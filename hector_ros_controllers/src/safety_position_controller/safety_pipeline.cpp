#include "safety_position_controller/safety_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace safety_position_controller
{
namespace
{
/// A command may legitimately lead its joint by tracking_leash. Twice that means the
/// hardware left on its own (backdriven, slipping, a re-homed encoder), not that it is
/// merely lagging: the configuration the collision check ran on no longer describes the
/// robot, so the caller is told to treat the safety state as unobservable.
constexpr double kDivergenceLeashFactor = 2.0;
} // namespace

void projectOntoJoints( const Eigen::VectorXd &gradient, const std::vector<int> &joint_v_index,
                        Eigen::VectorXd &projected )
{
  for ( std::size_t i = 0; i < joint_v_index.size(); ++i ) {
    const int v_idx = joint_v_index[i];
    projected[static_cast<Eigen::Index>( i )] =
        ( v_idx >= 0 && v_idx < gradient.size() ) ? gradient[v_idx] : 0.0;
  }
}

SafetyPipeline::SafetyPipeline( Config config )
    : config_( std::move( config ) ), monitor_( config_.stall_park )
{
  const std::size_t n = config_.joints.size();
  const auto ni = static_cast<Eigen::Index>( n );
  if ( n == 0 ) {
    throw std::invalid_argument( "SafetyPipeline: joints must not be empty" );
  }
  if ( config_.deviation_limits.size() != n ) {
    throw std::invalid_argument( "SafetyPipeline: deviation_limits size mismatch" );
  }
  if ( config_.joint_v_index.empty() ) {
    config_.joint_v_index.assign( n, -1 );
  } else if ( config_.joint_v_index.size() != n ) {
    throw std::invalid_argument( "SafetyPipeline: joint_v_index size mismatch" );
  }
  // The checker reads a pair cap of 0 as "unlimited"; here it would silently drop every
  // collision constraint.
  if ( config_.qp.max_collision_constraints == 0 ) {
    throw std::invalid_argument( "SafetyPipeline: qp.max_collision_constraints must be > 0" );
  }

  if ( config_.velocity_mode ) {
    // Without a position target these bound nothing. Zeroed here so config() shows it
    config_.reference_leash_time = 0.0;
    config_.tracking_leash = 0.0;
    std::fill( config_.deviation_limits.begin(), config_.deviation_limits.end(), 0.0 );
  }

  // A continuous joint's lag is only known modulo a full turn, so the divergence bound
  // has to be reachable before the wrapped lag could alias into the wrong half turn.
  if ( config_.tracking_leash > 0.0 && kDivergenceLeashFactor * config_.tracking_leash >= M_PI ) {
    for ( const JointInfo &joint : config_.joints ) {
      if ( joint.type == JointType::CONTINUOUS ) {
        throw std::invalid_argument(
            "SafetyPipeline: tracking_leash is too large for a continuous joint; the "
            "measured lag is only known modulo a full turn, so it must stay below pi/2" );
      }
    }
  }

  limiter_ = std::make_unique<SafetyQpLimiter>( n, config_.qp ); // validates qp params

  cmd_ = Eigen::VectorXd::Zero( ni );
  vel_ = Eigen::VectorXd::Zero( ni );
  ref_leashed_ = Eigen::VectorXd::Zero( ni );
  input_.v_des = Eigen::VectorXd::Zero( ni );
  input_.v_prev = Eigen::VectorXd::Zero( ni );
  input_.q = Eigen::VectorXd::Zero( ni );
  input_.q_lo = Eigen::VectorXd::Constant( ni, -std::numeric_limits<double>::infinity() );
  input_.q_hi = Eigen::VectorXd::Constant( ni, std::numeric_limits<double>::infinity() );
  input_.collisions.reserve( static_cast<Eigen::Index>( config_.qp.max_collision_constraints ), ni );
  normal_ = Eigen::VectorXd::Zero( ni );
  constraint_pair_indices_.reserve( config_.qp.max_collision_constraints );
  input_.hold.assign( n, 0 );
  reference_.assign( n, std::numeric_limits<double>::quiet_NaN() );
  parked_reference_.assign( n, std::numeric_limits<double>::quiet_NaN() );
  unwrapped_reference_.assign( n, std::numeric_limits<double>::quiet_NaN() );
}

bool SafetyPipeline::prepare( const std::vector<double> &reference,
                              const std::vector<double> &measured, const bool bypass_active,
                              const double period )
{
  period_ = std::isfinite( period ) && period > 0.0 ? period : 0.0;
  // The step the desired velocity aims to cover; without time passing nothing moves
  // anyway, so the nominal step keeps it well-defined.
  const double step = period_ > 0.0 ? period_ : config_.qp.dt;
  input_.dt = step;
  const std::size_t n = config_.joints.size();
  reference_.assign( reference.begin(), reference.end() );

  if ( !state_valid_ ) {
    for ( std::size_t i = 0; i < n; ++i ) { cmd_[static_cast<Eigen::Index>( i )] = measured[i]; }
    // The measurement may be wrapped, so the next reference anchors to the rebased command
    std::fill( unwrapped_reference_.begin(), unwrapped_reference_.end(),
               std::numeric_limits<double>::quiet_NaN() );
    vel_.setZero();
    monitor_.resetStall();
    state_valid_ = true;
  } else if ( config_.velocity_mode ) {
    // Follow the joint, one step ahead so the collision check sees where it is going
    for ( std::size_t i = 0; i < n; ++i ) {
      const auto idx = static_cast<Eigen::Index>( i );
      cmd_[idx] = measured[i] + vel_[idx] * step;
    }
  }
  if ( park_pending_ ) {
    monitor_.park();
    latchPark();
    park_pending_ = false;
  }

  // ---- Desired velocity toward the (leashed) reference ----
  wants_motion_ = false;
  measurement_diverged_ = false;
  for ( std::size_t i = 0; i < n; ++i ) {
    const auto idx = static_cast<Eigen::Index>( i );
    const JointInfo &joint = config_.joints[i];

    // Position limits (damper handled inside the QP); bypass extends them
    if ( joint.has_position_limits && joint.type != JointType::CONTINUOUS ) {
      const double tolerance =
          bypass_active ? ( joint.upper_limit - joint.lower_limit ) * config_.bypass_limit_tolerance
                        : 0.0;
      input_.q_lo[idx] = joint.lower_limit - tolerance;
      input_.q_hi[idx] = joint.upper_limit + tolerance;
    } else {
      input_.q_lo[idx] = -std::numeric_limits<double>::infinity();
      input_.q_hi[idx] = std::numeric_limits<double>::infinity();
    }

    if ( config_.velocity_mode ) {
      // The reference is the desired velocity. Limits, boxes and collisions still apply
      const double v_max = config_.qp.v_max[idx];
      const double v_ref =
          std::isfinite( reference[i] ) ? std::clamp( reference[i], -v_max, v_max ) : 0.0;
      ref_leashed_[idx] = cmd_[idx];
      input_.v_des[idx] = v_ref;
      wants_motion_ |= std::abs( v_ref ) > config_.stall_velocity_threshold;
      continue;
    }

    double diff = 0.0;
    if ( !std::isfinite( reference[i] ) ) {
      unwrapped_reference_[i] = std::numeric_limits<double>::quiet_NaN();
    } else {
      double target = reference[i];
      if ( joint.type == JointType::CONTINUOUS ) {
        // A new reference takes the shortest path from the command, a moving one keeps its
        // turns, so a lead beyond half a turn is never mirrored into the other direction
        const double anchor =
            std::isfinite( unwrapped_reference_[i] ) ? unwrapped_reference_[i] : cmd_[idx];
        unwrapped_reference_[i] = anchor + get_signed_distance( anchor, reference[i] );
        target = unwrapped_reference_[i];
      }
      // Keep the tracked target reachable. Widened to include the current command so a
      // joint resting outside its limits is held rather than asked to move further.
      target = std::clamp( target, std::min( input_.q_lo[idx], cmd_[idx] ),
                           std::max( input_.q_hi[idx], cmd_[idx] ) );
      diff = target - cmd_[idx];
      if ( config_.reference_leash_time > 0.0 ) {
        const double leash = config_.qp.v_max[idx] * config_.reference_leash_time;
        diff = std::clamp( diff, -leash, leash );
      }
    }
    ref_leashed_[idx] = cmd_[idx] + diff;
    input_.v_des[idx] =
        SafetyQpLimiter::desiredVelocity( diff, config_.qp.v_max[idx], config_.qp.a_dec[idx], step );
    wants_motion_ |= std::abs( input_.v_des[idx] ) > config_.stall_velocity_threshold;

    // Per-joint deviation box around the leashed reference: bounds how far every link
    // may leave the upstream-validated path. One-sided (widened to include the current
    // command): prevents drifting further, never demands catch-up.
    const double dev_limit = bypass_active ? 0.0 : config_.deviation_limits[i];
    if ( dev_limit > 0.0 ) {
      input_.q_lo[idx] =
          std::max( input_.q_lo[idx], std::min( ref_leashed_[idx] - dev_limit, cmd_[idx] ) );
      input_.q_hi[idx] =
          std::min( input_.q_hi[idx], std::max( ref_leashed_[idx] + dev_limit, cmd_[idx] ) );
    }

    // Anti-windup box around the measured position: bounds how far the command may run
    // ahead of the hardware, so a joint that cannot follow (compliant mode, contact, a
    // blockage) stores no energy and is reported as stalled instead. A box rather than a
    // correction after the solve: the QP brakes into it under its own velocity and
    // acceleration limits, and the configuration that was collision-checked is the one
    // that gets written. Unlike the deviation box this one is not widened to include the
    // command — a box only ever forbids motion, so an unreachable bound holds the command
    // where it is (positionLimitBound is 0 for a negative distance) without pulling it
    // toward a measurement that ran away by itself. Continuous joints integrate cmd_
    // freely while the hardware reports wrapped angles, so the box is centered in the
    // command's frame rather than the measurement's.
    if ( config_.tracking_leash > 0.0 && std::isfinite( measured[i] ) ) {
      const double lag = ( joint.type == JointType::CONTINUOUS )
                             ? get_signed_distance( measured[i], cmd_[idx] )
                             : ( cmd_[idx] - measured[i] );
      const double center = cmd_[idx] - lag;
      input_.q_lo[idx] = std::max( input_.q_lo[idx], center - config_.tracking_leash );
      input_.q_hi[idx] = std::min( input_.q_hi[idx], center + config_.tracking_leash );
      // The box bounds how far the command may LEAD the joint; it deliberately does not
      // chase a joint that leaves on its own. Report that case instead of steering a
      // model the robot has left: unbounded divergence would both invalidate the
      // collision check (it runs at the command) and, for a continuous joint, let the
      // wrapped lag alias into the wrong half turn and mirror the box.
      measurement_diverged_ |= std::abs( lag ) > kDivergenceLeashFactor * config_.tracking_leash;
    }
  }

  // ---- Parked: the latched reference is abandoned; hold until a NEW command ----
  bool resumed_from_park = false;
  if ( monitor_.parked() ) {
    // A velocity demand is released by a changed demand or by letting go and asking again.
    demand_released_ = demand_released_ || !demandsMotion( reference );
    if ( isNewReference( reference ) ) {
      monitor_.releasePark();
      resumed_from_park = true;
    } else {
      input_.v_des.setZero();
      wants_motion_ = false;
    }
  }

  // ---- Hold joints the reference is not asking to move ----
  // Evaluated on the FINAL v_des (park zeroes it), so a parked limb is pinned too. The
  // QP clamps a held joint toward zero velocity at its deceleration limit, which makes
  // it unavailable for flow-around and push-out: a resting limb that carries load is
  // never swept aside by a collision another joint drove into. The commanded joint is
  // blocked instead and, if it stays blocked, reported as stalled.
  for ( std::size_t i = 0; i < n; ++i ) {
    input_.hold[i] =
        config_.hold_unrequested && std::abs( input_.v_des[static_cast<Eigen::Index>( i )] ) <=
                                        config_.hold_velocity_threshold
            ? 1
            : 0;
  }

  input_.v_prev = vel_;
  input_.q = cmd_;
  return resumed_from_park;
}

SafetyPipeline::Events SafetyPipeline::step( const CollisionObservation &obs )
{
  // ---- Collision damper constraints ----
  input_.collisions.clear();
  constraint_pair_indices_.clear();
  if ( obs.checks_active ) {
    if ( obs.state_valid && obs.pairs ) {
      bool pairs_finite = true;
      for ( const auto &candidate : *obs.pairs ) {
        if ( candidate.gradient ) {
          projectOntoJoints( *candidate.gradient, config_.joint_v_index, normal_ );
        } else {
          normal_.setZero();
        }
        // A non-finite row never binds, so the pair would silently stop constraining.
        if ( !std::isfinite( candidate.distance ) || !normal_.allFinite() ) {
          pairs_finite = false;
          continue;
        }
        // A pair the controlled joints cannot influence must not constrain (or even
        // infeasible-block) the QP. Candidates are sorted closest-first, so a full
        // storage keeps the closest ones.
        if ( normal_.norm() > 1e-12 &&
             input_.collisions.push( normal_, candidate.distance, candidate.padding ) ) {
          constraint_pair_indices_.push_back( candidate.pair_index );
        }
      }
      if ( !pairs_finite || ( obs.in_collision && input_.collisions.empty() ) ) {
        // A pair without a usable distance, or in collision without usable constraints
        // (e.g. NaN/Inf positions → blanket collision without pairs): state untrusted →
        // stop demanding motion, QP brakes.
        input_.v_des.setZero();
        wants_motion_ = false;
        holdAll();
      }
    } else {
      // Safety state unobservable → stop demanding motion; the QP brakes smoothly.
      input_.v_des.setZero();
      wants_motion_ = false;
      holdAll();
    }
  }

  Events events;
  if ( period_ <= 0.0 ) {
    // No time passed. A position left as it is holds, a velocity must be zeroed
    if ( config_.velocity_mode ) {
      vel_.setZero();
    }
    return events;
  }

  // ---- Solve, integrate, clamp ----
  const SafetyQpResult &result = limiter_->solve( input_ );
  vel_ = result.v;
  if ( !config_.velocity_mode ) {
    // In velocity mode the hardware integrates and cmd_ stays the checked configuration
    cmd_ += vel_ * period_;
  }

  // ---- Stall detection: reference demands motion but the QP output is ~zero ----
  const bool moving = vel_.cwiseAbs().maxCoeff() > config_.stall_velocity_threshold;
  events.stall = monitor_.update( wants_motion_, moving, period_ );
  if ( events.stall.parked ) {
    latchPark();
  }
  return events;
}

void SafetyPipeline::holdAll()
{
  // Keeps the hold flags consistent with a v_des that step() zeroed after prepare()
  // decided them; a no-op unless the mode is on.
  if ( config_.hold_unrequested ) {
    std::fill( input_.hold.begin(), input_.hold.end(), uint8_t{ 1 } );
  }
}

void SafetyPipeline::latchPark()
{
  parked_reference_ = reference_;
  demand_released_ = false;
}

bool SafetyPipeline::demandsMotion( const std::vector<double> &reference ) const
{
  for ( std::size_t i = 0; i < config_.joints.size(); ++i ) {
    // Non-finite is no demand, so an inf glitch cannot release a park
    if ( std::isfinite( reference[i] ) && std::abs( reference[i] ) > config_.park_resume_threshold ) {
      return true;
    }
  }
  return false;
}

bool SafetyPipeline::isNewReference( const std::vector<double> &reference ) const
{
  if ( config_.velocity_mode ) {
    if ( !demandsMotion( reference ) ) {
      return false;
    }
    if ( demand_released_ ) {
      return true;
    }
    // A position controller upstream never lets go, a changed demand is its new request.
    // Compared as commanded, since a change beyond the speed limit asks for the same motion.
    for ( std::size_t i = 0; i < config_.joints.size(); ++i ) {
      const double v_max = config_.qp.v_max[static_cast<Eigen::Index>( i )];
      const double parked = std::isfinite( parked_reference_[i] )
                                ? std::clamp( parked_reference_[i], -v_max, v_max )
                                : 0.0;
      if ( std::isfinite( reference[i] ) && std::abs( std::clamp( reference[i], -v_max, v_max ) -
                                                      parked ) > config_.park_resume_threshold ) {
        return true;
      }
    }
    return false;
  }
  for ( std::size_t i = 0; i < config_.joints.size(); ++i ) {
    const double ref = reference[i];
    // Non-finite means "no target" (same as prepare()): an inf glitch must not count as
    // a new command and release the park.
    if ( !std::isfinite( ref ) ) {
      continue;
    }
    if ( !std::isfinite( parked_reference_[i] ) ) {
      return true;
    }
    const double delta = ( config_.joints[i].type == JointType::CONTINUOUS )
                             ? get_signed_distance( parked_reference_[i], ref )
                             : ( ref - parked_reference_[i] );
    if ( std::abs( delta ) > config_.park_resume_threshold ) {
      return true;
    }
  }
  return false;
}

} // namespace safety_position_controller
