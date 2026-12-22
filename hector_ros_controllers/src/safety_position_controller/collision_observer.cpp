#include "safety_position_controller/collision_observer.hpp"

#include <cmath>

namespace safety_position_controller
{

CollisionObserver::CollisionObserver( CollisionChecker *checker,
                                      std::vector<std::string> all_joint_names,
                                      std::vector<std::string> controlled_joints,
                                      std::vector<int> joint_v_index )
    : checker_( checker ), all_joint_names_( std::move( all_joint_names ) ),
      controlled_joints_( std::move( controlled_joints ) ),
      joint_v_index_( std::move( joint_v_index ) )
{
  projected_ = Eigen::VectorXd::Zero( static_cast<Eigen::Index>( joint_v_index_.size() ) );
  if ( !checker_ ) {
    return;
  }
  q_ = checker_->neutralConfiguration();
  pair_candidates_.reserve( checker_->getNumCollisionPairs() );
  // Resolving the slots once also tells us, once, which joints the collision model does
  // not represent: their positions are silently held at the neutral value.
  const auto resolve = [this]( const std::vector<std::string> &names,
                               std::vector<CollisionChecker::JointQSlot> &slots ) {
    slots.reserve( names.size() );
    for ( const auto &name : names ) {
      slots.push_back( checker_->getJointQSlot( name ) );
      if ( slots.back().index < 0 ) {
        unmodeled_joints_.push_back( name );
      }
    }
  };
  resolve( all_joint_names_, measured_slots_ );
  resolve( controlled_joints_, commanded_slots_ );
}

const std::vector<CollisionResult::PairInfo> &CollisionObserver::lastSafetyZonePairs() const
{
  static const std::vector<CollisionResult::PairInfo> kNone;
  return last_safety_zone_pairs_ ? *last_safety_zone_pairs_ : kNone;
}

void CollisionObserver::clearObservation()
{
  last_min_distance_ = std::numeric_limits<double>::max();
  last_min_distance_padding_ = 0.0;
  last_contact_distance_ = std::numeric_limits<double>::max();
  last_contact_padding_ = 0.0;
  last_contact_pair_index_ = std::numeric_limits<std::size_t>::max();
  last_safety_zone_pairs_ = nullptr;
  was_in_collision_ = false;
}

void CollisionObserver::reset()
{
  clearObservation();
  pair_candidates_.clear();
  observed_ = false;
}

CollisionObserver::Snapshot
CollisionObserver::observe( const bool checks_active, const std::vector<double> &measured_positions,
                            const bool state_valid, const Eigen::VectorXd &commanded_positions,
                            const double safety_zone_threshold )
{
  Snapshot snapshot;
  snapshot.observation.checks_active = checks_active && checker_;
  pair_candidates_.clear();
  observed_ = false;

  if ( !snapshot.observation.checks_active ) {
    clearObservation();
    return snapshot;
  }

  // Fewer positions than joints would silently check stale ones — fail safe.
  snapshot.observation.state_valid =
      state_valid && measured_positions.size() >= all_joint_names_.size();
  if ( !snapshot.observation.state_valid ) {
    // Nothing was observed this cycle: the caches must not keep reporting the
    // pre-fault distances as current.
    clearObservation();
    return snapshot;
  }

  // Measured everywhere, overlaid with the commanded configuration of the controlled
  // joints — the check must run at what is about to be written.
  for ( size_t i = 0; i < all_joint_names_.size(); ++i ) {
    CollisionChecker::writeJointPosition( q_, measured_slots_[i], measured_positions[i] );
  }
  for ( size_t i = 0; i < controlled_joints_.size(); ++i ) {
    CollisionChecker::writeJointPosition( q_, commanded_slots_[i],
                                          commanded_positions[static_cast<Eigen::Index>( i )] );
  }

  observed_ = true;
  // Always request gradients for the full zone: they ARE the constraints.
  checker_->setSafetyZoneThreshold( safety_zone_threshold );
  const auto &cc_result = checker_->checkCollisionQ( q_ );
  last_min_distance_ = cc_result.min_distance;
  last_min_distance_padding_ = cc_result.min_distance_padding;
  last_contact_distance_ = cc_result.min_clearance + cc_result.min_clearance_padding;
  last_contact_padding_ = cc_result.min_clearance_padding;
  last_contact_pair_index_ = cc_result.min_clearance_pair_index;
  last_safety_zone_pairs_ = &cc_result.safety_zone_pairs;
  snapshot.observation.in_collision = cc_result.in_collision;

  // The QP holds the arm right at the padding, so leaving it needs a margin
  if ( cc_result.in_collision ) {
    snapshot.collision_started = !was_in_collision_;
    was_in_collision_ = true;
  } else if ( was_in_collision_ && cc_result.min_clearance > kContactReleaseMargin ) {
    snapshot.collision_ended = true;
    was_in_collision_ = false;
  }

  for ( const auto &pair_info : cc_result.safety_zone_pairs ) {
    pair_candidates_.push_back(
        { pair_info.distance, pair_info.padding, &pair_info.gradient, pair_info.pair_index } );
  }
  snapshot.observation.pairs = &pair_candidates_;
  return snapshot;
}

const std::vector<double> &CollisionObserver::directionalInfo( const Eigen::VectorXd &velocity )
{
  const std::size_t num_pairs = checker_ ? checker_->getNumCollisionPairs() : 0;
  directional_.assign( num_pairs, std::numeric_limits<double>::quiet_NaN() );
  if ( !observed_ ) {
    return directional_;
  }
  for ( const auto &pi : lastSafetyZonePairs() ) {
    if ( pi.pair_index >= num_pairs ) {
      continue;
    }
    projectOntoJoints( pi.gradient, joint_v_index_, projected_ );
    directional_[pi.pair_index] = projected_.dot( velocity );
  }
  return directional_;
}

} // namespace safety_position_controller
