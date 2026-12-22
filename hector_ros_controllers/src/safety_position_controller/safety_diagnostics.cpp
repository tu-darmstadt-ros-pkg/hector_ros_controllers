#include "safety_position_controller/safety_diagnostics.hpp"

#include <algorithm>
#include <iomanip>
#include <limits>
#include <sstream>

namespace safety_position_controller
{

SafetyDiagnostics::SafetyDiagnostics( rclcpp_lifecycle::LifecycleNode::SharedPtr node,
                                      const Params &params, const CollisionChecker *checker )
    : node_( std::move( node ) ), params_( params ), checker_( checker )
{
  config_box_.set(
      StatusConfig{ {}, {}, {}, params_.set_current_limits, params_.check_self_collisions } );

  // Status publisher (latched)
  auto qos_latched = rclcpp::QoS( 1 ).transient_local().reliable();
  status_pub_ =
      node_->create_publisher<hector_ros_controllers_msgs::msg::SafetyPositionControllerStatus>(
          "~/status", qos_latched );

  // Debug joint state publishers (dynamically reconfigurable). Like ~/qp_debug below,
  // the publishers are created once and only the gate is toggled: destroying them from
  // the parameter callback would free them under the control thread's publish call.
  param_subscriber_ = std::make_shared<rclcpp::ParameterEventHandler>( node_ );
  js_in_.pub = node_->create_publisher<sensor_msgs::msg::JointState>( "~/debug_in_joint_states", 10 );
  js_out_.pub =
      node_->create_publisher<sensor_msgs::msg::JointState>( "~/debug_out_joint_states", 10 );
  debug_js_enabled_.store( params_.publish_debug_joint_states, std::memory_order_relaxed );
  cb_handle_debug_pubs_ = param_subscriber_->add_parameter_callback(
      "publish_debug_joint_states",
      [this]( const rclcpp::Parameter &p ) {
        debug_js_enabled_.store( p.as_bool(), std::memory_order_relaxed );
        const std::lock_guard<std::mutex> lock( timer_mutex_ );
        updateDebugTimer();
        RCLCPP_INFO( node_->get_logger(), "Debug joint state publishing %s",
                     p.as_bool() ? "enabled" : "disabled" );
      },
      node_->get_name() );

  // QP debug introspection publisher (dynamically reconfigurable)
  qp_debug_pub_ =
      node_->create_publisher<hector_ros_controllers_msgs::msg::SafetyQpDebug>( "~/qp_debug", 10 );
  qp_debug_enabled_.store( params_.publish_qp_debug, std::memory_order_relaxed );
  cb_handle_qp_debug_ = param_subscriber_->add_parameter_callback(
      "publish_qp_debug",
      [this]( const rclcpp::Parameter &p ) {
        qp_debug_enabled_.store( p.as_bool(), std::memory_order_relaxed );
        const std::lock_guard<std::mutex> lock( timer_mutex_ );
        updateDebugTimer();
        RCLCPP_INFO( node_->get_logger(), "QP debug publishing %s",
                     p.as_bool() ? "enabled" : "disabled" );
      },
      node_->get_name() );
}

void SafetyDiagnostics::updateSnapshot( const SafetyPipeline *pipeline, const double min_distance,
                                        const double min_distance_padding,
                                        const std::size_t num_pairs_in_safety_zone,
                                        const double manipulability )
{
  StatusSnapshot snap;
  snap.min_distance = min_distance;
  snap.min_distance_padding = min_distance_padding;
  snap.manipulability = manipulability;
  snap.num_pairs_in_safety_zone = static_cast<uint32_t>( num_pairs_in_safety_zone );
  if ( pipeline ) {
    const SafetyQpResult &qp_result = pipeline->lastResult();
    snap.qp_solved = qp_result.solved;
    snap.qp_braking = qp_result.braking;
    snap.qp_push_out_relaxed = qp_result.push_out_relaxed;
    snap.qp_num_collision_constraints = static_cast<uint32_t>( qp_result.num_collision_constraints );
    snap.qp_solve_time_us = qp_result.solve_time_us;
    snap.stalled = pipeline->stalled();
    snap.parked = pipeline->parked();
  }
  rt_status_box_.set( snap );
}

void SafetyDiagnostics::configure( std::vector<std::string> joint_names,
                                   std::vector<double> stiff_current_limits,
                                   std::vector<double> compliant_current_limits,
                                   const std::size_t max_constraints )
{
  const auto n = static_cast<Eigen::Index>( joint_names.size() );
  const auto m = static_cast<Eigen::Index>( max_constraints );
  {
    // A new activation starts without a capture: what the previous one left must
    // neither be published again nor be read against arrays sized for another limit.
    const std::lock_guard<std::mutex> lock( debug_mutex_ );
    qp_handoff_.reset( [&]( QpDebugSnapshot &qp ) {
      qp = QpDebugSnapshot{};
      for ( auto *v : { &qp.v_des, &qp.v_cmd, &qp.box_lb, &qp.box_ub, &qp.q_cmd } ) {
        v->setZero( n );
      }
      qp.reference.assign( joint_names.size(), 0.0 );
      qp.pair_indices.assign( max_constraints, 0 );
      for ( auto *v : { &qp.pair_distances, &qp.pair_rhs, &qp.pair_velocities } ) {
        v->setZero( m );
      }
    } );
    for ( auto *channel : { &js_in_, &js_out_ } ) {
      channel->handoff.reset(
          [&]( JointStateSnapshot &js ) { js.values.assign( joint_names.size(), 0.0 ); } );
    }

    debug_joint_names_ = joint_names;
    debug_velocity_interface_ = params_.interface_type == "velocity";
    pair_names_.clear();
    const std::size_t num_pairs = checker_ ? checker_->getNumCollisionPairs() : 0;
    pair_names_.reserve( num_pairs );
    for ( std::size_t k = 0; k < num_pairs; ++k ) {
      const auto [name_a, name_b] = checker_->getPairNames( k );
      pair_names_.push_back( name_a + "<->" + name_b );
    }
  }

  config_box_.set( StatusConfig{ std::move( joint_names ), std::move( stiff_current_limits ),
                                 std::move( compliant_current_limits ), params_.set_current_limits,
                                 params_.check_self_collisions } );
  // The snapshot outlives a deactivation, so drop it here: the first status of a new
  // activation must not report the previous one's park/stall state.
  rt_status_box_.set( StatusSnapshot{} );
}

void SafetyDiagnostics::publishStatus( const StatusFlags &flags )
{
  if ( !status_pub_ ) {
    return;
  }
  const StatusSnapshot snap = rt_status_box_.get();
  const StatusConfig config = config_box_.get();
  hector_ros_controllers_msgs::msg::SafetyPositionControllerStatus msg;
  msg.header.stamp = node_->now();
  msg.safety_bypass_active = flags.bypass_active;
  msg.compliant_mode = flags.compliant_mode;
  msg.current_limits_enabled = config.current_limits_enabled;
  msg.collision_check_enabled = config.collision_check_enabled;
  msg.min_collision_distance = snap.min_distance;
  msg.min_collision_distance_padding = snap.min_distance_padding;
  msg.num_pairs_in_safety_zone = snap.num_pairs_in_safety_zone;
  msg.manipulability = snap.manipulability;
  msg.qp_solved = snap.qp_solved;
  msg.qp_braking = snap.qp_braking;
  msg.qp_push_out_relaxed = snap.qp_push_out_relaxed;
  msg.qp_num_collision_constraints = snap.qp_num_collision_constraints;
  msg.qp_solve_time_us = snap.qp_solve_time_us;
  msg.stalled = snap.stalled;
  msg.parked = snap.parked;

  // Populate active current limits per joint (only meaningful when current_limits_enabled)
  if ( config.current_limits_enabled ) {
    msg.joint_names = config.joint_names;
    msg.current_limits =
        flags.compliant_mode ? config.compliant_current_limits : config.stiff_current_limits;
  }

  status_pub_->publish( msg );
}

void SafetyDiagnostics::captureQpDebug( const rclcpp::Time &stamp, const SafetyPipeline &pipeline,
                                        const std::vector<double> &processed_reference )
{
  QpDebugSnapshot &snap = qp_handoff_.staging();
  const auto n = static_cast<std::size_t>( snap.v_des.size() );
  if ( !qp_debug_enabled_.load( std::memory_order_relaxed ) || !qp_debug_pub_ ||
       pipeline.velocity().size() != snap.v_des.size() || processed_reference.size() < n ) {
    return;
  }
  const SafetyQpResult &qp_result = pipeline.lastResult();

  snap.stamp = stamp;
  snap.v_des = pipeline.qpInput().v_des;
  snap.v_cmd = pipeline.velocity();
  snap.box_lb = pipeline.limiter().lastBoxLower();
  snap.box_ub = pipeline.limiter().lastBoxUpper();
  snap.q_cmd = pipeline.commandedPositions();
  std::copy_n( processed_reference.begin(), n, snap.reference.begin() );

  const auto &pair_indices = pipeline.constraintPairIndices();
  snap.num_pairs = std::min( { static_cast<std::size_t>( qp_result.num_collision_constraints ),
                               pair_indices.size(), snap.pair_indices.size() } );
  const auto num_pairs = static_cast<Eigen::Index>( snap.num_pairs );
  std::copy_n( pair_indices.begin(), snap.num_pairs, snap.pair_indices.begin() );
  snap.pair_distances.head( num_pairs ) = pipeline.qpInput().collisions.distances().head( num_pairs );
  snap.pair_rhs.head( num_pairs ) = qp_result.collision_rhs.head( num_pairs );
  snap.pair_velocities.head( num_pairs ) = qp_result.collision_velocity.head( num_pairs );

  snap.solved = qp_result.solved;
  snap.braking = qp_result.braking;
  snap.push_out_relaxed = qp_result.push_out_relaxed;
  snap.bounds_conflict = qp_result.bounds_conflict;
  snap.solve_time_us = qp_result.solve_time_us;
  snap.iterations = qp_result.iterations;
  qp_handoff_.commit();
}

void SafetyDiagnostics::captureJointStateIn( const rclcpp::Time &stamp,
                                             const std::vector<double> &values )
{ captureJointState( js_in_, stamp, values ); }

void SafetyDiagnostics::captureJointStateOut( const rclcpp::Time &stamp,
                                              const std::vector<double> &values )
{ captureJointState( js_out_, stamp, values ); }

void SafetyDiagnostics::captureJointState( JointStateChannel &channel, const rclcpp::Time &stamp,
                                           const std::vector<double> &values )
{
  JointStateSnapshot &snap = channel.handoff.staging();
  if ( !debug_js_enabled_.load( std::memory_order_relaxed ) || values.size() != snap.values.size() ) {
    return;
  }
  snap.stamp = stamp;
  std::copy( values.begin(), values.end(), snap.values.begin() );
  channel.handoff.commit();
}

void SafetyDiagnostics::startDebugPublishing( const double period,
                                              std::shared_ptr<CollisionVisualizer> visualizer )
{
  const std::lock_guard<std::mutex> lock( timer_mutex_ );
  debug_visualizer_ = std::move( visualizer );
  debug_timer_ = node_->create_wall_timer( std::chrono::duration<double>( period ),
                                           [this]() { publishDebug(); } );
  updateDebugTimer();
}

void SafetyDiagnostics::stopDebugPublishing()
{
  const std::lock_guard<std::mutex> lock( timer_mutex_ );
  debug_timer_.reset();
  debug_visualizer_.reset();
}

void SafetyDiagnostics::updateDebugTimer()
{
  if ( !debug_timer_ ) {
    return;
  }
  const bool enabled = debug_visualizer_ || qp_debug_enabled_.load( std::memory_order_relaxed ) ||
                       debug_js_enabled_.load( std::memory_order_relaxed );
  if ( !enabled ) {
    debug_timer_->cancel();
  } else if ( debug_timer_->is_canceled() ) {
    debug_timer_->reset();
  }
}

void SafetyDiagnostics::publishDebug()
{
  std::shared_ptr<CollisionVisualizer> visualizer;
  {
    const std::lock_guard<std::mutex> lock( timer_mutex_ );
    visualizer = debug_visualizer_;
  }
  if ( visualizer ) {
    visualizer->publishPending();
  }

  // Built under the lock, published outside it: a slow subscriber must not hold up an
  // activation waiting in configure().
  std::optional<sensor_msgs::msg::JointState> js_in, js_out;
  std::optional<hector_ros_controllers_msgs::msg::SafetyQpDebug> qp_debug;
  {
    const std::lock_guard<std::mutex> lock( debug_mutex_ );
    if ( debug_js_enabled_.load( std::memory_order_relaxed ) ) {
      js_in = buildJointState( js_in_ );
      js_out = buildJointState( js_out_ );
    }
    if ( qp_debug_enabled_.load( std::memory_order_relaxed ) ) {
      qp_debug = buildQpDebug();
    }
  }
  if ( js_in && js_in_.pub ) {
    js_in_.pub->publish( *js_in );
  }
  if ( js_out && js_out_.pub ) {
    js_out_.pub->publish( *js_out );
  }
  if ( qp_debug && qp_debug_pub_ ) {
    qp_debug_pub_->publish( *qp_debug );
  }
}

std::optional<hector_ros_controllers_msgs::msg::SafetyQpDebug> SafetyDiagnostics::buildQpDebug()
{
  const QpDebugSnapshot *pending = qp_handoff_.take();
  if ( !pending ) {
    return std::nullopt;
  }
  const QpDebugSnapshot &snap = *pending;

  hector_ros_controllers_msgs::msg::SafetyQpDebug msg;
  msg.header.stamp = snap.stamp;
  msg.joint_names = debug_joint_names_;
  msg.v_des.assign( snap.v_des.begin(), snap.v_des.end() );
  msg.v_cmd.assign( snap.v_cmd.begin(), snap.v_cmd.end() );
  msg.box_lb.assign( snap.box_lb.begin(), snap.box_lb.end() );
  msg.box_ub.assign( snap.box_ub.begin(), snap.box_ub.end() );
  msg.q_cmd.assign( snap.q_cmd.begin(), snap.q_cmd.end() );
  const std::vector<double> unused( snap.reference.size(), std::numeric_limits<double>::quiet_NaN() );
  msg.q_ref = debug_velocity_interface_ ? unused : snap.reference;
  msg.v_ref = debug_velocity_interface_ ? snap.reference : unused;

  const auto num_pairs = static_cast<Eigen::Index>( snap.num_pairs );
  msg.pair_names.reserve( snap.num_pairs );
  for ( std::size_t k = 0; k < snap.num_pairs; ++k ) {
    const std::size_t pair_index = snap.pair_indices[k];
    msg.pair_names.push_back( pair_index < pair_names_.size() ? pair_names_[pair_index] : "<->" );
  }
  msg.pair_distances.assign( snap.pair_distances.begin(), snap.pair_distances.begin() + num_pairs );
  msg.pair_rhs.assign( snap.pair_rhs.begin(), snap.pair_rhs.begin() + num_pairs );
  msg.pair_velocities.assign( snap.pair_velocities.begin(), snap.pair_velocities.begin() + num_pairs );

  msg.solved = snap.solved;
  msg.braking = snap.braking;
  msg.push_out_relaxed = snap.push_out_relaxed;
  msg.bounds_conflict = snap.bounds_conflict;
  msg.solve_time_us = snap.solve_time_us;
  msg.iterations = snap.iterations;
  return msg;
}

std::optional<sensor_msgs::msg::JointState>
SafetyDiagnostics::buildJointState( JointStateChannel &channel )
{
  const JointStateSnapshot *snap = channel.handoff.take();
  if ( !snap ) {
    return std::nullopt;
  }
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = snap->stamp;
  msg.name = debug_joint_names_;
  // A velocity in the position field would plot as a joint sitting at half a radian.
  ( debug_velocity_interface_ ? msg.velocity : msg.position ) = snap->values;
  return msg;
}

void SafetyDiagnostics::recordEvent( const Event &event )
{
  if ( !events_.push( event ) ) {
    dropped_events_.fetch_add( 1, std::memory_order_relaxed );
  }
}

std::optional<SafetyDiagnostics::BlockedJoint>
SafetyDiagnostics::blockedJoint( const SafetyPipeline &pipeline, const std::size_t joint ) const
{
  const SafetyQpInput &qp_input = pipeline.qpInput();
  const auto idx = static_cast<Eigen::Index>( joint );
  const double v_des = qp_input.v_des[idx];
  const double thr = params_.qp_stall_velocity_threshold;
  if ( std::abs( v_des ) <= thr || std::abs( pipeline.velocity()[idx] ) > thr ) {
    return std::nullopt;
  }
  BlockedJoint blocked{ .joint = joint, .direction = v_des > 0.0 ? 1 : -1 };
  // The constraint whose normal opposes the desired direction most answers "why is it stuck"
  const auto &pair_indices = pipeline.constraintPairIndices();
  const auto num_constraints =
      std::min( static_cast<std::size_t>( qp_input.collisions.size() ), pair_indices.size() );
  double worst_opposition = 0.0;
  for ( std::size_t k = 0; k < num_constraints; ++k ) {
    const auto kk = static_cast<Eigen::Index>( k );
    const double opposition = -qp_input.collisions.normal( kk )[idx] * blocked.direction;
    if ( opposition > worst_opposition ) {
      worst_opposition = opposition;
      blocked.pair_index = pair_indices[k];
      blocked.pair_distance = qp_input.collisions.distance( kk );
      blocked.pair_padding = qp_input.collisions.padding( kk );
      blocked.gradient = -opposition * blocked.direction;
    }
  }
  return blocked;
}

void SafetyDiagnostics::recordStall( const Event::Type type, const SafetyPipeline &pipeline,
                                     const double min_distance, const double padding )
{
  Event event{ .type = type,
               .min_distance = min_distance,
               .padding = padding,
               .stall_time = pipeline.stallTime() };
  for ( std::size_t i = 0; i < params_.joints.size(); ++i ) {
    const auto blocked = blockedJoint( pipeline, i );
    if ( !blocked ) {
      continue;
    }
    recordEvent( { .type = Event::Type::BlockedDirection, .blocked = *blocked } );
    if ( event.blocked.joint == kNone ||
         std::abs( blocked->gradient ) > std::abs( event.blocked.gradient ) ) {
      event.blocked = *blocked;
    }
  }
  recordEvent( event );
}

void SafetyDiagnostics::logEvents()
{
  const std::lock_guard<std::mutex> events_lock( events_mutex_ );
  const std::lock_guard<std::mutex> names_lock( debug_mutex_ );
  Event event;
  while ( events_.pop( event ) ) { logEvent( event ); }
  if ( const auto dropped = dropped_events_.exchange( 0, std::memory_order_relaxed ); dropped > 0 ) {
    RCLCPP_WARN( node_->get_logger(), "%zu safety events were dropped from this log.", dropped );
  }
}

void SafetyDiagnostics::logEvent( const Event &event ) const
{
  const auto logger = node_->get_logger();
  switch ( event.type ) {
  case Event::Type::ContactStarted: {
    const std::string more =
        event.num_pairs > 1 ? " (" + std::to_string( event.num_pairs ) + " pairs in the padding)"
                            : "";
    if ( event.min_distance < 0.0 ) {
      RCLCPP_WARN( logger, "Collision: '%s' penetrates by %.4f m%s. QP pushing out.",
                   pairName( event.pair_index ).c_str(), -event.min_distance, more.c_str() );
    } else {
      RCLCPP_WARN( logger, "Padding contact: '%s' at %.4f m (padding %.4f m)%s. QP holding.",
                   pairName( event.pair_index ).c_str(), event.min_distance, event.padding,
                   more.c_str() );
    }
    break;
  }
  case Event::Type::ContactEnded:
    RCLCPP_INFO( logger, "Padding contact cleared (min_dist=%.4f m, padding %.4f m).",
                 event.min_distance, event.padding );
    break;
  case Event::Type::Stalled:
    RCLCPP_WARN( logger,
                 "Motion stalled for %.1f s (min_dist=%.4f m, padding %.4f m): %s. Upstream "
                 "should replan.",
                 event.stall_time, event.min_distance, event.padding,
                 describe( event.blocked ).c_str() );
    break;
  case Event::Type::Parked:
    RCLCPP_WARN( logger,
                 "Stalled for %.1f s, parking: %s. The limb holds position until a new command "
                 "arrives, even if the blockage clears.",
                 event.stall_time, describe( event.blocked ).c_str() );
    break;
  case Event::Type::StallResumed:
    RCLCPP_INFO( logger, "Motion resumed after stall." );
    break;
  case Event::Type::NewReference:
    RCLCPP_INFO( logger, "New reference received, resuming from parked state." );
    break;
  case Event::Type::BlockedDirection:
    RCLCPP_DEBUG( logger, "Blocked direction: %s.", describe( event.blocked ).c_str() );
    break;
  }
}

std::string SafetyDiagnostics::describe( const BlockedJoint &blocked ) const
{
  if ( blocked.joint >= debug_joint_names_.size() ) {
    return "no blocked joint identified";
  }
  std::ostringstream oss;
  oss << debug_joint_names_[blocked.joint] << "[" << ( blocked.direction > 0 ? "+" : "-" ) << "] ";
  if ( blocked.pair_index == kNone ) {
    oss << "has no opposing collision constraint (velocity or position bounds?)";
  } else {
    oss << "blocked by '" << pairName( blocked.pair_index ) << "' (d=" << std::fixed
        << std::setprecision( 4 ) << blocked.pair_distance << " m, padding " << blocked.pair_padding
        << " m, g_i=" << std::setprecision( 3 ) << blocked.gradient << ")";
  }
  return oss.str();
}

const std::string &SafetyDiagnostics::pairName( const std::size_t pair_index ) const
{
  static const std::string kUnknown = "unknown";
  return pair_index < pair_names_.size() ? pair_names_[pair_index] : kUnknown;
}

} // namespace safety_position_controller
