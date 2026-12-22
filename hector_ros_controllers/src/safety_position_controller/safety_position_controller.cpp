#include "safety_position_controller/safety_position_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <utility>

#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include <hector_ros_controllers/reference_handles.hpp>
#include <rclcpp/rclcpp.hpp>

namespace safety_position_controller
{

SafetyPositionController::SafetyPositionController()
    : controller_interface::ChainableControllerInterface()
{
}

bool SafetyPositionController::on_set_chained_mode( const bool )
{
  // switching the reference source must not resume a stale target
  return hector_ros_controllers::invalidate_references( ordered_exported_reference_interfaces_ );
}

controller_interface::CallbackReturn SafetyPositionController::on_init()
{
  const auto node = get_node();
  if ( !node ) {
    RCLCPP_ERROR( rclcpp::get_logger( "SafetyPositionController" ), "No node in on_init()" );
    return controller_interface::CallbackReturn::ERROR;
  }

  try {
    param_listener_ = std::make_shared<ParamListener>( get_node() );
    params_ = param_listener_->get_params();
    safety_bypass_timeout_.store( params_.safety_bypass_timeout, std::memory_order_relaxed );
  } catch ( const std::exception &e ) {
    RCLCPP_WARN( get_node()->get_logger(), "Exception thrown during init stage with message: %s",
                 e.what() );
    return controller_interface::CallbackReturn::ERROR;
  }

  // Get SRDF: prefer parameter, fall back to topic subscription. Declared, because the
  // controller manager passes it as a parameter override, which only a declared parameter sees.
  if ( !get_node()->has_parameter( "robot_description_semantic" ) ) {
    get_node()->declare_parameter<std::string>( "robot_description_semantic", "" );
  }
  srdf_ = get_node()->get_parameter( "robot_description_semantic" ).as_string();
  if ( !srdf_.empty() ) {
    srdf_received_ = true;
    RCLCPP_INFO( get_node()->get_logger(), "Loaded robot_description_semantic from parameter." );
  } else {
    RCLCPP_INFO( get_node()->get_logger(),
                 "robot_description_semantic parameter not set, subscribing to topic." );
    auto qos = rclcpp::QoS( 10 );
    qos.transient_local();
    semantic_description_sub_ = get_node()->create_subscription<std_msgs::msg::String>(
        "robot_description_semantic", qos, [this]( const std_msgs::msg::String::SharedPtr msg ) {
          const std::lock_guard<std::mutex> lock( srdf_mutex_ );
          srdf_ = msg->data;
          srdf_received_ = true;
        } );
  }

  // Read-only, cached to keep string comparisons out of the cycle
  velocity_mode_ = params_.interface_type == "velocity";

  if ( params_.check_self_collisions ) {
    collision_checker_ = std::make_unique<CollisionChecker>( node, params_.collision_padding,
                                                             params_.collision_cache_epsilon );
  }

  auto parsed = parse_joint_infos( this->get_robot_description(), params_.joints,
                                   params_.default_velocity_limit );
  for ( const auto &warning : parsed.warnings ) {
    RCLCPP_WARN( node->get_logger(), "%s", warning.c_str() );
  }
  if ( !parsed.ok ) {
    RCLCPP_ERROR( node->get_logger(), "Failed to parse URDF / joint limits." );
    return controller_interface::CallbackReturn::ERROR;
  }
  all_joint_names_ = std::move( parsed.all_joint_names );
  joint_infos_ = std::move( parsed.joints );

  // Status / debug ROS I/O (needed by the service callbacks below)
  diagnostics_ = std::make_unique<SafetyDiagnostics>( node, params_, collision_checker_.get() );

  if ( params_.set_current_limits ) {
    enforce_current_limits_service_ = node->create_service<std_srvs::srv::SetBool>(
        "~/enforce_current_limits",
        [this]( const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                std::shared_ptr<std_srvs::srv::SetBool::Response> response ) {
          in_compliant_mode_ = request->data;
          response->success = true;
          response->message = std::string( "Set enforce_current_limits to " ) +
                              ( in_compliant_mode_ ? "true" : "false" );
          RCLCPP_INFO( get_node()->get_logger(), "%s", response->message.c_str() );
          publish_status();
        } );
  }

  // Service to temporarily bypass safety checks (collision + relaxed joint limits)
  bypass_safety_checks_service_ = node->create_service<std_srvs::srv::SetBool>(
      "~/bypass_safety_checks",
      [this]( const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
              std::shared_ptr<std_srvs::srv::SetBool::Response> response ) {
        if ( request->data ) {
          const double timeout_sec = safety_bypass_timeout_.load( std::memory_order_relaxed );
          const auto deadline = std::chrono::steady_clock::now() +
                                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                    std::chrono::duration<double>( timeout_sec ) );
          safety_bypass_deadline_.store( deadline.time_since_epoch().count(),
                                         std::memory_order_relaxed );
          response->success = true;
          response->message = "Safety bypass ENABLED. Collision checks disabled, joint limits "
                              "relaxed. Will auto-disable after " +
                              std::to_string( timeout_sec ) + " seconds.";
          RCLCPP_WARN( get_node()->get_logger(), "%s", response->message.c_str() );
          publish_status();
        } else {
          clear_bypass();
          response->success = true;
          response->message = "Safety bypass DISABLED. Normal safety checks restored.";
          RCLCPP_INFO( get_node()->get_logger(), "%s", response->message.c_str() );
          publish_status();
        }
      } );

  // Non-chained command subscriber (RT buffer)
  joints_command_subscriber_ = node->create_subscription<CmdType>(
      "~/commands", rclcpp::SystemDefaultsQoS(), [this]( const CmdType::SharedPtr msg ) {
        rt_command_ptr_.writeFromNonRT( msg );
        // The buffer replays its last message, velocity mode ages it out from here
        command_is_fresh_.store( true, std::memory_order_relaxed );
      } );

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
SafetyPositionController::on_configure( const rclcpp_lifecycle::State & )
{
  const auto node = get_node();

  // The pipeline integrates with 1 / rate
  if ( get_update_rate() == 0 ) {
    RCLCPP_ERROR( node->get_logger(), "An update rate of 0 Hz leaves no control period." );
    return controller_interface::CallbackReturn::ERROR;
  }

  if ( params_.joints.empty() ) {
    RCLCPP_ERROR( node->get_logger(), "'joints' parameter must not be empty." );
    return controller_interface::CallbackReturn::ERROR;
  }

  if ( !wait_for_srdf() ) {
    return controller_interface::CallbackReturn::ERROR;
  }

  if ( collision_checker_ ) {
    collision_checker_->setBroadphase( params_.use_broadphase );
    const std::string srdf = [this]() {
      const std::lock_guard<std::mutex> lock( srdf_mutex_ );
      return srdf_;
    }();
    if ( !collision_checker_->initFromXml( this->get_robot_description(), srdf, params_.joints,
                                           false ) ) {
      RCLCPP_ERROR( node->get_logger(), "Failed to initialize collision checker from URDF/SRDF." );
      return controller_interface::CallbackReturn::ERROR;
    }
    if ( collision_checker_->getNumCollisionPairs() == 0 ) {
      // Every distance query would answer "no collision" at DBL_MAX, so collision
      // checking would be silently off while reporting healthy.
      RCLCPP_ERROR( node->get_logger(),
                    "Collision checking is enabled but no collision pair is left to check. "
                    "Check that the URDF has collision geometry, that the SRDF does not "
                    "disable every pair, and that the 'joints' parameter names joints of "
                    "this model." );
      return controller_interface::CallbackReturn::ERROR;
    }

    // Build velocity-space index mapping for the collision constraint gradients
    joint_v_index_.resize( params_.joints.size(), -1 );
    for ( size_t i = 0; i < params_.joints.size(); ++i ) {
      joint_v_index_[i] = collision_checker_->getJointVelocityIndex( params_.joints[i] );
      if ( joint_v_index_[i] < 0 ) {
        RCLCPP_WARN( node->get_logger(), "Joint '%s' not found in collision model velocity space",
                     params_.joints[i].c_str() );
      }
    }
  }

  const size_t n = params_.joints.size();
  reference_values_.assign( n, std::numeric_limits<double>::quiet_NaN() );
  joint_index_.assign( n, -1 );
  current_positions_.assign( n, std::numeric_limits<double>::quiet_NaN() );
  zero_commands_.assign( n, 0.0 );
  all_positions_.assign( all_joint_names_.size(), std::numeric_limits<double>::quiet_NaN() );

  if ( !gather_joint_indices() ) {
    RCLCPP_ERROR( get_node()->get_logger(),
                  "Failed to gather state interface indices for joints." );
    return controller_interface::CallbackReturn::ERROR;
  }

  collision_observer_ = std::make_unique<CollisionObserver>(
      collision_checker_.get(), all_joint_names_, params_.joints, joint_v_index_ );
  for ( const auto &joint : collision_observer_->unmodeledJoints() ) {
    RCLCPP_WARN( node->get_logger(),
                 "Joint '%s' is not in the collision model (unknown or unsupported DoF "
                 "layout); it stays at its neutral position in every check.",
                 joint.c_str() );
  }

  log_parameters();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
SafetyPositionController::on_activate( const rclcpp_lifecycle::State & )
{
  diagnostics_->stopDebugPublishing();
  // Nobody is supervising a controller that is only now starting, so it starts guarded
  // whatever was in effect before. First, so no failing check below can skip it.
  clear_bypass();
  // a target from before the deactivation must never be resumed on activation
  if ( !hector_ros_controllers::invalidate_references( ordered_exported_reference_interfaces_ ) ) {
    return controller_interface::CallbackReturn::ERROR;
  }
  // Compliant mode is granted the same way and must not be inherited either: a
  // controller that comes back compliant holds with the lower current ceiling, which is
  // how an arm sags or drops what it was carrying.
  in_compliant_mode_.store( false, std::memory_order_relaxed );

  // update params in case they changed
  param_listener_->try_update_params( params_ );
  safety_bypass_timeout_.store( params_.safety_bypass_timeout, std::memory_order_relaxed );
  if ( params_.check_self_collisions && params_.collision_safety_zone <= params_.collision_padding ) {
    RCLCPP_ERROR( get_node()->get_logger(),
                  "collision_safety_zone (%.4f) must be > collision_padding (%.4f)",
                  params_.collision_safety_zone, params_.collision_padding );
    return controller_interface::CallbackReturn::ERROR;
  }
  if ( collision_observer_ ) {
    collision_observer_->reset();
  }

  if ( collision_checker_ ) {
    collision_checker_->updateCollisionPadding( params_.collision_padding );
    if ( !apply_link_pair_paddings() ) {
      return controller_interface::CallbackReturn::ERROR;
    }
    collision_checker_->updateCollisionCacheEpsilon( params_.collision_cache_epsilon );
    if ( params_.debug_visualize_collisions || params_.publish_collision_distances ) {
      if ( !collision_visualizer_ ) {
        collision_visualizer_ =
            std::make_shared<CollisionVisualizer>( get_node(), params_.collision_visualization_rate );
      } else {
        // Kept across a deactivate/activate cycle so the topic stays advertised; the
        // rate still has to follow a parameter change.
        collision_visualizer_->setPublishRate( params_.collision_visualization_rate );
      }
      collision_visualizer_->setModel( *collision_checker_ );
    } else {
      collision_visualizer_.reset();
    }
    if ( !collision_checker_->setManipulabilityFrame( params_.manipulability_ee_frame ) ) {
      RCLCPP_WARN( get_node()->get_logger(),
                   "manipulability_ee_frame '%s' is not in the model; manipulability disabled.",
                   params_.manipulability_ee_frame.c_str() );
    }
  }

  // Resolve the per-joint current limits once; the update loop must not do map lookups.
  if ( params_.set_current_limits ) {
    stiff_current_limits_.resize( params_.joints.size() );
    compliant_current_limits_.resize( params_.joints.size() );
    for ( size_t i = 0; i < params_.joints.size(); ++i ) {
      const auto &limits = params_.current_limits.joints_map.at( params_.joints[i] );
      // These are written to the motors as an ampere ceiling, so a value that cannot be
      // meant must not reach them. Compliant is the mode that should yield, so it may
      // never be allowed to pull harder than the stiff one.
      if ( !std::isfinite( limits.stiff_limit ) || !std::isfinite( limits.compliant_limit ) ||
           limits.stiff_limit <= 0.0 || limits.compliant_limit <= 0.0 ||
           limits.compliant_limit > limits.stiff_limit ) {
        RCLCPP_ERROR( get_node()->get_logger(),
                      "Current limits for '%s' are not usable: compliant %.3f A, stiff %.3f A. "
                      "Both must be positive and finite, and compliant must not exceed stiff.",
                      params_.joints[i].c_str(), limits.compliant_limit, limits.stiff_limit );
        return controller_interface::CallbackReturn::ERROR;
      }
      stiff_current_limits_[i] = limits.stiff_limit;
      compliant_current_limits_[i] = limits.compliant_limit;
    }
  }
  // Recompute manipulability once per status message; fall back to 1 Hz in event-only
  // mode, where events force a refresh anyway.
  const double status_rate = params_.status_publish_rate > 0.0 ? params_.status_publish_rate : 1.0;
  manipulability_period_ =
      std::max( 1, static_cast<int>( std::lround( get_update_rate() / status_rate ) ) );
  manipulability_countdown_ = 0;

  // Hand the resolved values over BEFORE the status timer can fire: publishStatus()
  // reads them from executor threads, so they must not be written while it can run.
  diagnostics_->configure( params_.joints, stiff_current_limits_, compliant_current_limits_,
                           static_cast<std::size_t>( params_.qp_max_pair_constraints ) );

  if ( !setup_pipeline_on_activate() ) {
    return controller_interface::CallbackReturn::ERROR;
  }

  if ( state_interfaces_.size() != all_joint_names_.size() ) {
    RCLCPP_ERROR( get_node()->get_logger(), "Expected %zu state interfaces, got %zu.",
                  all_joint_names_.size(), state_interfaces_.size() );
    return controller_interface::CallbackReturn::ERROR;
  }
  // Positions are read by index, so a different order would feed one joint's state to
  // another, both to the pipeline and to the collision check.
  for ( size_t i = 0; i < all_joint_names_.size(); ++i ) {
    if ( state_interfaces_[i].get_name() != all_joint_names_[i] + "/position" ) {
      RCLCPP_ERROR( get_node()->get_logger(), "State interface %zu is '%s', expected '%s/position'.",
                    i, state_interfaces_[i].get_name().c_str(), all_joint_names_[i].c_str() );
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  // check order of command interfaces
  // TODO: if this fails use command interface reordering function or indexing as for state interfaces
  for ( size_t i = 0; i < params_.joints.size(); ++i ) {
    if ( command_interfaces_[i].get_name() != params_.joints[i] + "/" + params_.interface_type ) {
      RCLCPP_ERROR( get_node()->get_logger(), "Command interfaces are not in the expected order." );
      return controller_interface::CallbackReturn::ERROR;
    }
    if ( params_.set_current_limits && command_interfaces_[i + params_.joints.size()].get_name() !=
                                           params_.joints[i] + "/max_current" ) {
      RCLCPP_ERROR( get_node()->get_logger(),
                    "Current limit command interfaces are not in the expected order." );
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  // drop commands received while inactive
  rt_command_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<CmdType>>( nullptr );
  command_is_fresh_.store( false, std::memory_order_relaxed );
  command_age_ = rclcpp::Duration( 0, 0 );
  state_read_failure_time_ = 0.0;
  park_on_recovery_pending_ = false;
  last_manipulability_ = 0.0;

  // Last, so a failed activation does not leave a timer publishing status for a
  // controller that never became active.
  status_timer_.reset();
  if ( params_.status_publish_rate > 0.0 ) {
    const auto period = std::chrono::duration<double>( 1.0 / params_.status_publish_rate );
    status_timer_ = get_node()->create_wall_timer( period, [this]() { publish_status(); } );
  }
  // Debug messages are built off the control thread, polled at the control rate in wall
  // time: with a clock faster than real time, later cycles overwrite unpublished ones.
  diagnostics_->startDebugPublishing( pipeline_->config().qp.dt, collision_visualizer_ );
  event_timer_ = get_node()->create_wall_timer( std::chrono::milliseconds( 100 ),
                                                [this]() { publish_events(); } );

  publish_status();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
SafetyPositionController::on_deactivate( const rclcpp_lifecycle::State & )
{
  // A velocity left in the released interfaces keeps the joint moving
  // hcm neutralizes them too. Off the control thread, so it may wait for the handle
  if ( velocity_mode_ ) {
    for ( size_t i = 0; i < params_.joints.size() && i < command_interfaces_.size(); ++i ) {
      if ( !command_interfaces_[i].set_value( 0.0, std::numeric_limits<unsigned int>::max() ) ) {
        RCLCPP_ERROR( get_node()->get_logger(),
                      "Could not write zero velocity to '%s' on deactivation.",
                      params_.joints[i].c_str() );
      }
    }
  }
  status_timer_.reset();
  diagnostics_->stopDebugPublishing();
  event_timer_.reset();
  publish_events();
  // A bypass is granted for as long as someone is watching this controller run. It must
  // not outlive the controller and be inherited by whatever activates next.
  clear_bypass();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
SafetyPositionController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for ( const auto &j : params_.joints ) {
    conf.names.emplace_back( j + "/" + params_.interface_type );
  }
  if ( params_.set_current_limits ) {
    for ( const auto &j : params_.joints ) { conf.names.emplace_back( j + "/max_current" ); }
  }
  return conf;
}

controller_interface::InterfaceConfiguration
SafetyPositionController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for ( const auto &j : all_joint_names_ ) { conf.names.emplace_back( j + "/position" ); }
  return conf;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
SafetyPositionController::on_export_reference_interfaces_list()
{
  const size_t n = params_.joints.size();
  std::vector<hardware_interface::CommandInterface::SharedPtr> refs;
  refs.reserve( n );

  const std::string controller_name = get_node()->get_name();

  for ( size_t i = 0; i < n; ++i ) {
    const std::string resource_name = controller_name + "/" + params_.joints[i];
    refs.push_back( std::make_shared<hardware_interface::CommandInterface>(
        resource_name, params_.interface_type ) );
  }
  return refs;
}

controller_interface::return_type
SafetyPositionController::update_reference_from_subscribers( const rclcpp::Time &,
                                                             const rclcpp::Duration &period )
{
  // In chained mode, references come from upstream controller
  if ( is_in_chained_mode() ) {
    return controller_interface::return_type::OK;
  }

  // Non-chained mode: read from RT buffer
  const auto cmd = rt_command_ptr_.readFromRT();
  if ( !cmd || !( *cmd ) ) {
    // no new command → keep the previous references
    return controller_interface::return_type::OK;
  }

  const auto &data = ( *cmd )->data;
  const size_t n_expected = params_.joints.size();

  // All of the message or none of it: a prefix would leave the joints it does not name
  // on the targets of an earlier command, which is a pose nobody asked for, and the
  // sender cannot tell that from success.
  if ( data.size() != n_expected ) {
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), throttle_logging_msg,
                          "Ignoring a command for %zu joints; this controller has %zu.",
                          data.size(), n_expected );
    return controller_interface::return_type::OK;
  }

  if ( velocity_mode_ ) {
    // A lapsed message leaves the consumed references at NaN, so the joints brake
    if ( command_is_fresh_.exchange( false, std::memory_order_relaxed ) ) {
      command_age_ = rclcpp::Duration( 0, 0 );
    } else if ( params_.velocity_command_timeout > 0.0 ) {
      // Checked before the period is added, so the demand counts for at least one cycle
      if ( command_age_ >= rclcpp::Duration::from_seconds( params_.velocity_command_timeout ) ) {
        RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(),
                              throttle_logging_msg,
                              "No velocity command for %.2f s; braking to a stop.",
                              params_.velocity_command_timeout );
        return controller_interface::return_type::OK;
      }
      if ( period > rclcpp::Duration( 0, 0 ) ) {
        command_age_ += period;
      }
    }
  }

  if ( const auto busy =
           hector_ros_controllers::write_references( ordered_exported_reference_interfaces_, data );
       busy > 0 ) {
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), throttle_logging_msg,
                          "%zu reference interfaces were busy; they keep their previous %s", busy,
                          velocity_mode_ ? "value, which is no demand" : "target" );
  }
  return controller_interface::return_type::OK;
}

controller_interface::return_type
SafetyPositionController::update_and_write_commands( const rclcpp::Time &time,
                                                     const rclcpp::Duration &period )
{
  // A busy reference keeps last cycle's target, like a busy state or command handle never fails
  if ( const auto busy = hector_ros_controllers::read_references(
           ordered_exported_reference_interfaces_, reference_values_ );
       busy > 0 ) {
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), throttle_logging_msg,
                          "%zu reference interfaces were busy; %s", busy,
                          velocity_mode_ ? "no demand from them this cycle"
                                         : "keeping their last target" );
  }
  // Debug: incoming joint states
  diagnostics_->captureJointStateIn( time, reference_values_ );

  // The bypass lapses on its own so an unattended one cannot last: enforced here rather
  // than by a timer, which would mean an unsynchronised handle shared with the control
  // thread. Checked before anything reads the flag, so the cycle that ends it is already
  // guarded.
  bool status_event = expire_bypass();

  if ( !read_current_positions() ) {
    // Busy or non-finite state. A skipped cycle holds a position servo, but a velocity
    // servo must be stopped and the pipeline must accelerate from that stop.
    if ( velocity_mode_ ) {
      write_commands( time, zero_commands_ );
      pipeline_->noteCommandedStop();
    }
    // The safety state is unobservable, so this counts toward the same watchdog as a
    // failed collision-state read below.
    note_state_unobservable( period );
  } else {
    status_event |= run_safety_pipeline( time, period );
    if ( params_.set_current_limits ) {
      write_current_limits();
    }
    // Manipulability is only ever read by ~/status, so recompute it at that rate (and
    // on any event that publishes) instead of every cycle. It describes the last
    // checked configuration, so it goes stale while checks are bypassed.
    if ( collision_checker_ && ( --manipulability_countdown_ <= 0 || status_event ) ) {
      last_manipulability_ = collision_checker_->computeManipulability();
      manipulability_countdown_ = manipulability_period_;
    }
  }

  // Flagged only once the snapshot has caught up with this cycle, otherwise the event
  // status could still report the previous cycle's stall/park state.
  diagnostics_->updateSnapshot( pipeline_.get(), collision_observer_->lastMinDistance(),
                                collision_observer_->lastMinDistancePadding(),
                                collision_observer_->lastSafetyZonePairs().size(),
                                last_manipulability_ );
  if ( status_event ) {
    // Publishing allocates, so the event timer publishes it
    status_event_pending_.store( true );
  }

  // Consume velocity demands so a silent upstream brakes on the next cycle
  if ( velocity_mode_ ) {
    std::fill( reference_values_.begin(), reference_values_.end(),
               std::numeric_limits<double>::quiet_NaN() );
    if ( const auto busy =
             hector_ros_controllers::clear_references( ordered_exported_reference_interfaces_ );
         busy > 0 ) {
      RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), throttle_logging_msg,
                            "%zu velocity references were busy; their demand lasts one more cycle",
                            busy );
    }
  }
  return controller_interface::return_type::OK;
}

// ===== Helpers =====

bool SafetyPositionController::expire_bypass()
{
  auto deadline = safety_bypass_deadline_.load( std::memory_order_relaxed );
  if ( deadline == 0 || std::chrono::steady_clock::now().time_since_epoch().count() < deadline ) {
    return false;
  }
  // Only the caller that still sees this deadline clears it, so a bypass armed in the
  // meantime keeps the time it was granted instead of being cancelled by this one.
  if ( !safety_bypass_deadline_.compare_exchange_strong( deadline, 0, std::memory_order_relaxed ) ) {
    return false;
  }
  RCLCPP_WARN( get_node()->get_logger(), "Safety bypass expired; safety checks are back on." );
  return true;
}

void SafetyPositionController::note_state_unobservable( const rclcpp::Duration &period )
{
  // Measured time, like the pipeline's stall and park timers: a cycle in which no time
  // passed (paused clock) does not count.
  const double seconds = period.seconds();
  state_read_failure_time_ += std::isfinite( seconds ) && seconds > 0.0 ? seconds : 0.0;
  // Only on the edge: invalidate() rebases the command onto the measured position, so
  // repeating it every cycle would turn the hold into "follow the measurement" and let
  // a loaded limb sag away under gravity.
  if ( state_read_failure_time_ >= params_.state_read_timeout && !park_on_recovery_pending_ ) {
    RCLCPP_ERROR( get_node()->get_logger(),
                  "Safety state unobservable for %.2f s; holding. The pipeline is rebased "
                  "and parks until a new reference arrives.",
                  state_read_failure_time_ );
    pipeline_->invalidate();
    park_on_recovery_pending_ = true;
  }
}

bool SafetyPositionController::take_recovery_event()
{
  state_read_failure_time_ = 0.0;
  return std::exchange( park_on_recovery_pending_, false );
}

bool SafetyPositionController::read_current_positions()
{
  // One read per cycle for every joint: the controlled ones drive the pipeline, the
  // rest complete the collision-check configuration. Reading them separately could
  // hand the two consumers different snapshots of the same robot.
  all_positions_.assign( all_joint_names_.size(), std::numeric_limits<double>::quiet_NaN() );
  all_state_valid_ = state_interfaces_.size() >= all_joint_names_.size();
  for ( size_t i = 0; i < all_joint_names_.size() && i < state_interfaces_.size(); ++i ) {
    const auto opt = state_interfaces_[i].get_optional();
    if ( opt.has_value() && std::isfinite( *opt ) ) {
      all_positions_[i] = *opt;
    } else {
      all_state_valid_ = false;
      RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), throttle_logging_msg,
                            "Joint state of '%s' is unreadable (busy or non-finite).",
                            all_joint_names_[i].c_str() );
    }
  }

  // Only the controlled joints gate the cycle; the rest merely make the collision state
  // observable (handled via all_state_valid_).
  for ( size_t i = 0; i < params_.joints.size(); ++i ) {
    const double position = all_positions_[static_cast<size_t>( joint_index_[i] )];
    if ( !std::isfinite( position ) ) {
      return false;
    }
    current_positions_[i] = position;
  }
  return true;
}

void SafetyPositionController::write_commands( const rclcpp::Time &time,
                                               const std::vector<double> &commands )
{
  if ( command_interfaces_.size() < params_.joints.size() ) {
    return; // called outside an activation that claimed them
  }
  for ( size_t i = 0; i < params_.joints.size(); ++i ) {
    if ( std::isfinite( commands[i] ) && !command_interfaces_[i].set_value( commands[i] ) ) {
      RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), throttle_logging_msg,
                            "The %s command interface of '%s' is busy; command not written.",
                            params_.interface_type.c_str(), params_.joints[i].c_str() );
    }
  }
  diagnostics_->captureJointStateOut( time, commands );
}

bool SafetyPositionController::apply_link_pair_paddings()
{
  collision_checker_->clearLinkPairPaddings();
  for ( const auto &name : params_.padded_link_pairs ) {
    const auto &pair = params_.link_pair_paddings.padded_link_pairs_map.at( name );
    if ( pair.links.size() != 2 ) {
      RCLCPP_ERROR( get_node()->get_logger(),
                    "link_pair_paddings.%s.links must name exactly two links, got %zu.",
                    name.c_str(), pair.links.size() );
      return false;
    }
    if ( !( pair.padding <= params_.collision_padding ) ) {
      RCLCPP_ERROR(
          get_node()->get_logger(),
          "link_pair_paddings.%s.padding (%.4f) must be at most collision_padding (%.4f).",
          name.c_str(), pair.padding, params_.collision_padding );
      return false;
    }
    const std::size_t matched =
        collision_checker_->setLinkPairPadding( pair.links[0], pair.links[1], pair.padding );
    if ( matched == 0 ) {
      RCLCPP_ERROR( get_node()->get_logger(),
                    "link_pair_paddings.%s: no checked collision pair between '%s' and '%s'.",
                    name.c_str(), pair.links[0].c_str(), pair.links[1].c_str() );
      return false;
    }
    RCLCPP_INFO( get_node()->get_logger(), "Padding %.4f m between '%s' and '%s' (%zu pairs).",
                 pair.padding, pair.links[0].c_str(), pair.links[1].c_str(), matched );
  }
  return true;
}

bool SafetyPositionController::setup_pipeline_on_activate()
{
  const size_t n = params_.joints.size();
  const auto ni = static_cast<Eigen::Index>( n );
  const double dt = 1.0 / get_update_rate();

  SafetyPipeline::Config cfg;
  cfg.joints = joint_infos_;
  cfg.qp.dt = dt;
  cfg.qp.v_max.resize( ni );
  cfg.qp.a_acc.resize( ni );
  cfg.qp.a_dec.resize( ni );
  cfg.deviation_limits.resize( n );
  for ( size_t i = 0; i < n; ++i ) {
    const auto idx = static_cast<Eigen::Index>( i );
    cfg.qp.v_max[idx] = joint_infos_[i].velocity_limit;
    cfg.qp.a_acc[idx] = params_.acceleration_limits.joints_map[params_.joints[i]].limit;
    cfg.qp.a_dec[idx] = cfg.qp.a_acc[idx] * params_.deceleration_scale;
    cfg.deviation_limits[i] = params_.joint_deviation_limits.joints_map[params_.joints[i]].limit;
  }
  cfg.qp.damper_xi = params_.qp_damper_xi;
  cfg.qp.d_pad = params_.collision_padding;
  cfg.qp.d_zone = params_.collision_safety_zone;
  cfg.qp.max_repulsion_speed = params_.qp_max_repulsion_speed;
  cfg.qp.contact_crawl_speed = params_.qp_contact_crawl_speed;
  cfg.qp.max_collision_constraints = static_cast<std::size_t>( params_.qp_max_pair_constraints );
  cfg.joint_v_index = joint_v_index_;
  cfg.reference_leash_time = params_.reference_leash_time;
  cfg.tracking_leash = params_.tracking_leash;
  cfg.bypass_limit_tolerance = params_.safety_bypass_joint_limit_tolerance;
  cfg.stall_velocity_threshold = params_.qp_stall_velocity_threshold;
  cfg.hold_unrequested = params_.hold_unrequested_joints;
  cfg.hold_velocity_threshold = params_.hold_unrequested_velocity_threshold;
  cfg.park_resume_threshold = params_.park_resume_reference_threshold;
  cfg.stall_park.stall_timeout = params_.qp_stall_timeout;
  cfg.stall_park.park_timeout = params_.stall_park_timeout;
  cfg.velocity_mode = velocity_mode_;

  // Tunneling check: if one full-speed step can cross the whole braking zone, the damper
  // may be skipped over between two collision checks. Comparing the joint step [rad]
  // against the zone width [m] assumes a ~1 m lever arm, so this is a conservative
  // heuristic, not an exact criterion — hence a warning rather than a hard failure.
  const double zone_width = params_.collision_safety_zone - params_.collision_padding;
  const double max_step = cfg.qp.v_max.maxCoeff() * dt;
  if ( params_.check_self_collisions && max_step >= zone_width ) {
    RCLCPP_WARN( get_node()->get_logger(),
                 "Max per-cycle step (%.4f rad) >= safety zone width (%.4f m): a fast joint on a "
                 "long lever could cross the damper zone between two checks. Increase "
                 "collision_safety_zone (currently %.4f) or the update rate (currently %.0f Hz).",
                 max_step, zone_width, params_.collision_safety_zone, 1.0 / dt );
  }

  try {
    pipeline_ = std::make_unique<SafetyPipeline>( std::move( cfg ) );
  } catch ( const std::invalid_argument &e ) {
    RCLCPP_ERROR( get_node()->get_logger(), "Failed to construct safety pipeline: %s", e.what() );
    return false;
  }

  if ( collision_checker_ ) {
    collision_checker_->setMaxSafetyZonePairs(
        static_cast<std::size_t>( params_.qp_max_pair_constraints ) );
  }

  qp_cmd_std_.assign( n, std::numeric_limits<double>::quiet_NaN() );
  if ( params_.stall_park_timeout > 0.0 && params_.stall_park_timeout <= params_.qp_stall_timeout ) {
    RCLCPP_WARN( get_node()->get_logger(),
                 "stall_park_timeout (%.2f s) <= qp_stall_timeout (%.2f s): the limb will park "
                 "as soon as the stall is reported.",
                 params_.stall_park_timeout, params_.qp_stall_timeout );
  }

  return true;
}

bool SafetyPositionController::run_safety_pipeline( const rclcpp::Time &time,
                                                    const rclcpp::Duration &period )
{
  const size_t n = params_.joints.size();
  const bool bypass_active = this->bypass_active();
  const bool collision_checks_active =
      !bypass_active && params_.check_self_collisions && collision_checker_ != nullptr;

  bool status_event = false;
  using Event = SafetyDiagnostics::Event;
  if ( pipeline_->prepare( reference_values_, current_positions_, bypass_active, period.seconds() ) ) {
    diagnostics_->recordEvent( { .type = Event::Type::NewReference } );
    status_event = true;
  }

  // ---- Collision observation at the commanded configuration ----
  const auto snapshot =
      collision_observer_->observe( collision_checks_active, all_positions_, all_state_valid_,
                                    pipeline_->commandedPositions(), params_.collision_safety_zone );
  if ( snapshot.collision_started ) {
    const auto &pairs = collision_observer_->lastSafetyZonePairs();
    const auto num_pairs = std::count_if( pairs.begin(), pairs.end(), []( const auto &pair ) {
      return pair.distance <= pair.padding;
    } );
    diagnostics_->recordEvent( { .type = Event::Type::ContactStarted,
                                 .min_distance = collision_observer_->lastContactDistance(),
                                 .padding = collision_observer_->lastContactPadding(),
                                 .pair_index = collision_observer_->lastContactPairIndex(),
                                 .num_pairs = static_cast<std::size_t>( num_pairs ) } );
    status_event = true;
  }
  if ( snapshot.collision_ended ) {
    diagnostics_->recordEvent( { .type = Event::Type::ContactEnded,
                                 .min_distance = collision_observer_->lastContactDistance(),
                                 .padding = collision_observer_->lastContactPadding() } );
    status_event = true;
  }
  if ( snapshot.observation.checks_active && !snapshot.observation.state_valid ) {
    // The collision state is as unobservable as a failed controlled-joint read: feed
    // the same watchdog so a dead encoder on an uncontrolled joint also parks on
    // recovery instead of jump-starting toward the still-live reference.
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), throttle_logging_msg,
                          "Failed to setup collision checking. Braking to a stop." );
    note_state_unobservable( period );
  } else if ( pipeline_->measurementDiverged() ) {
    // A joint is further from its command than the tracking leash can explain, so it
    // left on its own (backdriven, slipping, a re-homed encoder). The collision check
    // runs at the commanded configuration, which therefore no longer describes the
    // robot: same watchdog, so a lasting divergence rebases onto the measured state and
    // parks instead of steering a model the robot has left.
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), throttle_logging_msg,
                          "A joint is far from its command; the checked configuration no "
                          "longer describes the robot. Braking to a stop." );
    note_state_unobservable( period );
  } else {
    // Recovered: the pipeline parks on this cycle, which is an event worth publishing.
    status_event |= take_recovery_event();
  }

  // ---- Solve, integrate, stall/park ----
  const auto events = pipeline_->step( snapshot.observation );
  if ( events.stall.stalled ) {
    diagnostics_->recordStall( Event::Type::Stalled, *pipeline_,
                               collision_observer_->lastMinDistance(),
                               collision_observer_->lastMinDistancePadding() );
    status_event = true;
  }
  if ( events.stall.parked ) {
    diagnostics_->recordStall( Event::Type::Parked, *pipeline_,
                               collision_observer_->lastMinDistance(),
                               collision_observer_->lastMinDistancePadding() );
    status_event = true;
  }
  if ( events.stall.resumed ) {
    diagnostics_->recordEvent( { .type = Event::Type::StallResumed } );
    status_event = true;
  }

  // ---- Write ----
  const auto &qp_out = velocity_mode_ ? pipeline_->velocity() : pipeline_->commandedPositions();
  for ( size_t i = 0; i < n; ++i ) { qp_cmd_std_[i] = qp_out[static_cast<Eigen::Index>( i )]; }
  write_commands( time, qp_cmd_std_ );

  // RViz markers, colored by whether the motion moves each pair apart. Only after a
  // real check: the visualizer draws the checker's latched state, which would otherwise
  // be redrawn with fresh stamps while the arm moves on (bypass, unobservable state).
  if ( collision_visualizer_ && collision_checker_ && snapshot.observation.checks_active &&
       snapshot.observation.state_valid ) {
    collision_visualizer_->capture( time, *collision_checker_,
                                    params_.debug_visualize_collisions
                                        ? CollisionVisualizer::Level::FullGeometry
                                        : CollisionVisualizer::Level::LinesOnly,
                                    collision_observer_->directionalInfo( pipeline_->velocity() ),
                                    params_.collision_safety_zone );
  }

  diagnostics_->captureQpDebug( time, *pipeline_, reference_values_ );
  return status_event;
}

void SafetyPositionController::write_current_limits()
{
  if ( command_interfaces_.size() <= params_.joints.size() ) {
    return;
  }
  const auto &limits = in_compliant_mode_.load( std::memory_order_relaxed )
                           ? compliant_current_limits_
                           : stiff_current_limits_;
  for ( size_t i = 0; i < params_.joints.size(); ++i ) {
    if ( !command_interfaces_[i + params_.joints.size()].set_value( limits[i] ) ) {
      RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), throttle_logging_msg,
                            "Current limit interface of '%s' is busy; limit not written.",
                            params_.joints[i].c_str() );
    }
  }
}

bool SafetyPositionController::gather_joint_indices()
{
  bool success = true;
  for ( size_t i = 0; i < params_.joints.size(); ++i ) {
    const auto &jn = params_.joints[i];
    for ( size_t s = 0; s < all_joint_names_.size(); ++s ) {
      const auto &candidate = all_joint_names_[s];
      if ( candidate == jn ) {
        joint_index_[i] = static_cast<int>( s );
        break;
      }
    }
    if ( joint_index_[i] < 0 ) {
      RCLCPP_WARN( get_node()->get_logger(), "Error in joint indexing '%s'.",
                   params_.joints[i].c_str() );
    }
    success &= ( joint_index_[i] >= 0 );
    RCLCPP_DEBUG( get_node()->get_logger(), "Joint '%s' mapped to state interface index %d.",
                  params_.joints[i].c_str(), joint_index_[i] );
  }
  return success;
}

bool SafetyPositionController::wait_for_srdf()
{
  // wait for the semantic description message to be received
  rclcpp::Rate rate( 3 );
  int attempt = 0;
  constexpr int max_attempts = 50;
  while ( !srdf_received_ ) {
    rate.sleep();
    ++attempt;
    if ( attempt % 10 == 0 ) {
      RCLCPP_INFO( get_node()->get_logger(),
                   "Waiting for semantic robot description on topic 'robot_description_semantic'" );
    }
    if ( attempt > max_attempts ) {
      return false;
    }
  }
  return true;
}

void SafetyPositionController::log_parameters() const
{
  RCLCPP_INFO( get_node()->get_logger(),
               "SafetyPositionController config: interface=%s, joints=%zu, collisions=%s, "
               "broadphase=%s, padding=%.4f, safety_zone=%.4f, cache_eps=%.1e, debug_viz=%s, "
               "publish_distances=%s, hold_unrequested=%s",
               params_.interface_type.c_str(), params_.joints.size(),
               params_.check_self_collisions ? "ON" : "OFF", params_.use_broadphase ? "ON" : "OFF",
               params_.collision_padding, params_.collision_safety_zone,
               params_.collision_cache_epsilon, params_.debug_visualize_collisions ? "ON" : "OFF",
               params_.publish_collision_distances ? "ON" : "OFF",
               params_.hold_unrequested_joints ? "ON" : "OFF" );
  RCLCPP_INFO( get_node()->get_logger(),
               "Safety QP: joints=%zu, xi=%.2f, max_pairs=%ld, decel_scale=%.1f, "
               "crawl=%.2f, leash(ref=%.2fs, track=%.2frad)",
               params_.joints.size(), params_.qp_damper_xi, params_.qp_max_pair_constraints,
               params_.deceleration_scale, params_.qp_contact_crawl_speed,
               params_.reference_leash_time, params_.tracking_leash );
}

void SafetyPositionController::publish_events()
{
  diagnostics_->logEvents();
  if ( status_event_pending_.exchange( false ) ) {
    publish_status();
  }
}

void SafetyPositionController::publish_status()
{
  if ( !diagnostics_ ) {
    return;
  }
  SafetyDiagnostics::StatusFlags flags;
  flags.bypass_active = bypass_active();
  flags.compliant_mode = in_compliant_mode_.load( std::memory_order_relaxed );
  diagnostics_->publishStatus( flags );
}

} // namespace safety_position_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS( safety_position_controller::SafetyPositionController,
                        controller_interface::ChainableControllerInterface )
