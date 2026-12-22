#include "sync_group_velocity_to_position_controller/sync_group_velocity_to_position_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include "controller_interface/helpers.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hector_ros_controllers/reference_handles.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"

namespace sync_group_velocity_to_position_controller
{

SyncGroupVelocityToPositionController::SyncGroupVelocityToPositionController()
    : controller_interface::ChainableControllerInterface(), stopping_vel_threshold_( 0.005 ),
      max_velocity_( 1.0 ), max_acceleration_( 2.0 ), max_deceleration_( 4.0 ),
      interfaces_valid_( false ), kp_( 0.0 ), kd_( 0.0 ), kp_sync_( 0.0 ),
      velocity_command_timeout_( 0.0 ), rt_buffer_ptr_( nullptr )
{
}

// ---------------------------------------------------------------------------
// Parameter utilities
// ---------------------------------------------------------------------------

void SyncGroupVelocityToPositionController::declare_parameters()
{ param_listener_ = std::make_shared<ParamListener>( get_node() ); }

controller_interface::CallbackReturn SyncGroupVelocityToPositionController::read_parameters()
{
  if ( !param_listener_ ) {
    RCLCPP_ERROR( get_node()->get_logger(), "Error encountered during init" );
    return controller_interface::CallbackReturn::ERROR;
  }
  params_ = param_listener_->get_params();

  // Clear vectors to prevent duplicates if on_configure() is called multiple times
  joints_.clear();
  command_interface_types_.clear();
  state_interface_types_.clear();
  reference_interface_names_.clear();
  joint_position_states_.clear();
  joint_velocity_states_.clear();
  joint_groups_.clear();
  groups_.clear();

  if ( params_.joints.empty() ) {
    RCLCPP_ERROR( get_node()->get_logger(), "'joints' parameter was empty" );
    return controller_interface::CallbackReturn::ERROR;
  }

  std::string interface_prefix;
  if ( !params_.passthrough_controller.empty() )
    interface_prefix = params_.passthrough_controller + "/";

  for ( const auto &joint : params_.joints ) {
    joints_.push_back( joint );
    command_interface_types_.push_back( interface_prefix + joint + "/position" );
    state_interface_types_.push_back( joint + "/position" );
    state_interface_types_.push_back( joint + "/velocity" );
    reference_interface_names_.push_back( joint + "/velocity" );

    joint_position_states_.push_back( std::numeric_limits<double>::quiet_NaN() );
    joint_velocity_states_.push_back( std::numeric_limits<double>::quiet_NaN() );
  }

  if ( !params_.synchronous_groups.empty() && params_.synchronous_groups.size() != joints_.size() ) {
    RCLCPP_ERROR( get_node()->get_logger(),
                  "Need to either specify a sync group for each joint or none at all" );
    return controller_interface::CallbackReturn::ERROR;
  }

  sync_states_ = std::vector<bool>( joints_.size(), false );

  for ( size_t i = 0; i < params_.synchronous_groups.size(); i++ ) {
    joint_groups_.push_back( params_.synchronous_groups[i] );
    groups_[params_.synchronous_groups[i]].push_back( i );
  }

  for ( const auto &group : groups_ ) {
    const size_t n = group.second.size();
    // Allow singleton groups (solo, unsynchronized joints) and pairs (synchronized
    // joints). Larger groups are unsupported: sync_pairs_ only links pairs.
    if ( n != 1 && n != 2 ) {
      RCLCPP_ERROR( get_node()->get_logger(),
                    "Synchronous group '%s' must contain 1 (solo) or 2 (pair) joints, got %zu",
                    group.first.c_str(), n );
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  sync_pairs_.init( joints_.size(), groups_ );

  for ( size_t i = 0; i < joints_.size(); ++i ) {
    if ( sync_pairs_.has_partner( i ) ) {
      RCLCPP_INFO( get_node()->get_logger(),
                   "Sync pair: joint %s <-> joint %s for vel to pos controller", joints_[i].c_str(),
                   joints_[sync_pairs_.partner( i )].c_str() );
    }
  }

  const size_t num_joints = reference_interface_names_.size();
  reference_values_.assign( num_joints, std::numeric_limits<double>::quiet_NaN() );
  hold_positions_.resize( num_joints );
  desired_positions_.resize( num_joints );
  move_states_.resize( num_joints );
  braking_profiles_.resize( num_joints );
  braking_start_times_.resize( num_joints );

  // Initialize limits to NaN (= no limit) by default
  joint_lower_limits_.assign( joints_.size(), std::numeric_limits<double>::quiet_NaN() );
  joint_upper_limits_.assign( joints_.size(), std::numeric_limits<double>::quiet_NaN() );
  joint_continuous_.assign( joints_.size(), false );

  kp_ = params_.kp;
  kd_ = params_.kd;
  kp_sync_ = params_.kp_sync;
  kd_sync_ = params_.kd_sync;
  sync_velocity_factor_ = params_.sync_velocity_factor;
  sync_velocity_min_threshold_ = params_.sync_velocity_min_threshold;
  stopping_vel_threshold_ = params_.stopping_velocity_threshold;
  max_velocity_ = params_.max_velocity;
  max_acceleration_ = params_.max_acceleration;
  max_deceleration_ = params_.max_deceleration;
  max_position_lead_ = params_.max_position_lead;
  velocity_command_timeout_ = params_.velocity_command_timeout;

  // Build group index map and RT buffers for group actions.
  // Sort group names so indices are deterministic across runs/platforms —
  // groups_ is an unordered_map and iteration order would otherwise leak
  // into action result vectors when group_names is empty.
  group_index_map_.clear();
  group_names_.clear();
  group_names_.reserve( groups_.size() );
  for ( const auto &group : groups_ ) { group_names_.push_back( group.first ); }
  std::sort( group_names_.begin(), group_names_.end() );
  for ( size_t i = 0; i < group_names_.size(); ++i ) { group_index_map_[group_names_[i]] = i; }
  rt_group_action_cmds_.resize( group_names_.size() );
  monitor_group_action_cmds_.resize( group_names_.size() );
  group_action_states_ = std::vector<std::atomic<GroupActionState>>( group_names_.size() );
  for ( auto &state : group_action_states_ ) { state.store( GroupActionState::IDLE ); }
  group_last_rt_state_.assign( group_names_.size(), GroupActionState::IDLE );

  // Per-group sticky-offset bookkeeping (indexed by group_index_map_ order).
  group_pending_recapture_.assign( group_names_.size(), false );

  return controller_interface::CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------
// URDF joint limit parsing
// ---------------------------------------------------------------------------

void SyncGroupVelocityToPositionController::parse_joint_limits_from_urdf()
{
  const std::string &urdf_string = this->get_robot_description();
  if ( urdf_string.empty() ) {
    RCLCPP_WARN( get_node()->get_logger(),
                 "Robot description is empty, position limits will not be enforced" );
    return;
  }

  urdf::ModelInterfaceSharedPtr urdf_model = urdf::parseURDF( urdf_string );
  if ( !urdf_model ) {
    RCLCPP_WARN( get_node()->get_logger(),
                 "Failed to parse URDF, position limits will not be enforced" );
    return;
  }

  for ( size_t i = 0; i < joints_.size(); ++i ) {
    auto urdf_joint = urdf_model->getJoint( joints_[i] );
    if ( !urdf_joint ) {
      RCLCPP_WARN( get_node()->get_logger(), "Joint '%s' not found in URDF, no limits applied",
                   joints_[i].c_str() );
      continue;
    }

    if ( urdf_joint->type == urdf::Joint::CONTINUOUS ) {
      joint_continuous_[i] = true;
      RCLCPP_DEBUG( get_node()->get_logger(), "Joint '%s' is continuous, no position limits",
                    joints_[i].c_str() );
      continue;
    }

    if ( ( urdf_joint->type == urdf::Joint::REVOLUTE || urdf_joint->type == urdf::Joint::PRISMATIC ) &&
         urdf_joint->limits ) {
      joint_lower_limits_[i] = urdf_joint->limits->lower;
      joint_upper_limits_[i] = urdf_joint->limits->upper;
      RCLCPP_INFO( get_node()->get_logger(), "Joint '%s': position limits [%f, %f]",
                   joints_[i].c_str(), joint_lower_limits_[i], joint_upper_limits_[i] );
    }
  }
}

// ---------------------------------------------------------------------------
// Dynamic parameter reconfiguration
// ---------------------------------------------------------------------------

rcl_interfaces::msg::SetParametersResult
SyncGroupVelocityToPositionController::set_pid_gains( const rclcpp::Parameter &p )
{
  auto result = rcl_interfaces::msg::SetParametersResult();
  const double val = p.as_double();

  if ( val < 0 ) {
    result.successful = false;
  } else {
    result.successful = true;
    if ( p.get_name() == "kp" ) {
      kp_ = val;
    } else if ( p.get_name() == "kd" ) {
      kd_ = val;
    } else if ( p.get_name() == "kp_sync" ) {
      kp_sync_ = val;
    } else if ( p.get_name() == "kd_sync" ) {
      kd_sync_ = val;
    } else if ( p.get_name() == "sync_velocity_factor" ) {
      sync_velocity_factor_ = val;
    } else if ( p.get_name() == "sync_velocity_min_threshold" ) {
      sync_velocity_min_threshold_ = val;
    } else if ( p.get_name() == "max_velocity" ) {
      max_velocity_ = val;
    } else if ( p.get_name() == "max_acceleration" ) {
      max_acceleration_ = val;
    } else if ( p.get_name() == "max_deceleration" ) {
      max_deceleration_ = val;
    }
    RCLCPP_INFO( get_node()->get_logger(), "Reconfigured %s to %f", p.get_name().c_str(), val );
  }

  return result;
}

// ---------------------------------------------------------------------------
// Lifecycle callbacks
// ---------------------------------------------------------------------------

controller_interface::CallbackReturn SyncGroupVelocityToPositionController::on_init()
{
  try {
    declare_parameters();

    param_subscriber_ = std::make_shared<rclcpp::ParameterEventHandler>( get_node() );
    cb_handle_kp_ = param_subscriber_->add_parameter_callback(
        "kp",
        std::bind( &SyncGroupVelocityToPositionController::set_pid_gains, this,
                   std::placeholders::_1 ),
        get_node()->get_name() );

    cb_handle_kd_ = param_subscriber_->add_parameter_callback(
        "kd",
        std::bind( &SyncGroupVelocityToPositionController::set_pid_gains, this,
                   std::placeholders::_1 ),
        get_node()->get_name() );

    cb_handle_sync_kp_ = param_subscriber_->add_parameter_callback(
        "kp_sync",
        std::bind( &SyncGroupVelocityToPositionController::set_pid_gains, this,
                   std::placeholders::_1 ),
        get_node()->get_name() );

    cb_handle_sync_kd_ = param_subscriber_->add_parameter_callback(
        "kd_sync",
        std::bind( &SyncGroupVelocityToPositionController::set_pid_gains, this,
                   std::placeholders::_1 ),
        get_node()->get_name() );

    cb_handle_sync_velocity_factor_ = param_subscriber_->add_parameter_callback(
        "sync_velocity_factor",
        std::bind( &SyncGroupVelocityToPositionController::set_pid_gains, this,
                   std::placeholders::_1 ),
        get_node()->get_name() );

    cb_handle_sync_velocity_min_threshold_ = param_subscriber_->add_parameter_callback(
        "sync_velocity_min_threshold",
        std::bind( &SyncGroupVelocityToPositionController::set_pid_gains, this,
                   std::placeholders::_1 ),
        get_node()->get_name() );

    cb_handle_max_velocity_ = param_subscriber_->add_parameter_callback(
        "max_velocity",
        std::bind( &SyncGroupVelocityToPositionController::set_pid_gains, this,
                   std::placeholders::_1 ),
        get_node()->get_name() );

    cb_handle_max_acceleration_ = param_subscriber_->add_parameter_callback(
        "max_acceleration",
        std::bind( &SyncGroupVelocityToPositionController::set_pid_gains, this,
                   std::placeholders::_1 ),
        get_node()->get_name() );

    cb_handle_max_deceleration_ = param_subscriber_->add_parameter_callback(
        "max_deceleration",
        std::bind( &SyncGroupVelocityToPositionController::set_pid_gains, this,
                   std::placeholders::_1 ),
        get_node()->get_name() );

    // Debug joint state publishers (dynamically reconfigurable)
    cb_handle_debug_pubs_ = param_subscriber_->add_parameter_callback(
        "publish_debug_joint_states",
        [this]( const rclcpp::Parameter &p ) { update_debug_publishers( p.as_bool() ); },
        get_node()->get_name() );

  } catch ( const std::exception &e ) {
    RCLCPP_ERROR( get_node()->get_logger(), "Exception thrown during init: %s", e.what() );
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SyncGroupVelocityToPositionController::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/ )
{
  auto ret = read_parameters();
  if ( ret != controller_interface::CallbackReturn::SUCCESS ) {
    return ret;
  }

  parse_joint_limits_from_urdf();

  update_debug_publishers( params_.publish_debug_joint_states );

  RCLCPP_INFO( get_node()->get_logger(), "configure successful" );
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
SyncGroupVelocityToPositionController::on_activate( const rclcpp_lifecycle::State & /*previous_state*/ )
{
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> ordered_interfaces;
  ordered_interfaces.reserve( command_interface_types_.size() );
  if ( !controller_interface::get_ordered_interfaces( command_interfaces_, command_interface_types_,
                                                      std::string( "" ), ordered_interfaces ) ||
       command_interface_types_.size() != ordered_interfaces.size() ) {
    RCLCPP_ERROR( get_node()->get_logger(), "Expected %zu command interfaces, got %zu",
                  command_interface_types_.size(), ordered_interfaces.size() );
    return controller_interface::CallbackReturn::ERROR;
  }

  // Reset command buffer and reference interfaces to prevent stale velocity commands
  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<CmdType>>( nullptr );
  if ( !hector_ros_controllers::invalidate_references( ordered_exported_reference_interfaces_ ) ) {
    return controller_interface::CallbackReturn::ERROR;
  }

  // Topic subscriber for non-chained mode
  auto cmd_qos = rclcpp::QoS( rclcpp::KeepLast( 1 ) );
  cmd_sub_ = get_node()->create_subscription<CmdType>(
      "~/commands", cmd_qos,
      [this]( const CmdType::SharedPtr msg ) { rt_buffer_ptr_.writeFromNonRT( msg ); } );

  update_joint_states_if_valid();

  for ( size_t i = 0; i < joints_.size(); i++ ) {
    move_states_[i] = STOPPED;

    if ( interfaces_valid_ ) {
      hold_positions_[i] = joint_position_states_[i];
      desired_positions_[i] = joint_position_states_[i];
    } else {
      hold_positions_[i] = std::numeric_limits<double>::quiet_NaN();
      desired_positions_[i] = std::numeric_limits<double>::quiet_NaN();
    }

    sync_states_[i] = false;
  }
  // Seed each pair offset from the current measured relative pose. The offset
  // is then sticky and only changes on deliberate independent driving.
  for ( size_t i = 0; i < joints_.size(); i++ ) { reset_sync_offsets( i ); }

  // Initialize velocity command timeout (use Time(0) as default; update loop will set it)
  last_command_time_ = rclcpp::Time( 0, 0, RCL_ROS_TIME );

  // Reset group action states
  for ( size_t i = 0; i < group_names_.size(); i++ ) {
    GroupActionCommand idle_cmd;
    idle_cmd.active = false;
    rt_group_action_cmds_[i].writeFromNonRT( idle_cmd );
    group_action_states_[i].store( GroupActionState::IDLE );
    group_last_rt_state_[i] = GroupActionState::IDLE;
    group_pending_recapture_[i] = false;
  }

  // Seed snapshot so non-RT readers see a correctly sized vector before the first update tick.
  rt_joint_position_snapshot_.set( joint_position_states_ );

  // Create action servers
  using namespace std::placeholders;
  drive_flipper_action_server_ = rclcpp_action::create_server<DriveFlipperGroupAction>(
      get_node(), "~/drive_flipper_group",
      std::bind( &SyncGroupVelocityToPositionController::handle_drive_goal, this, _1, _2 ),
      std::bind( &SyncGroupVelocityToPositionController::handle_drive_cancel, this, _1 ),
      std::bind( &SyncGroupVelocityToPositionController::handle_drive_accepted, this, _1 ) );

  sync_flipper_action_server_ = rclcpp_action::create_server<SyncFlipperGroupAction>(
      get_node(), "~/sync_flipper_group",
      std::bind( &SyncGroupVelocityToPositionController::handle_sync_goal, this, _1, _2 ),
      std::bind( &SyncGroupVelocityToPositionController::handle_sync_cancel, this, _1 ),
      std::bind( &SyncGroupVelocityToPositionController::handle_sync_accepted, this, _1 ) );

  RCLCPP_INFO( get_node()->get_logger(), "activate successful" );
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SyncGroupVelocityToPositionController::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/ )
{
  // Cancel all active group actions
  for ( size_t i = 0; i < group_names_.size(); i++ ) {
    group_action_states_[i].store( GroupActionState::CANCELLED );
  }

  cleanup_monitor_threads();

  drive_flipper_action_server_.reset();
  sync_flipper_action_server_.reset();
  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<CmdType>>( nullptr );
  cmd_sub_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

void SyncGroupVelocityToPositionController::cleanup_monitor_threads()
{
  std::lock_guard<std::mutex> lock( action_monitor_threads_mutex_ );
  for ( auto &mt : action_monitor_threads_ ) {
    if ( mt.thread.joinable() ) {
      mt.thread.join();
    }
  }
  action_monitor_threads_.clear();
}

void SyncGroupVelocityToPositionController::reap_finished_monitor_threads()
{
  std::lock_guard<std::mutex> lock( action_monitor_threads_mutex_ );
  auto it = action_monitor_threads_.begin();
  while ( it != action_monitor_threads_.end() ) {
    if ( it->done && it->done->load() ) {
      if ( it->thread.joinable() ) {
        it->thread.join();
      }
      it = action_monitor_threads_.erase( it );
    } else {
      ++it;
    }
  }
}

// ---------------------------------------------------------------------------
// Chainable controller interface
// ---------------------------------------------------------------------------

controller_interface::InterfaceConfiguration
SyncGroupVelocityToPositionController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names = command_interface_types_;
  return config;
}

controller_interface::InterfaceConfiguration
SyncGroupVelocityToPositionController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names = state_interface_types_;
  return config;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
SyncGroupVelocityToPositionController::on_export_reference_interfaces_list()
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> reference_interfaces;
  RCLCPP_INFO( get_node()->get_logger(), "Exporting reference interfaces" );
  for ( size_t i = 0; i < reference_interface_names_.size(); ++i ) {
    RCLCPP_INFO( get_node()->get_logger(), "Exporting reference interface %s",
                 reference_interface_names_[i].c_str() );
    reference_interfaces.push_back( std::make_shared<hardware_interface::CommandInterface>(
        get_node()->get_name(), reference_interface_names_[i] ) );
  }
  return reference_interfaces;
}

controller_interface::return_type
SyncGroupVelocityToPositionController::update_reference_from_subscribers(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/ )
{
  auto joint_commands = rt_buffer_ptr_.readFromRT();
  if ( joint_commands && *joint_commands ) {
    const auto &data = ( *joint_commands )->data;
    const auto &references = ordered_exported_reference_interfaces_;
    if ( references.size() != data.size() ) {
      // Not a command to this controller, and keeping the previous one would keep a velocity
      // running. No target holds; an ERROR would stop the whole chain for one bad message.
      RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *( get_node()->get_clock() ), 1000,
                            "Holding: a command of size %zu, %zu joints are controlled",
                            data.size(), references.size() );
      std::ignore = hector_ros_controllers::clear_references( references );
      return controller_interface::return_type::OK;
    }
    if ( const auto busy = hector_ros_controllers::write_references( references, data ); busy > 0 ) {
      RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *( get_node()->get_clock() ), 1000,
                            "%zu reference interfaces were busy; they keep their previous value",
                            busy );
    }
  }

  return controller_interface::return_type::OK;
}

bool SyncGroupVelocityToPositionController::on_set_chained_mode( bool /*chained_mode*/ )
{
  // The previous source's last reference must not outlive the switch
  return hector_ros_controllers::invalidate_references( ordered_exported_reference_interfaces_ );
}

// ---------------------------------------------------------------------------
// State reading
// ---------------------------------------------------------------------------

static bool is_valid( const std::optional<double> &v_opt )
{ return v_opt.has_value() && !std::isnan( v_opt.value() ); }

void SyncGroupVelocityToPositionController::update_joint_states_if_valid()
{
  bool all_joints_valid = true;
  for ( size_t i = 0; i < joints_.size(); ++i ) {
    const auto &pos_state = state_interfaces_[2 * i].get_optional();
    const auto &vel_state = state_interfaces_[2 * i + 1].get_optional();

    bool states_valid = is_valid( pos_state ) && is_valid( vel_state );
    all_joints_valid &= states_valid;
    if ( states_valid ) {
      joint_position_states_[i] = pos_state.value();
      joint_velocity_states_[i] = vel_state.value();
    } else {
      joint_position_states_[i] = std::numeric_limits<double>::quiet_NaN();
      joint_velocity_states_[i] = std::numeric_limits<double>::quiet_NaN();
      RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *( get_node()->get_clock() ), 2000,
                            "Joint '%s' has invalid state interfaces (pos=%s, vel=%s)",
                            joints_[i].c_str(), is_valid( pos_state ) ? "ok" : "NaN/missing",
                            is_valid( vel_state ) ? "ok" : "NaN/missing" );
    }
  }

  interfaces_valid_ = all_joints_valid;
}

// ---------------------------------------------------------------------------
// State machine
// ---------------------------------------------------------------------------

void SyncGroupVelocityToPositionController::update_move_states( double vel_command, size_t joint_idx,
                                                                const rclcpp::Time &time )
{
  switch ( move_states_[joint_idx] ) {
  case MOVING:
    if ( vel_command == 0.0 ) {
      const double current_pos = joint_position_states_[joint_idx];
      const double current_vel = joint_velocity_states_[joint_idx];

      braking_profiles_[joint_idx] =
          TrapezoidalProfile::compute_braking( current_pos, current_vel, max_deceleration_ );

      // Clamp target to URDF limits
      if ( !std::isnan( joint_lower_limits_[joint_idx] ) ) {
        braking_profiles_[joint_idx].target_position =
            std::clamp( braking_profiles_[joint_idx].target_position,
                        joint_lower_limits_[joint_idx], joint_upper_limits_[joint_idx] );
      }
      braking_start_times_[joint_idx] = time;
      move_states_[joint_idx] = STOPPING;
    }
    break;

  case STOPPING:
    if ( vel_command != 0.0 ) {
      move_states_[joint_idx] = MOVING;
      desired_positions_[joint_idx] = joint_position_states_[joint_idx];
    }
    break;

  case STOPPED:
    if ( vel_command != 0.0 ) {
      move_states_[joint_idx] = MOVING;
      desired_positions_[joint_idx] = joint_position_states_[joint_idx];
    }
    break;
  }
}

// ---------------------------------------------------------------------------
// Synchronization
// ---------------------------------------------------------------------------

void SyncGroupVelocityToPositionController::update_sync_states( const std::vector<double> &vel_commands )
{
  // Classify each group every tick from its velocity commands: independent
  // driving (diverged -> no correction, arm re-capture), moving together
  // (equal & non-zero -> correct, re-baseline once if armed), or stopped (both
  // zero -> hold, offset untouched so stop/restart preserves it).
  for ( auto &group : groups_ ) {
    const std::vector<size_t> &group_indices = group.second;

    if ( group_indices.size() < 2 ) {
      sync_states_[group_indices[0]] = false;
      continue;
    }

    // Indexed by group_index_map_ order, NOT groups_ iteration order.
    const auto group_it = group_index_map_.find( group.first );
    if ( group_it == group_index_map_.end() ) {
      for ( size_t idx : group_indices ) { sync_states_[idx] = false; }
      continue;
    }
    const size_t g = group_it->second;

    const double vel_a = vel_commands[group_indices[0]];
    const double vel_b = vel_commands[group_indices[1]];
    const bool commands_valid = !std::isnan( vel_a ) && !std::isnan( vel_b );

    // Commands are exactly zero/equal in practice; the epsilon is a guard.
    const bool diverged = commands_valid && std::abs( vel_a - vel_b ) > SYNC_DIVERGENCE_EPS;
    // Moving together: equal (within epsilon), both non-zero commands. Requiring
    // both non-zero keeps a partner that is exactly stopped while the other holds
    // a tiny non-zero command from being misread as common motion.
    const bool moving_together = commands_valid && !diverged && ( vel_a != 0.0 && vel_b != 0.0 );

    if ( diverged ) {
      for ( size_t idx : group_indices ) { sync_states_[idx] = false; }
      group_pending_recapture_[g] = true;
    } else if ( moving_together ) {
      // Re-baseline once on the return to common motion after independent driving.
      if ( group_pending_recapture_[g] ) {
        for ( size_t idx : group_indices ) {
          if ( !sync_pairs_.has_partner( idx ) )
            continue;
          if ( std::isnan( joint_position_states_[idx] ) )
            continue;
          const size_t p = sync_pairs_.partner( idx );
          if ( std::isnan( joint_position_states_[p] ) )
            continue;
          sync_pairs_.set_offset( idx, joint_position_states_[p] - joint_position_states_[idx] );
        }
        group_pending_recapture_[g] = false;
      }
      for ( size_t idx : group_indices ) { sync_states_[idx] = true; }
    } else {
      // Stopped (both commands zero) or invalid commands: hold, do not touch offset.
      for ( size_t idx : group_indices ) { sync_states_[idx] = false; }
    }
  }
}

void SyncGroupVelocityToPositionController::reset_sync_offsets( size_t joint_idx )
{
  if ( !sync_pairs_.has_partner( joint_idx ) || std::isnan( joint_position_states_[joint_idx] ) )
    return;
  const size_t p = sync_pairs_.partner( joint_idx );
  if ( !std::isnan( joint_position_states_[p] ) ) {
    sync_pairs_.set_offset( joint_idx, joint_position_states_[p] - joint_position_states_[joint_idx] );
  }
}

double SyncGroupVelocityToPositionController::sync_pd_control( size_t joint_idx, double vel_command )
{
  if ( !sync_pairs_.has_partner( joint_idx ) || sync_pairs_.is_offset_nan( joint_idx ) )
    return 0.0;

  const size_t p = sync_pairs_.partner( joint_idx );
  if ( std::isnan( joint_position_states_[p] ) )
    return 0.0;

  // P-term: proportional to position offset error
  const double current_diff = joint_position_states_[p] - joint_position_states_[joint_idx];
  const double offset_error = current_diff - sync_pairs_.get_offset( joint_idx );
  const double p_term = kp_sync_ * offset_error;

  // D-term: damps oscillation using velocity difference between partners
  const double vel_diff = joint_velocity_states_[p] - joint_velocity_states_[joint_idx];
  const double d_term = kd_sync_ * vel_diff;

  double correction = p_term + d_term;

  // Clamp correction to prevent excessive corrections at high speeds
  double max_correction =
      std::max( std::abs( vel_command ) * sync_velocity_factor_, sync_velocity_min_threshold_ );
  return std::clamp( correction, -max_correction, max_correction );
}

// ---------------------------------------------------------------------------
// Control law
// ---------------------------------------------------------------------------

double SyncGroupVelocityToPositionController::pos_pd_control( size_t joint_idx, double vel_command,
                                                              const rclcpp::Duration &period )
{
  const double dt = period.seconds();
  // feedforward position from velocity command
  desired_positions_[joint_idx] += vel_command * dt;
  // A blocked joint would otherwise wind the target up without bound
  const double measured = joint_position_states_[joint_idx];
  desired_positions_[joint_idx] = std::clamp(
      desired_positions_[joint_idx], measured - max_position_lead_, measured + max_position_lead_ );
  // PD control to achieve desired velocity
  const double vel_p = kp_ * ( vel_command - joint_velocity_states_[joint_idx] ) * dt;
  const double vel_d = kd_ * joint_velocity_states_[joint_idx] * dt;

  return desired_positions_[joint_idx] + vel_p - vel_d;
}

double SyncGroupVelocityToPositionController::position_control( size_t joint_idx, double vel_command,
                                                                const rclcpp::Duration &period )
{
  double next_position = pos_pd_control( joint_idx, vel_command, period );
  if ( sync_states_[joint_idx] ) {
    const double sync_correction = sync_pd_control( joint_idx, vel_command );
    const double corrected_position = next_position + sync_correction;

    // Prevent sync correction from causing movement opposite to the commanded direction
    if ( vel_command > 0.0 ) {
      next_position = std::max( corrected_position, joint_position_states_[joint_idx] );
    } else if ( vel_command < 0.0 ) {
      next_position = std::min( corrected_position, joint_position_states_[joint_idx] );
    } else {
      next_position = corrected_position;
    }
  }

  return next_position;
}

// ---------------------------------------------------------------------------
// Debug publishers
// ---------------------------------------------------------------------------

void SyncGroupVelocityToPositionController::update_debug_publishers( bool enable )
{
  if ( enable ) {
    if ( !rt_debug_in_js_pub_ ) {
      rt_debug_in_js_pub_ =
          std::make_shared<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
              get_node()->create_publisher<sensor_msgs::msg::JointState>( "~/debug_in_joint_states",
                                                                          10 ) );
      // Pre-allocate message fields once
      debug_in_js_msg_.name = joints_;
      debug_in_js_msg_.velocity.resize( joints_.size(), 0.0 );
    }
    if ( !rt_debug_out_js_pub_ ) {
      rt_debug_out_js_pub_ =
          std::make_shared<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
              get_node()->create_publisher<sensor_msgs::msg::JointState>(
                  "~/debug_out_joint_states", 10 ) );
      // Pre-allocate message fields once
      debug_out_js_msg_.name = joints_;
      debug_out_js_msg_.position.resize( joints_.size(), 0.0 );
    }
    if ( !rt_sync_status_pub_ ) {
      rt_sync_status_pub_ =
          std::make_shared<realtime_tools::RealtimePublisher<hector_ros_controllers_msgs::msg::SyncStatus>>(
              get_node()->create_publisher<hector_ros_controllers_msgs::msg::SyncStatus>(
                  "~/sync_status", 10 ) );
      // Pre-allocate message fields once
      auto &msg = sync_status_msg_;
      msg.joint_names = joints_;
      msg.vel_command_in.resize( joints_.size(), 0.0 );
      msg.vel_command_out.resize( joints_.size(), 0.0 );
      msg.desired_sync_offset.resize( joints_.size(), std::numeric_limits<double>::quiet_NaN() );
      msg.current_sync_offset.resize( joints_.size(), std::numeric_limits<double>::quiet_NaN() );
    }
    // Set flag last -- publishers are fully initialized before RT loop sees them
    debug_pubs_enabled_.store( true, std::memory_order_release );
    RCLCPP_INFO( get_node()->get_logger(), "Debug publishers enabled" );
  } else {
    // Clear flag first -- RT loop stops accessing publishers before we destroy them
    debug_pubs_enabled_.store( false, std::memory_order_release );
    rt_debug_in_js_pub_.reset();
    rt_debug_out_js_pub_.reset();
    rt_sync_status_pub_.reset();
  }
}

void SyncGroupVelocityToPositionController::publish_debug_joint_state_in()
{
  if ( !debug_pubs_enabled_.load( std::memory_order_acquire ) )
    return;
  if ( !rt_debug_in_js_pub_->can_publish() )
    return;

  debug_in_js_msg_.header.stamp = get_node()->now();
  for ( size_t i = 0; i < joints_.size(); i++ ) {
    debug_in_js_msg_.velocity[i] = reference_values_[i];
  }
  rt_debug_in_js_pub_->try_publish( debug_in_js_msg_ );
}

void SyncGroupVelocityToPositionController::publish_debug_joint_state_out(
    const std::vector<double> &positions )
{
  if ( !debug_pubs_enabled_.load( std::memory_order_acquire ) )
    return;
  if ( !rt_debug_out_js_pub_->can_publish() )
    return;

  debug_out_js_msg_.header.stamp = get_node()->now();
  for ( size_t i = 0; i < positions.size(); i++ ) { debug_out_js_msg_.position[i] = positions[i]; }
  rt_debug_out_js_pub_->try_publish( debug_out_js_msg_ );
}

void SyncGroupVelocityToPositionController::publish_sync_status(
    const std::vector<double> &vel_commands_out )
{
  if ( !debug_pubs_enabled_.load( std::memory_order_acquire ) )
    return;
  if ( !rt_sync_status_pub_->can_publish() )
    return;

  auto &msg = sync_status_msg_;
  msg.header.stamp = get_node()->now();

  for ( size_t i = 0; i < joints_.size(); ++i ) {
    msg.vel_command_in[i] = reference_values_[i];
    msg.vel_command_out[i] = vel_commands_out[i];

    if ( sync_pairs_.has_partner( i ) ) {
      const size_t p = sync_pairs_.partner( i );
      msg.desired_sync_offset[i] = sync_pairs_.get_offset( i );
      msg.current_sync_offset[i] = joint_position_states_[p] - joint_position_states_[i];
    } else {
      msg.desired_sync_offset[i] = std::numeric_limits<double>::quiet_NaN();
      msg.current_sync_offset[i] = std::numeric_limits<double>::quiet_NaN();
    }
  }

  rt_sync_status_pub_->try_publish( msg );
}

// ---------------------------------------------------------------------------
// Main update
// ---------------------------------------------------------------------------

controller_interface::return_type
SyncGroupVelocityToPositionController::update_and_write_commands( const rclcpp::Time &time,
                                                                  const rclcpp::Duration &period )
{
  if ( const auto busy = hector_ros_controllers::read_references(
           ordered_exported_reference_interfaces_, reference_values_ );
       busy > 0 ) {
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *( get_node()->get_clock() ), 1000,
                          "%zu reference interfaces were busy; using their last value", busy );
  }
  update_joint_states_if_valid();

  // Snapshot positions for non-RT consumers (action feedback). try_set is non-blocking.
  rt_joint_position_snapshot_.try_set( joint_position_states_ );

  publish_debug_joint_state_in();

  // Velocity command timeout: zero references if no non-zero command received within timeout
  if ( velocity_command_timeout_ > 0.0 ) {
    bool has_nonzero_command = false;
    for ( size_t i = 0; i < reference_values_.size(); i++ ) {
      if ( !std::isnan( reference_values_[i] ) && reference_values_[i] != 0.0 ) {
        has_nonzero_command = true;
        break;
      }
    }
    if ( has_nonzero_command ) {
      last_command_time_ = time;
    } else if ( ( time - last_command_time_ ).seconds() > velocity_command_timeout_ ) {
      for ( size_t i = 0; i < reference_values_.size(); i++ ) {
        if ( !std::isnan( reference_values_[i] ) ) {
          reference_values_[i] = 0.0;
        }
      }
    }
  }

  bool successful = true;

  // Process active group actions (drive/sync). This may write position commands directly
  // and clear the references of the joints it drives to skip normal control.
  successful &= process_group_actions( time );

  update_sync_states( reference_values_ );

  const double dt = period.seconds();
  std::vector<double> vel_commands_out( joints_.size(), std::numeric_limits<double>::quiet_NaN() );

  for ( size_t joint_idx = 0; joint_idx < command_interfaces_.size(); joint_idx++ ) {

    // Skip joints without a velocity reference. Reference is NaN at startup
    // before the upstream chain produces commands, and is intentionally
    // nulled by process_group_actions() while a group action is driving the
    // joint -- both are normal, so this is debug-level only.
    if ( std::isnan( reference_values_[joint_idx] ) ) {
      RCLCPP_DEBUG_THROTTLE( get_node()->get_logger(), *( get_node()->get_clock() ), 2000,
                             "No velocity reference for joint '%s' (idle or group-action driven)",
                             joints_[joint_idx].c_str() );
      continue;
    }
    // Skip joints with invalid state interfaces
    if ( std::isnan( joint_position_states_[joint_idx] ) ||
         std::isnan( joint_velocity_states_[joint_idx] ) ) {
      RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *( get_node()->get_clock() ), 2000,
                            "Joint '%s' has invalid state interfaces (pos=%s, vel=%s)",
                            joints_[joint_idx].c_str(),
                            std::isnan( joint_position_states_[joint_idx] ) ? "NaN" : "ok",
                            std::isnan( joint_velocity_states_[joint_idx] ) ? "NaN" : "ok" );
      continue;
    }

    // Clamp velocity reference to max_velocity (use abs to be safe if param is set negative)
    const double velocity_limit = std::abs( max_velocity_ );
    const double vel_command =
        std::clamp( reference_values_[joint_idx], -velocity_limit, velocity_limit );

    update_move_states( vel_command, joint_idx, time );

    double pos_command = std::numeric_limits<double>::quiet_NaN();
    switch ( move_states_[joint_idx] ) {
    case STOPPED:
      pos_command = hold_positions_[joint_idx];
      break;

    case STOPPING: {
      const double elapsed = ( time - braking_start_times_[joint_idx] ).seconds();
      const auto [pos, vel] = braking_profiles_[joint_idx].evaluate( elapsed );

      if ( elapsed >= braking_profiles_[joint_idx].total_time ) {
        // Profile complete -- hold at target
        const double target = braking_profiles_[joint_idx].target_position;
        hold_positions_[joint_idx] = target;
        desired_positions_[joint_idx] = target;
        pos_command = target;
        move_states_[joint_idx] = STOPPED;
      } else {
        desired_positions_[joint_idx] = pos;
        pos_command = pos;
        hold_positions_[joint_idx] = pos;
      }
      break;
    }

    case MOVING:
      pos_command = position_control( joint_idx, vel_command, period );
      // Update hold position to desired position (where joint *should* be)
      hold_positions_[joint_idx] = desired_positions_[joint_idx];
      break;
    }

    if ( std::isnan( pos_command ) ) {
      RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *( get_node()->get_clock() ), 2000,
                            "Position command is NaN for joint '%s'", joints_[joint_idx].c_str() );
      continue;
    }

    // Clamp to URDF position limits for revolute/prismatic joints
    if ( !std::isnan( joint_lower_limits_[joint_idx] ) ) {
      pos_command =
          std::clamp( pos_command, joint_lower_limits_[joint_idx], joint_upper_limits_[joint_idx] );
      desired_positions_[joint_idx] =
          std::clamp( desired_positions_[joint_idx], joint_lower_limits_[joint_idx],
                      joint_upper_limits_[joint_idx] );
      hold_positions_[joint_idx] =
          std::clamp( hold_positions_[joint_idx], joint_lower_limits_[joint_idx],
                      joint_upper_limits_[joint_idx] );
    }

    if ( dt > 0.0 ) {
      vel_commands_out[joint_idx] = ( pos_command - joint_position_states_[joint_idx] ) / dt;
    }

    successful &= command_interfaces_[joint_idx].set_value( pos_command );
  }

  publish_debug_joint_state_out( desired_positions_ );
  publish_sync_status( vel_commands_out );

  if ( !successful )
    return controller_interface::return_type::ERROR;

  return controller_interface::return_type::OK;
}

} // namespace sync_group_velocity_to_position_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS( sync_group_velocity_to_position_controller::SyncGroupVelocityToPositionController,
                        controller_interface::ChainableControllerInterface )
