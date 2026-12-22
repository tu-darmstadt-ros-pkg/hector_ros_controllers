#include "log_capture.hpp"
#include "test_helpers.hpp"
#include <algorithm>

#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>

#include <cerrno>
#include <future>
#include <shared_mutex>
#include <thread>

// __gcov_dump is only available when compiled with --coverage.
// Use a weak symbol so the call is a no-op in normal (non-coverage) builds.
#if defined( __GNUC__ )
extern "C" void __gcov_dump() __attribute__( ( weak ) );
#endif

using SafetyPositionControllerStatus =
    hector_ros_controllers_msgs::msg::SafetyPositionControllerStatus;

namespace
{
/// Arm the safety bypass directly, with a deadline far enough out that it cannot lapse
/// during a test. The service path is exercised separately.
void armBypassOn( safety_position_controller::SafetyPositionController &controller )
{
  controller.safety_bypass_deadline_.store(
      ( std::chrono::steady_clock::now() + std::chrono::hours( 1 ) ).time_since_epoch().count() );
}
} // namespace
using SPC = safety_position_controller::SafetyPositionController;

// ============================================================================
// Fixture for full controller tests
// ============================================================================

class SafetyPositionControllerTest
    : public hector_test::SafetyControllerTestBase<SafetyPositionControllerTest>
{
public:
  using ControllerType = SPC;
  using StatusMsgType = SafetyPositionControllerStatus;

  std::vector<std::string> controlled_joints_{ "joint1", "joint2", "joint3" };

  std::shared_ptr<ControllerType> controller_;
  std::shared_ptr<rtest::PublisherMock<StatusMsgType>> status_pub_mock_;

  // Controller-specific mocks
  std::shared_ptr<rtest::ServiceMock<std_srvs::srv::SetBool>> bypass_service_mock_;

  void resetControllerSpecificMocks() { bypass_service_mock_.reset(); }

  void findControllerSpecificMocks( const std::string & /*node_name*/ )
  {
    bypass_service_mock_ = rtest::findService<std_srvs::srv::SetBool>( controller_->get_node(),
                                                                       "~/bypass_safety_checks" );
  }

  void SetUp() override { controller_ = std::make_shared<ControllerType>(); }

  void initController( const std::vector<std::string> &joints = {},
                       bool check_self_collisions = false, bool set_current_limits = false,
                       const std::string &urdf_file = "test_robot.urdf",
                       const std::vector<rclcpp::Parameter> &extra_params = {} )
  {
    auto j = joints.empty() ? controlled_joints_ : joints;
    const auto urdf = hector_test::loadUrdfFile( urdf_file );

    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "test_safety_position";
    params.robot_description = urdf;
    params.update_rate = kUpdateRate;
    params.controller_manager_update_rate = kUpdateRate;
    params.node_namespace = "";

    rclcpp::NodeOptions opts;
    std::vector<rclcpp::Parameter> overrides = {
        rclcpp::Parameter( "joints", j ),
        rclcpp::Parameter( "check_self_collisions", check_self_collisions ),
        rclcpp::Parameter( "collision_safety_zone", 0.05 ),
        rclcpp::Parameter( "set_current_limits", set_current_limits ),
        rclcpp::Parameter( "safety_bypass_timeout", 60.0 ),
        rclcpp::Parameter( "safety_bypass_joint_limit_tolerance", 0.03 ),
        rclcpp::Parameter( "publish_debug_joint_states", false ),
        rclcpp::Parameter( "collision_padding", 0.0 ),
        rclcpp::Parameter( "collision_cache_epsilon", 0.000001 ),
        rclcpp::Parameter( "debug_visualize_collisions", false ),
    };
    overrides.insert( overrides.end(), extra_params.begin(), extra_params.end() );
    opts.parameter_overrides( overrides );
    params.node_options = opts;

    auto result = controller_->init( params );
    ASSERT_EQ( result, controller_interface::return_type::OK );
  }

  void configureController()
  {
    // Skip SRDF wait
    controller_->srdf_received_ = true;
    controller_->srdf_ = "";

    rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                          "unconfigured" );
    auto cb = controller_->on_configure( unconfigured );
    ASSERT_EQ( cb, controller_interface::CallbackReturn::SUCCESS );
    // The controller manager exports the references after configure
    ASSERT_EQ( controller_->export_reference_interfaces().size(), controller_->params_.joints.size() );
  }

  void setupHardwareInterfaces( const std::vector<std::string> &joints = {},
                                const std::string &command_interface = "position" )
  {
    auto cj = joints.empty() ? controlled_joints_ : joints;

    // State interfaces for ALL non-fixed joints (from all_joint_names_)
    hw_state_values_.assign( controller_->all_joint_names_.size(), 0.0 );
    // Command interfaces for controlled joints only
    hw_cmd_values_.assign( cj.size(), 0.0 );

    cmd_ifaces_.clear();
    state_ifaces_.clear();

    for ( size_t i = 0; i < cj.size(); ++i ) {
      cmd_ifaces_.push_back( hw_cmd_values_.make_command( i, cj[i], command_interface ) );
    }
    for ( size_t i = 0; i < controller_->all_joint_names_.size(); ++i ) {
      state_ifaces_.push_back(
          hw_state_values_.make_state( i, controller_->all_joint_names_[i], "position" ) );
    }

    controller_->command_interfaces_.clear();
    controller_->state_interfaces_.clear();

    for ( auto &ci : cmd_ifaces_ ) {
      controller_->command_interfaces_.emplace_back( ci, []() { } );
    }
    for ( auto &si : state_ifaces_ ) { controller_->state_interfaces_.emplace_back( si ); }
  }

  // Set state value for a specific joint by name
  void setStateValue( const std::string &joint, double value )
  {
    for ( size_t i = 0; i < controller_->all_joint_names_.size(); ++i ) {
      if ( controller_->all_joint_names_[i] == joint ) {
        hw_state_values_[i] = value;
        return;
      }
    }
    FAIL() << "Joint '" << joint << "' not found in all_joint_names_";
  }

  // Mock hardware that follows the position command exactly.
  void followCommands()
  {
    for ( size_t i = 0; i < controlled_joints_.size(); ++i ) {
      setStateValue( controlled_joints_[i], hw_cmd_values_[i] );
    }
  }

  // Mock hardware that integrates the velocity command over one 10 ms cycle.
  void followVelocityCommands()
  {
    for ( size_t i = 0; i < controlled_joints_.size(); ++i ) {
      const auto index = static_cast<size_t>( controller_->joint_index_[i] );
      hw_state_values_[index] = hw_state_values_[index] + hw_cmd_values_[i] * 0.01;
    }
  }

  // Full chainable update. Unlike callUpdate() this also runs
  // update_reference_from_subscribers(), i.e. the non-chained "~/commands" path.
  controller_interface::return_type
  callFullUpdate( const std::chrono::milliseconds period = std::chrono::milliseconds( 10 ) )
  {
    rclcpp::Time now( 0, 0, RCL_ROS_TIME );
    return controller_->update( now, rclcpp::Duration( period ) );
  }

  void sendCommand( const std::vector<double> &positions )
  {
    auto msg = std::make_shared<safety_position_controller::CmdType>();
    msg->data = positions;
    controller_->rt_command_ptr_.writeFromNonRT( msg );
    // As the ~/commands subscriber does, so velocity mode sees a fresh message
    controller_->command_is_fresh_.store( true );
  }
};

// ============================================================================
// Lifecycle & Init Tests
// ============================================================================

TEST_F( SafetyPositionControllerTest, OnInitSucceeds )
{
  initController();
  EXPECT_TRUE( controller_->param_listener_ != nullptr );
  EXPECT_TRUE( controller_->collision_checker_ == nullptr ); // disabled
  EXPECT_TRUE( controller_->bypass_safety_checks_service_ != nullptr );
}

// ============================================================================
// Enforce Limits Tests
// ============================================================================

TEST_F( SafetyPositionControllerTest, ReferenceAbovePositionLimitIsClamped )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // Set current positions to 0
  hw_state_values_.fill( 0.0 );

  // Set reference beyond limit: joint2 upper is 1.5
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = 5.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  callUpdate();
  EXPECT_LE( hw_cmd_values_[1], 1.5 );
}

TEST_F( SafetyPositionControllerTest, ReferenceBelowPositionLimitIsClamped )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );

  // joint2 lower limit is -1.5
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = -5.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  callUpdate();
  EXPECT_GE( hw_cmd_values_[1], -1.5 );
}

TEST_F( SafetyPositionControllerTest, ContinuousJointTakesShortestPath )
{
  // Use joints including joint4 (continuous)
  std::vector<std::string> j = { "joint1", "joint4" };
  initController( j );
  configureController();
  setupHardwareInterfaces( j );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // joint4 is continuous, current at 10.0, target at 0.1
  setStateValue( "joint4", 10.0 );
  setStateValue( "joint1", 0.0 );

  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = 0.1; // equivalent to 0.1 + 4*pi

  callUpdate();

  // The shortest path stays near 10.0 instead of unwinding to 0.1
  EXPECT_GT( hw_cmd_values_[1], 5.0 );
}

// ============================================================================
// Velocity Limiting Tests (no collision fixture — collision checks disabled)
// ============================================================================

TEST_F( SafetyPositionControllerTest, ImpossibleCurrentLimitsRefuseActivation )
{
  // These go straight to the motors as an ampere ceiling. A compliant limit above the
  // stiff one means the mode meant to make the arm yield pushes harder than the one
  // meant to hold it, which is backwards exactly when a person is likely to be near it.
  initController( {}, /*check_self_collisions=*/false, /*set_current_limits=*/true, "test_robot.urdf",
                  { rclcpp::Parameter( "current_limits.joint1.compliant_limit", 9.0 ),
                    rclcpp::Parameter( "current_limits.joint1.stiff_limit", 3.0 ) } );
  configureController();

  auto cj = controlled_joints_;
  hw_state_values_.assign( controller_->all_joint_names_.size(), 0.0 );
  hw_cmd_values_.assign( cj.size() * 2, 0.0 );
  cmd_ifaces_.clear();
  state_ifaces_.clear();
  for ( size_t i = 0; i < cj.size(); ++i ) {
    cmd_ifaces_.push_back( hw_cmd_values_.make_command( i, cj[i], "position" ) );
  }
  for ( size_t i = 0; i < cj.size(); ++i ) {
    cmd_ifaces_.push_back( hw_cmd_values_.make_command( cj.size() + i, cj[i], "max_current" ) );
  }
  for ( size_t i = 0; i < controller_->all_joint_names_.size(); ++i ) {
    state_ifaces_.push_back(
        hw_state_values_.make_state( i, controller_->all_joint_names_[i], "position" ) );
  }
  controller_->command_interfaces_.clear();
  controller_->state_interfaces_.clear();
  for ( auto &ci : cmd_ifaces_ ) {
    controller_->command_interfaces_.emplace_back( ci, []() { } );
  }
  for ( auto &si : state_ifaces_ ) { controller_->state_interfaces_.emplace_back( si ); }

  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  EXPECT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::ERROR )
      << "a compliant limit above the stiff one must not reach the motors";

  // A limit of zero is no torque at all, and the parameter bound is exclusive, so the
  // two agree rather than one advertising a value the other refuses.
  controller_->params_.current_limits.joints_map.at( "joint1" ).compliant_limit = 0.0;
  controller_->params_.current_limits.joints_map.at( "joint1" ).stiff_limit = 5.0;
  EXPECT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::ERROR )
      << "a zero current ceiling would leave the joint limp";

  controller_->params_.current_limits.joints_map.at( "joint1" ).compliant_limit =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::ERROR )
      << "not a number is refused too; the parameter bound already rejects it, this is "
         "the second line of defence for a value written straight into params_";

  controller_->params_.current_limits.joints_map.at( "joint1" ).compliant_limit = 3.0;
  EXPECT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::SUCCESS )
      << "a usable pair activates";
  EXPECT_FALSE( controller_->in_compliant_mode_.load() )
      << "compliant mode must not be inherited across an activation";
}

TEST_F( SafetyPositionControllerTest, StateInterfacesOutOfOrderRefuseActivation )
{
  // Joint positions are read by index: interfaces in another order would hand one
  // joint's measurement to another, and the controller would steer a robot that is not
  // there.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  ASSERT_GE( state_ifaces_.size(), 2u );

  controller_->state_interfaces_.clear();
  for ( auto it = state_ifaces_.rbegin(); it != state_ifaces_.rend(); ++it ) {
    controller_->state_interfaces_.emplace_back( *it );
  }
  EXPECT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::ERROR );

  controller_->state_interfaces_.clear();
  for ( auto &si : state_ifaces_ ) { controller_->state_interfaces_.emplace_back( si ); }
  EXPECT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::SUCCESS );
}

TEST_F( SafetyPositionControllerTest, BypassDoesNotSurviveALifecycleTransition )
{
  // The bypass drops collision checking and widens the joint limits. It is a deliberate,
  // supervised act on a controller someone is watching, so it must not be inherited by a
  // controller that has since been stopped and started again - which is exactly what
  // happens after a hardware fault, when nobody is expecting an arm to come back
  // unguarded.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  ASSERT_TRUE( bypass_service_mock_ );

  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = true;
  auto req_header = std::make_shared<rmw_request_id_t>();
  EXPECT_CALL( *bypass_service_mock_, send_response( ::testing::_, ::testing::_ ) )
      .Times( ::testing::AnyNumber() );
  bypass_service_mock_->handle_request( req_header, request );
  ASSERT_TRUE( controller_->bypass_active() );

  ASSERT_EQ( controller_->on_deactivate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::SUCCESS );
  EXPECT_FALSE( controller_->bypass_active() ) << "deactivation must not leave a bypass armed";
  EXPECT_EQ( controller_->safety_bypass_deadline_.load(), 0 ) << "and no deadline may survive";

  // The service answers in every state, so arm one while INACTIVE: activation is the
  // call that has to refuse to inherit it, and it must do so whether or not a
  // deactivation preceded it.
  bypass_service_mock_->handle_request( req_header, request );
  ASSERT_TRUE( controller_->bypass_active() );
  activateController();
  EXPECT_FALSE( controller_->bypass_active() )
      << "a freshly activated controller must check collisions";
  EXPECT_EQ( controller_->safety_bypass_deadline_.load(), 0 );
}

TEST_F( SafetyPositionControllerTest, ArmingAndClearingABypassCannotStrandItArmed )
{
  // The bypass is armed on an executor thread and cleared on the control thread. Held as
  // a flag beside a deadline, those two could interleave into armed-with-no-deadline,
  // which nothing would ever expire: collision checking off until somebody noticed. One
  // atomic makes that state unrepresentable, so hammer both sides and assert the
  // invariant rather than trusting the ordering.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  ASSERT_TRUE( bypass_service_mock_ );

  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = true;
  auto req_header = std::make_shared<rmw_request_id_t>();
  EXPECT_CALL( *bypass_service_mock_, send_response( ::testing::_, ::testing::_ ) )
      .Times( ::testing::AnyNumber() );

  std::atomic<bool> stop{ false };
  std::thread arming( [&]() {
    while ( !stop.load() ) { bypass_service_mock_->handle_request( req_header, request ); }
  } );
  for ( int i = 0; i < 5000; ++i ) {
    controller_->clear_bypass();
    // Armed always means a deadline that some later cycle can act on.
    ASSERT_TRUE( !controller_->bypass_active() || controller_->safety_bypass_deadline_.load() != 0 )
        << "a bypass must never be armed without a deadline (iteration " << i << ")";
  }
  stop.store( true );
  arming.join();

  controller_->clear_bypass();
  EXPECT_FALSE( controller_->bypass_active() );
}

TEST_F( SafetyPositionControllerTest, BypassLapsesOnItsOwn )
{
  // An unattended bypass must not last. The deadline is enforced by the update loop, so
  // the cycle that ends it is already checking collisions again.
  initController( {}, false, false, "test_robot.urdf",
                  { rclcpp::Parameter( "safety_bypass_timeout", 0.1 ) } );
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  ASSERT_TRUE( bypass_service_mock_ );

  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = true;
  auto req_header = std::make_shared<rmw_request_id_t>();
  EXPECT_CALL( *bypass_service_mock_, send_response( ::testing::_, ::testing::_ ) )
      .Times( ::testing::AnyNumber() );
  bypass_service_mock_->handle_request( req_header, request );
  ASSERT_TRUE( controller_->bypass_active() );

  hw_state_values_.fill( 0.0 );
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_TRUE( controller_->bypass_active() ) << "still within the timeout";

  std::this_thread::sleep_for( std::chrono::milliseconds( 150 ) );
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_FALSE( controller_->bypass_active() ) << "the timeout must end it";
  EXPECT_EQ( controller_->safety_bypass_deadline_.load(), 0 );
}

TEST_F( SafetyPositionControllerTest, WrongSizedCommandIsRejectedWhole )
{
  // A short array used to be applied as a prefix, leaving the joints it did not mention
  // on their previous targets: half of one command mixed with half of an older one. An
  // oversized array was truncated just as quietly. The sender cannot tell either case
  // from success, so refuse the whole message and keep the last good reference.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  ASSERT_FALSE( controller_->is_in_chained_mode() );

  hw_state_values_.fill( 0.0 );
  sendCommand( { 0.2, -0.1, 0.3 } );
  ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  ASSERT_DOUBLE_EQ( hector_test::reference( *controller_, 0 ), 0.2 );
  ASSERT_DOUBLE_EQ( hector_test::reference( *controller_, 1 ), -0.1 );
  ASSERT_DOUBLE_EQ( hector_test::reference( *controller_, 2 ), 0.3 );

  sendCommand( { 0.9 } ); // too short
  ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  EXPECT_DOUBLE_EQ( hector_test::reference( *controller_, 0 ), 0.2 ) << "no prefix may be applied";
  EXPECT_DOUBLE_EQ( hector_test::reference( *controller_, 1 ), -0.1 );
  EXPECT_DOUBLE_EQ( hector_test::reference( *controller_, 2 ), 0.3 );

  sendCommand( { 0.9, 0.9, 0.9, 0.9 } ); // too long
  ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  EXPECT_DOUBLE_EQ( hector_test::reference( *controller_, 0 ), 0.2 )
      << "no truncation may be applied";
  EXPECT_DOUBLE_EQ( hector_test::reference( *controller_, 1 ), -0.1 );
  EXPECT_DOUBLE_EQ( hector_test::reference( *controller_, 2 ), 0.3 );

  sendCommand( {} ); // empty
  ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  EXPECT_DOUBLE_EQ( hector_test::reference( *controller_, 0 ), 0.2 );

  sendCommand( { 0.4, 0.5, 0.6 } ); // the right size is still accepted
  ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  EXPECT_DOUBLE_EQ( hector_test::reference( *controller_, 0 ), 0.4 );
  EXPECT_DOUBLE_EQ( hector_test::reference( *controller_, 1 ), 0.5 );
  EXPECT_DOUBLE_EQ( hector_test::reference( *controller_, 2 ), 0.6 );
}

TEST_F( SafetyPositionControllerTest, RejectedCommandCannotReleaseAPark )
{
  // Releasing a park needs a reference that differs from the abandoned one, and a
  // refused command leaves the reference untouched. A publisher sending the wrong
  // number of joints therefore cannot restart the limb - which is the point: it is not
  // commanding this controller, and the previous behaviour of applying its first few
  // values would have moved the arm on a command nobody could have meant. Fixing the
  // publisher restores control; nothing else has to be restarted.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  sendCommand( { 0.5, 0.0, 0.0 } );
  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
    followCommands();
  }

  controller_->pipeline_->invalidate();
  ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  ASSERT_TRUE( controller_->pipeline_->parked() );
  const double parked_at = hw_cmd_values_[0];

  sendCommand( { 0.9, 0.9 } ); // wrong size: not a command to this controller
  for ( int i = 0; i < 20; ++i ) {
    ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
    followCommands();
    ASSERT_TRUE( controller_->pipeline_->parked() ) << "a refused command releases nothing";
    ASSERT_NEAR( hw_cmd_values_[0], parked_at, 1e-6 );
  }

  sendCommand( { 0.9, 0.0, 0.0 } ); // a correctly sized one does
  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  EXPECT_FALSE( controller_->pipeline_->parked() );
  EXPECT_GT( hw_cmd_values_[0], parked_at + 1e-4 ) << "control returns once the sender is fixed";
}

// ============================================================================
// Safety Bypass Tests
// ============================================================================

TEST_F( SafetyPositionControllerTest, SafetyBypassServiceEnables )
{
  initController();
  findMocks();
  ASSERT_TRUE( bypass_service_mock_ );
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );

  auto req_header = std::make_shared<rmw_request_id_t>();
  req_header->sequence_number = 1L;
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = true;

  std_srvs::srv::SetBool::Response expected_resp;
  expected_resp.success = true;
  EXPECT_CALL( *bypass_service_mock_, send_response( ::testing::_, ::testing::_ ) ).Times( 1 );

  bypass_service_mock_->handle_request( req_header, request );

  EXPECT_TRUE( controller_->bypass_active() );
}

TEST_F( SafetyPositionControllerTest, SafetyBypassServiceDisables )
{
  initController();
  findMocks();
  ASSERT_TRUE( bypass_service_mock_ );
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );

  // First enable
  armBypassOn( *controller_ );

  auto req_header = std::make_shared<rmw_request_id_t>();
  req_header->sequence_number = 2L;
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = false;

  EXPECT_CALL( *bypass_service_mock_, send_response( ::testing::_, ::testing::_ ) ).Times( 1 );

  bypass_service_mock_->handle_request( req_header, request );

  EXPECT_FALSE( controller_->bypass_active() );
}

// ============================================================================
// NaN Handling
// ============================================================================

TEST_F( SafetyPositionControllerTest, NaNReferenceHoldsAtCurrentPosition )
{
  // NaN references demand zero velocity: the controller holds the (rebased) commanded
  // position instead of tracking anything — the joints must not move.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  setStateValue( "joint1", 0.4 );
  setStateValue( "joint2", -0.2 );
  setStateValue( "joint3", 0.1 );

  hector_test::reference( *controller_, 0 ) = std::numeric_limits<double>::quiet_NaN();
  hector_test::reference( *controller_, 1 ) = std::numeric_limits<double>::quiet_NaN();
  hector_test::reference( *controller_, 2 ) = std::numeric_limits<double>::quiet_NaN();

  for ( int i = 0; i < 20; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    EXPECT_NEAR( hw_cmd_values_[0], 0.4, 1e-6 );
    EXPECT_NEAR( hw_cmd_values_[1], -0.2, 1e-6 );
    EXPECT_NEAR( hw_cmd_values_[2], 0.1, 1e-6 );
  }
}

TEST_F( SafetyPositionControllerTest, NaNAfterValidReferenceBrakesAndHolds )
{
  // A reference that becomes NaN means "no target" and must make the joint brake to a
  // stop and hold. It must NOT keep tracking the target that was valid before: the
  // reference interfaces are reset to NaN on activation, and
  // resuming the old target there would be unexpected delayed motion.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  // Move toward the target for a while; the mock hardware follows the command exactly.
  for ( int i = 0; i < 10; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  const double cmd_when_invalidated = hw_cmd_values_[0];
  ASSERT_GT( cmd_when_invalidated, 0.0 ) << "should have started moving toward the target";
  ASSERT_LT( cmd_when_invalidated, 1.0 ) << "should not have arrived yet";

  // Upstream stops commanding: all references become NaN.
  for ( std::size_t i = 0; i < controller_->ordered_exported_reference_interfaces_.size(); ++i ) {
    hector_test::reference( *controller_, i ) = std::numeric_limits<double>::quiet_NaN();
  }

  for ( int i = 0; i < 100; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }

  // joint1: v_max = 1.0 rad/s, a_dec = deceleration_scale(3) * 8 rad/s^2 = 24 rad/s^2.
  // Braking distance is at most v^2 / (2 * a_dec) ~= 0.021 rad; allow a few cycles slack.
  constexpr double kBrakingDistance = 1.0 / ( 2.0 * 24.0 ) + 0.03;
  EXPECT_NEAR( hw_cmd_values_[0], cmd_when_invalidated, kBrakingDistance )
      << "NaN reference must brake and hold instead of tracking the stale target";
  EXPECT_LT( hw_cmd_values_[0], 0.9 ) << "the abandoned target must never be reached";
}

TEST_F( SafetyPositionControllerTest, ReactivateDoesNotResumeStaleReference )
{
  // After a deactivate/activate cycle the references are NaN again. The processed
  // reference derived from them must be invalidated too, otherwise the controller keeps
  // driving toward the target from before the deactivation.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  for ( int i = 0; i < 10; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }

  deactivateController();
  activateController();

  // Fresh activation: references are NaN and nothing new is commanded.
  for ( size_t i = 0; i < controlled_joints_.size(); ++i ) {
    ASSERT_TRUE( std::isnan( hector_test::reference( *controller_, i ) ) );
  }
  const double position_at_activation = hw_state_values_[0];

  for ( int i = 0; i < 20; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
    EXPECT_NEAR( hw_cmd_values_[0], position_at_activation, 1e-6 )
        << "reactivated controller must hold, not resume the pre-deactivation target "
           "(cycle "
        << i << ")";
  }
}

// ============================================================================
// Debug output
// ============================================================================

TEST_F( SafetyPositionControllerTest, QpDebugIsPublishedOffTheControlThread )
{
  // Building and publishing the introspection message allocates and can block, so the
  // control cycle only captures it. What goes out later must be that cycle, whole, and
  // only once.
  initController( {}, false, false, "test_robot.urdf",
                  { rclcpp::Parameter( "publish_qp_debug", true ) } );
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  const auto node_name = std::string( controller_->get_node()->get_fully_qualified_name() );
  auto qp_debug_mock = rtest::findPublisher<hector_ros_controllers_msgs::msg::SafetyQpDebug>(
      controller_->get_node(), node_name + "/qp_debug" );
  ASSERT_TRUE( qp_debug_mock );

  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;
  EXPECT_CALL( *qp_debug_mock, publish( ::testing::_ ) ).Times( 0 );
  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  ::testing::Mock::VerifyAndClearExpectations( qp_debug_mock.get() );

  hector_ros_controllers_msgs::msg::SafetyQpDebug msg;
  EXPECT_CALL( *qp_debug_mock, publish( ::testing::_ ) ).WillOnce( ::testing::SaveArg<0>( &msg ) );
  controller_->diagnostics_->publishDebug();
  controller_->diagnostics_->publishDebug();
  ::testing::Mock::VerifyAndClearExpectations( qp_debug_mock.get() );

  const auto &pipeline = *controller_->pipeline_;
  ASSERT_EQ( msg.joint_names, controlled_joints_ );
  for ( size_t i = 0; i < controlled_joints_.size(); ++i ) {
    const auto idx = static_cast<Eigen::Index>( i );
    EXPECT_EQ( msg.v_cmd[i], pipeline.velocity()[idx] ) << "the last cycle, not an earlier one";
    EXPECT_EQ( msg.q_cmd[i], pipeline.commandedPositions()[idx] );
    EXPECT_EQ( msg.v_des[i], pipeline.qpInput().v_des[idx] );
    EXPECT_EQ( msg.q_ref[i], controller_->reference_values_[i] );
    EXPECT_TRUE( std::isnan( msg.v_ref[i] ) ) << "a position reference has no velocity";
  }
  EXPECT_GT( msg.v_cmd[0], 0.0 ) << "joint1 was moving toward its reference";
  EXPECT_EQ( msg.solved, pipeline.lastResult().solved );
}

TEST_F( SafetyPositionControllerTest, VelocityModeQpDebugCarriesTheReferenceAsAVelocity )
{
  initController( {}, false, false, "test_robot.urdf",
                  { rclcpp::Parameter( "interface_type", "velocity" ),
                    rclcpp::Parameter( "publish_qp_debug", true ) } );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  const auto node_name = std::string( controller_->get_node()->get_fully_qualified_name() );
  auto qp_debug_mock = rtest::findPublisher<hector_ros_controllers_msgs::msg::SafetyQpDebug>(
      controller_->get_node(), node_name + "/qp_debug" );
  ASSERT_TRUE( qp_debug_mock );
  hector_ros_controllers_msgs::msg::SafetyQpDebug msg;
  EXPECT_CALL( *qp_debug_mock, publish( ::testing::_ ) ).WillOnce( ::testing::SaveArg<0>( &msg ) );

  hector_test::reference( *controller_, 0 ) = 0.5;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  controller_->diagnostics_->publishDebug();

  ASSERT_EQ( msg.v_ref.size(), controlled_joints_.size() );
  ASSERT_EQ( msg.q_ref.size(), controlled_joints_.size() );
  EXPECT_EQ( msg.v_ref[0], 0.5 );
  EXPECT_EQ( msg.v_ref[1], 0.0 );
  for ( const double q : msg.q_ref ) {
    EXPECT_TRUE( std::isnan( q ) ) << "a velocity reference has no position";
  }
}

TEST_F( SafetyPositionControllerTest, DebugJointStatesArePublishedOffTheControlThread )
{
  initController( {}, false, false, "test_robot.urdf",
                  { rclcpp::Parameter( "publish_debug_joint_states", true ) } );
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  const auto node_name = std::string( controller_->get_node()->get_fully_qualified_name() );
  auto in_mock = rtest::findPublisher<sensor_msgs::msg::JointState>(
      controller_->get_node(), node_name + "/debug_in_joint_states" );
  auto out_mock = rtest::findPublisher<sensor_msgs::msg::JointState>(
      controller_->get_node(), node_name + "/debug_out_joint_states" );
  ASSERT_TRUE( in_mock && out_mock );

  hector_test::reference( *controller_, 0 ) = 1.0;
  EXPECT_CALL( *in_mock, publish( ::testing::_ ) ).Times( 0 );
  EXPECT_CALL( *out_mock, publish( ::testing::_ ) ).Times( 0 );
  for ( int i = 0; i < 3; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  ::testing::Mock::VerifyAndClearExpectations( in_mock.get() );
  ::testing::Mock::VerifyAndClearExpectations( out_mock.get() );

  sensor_msgs::msg::JointState in_msg, out_msg;
  EXPECT_CALL( *in_mock, publish( ::testing::_ ) ).WillOnce( ::testing::SaveArg<0>( &in_msg ) );
  EXPECT_CALL( *out_mock, publish( ::testing::_ ) ).WillOnce( ::testing::SaveArg<0>( &out_msg ) );
  controller_->diagnostics_->publishDebug();
  controller_->diagnostics_->publishDebug();

  EXPECT_EQ( in_msg.name, controlled_joints_ );
  ASSERT_EQ( in_msg.position.size(), controlled_joints_.size() );
  EXPECT_EQ( in_msg.position[0], 1.0 );
  EXPECT_EQ( out_msg.name, controlled_joints_ );
  std::vector<double> written;
  for ( std::size_t i = 0; i < hw_cmd_values_.size(); ++i ) {
    written.push_back( hw_cmd_values_[i] );
  }
  EXPECT_EQ( out_msg.position, written ) << "the commands written in the last cycle";
}

TEST_F( SafetyPositionControllerTest, ReactivationDoesNotRepublishThePreviousCapture )
{
  // The debug snapshots outlive a deactivation. What the last activation captured is
  // stale, and with a lower constraint limit its pair count no longer fits the arrays
  // the new activation sized.
  initController( {}, true, false, "test_robot_collision.urdf",
                  { rclcpp::Parameter( "publish_qp_debug", true ),
                    rclcpp::Parameter( "publish_debug_joint_states", true ),
                    rclcpp::Parameter( "debug_visualize_collisions", true ),
                    rclcpp::Parameter( "collision_visualization_rate", 0.0 ),
                    rclcpp::Parameter( "qp_max_pair_constraints", 10 ),
                    rclcpp::Parameter( "collision_safety_zone", 0.5 ) } );
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  const auto node = controller_->get_node();
  const auto node_name = std::string( node->get_fully_qualified_name() );
  auto qp_debug_mock = rtest::findPublisher<hector_ros_controllers_msgs::msg::SafetyQpDebug>(
      node, node_name + "/qp_debug" );
  auto in_mock = rtest::findPublisher<sensor_msgs::msg::JointState>(
      node, node_name + "/debug_in_joint_states" );
  auto marker_mock = rtest::findPublisher<visualization_msgs::msg::MarkerArray>(
      node, node_name + "/debug_collision_geometry" );
  ASSERT_TRUE( qp_debug_mock && in_mock && marker_mock );

  hector_test::reference( *controller_, 0 ) = 0.3;
  hector_test::reference( *controller_, 1 ) = 0.2;
  hector_test::reference( *controller_, 2 ) = 0.1;
  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  ASSERT_GT( controller_->pipeline_->lastResult().num_collision_constraints, 2 );

  deactivateController();
  node->set_parameter( rclcpp::Parameter( "qp_max_pair_constraints", 2 ) );
  activateController();

  EXPECT_CALL( *qp_debug_mock, publish( ::testing::_ ) ).Times( 0 );
  EXPECT_CALL( *in_mock, publish( ::testing::_ ) ).Times( 0 );
  EXPECT_CALL( *marker_mock, publish( ::testing::_ ) ).Times( 0 );
  controller_->diagnostics_->publishDebug();
}

TEST_F( SafetyPositionControllerTest, DebugIsPublishedWithoutHoldingTheModelLocks )
{
  // A reliable publisher can block on a slow subscriber. Activation waits for these
  // locks to resize the snapshots, so they must not be held while publishing.
  initController( {}, true, false, "test_robot_collision.urdf",
                  { rclcpp::Parameter( "publish_qp_debug", true ),
                    rclcpp::Parameter( "debug_visualize_collisions", true ),
                    rclcpp::Parameter( "collision_visualization_rate", 0.0 ) } );
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  const auto node = controller_->get_node();
  const auto node_name = std::string( node->get_fully_qualified_name() );
  auto qp_debug_mock = rtest::findPublisher<hector_ros_controllers_msgs::msg::SafetyQpDebug>(
      node, node_name + "/qp_debug" );
  auto marker_mock = rtest::findPublisher<visualization_msgs::msg::MarkerArray>(
      node, node_name + "/debug_collision_geometry" );
  ASSERT_TRUE( qp_debug_mock && marker_mock );

  const auto lockable_elsewhere = []( std::mutex &mutex ) {
    return std::async( std::launch::async,
                       [&mutex]() {
                         if ( !mutex.try_lock() ) {
                           return false;
                         }
                         mutex.unlock();
                         return true;
                       } )
        .get();
  };
  bool qp_lock_free = false, marker_lock_free = false;
  EXPECT_CALL( *qp_debug_mock, publish( ::testing::_ ) ).WillOnce( [&]( const auto & ) {
    qp_lock_free = lockable_elsewhere( controller_->diagnostics_->debug_mutex_ );
  } );
  EXPECT_CALL( *marker_mock, publish( ::testing::_ ) ).WillOnce( [&]( const auto & ) {
    marker_lock_free = lockable_elsewhere( controller_->collision_visualizer_->model_mutex_ );
  } );
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  controller_->diagnostics_->publishDebug();
  EXPECT_TRUE( qp_lock_free );
  EXPECT_TRUE( marker_lock_free );
}

TEST_F( SafetyPositionControllerTest, DebugTimerRunsOnlyWhileDebugOutputIsEnabled )
{
  // The timer polls at the control rate on the executor; with every debug output off
  // that is pure load.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  auto &diagnostics = *controller_->diagnostics_;
  ASSERT_TRUE( diagnostics.debug_timer_ );
  EXPECT_TRUE( diagnostics.debug_timer_->is_canceled() );

  diagnostics.qp_debug_enabled_.store( true );
  {
    const std::lock_guard<std::mutex> lock( diagnostics.timer_mutex_ );
    diagnostics.updateDebugTimer();
  }
  EXPECT_FALSE( diagnostics.debug_timer_->is_canceled() );

  diagnostics.qp_debug_enabled_.store( false );
  {
    const std::lock_guard<std::mutex> lock( diagnostics.timer_mutex_ );
    diagnostics.updateDebugTimer();
  }
  EXPECT_TRUE( diagnostics.debug_timer_->is_canceled() );

  deactivateController();
  EXPECT_FALSE( diagnostics.debug_timer_ );
}

TEST_F( SafetyPositionControllerTest, DebugPublishingKeepsItsVisualizerAlive )
{
  // An activation that turns the markers off drops the controller's visualizer while a
  // debug tick may still be publishing from it on an executor thread.
  initController( {}, true, false, "test_robot_collision.urdf",
                  { rclcpp::Parameter( "debug_visualize_collisions", true ) } );
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  const std::weak_ptr<safety_position_controller::CollisionVisualizer> visualizer =
      controller_->collision_visualizer_;
  ASSERT_FALSE( visualizer.expired() );

  controller_->collision_visualizer_.reset();
  EXPECT_FALSE( visualizer.expired() ) << "the debug publisher still holds it";
  controller_->diagnostics_->publishDebug();

  controller_->diagnostics_->stopDebugPublishing();
  EXPECT_TRUE( visualizer.expired() );
}

// ============================================================================
// Status Publishing
// ============================================================================

TEST_F( SafetyPositionControllerTest, StatusPublishesCorrectFields )
{
  initController( {}, false, false );
  configureController();
  setupHardwareInterfaces();
  findMocks();

  SafetyPositionControllerStatus captured;
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) )
      .WillRepeatedly( [&captured]( const auto &msg ) { captured = msg; } );

  activateController();

  EXPECT_FALSE( captured.safety_bypass_active );
  EXPECT_FALSE( captured.compliant_mode );
  EXPECT_FALSE( captured.current_limits_enabled );
  EXPECT_FALSE( captured.collision_check_enabled ); // disabled in params
}

TEST_F( SafetyPositionControllerTest, StatusReflectsCollisionCheckEnabled )
{
  // Collision checking needs a model with collision geometry: configuring it against a
  // model with no checkable pair is refused, because the check would pass everything.
  initController( {}, /*check_self_collisions=*/true, /*set_current_limits=*/false,
                  "test_robot_collision.urdf" );
  configureController();
  setupHardwareInterfaces();
  findMocks();

  SafetyPositionControllerStatus captured;
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) )
      .WillRepeatedly( [&captured]( const auto &msg ) { captured = msg; } );

  activateController();
  EXPECT_TRUE( captured.collision_check_enabled );
}

TEST_F( SafetyPositionControllerTest, StatusReflectsSafetyBypassActive )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();

  SafetyPositionControllerStatus captured;
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) )
      .WillRepeatedly( [&captured]( const auto &msg ) { captured = msg; } );

  activateController();
  EXPECT_FALSE( captured.safety_bypass_active );

  // The bypass publish happens in the service callback, not in update.
  // Simulate what the service callback does: set active + publish.
  armBypassOn( *controller_ );
  controller_->publish_status();
  EXPECT_TRUE( captured.safety_bypass_active );
}

// ============================================================================
// Repeated Activation/Deactivation Cycle Tests
// ============================================================================

TEST_F( SafetyPositionControllerTest, RepeatedActivateDeactivateCycles )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );

  for ( int cycle = 0; cycle < 3; ++cycle ) {
    activateController();

    // Verify references are NaN after activation (reset)
    for ( size_t i = 0; i < controlled_joints_.size(); ++i ) {
      EXPECT_TRUE( std::isnan( hector_test::reference( *controller_, i ) ) )
          << "Cycle " << cycle << ": reference_interfaces_[" << i << "] not NaN after activate";
    }

    // Set valid references and verify operation
    hw_state_values_.fill( 0.0 );
    hector_test::reference( *controller_, 0 ) = 0.01;
    hector_test::reference( *controller_, 1 ) = 0.0;
    hector_test::reference( *controller_, 2 ) = 0.0;
    auto ret = callUpdate();
    EXPECT_EQ( ret, controller_interface::return_type::OK );
    EXPECT_GT( std::abs( hw_cmd_values_[0] ), 0.0 );

    deactivateController();

    // The subscription outlives the activation
    EXPECT_TRUE( controller_->joints_command_subscriber_ != nullptr );
  }
}

TEST_F( SafetyPositionControllerTest, ConfigurationIsLoggedOnConfigureOnly )
{
  // Activation runs on every mode switch, so repeating the configuration there is noise
  initController();
  hector_test::LogCapture log;
  configureController();
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_INFO, "SafetyPositionController config" ), 1u );
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_INFO, "Safety QP:" ), 1u );
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );

  log.clear();
  activateController();
  deactivateController();
  activateController();
  deactivateController();
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_INFO, "SafetyPositionController config" ), 0u )
      << log.text( RCUTILS_LOG_SEVERITY_INFO );
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_INFO, "Safety QP:" ), 0u );
}

TEST_F( SafetyPositionControllerTest, BusyStateHandleSkipsTheCycleWithoutFailing )
{
  // An async hardware component can hold a handle's lock while the controller reads it.
  // A missed try_lock is contention, not a fault: returning ERROR makes the controller
  // manager deactivate this controller and every controller in its chain.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  const double cmd_before = hw_cmd_values_[0];
  ASSERT_GT( cmd_before, 0.0 );

  {
    const auto state_index = static_cast<size_t>( controller_->joint_index_[0] );
    std::unique_lock<std::shared_mutex> busy( state_ifaces_[state_index]->get_mutex() );
    EXPECT_EQ( callUpdate(), controller_interface::return_type::OK )
        << "a busy state handle must not fail the update";
    EXPECT_DOUBLE_EQ( hw_cmd_values_[0], cmd_before ) << "the cycle is skipped, not guessed";
  }

  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_GT( hw_cmd_values_[0], cmd_before ) << "tracking resumes once the handle is free";
}

TEST_F( SafetyPositionControllerTest, NonFiniteJointStateHoldsPositionAndIsNeverCommanded )
{
  // A broken encoder must never become a command. The pipeline seeds its integration
  // state from the measured position and the tracking leash pulls the command toward it,
  // while only NaN was filtered on the way out - so an infinity reached the hardware.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  const double cmd_before = hw_cmd_values_[0];
  ASSERT_GT( cmd_before, 0.0 );

  for ( const double bad :
        { std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
          std::numeric_limits<double>::quiet_NaN() } ) {
    setStateValue( "joint1", bad );
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    ASSERT_TRUE( std::isfinite( hw_cmd_values_[0] ) )
        << "non-finite feedback must never be commanded";
    ASSERT_DOUBLE_EQ( hw_cmd_values_[0], cmd_before )
        << "the cycle is skipped: no motion without valid feedback";
  }

  setStateValue( "joint1", cmd_before );
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_GT( hw_cmd_values_[0], cmd_before ) << "tracking resumes once feedback is valid again";
}

TEST_F( SafetyPositionControllerTest, ProlongedBusyStateHandleParksOnRecovery )
{
  // A single missed try_lock is contention and skips the cycle; a handle that stays
  // busy past state_read_timeout is a fault. The pipeline must be invalidated so that
  // recovery rebases to the measured state and PARKS: resuming the pre-failure
  // reference from a stale velocity state could jump-start a long-stopped arm.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  StatusMsgType captured;
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) )
      .WillRepeatedly( [&captured]( const auto &msg ) { captured = msg; } );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  const double cmd_before = hw_cmd_values_[0];
  ASSERT_GT( cmd_before, 0.0 );

  {
    const auto state_index = static_cast<size_t>( controller_->joint_index_[0] );
    std::unique_lock<std::shared_mutex> busy( state_ifaces_[state_index]->get_mutex() );
    // default state_read_timeout is 0.1 s = 10 cycles at the 100 Hz test rate
    for ( int i = 0; i < 20; ++i ) {
      ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
      EXPECT_DOUBLE_EQ( hw_cmd_values_[0], cmd_before ) << "cycles are skipped while busy";
    }
  }

  // Recovery: the pre-failure reference (still 1.0) is abandoned, the limb holds
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  controller_->publish_events();
  EXPECT_TRUE( controller_->pipeline_->parked() )
      << "recovery after a prolonged state-read failure must park";
  EXPECT_TRUE( captured.parked )
      << "the recovery park is an event and must be published (event-only mode consumers)";
  for ( int i = 0; i < 20; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    EXPECT_NEAR( hw_cmd_values_[0], cmd_before, 1e-9 ) << "parked limb must hold, not resume";
  }

  // A NEW reference releases the park and is tracked again
  hector_test::reference( *controller_, 0 ) = 0.1;
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_FALSE( controller_->pipeline_->parked() );
  const double resume_start = hw_cmd_values_[0];
  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  EXPECT_GT( hw_cmd_values_[0], resume_start ) << "tracking must resume toward the new reference";
}

TEST_F( SafetyPositionControllerTest, StateReadWatchdogCountsMeasuredTime )
{
  // The watchdog limits how long the safety state may stay unobservable. Cycles in which
  // no time passed (a paused clock) must not count, and a late cycle counts in full.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;
  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }

  const auto update = [this]( const std::chrono::milliseconds period ) {
    return controller_->update_and_write_commands( rclcpp::Time( 0, 0, RCL_ROS_TIME ),
                                                   rclcpp::Duration( period ) );
  };
  const auto state_index = static_cast<size_t>( controller_->joint_index_[0] );
  std::unique_lock<std::shared_mutex> busy( state_ifaces_[state_index]->get_mutex() );
  for ( int i = 0; i < 50; ++i ) {
    ASSERT_EQ( update( std::chrono::milliseconds( 0 ) ), controller_interface::return_type::OK );
  }
  EXPECT_EQ( controller_->state_read_failure_time_, 0.0 );
  EXPECT_FALSE( controller_->park_on_recovery_pending_ );

  // default state_read_timeout is 0.1 s
  ASSERT_EQ( update( std::chrono::milliseconds( 60 ) ), controller_interface::return_type::OK );
  EXPECT_FALSE( controller_->park_on_recovery_pending_ );
  ASSERT_EQ( update( std::chrono::milliseconds( 60 ) ), controller_interface::return_type::OK );
  EXPECT_TRUE( controller_->park_on_recovery_pending_ );
}

TEST_F( SafetyPositionControllerTest, ProlongedNonFiniteJointStateParksOnRecovery )
{
  // The dead-encoder variant of the prolonged failure: non-finite reads accumulate into
  // the same escalation as busy handles.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  const double cmd_before = hw_cmd_values_[0];
  ASSERT_GT( cmd_before, 0.0 );

  setStateValue( "joint1", std::numeric_limits<double>::quiet_NaN() );
  for ( int i = 0; i < 20; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  }

  setStateValue( "joint1", cmd_before );
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_TRUE( controller_->pipeline_->parked() )
      << "recovery after prolonged non-finite feedback must park";
}

TEST_F( SafetyPositionControllerTest, ProlongedMeasurementDivergenceParksOnRecovery )
{
  // A joint that leaves on its own (backdriven, slipping, a re-homed encoder) is not
  // something the command may chase: the self-collision check runs at the commanded
  // configuration, so a command that keeps steering a robot which is somewhere else is
  // validating a fiction. A lasting divergence must rebase onto the measured state and
  // park, exactly as an unreadable joint state does.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  const double cmd_before = hw_cmd_values_[0];
  ASSERT_GT( cmd_before, 0.0 );

  // Being blocked is not divergence: the command leads by at most the leash and the
  // joint keeps being pushed, which is what a loaded flipper needs.
  for ( int i = 0; i < 20; ++i ) {
    setStateValue( "joint1", 0.0 ); // hardware refuses to follow
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    ASSERT_FALSE( controller_->pipeline_->parked() ) << "a blocked joint must keep pushing";
  }

  // The joint being dragged well past the leash is. Default tracking_leash is 0.5, so
  // 1.5 rad away is past the bound the leash can explain.
  for ( int i = 0; i < 20; ++i ) {
    setStateValue( "joint1", -1.5 );
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  }
  setStateValue( "joint1", -1.5 );
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_TRUE( controller_->pipeline_->parked() )
      << "a lasting divergence must rebase and park, not keep steering a stale model";

  // Parked at the measured state, and the pre-divergence reference stays abandoned.
  for ( int i = 0; i < 10; ++i ) {
    setStateValue( "joint1", -1.5 );
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    EXPECT_NEAR( hw_cmd_values_[0], -1.5, 1e-6 ) << "held at where the joint actually is";
  }
}

TEST_F( SafetyPositionControllerTest, BusyCommandHandleDoesNotFailTheCycle )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  std::unique_lock<std::shared_mutex> busy( cmd_ifaces_[0]->get_mutex() );
  EXPECT_EQ( callUpdate(), controller_interface::return_type::OK )
      << "a busy command handle must not fail the update";
}

TEST_F( SafetyPositionControllerTest, SemanticDescriptionComesFromTheParameterOverride )
{
  const std::string srdf = "<robot name=\"test_robot\"/>";
  initController( {}, false, false, "test_robot.urdf",
                  { rclcpp::Parameter( "robot_description_semantic", srdf ) } );
  EXPECT_TRUE( controller_->srdf_received_ ) << "the controller manager passes the SRDF as an "
                                                "override, which only a declared parameter sees";
  EXPECT_EQ( controller_->srdf_, srdf );
}

TEST_F( SafetyPositionControllerTest, BusyReferenceHandleDoesNotFailTheCycle )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 1.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  followCommands();
  const double before = hw_cmd_values_[0];

  {
    std::unique_lock<std::shared_mutex> busy(
        controller_->ordered_exported_reference_interfaces_[0]->get_mutex() );
    EXPECT_EQ( callUpdate(), controller_interface::return_type::OK )
        << "a busy reference handle must not fail the update";
  }
  EXPECT_GT( hw_cmd_values_[0], before ) << "the joint keeps moving to last cycle's target";
}

// ============================================================================
// Chained Mode Tests
// ============================================================================

TEST_F( SafetyPositionControllerTest, SwitchingChainedModeInvalidatesReferences )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  for ( const bool chained : { true, false } ) {
    hector_test::reference( *controller_, 0 ) = 1.0;
    hector_test::reference( *controller_, 1 ) = 2.0;
    hector_test::reference( *controller_, 2 ) = 3.0;

    controller_->on_set_chained_mode( chained );

    for ( size_t i = 0; i < controlled_joints_.size(); ++i ) {
      EXPECT_TRUE( std::isnan( hector_test::reference( *controller_, i ) ) )
          << "reference_interfaces_[" << i << "] must be NaN after switching to "
          << ( chained ? "chained" : "unchained" ) << " mode";
    }
  }
}

TEST_F( SafetyPositionControllerTest, AZeroUpdateRateRefusesConfiguration )
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "test_safety_position";
  params.robot_description = hector_test::loadUrdfFile( "test_robot.urdf" );
  params.update_rate = 0;
  params.controller_manager_update_rate = 0;
  rclcpp::NodeOptions opts;
  opts.parameter_overrides( { rclcpp::Parameter( "joints", controlled_joints_ ),
                              rclcpp::Parameter( "check_self_collisions", false ) } );
  params.node_options = opts;
  ASSERT_EQ( controller_->init( params ), controller_interface::return_type::OK );
  ASSERT_EQ( controller_->get_update_rate(), 0u );
  controller_->srdf_received_ = true;
  EXPECT_EQ( controller_->on_configure( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::ERROR );
}

// The controller manager owns the e-stop and stops this controller on it
TEST_F( SafetyPositionControllerTest, SubscribesToNoEstop )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  const auto node_name = std::string( controller_->get_node()->get_fully_qualified_name() );
  EXPECT_FALSE( controller_->get_node()->has_parameter( "e_stop_topic" ) );
  EXPECT_FALSE( rtest::findSubscription<std_msgs::msg::Bool>( controller_->get_node(),
                                                              node_name + "/safety_estop" ) );
}

TEST_F( SafetyPositionControllerTest, InputSubscriptionsSurviveReactivation )
{
  // Both reference inputs live for the whole controller lifetime. Re-creating them per
  // activation left "~/commands" without a subscription after the first deactivation.
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  deactivateController();
  activateController();

  const auto node_name = std::string( controller_->get_node()->get_fully_qualified_name() );
  EXPECT_TRUE( rtest::findSubscription<safety_position_controller::CmdType>(
      controller_->get_node(), node_name + "/commands" ) );

  hw_state_values_.fill( 0.0 );
  sendCommand( { 0.5, 0.0, 0.0 } );
  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
    followCommands();
  }
  EXPECT_GT( hw_cmd_values_[0], 0.0 ) << "the command topic must still reach the hardware";
}

// ============================================================================
// Collision Tests
// ============================================================================

class SafetyPositionControllerCollisionTest
    : public hector_test::SafetyControllerTestBase<SafetyPositionControllerCollisionTest>
{
public:
  using ControllerType = SPC;
  using StatusMsgType = SafetyPositionControllerStatus;

  std::vector<std::string> controlled_joints_{ "joint1", "joint2", "joint3" };

  std::shared_ptr<ControllerType> controller_;
  std::shared_ptr<rtest::PublisherMock<StatusMsgType>> status_pub_mock_;

  void resetControllerSpecificMocks() { }
  void findControllerSpecificMocks( const std::string & /*node_name*/ ) { }

  void SetUp() override { controller_ = std::make_shared<ControllerType>(); }

  void initWithCollisions( const std::vector<std::string> &joints = {},
                           const std::string &urdf_file = "test_robot_collision.urdf",
                           const std::vector<rclcpp::Parameter> &extra_overrides = {} )
  {
    auto cj = joints.empty() ? controlled_joints_ : joints;
    const auto urdf = hector_test::loadUrdfFile( urdf_file );

    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "test_safety_position_cc";
    params.robot_description = urdf;
    params.update_rate = kUpdateRate;
    params.controller_manager_update_rate = kUpdateRate;
    params.node_namespace = "";

    std::vector<rclcpp::Parameter> overrides = {
        rclcpp::Parameter( "joints", cj ),
        rclcpp::Parameter( "check_self_collisions", true ),
        rclcpp::Parameter( "collision_safety_zone", 0.05 ),
        rclcpp::Parameter( "set_current_limits", false ),
        rclcpp::Parameter( "safety_bypass_timeout", 60.0 ),
        rclcpp::Parameter( "safety_bypass_joint_limit_tolerance", 0.03 ),
        rclcpp::Parameter( "publish_debug_joint_states", false ),
        rclcpp::Parameter( "collision_padding", 0.0 ),
        rclcpp::Parameter( "collision_cache_epsilon", 0.0 ), // disable cache for tests
        rclcpp::Parameter( "debug_visualize_collisions", false ),
    };
    // Apply extra overrides (replaces matching parameters by name)
    for ( const auto &extra : extra_overrides ) {
      bool found = false;
      for ( auto &base : overrides ) {
        if ( base.get_name() == extra.get_name() ) {
          base = extra;
          found = true;
          break;
        }
      }
      if ( !found ) {
        overrides.push_back( extra );
      }
    }

    rclcpp::NodeOptions opts;
    opts.parameter_overrides( overrides );
    params.node_options = opts;

    auto result = controller_->init( params );
    ASSERT_EQ( result, controller_interface::return_type::OK );
  }

  void configureWithSrdf()
  {
    // Provide empty SRDF (no disabled collision pairs)
    controller_->srdf_received_ = true;
    controller_->srdf_ = "";

    rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                          "unconfigured" );
    auto cb = controller_->on_configure( unconfigured );
    ASSERT_EQ( cb, controller_interface::CallbackReturn::SUCCESS );
    // The controller manager exports the references after configure
    ASSERT_EQ( controller_->export_reference_interfaces().size(), controller_->params_.joints.size() );
  }

  void setupHardwareInterfaces( const std::vector<std::string> &joints = {} )
  {
    auto cj = joints.empty() ? controlled_joints_ : joints;

    hw_state_values_.assign( controller_->all_joint_names_.size(), 0.0 );
    hw_cmd_values_.assign( cj.size(), 0.0 );

    cmd_ifaces_.clear();
    state_ifaces_.clear();

    for ( size_t i = 0; i < cj.size(); ++i ) {
      cmd_ifaces_.push_back( hw_cmd_values_.make_command( i, cj[i], "position" ) );
    }
    for ( size_t i = 0; i < controller_->all_joint_names_.size(); ++i ) {
      state_ifaces_.push_back(
          hw_state_values_.make_state( i, controller_->all_joint_names_[i], "position" ) );
    }

    controller_->command_interfaces_.clear();
    controller_->state_interfaces_.clear();

    for ( auto &ci : cmd_ifaces_ ) {
      controller_->command_interfaces_.emplace_back( ci, []() { } );
    }
    for ( auto &si : state_ifaces_ ) { controller_->state_interfaces_.emplace_back( si ); }
  }

  // Set state value for a specific joint by name
  void setStateValue( const std::string &joint, double value )
  {
    for ( size_t i = 0; i < controller_->all_joint_names_.size(); ++i ) {
      if ( controller_->all_joint_names_[i] == joint ) {
        hw_state_values_[i] = value;
        return;
      }
    }
    FAIL() << "Joint '" << joint << "' not found";
  }
};

TEST_F( SafetyPositionControllerCollisionTest, CollisionCheckerInitializedCorrectly )
{
  initWithCollisions();
  EXPECT_TRUE( controller_->collision_checker_ != nullptr );
}

TEST_F( SafetyPositionControllerCollisionTest, LinkPairPaddingsAreCheckedOnActivation )
{
  initWithCollisions(
      {}, "test_robot_collision.urdf",
      { rclcpp::Parameter( "collision_padding", 0.02 ),
        rclcpp::Parameter( "padded_link_pairs", std::vector<std::string>{ "pair" } ),
        rclcpp::Parameter( "link_pair_paddings.pair.links",
                           std::vector<std::string>{ "link1", "link3" } ),
        rclcpp::Parameter( "link_pair_paddings.pair.padding", 0.005 ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  ASSERT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::SUCCESS );

  const auto &checker = *controller_->collision_checker_;
  bool found = false;
  for ( std::size_t k = 0; k < checker.getNumCollisionPairs(); ++k ) {
    const auto [a, b] = checker.getPairNames( k );
    const bool padded =
        std::minmax( a, b ) == std::minmax( std::string( "link1_0" ), std::string( "link3_0" ) );
    found |= padded;
    EXPECT_DOUBLE_EQ( checker.pairPadding( k ), padded ? 0.005 : 0.02 ) << a << " <-> " << b;
  }
  EXPECT_TRUE( found );

  auto &pair = controller_->params_.link_pair_paddings.padded_link_pairs_map.at( "pair" );
  pair.links = { "link1" };
  EXPECT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::ERROR )
      << "a pair needs two links";
  pair.links = { "link1", "no_such_link" };
  EXPECT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::ERROR )
      << "a pair that matches no checked collision pair is a typo";
  pair.links = { "link1", "link3" };
  pair.padding = 0.03;
  EXPECT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::ERROR )
      << "a pair padding above collision_padding";
  pair.padding = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ( controller_->on_activate( rclcpp_lifecycle::State() ),
             controller_interface::CallbackReturn::ERROR )
      << "not a number";
}

TEST_F( SafetyPositionControllerCollisionTest, NoCollisionAllowsMovement )
{
  initWithCollisions();
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // Start at [0,0,0] (straight chain, no collision)
  hw_state_values_.fill( 0.0 );

  // Command a small safe movement
  double small_step = 0.01;
  hector_test::reference( *controller_, 0 ) = small_step;
  hector_test::reference( *controller_, 1 ) = small_step;
  hector_test::reference( *controller_, 2 ) = small_step;

  auto ret = callUpdate();
  EXPECT_EQ( ret, controller_interface::return_type::OK );

  // Commands should be applied (possibly limited by block_if_too_far but non-zero)
  EXPECT_GT( std::abs( hw_cmd_values_[0] ), 0.0 );
}

TEST_F( SafetyPositionControllerCollisionTest, CollisionBlocksMovement )
{
  initWithCollisions();
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // Start at a colliding configuration: joint2=pi, joint3=-pi folds link3 back onto link1
  setStateValue( "joint1", 0.0 );
  setStateValue( "joint2", M_PI );
  setStateValue( "joint3", -M_PI );

  // Command to the same colliding position
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = M_PI;
  hector_test::reference( *controller_, 2 ) = -M_PI;

  auto ret = callUpdate();
  EXPECT_EQ( ret, controller_interface::return_type::OK );

  // When collision detected, controller holds CURRENT positions, not commanded.
  // The commands should be the current positions (collision hold).
  EXPECT_DOUBLE_EQ( hw_cmd_values_[0], 0.0 );
  EXPECT_DOUBLE_EQ( hw_cmd_values_[1], M_PI );
  EXPECT_DOUBLE_EQ( hw_cmd_values_[2], -M_PI );
}

TEST_F( SafetyPositionControllerCollisionTest, CollisionBypassSkipsCheck )
{
  initWithCollisions();
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // Enable safety bypass -> collision check skipped
  armBypassOn( *controller_ );

  // Start at safe position
  hw_state_values_.fill( 0.0 );

  // Command a small movement
  double small_step = 0.01;
  hector_test::reference( *controller_, 0 ) = small_step;
  hector_test::reference( *controller_, 1 ) = small_step;
  hector_test::reference( *controller_, 2 ) = small_step;

  auto ret = callUpdate();
  EXPECT_EQ( ret, controller_interface::return_type::OK );

  // With bypass, commands should pass through (not blocked)
  EXPECT_GT( std::abs( hw_cmd_values_[0] ), 0.0 );
}

// ============================================================================
// Continuous Joint Collision Tests (exercises cos/sin encoding in collision_checker)
// ============================================================================

TEST_F( SafetyPositionControllerCollisionTest, ContinuousJointNoCollisionAtZero )
{
  // Use all 4 joints including the continuous joint4
  std::vector<std::string> joints = { "joint1", "joint2", "joint3", "joint4" };
  initWithCollisions( joints );
  configureWithSrdf();
  setupHardwareInterfaces( joints );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // All joints at 0 (straight chain, no collision)
  hw_state_values_.fill( 0.0 );

  // Command small movement on joint4 (continuous)
  double small_step = 0.01;
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;
  hector_test::reference( *controller_, 3 ) = small_step;

  auto ret = callUpdate();
  EXPECT_EQ( ret, controller_interface::return_type::OK );

  // Commands should pass through (no collision at zero config)
  EXPECT_GT( std::abs( hw_cmd_values_[3] ), 0.0 );
}

TEST_F( SafetyPositionControllerCollisionTest, ContinuousJointAtLargeAngle )
{
  // Continuous joint at 2*pi (equivalent to 0 in cos/sin encoding)
  std::vector<std::string> joints = { "joint1", "joint2", "joint3", "joint4" };
  initWithCollisions( joints );
  configureWithSrdf();
  setupHardwareInterfaces( joints );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // Straight chain, joint4 at 2*pi (should be equivalent to 0 for collision)
  hw_state_values_.fill( 0.0 );
  setStateValue( "joint4", 2.0 * M_PI );

  // Command near current position (small perturbation)
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;
  hector_test::reference( *controller_, 3 ) = 2.0 * M_PI + 0.01;

  auto ret = callUpdate();
  EXPECT_EQ( ret, controller_interface::return_type::OK );

  // Should not falsely detect collision at wrapped angle
  // Commands should be non-trivially different from zero (movement allowed)
  EXPECT_GT( std::abs( hw_cmd_values_[3] ), 0.0 );
}

TEST_F( SafetyPositionControllerCollisionTest, ContinuousJointCollisionDetected )
{
  // Folded-back chain should cause collision for ALL joints including joint4
  std::vector<std::string> joints = { "joint1", "joint2", "joint3", "joint4" };
  initWithCollisions( joints );
  configureWithSrdf();
  setupHardwareInterfaces( joints );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // Folded-back configuration: link1 and link4 spheres collide
  // joint2=pi, joint3=-pi folds the chain back
  setStateValue( "joint1", 0.0 );
  setStateValue( "joint2", M_PI );
  setStateValue( "joint3", -M_PI );
  setStateValue( "joint4", 0.0 );

  // Command to the same colliding position
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = M_PI;
  hector_test::reference( *controller_, 2 ) = -M_PI;
  hector_test::reference( *controller_, 3 ) = 0.0;

  auto ret = callUpdate();
  EXPECT_EQ( ret, controller_interface::return_type::OK );

  // Collision detected -> controller holds current positions
  EXPECT_DOUBLE_EQ( hw_cmd_values_[0], 0.0 );
  EXPECT_DOUBLE_EQ( hw_cmd_values_[1], M_PI );
  EXPECT_DOUBLE_EQ( hw_cmd_values_[2], -M_PI );
  EXPECT_DOUBLE_EQ( hw_cmd_values_[3], 0.0 );
}

// ============================================================================
// Velocity Limiting & Distance-Based Scaling Tests (collision fixture)
// ============================================================================

// ============================================================================
// Directional Collision Scaling Tests
// ============================================================================

// ============================================================================
// Current Limits Tests
// ============================================================================

// A cap beside position, so the claim never asks the hardware for a torque goal
TEST_F( SafetyPositionControllerTest, CurrentLimitsClaimMaxCurrent )
{
  initController( {}, /*check_self_collisions=*/false, /*set_current_limits=*/true );
  configureController();
  const auto names = controller_->command_interface_configuration().names;
  for ( const auto &joint : controlled_joints_ ) {
    EXPECT_NE( std::find( names.begin(), names.end(), joint + "/max_current" ), names.end() )
        << joint;
    EXPECT_EQ( std::find( names.begin(), names.end(), joint + "/current" ), names.end() ) << joint;
  }
}

TEST_F( SafetyPositionControllerTest, CurrentLimitsWriteStiffByDefault )
{
  initController( {}, /*check_self_collisions=*/false, /*set_current_limits=*/true );
  configureController();

  // Setup hardware interfaces with current command interfaces
  auto cj = controlled_joints_;
  hw_state_values_.assign( controller_->all_joint_names_.size(), 0.0 );
  hw_cmd_values_.assign( cj.size() * 2, 0.0 ); // position + current

  cmd_ifaces_.clear();
  state_ifaces_.clear();

  for ( size_t i = 0; i < cj.size(); ++i ) {
    cmd_ifaces_.push_back( hw_cmd_values_.make_command( i, cj[i], "position" ) );
  }
  for ( size_t i = 0; i < cj.size(); ++i ) {
    cmd_ifaces_.push_back( hw_cmd_values_.make_command( cj.size() + i, cj[i], "max_current" ) );
  }
  for ( size_t i = 0; i < controller_->all_joint_names_.size(); ++i ) {
    state_ifaces_.push_back(
        hw_state_values_.make_state( i, controller_->all_joint_names_[i], "position" ) );
  }

  controller_->command_interfaces_.clear();
  controller_->state_interfaces_.clear();
  for ( auto &ci : cmd_ifaces_ ) {
    controller_->command_interfaces_.emplace_back( ci, []() { } );
  }
  for ( auto &si : state_ifaces_ ) { controller_->state_interfaces_.emplace_back( si ); }

  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  callUpdate();

  // Default mode is stiff -> current limits should be stiff_limit (5.0)
  for ( size_t i = 0; i < cj.size(); ++i ) {
    EXPECT_DOUBLE_EQ( hw_cmd_values_[cj.size() + i], 5.0 )
        << "Joint " << cj[i] << " should have stiff current limit";
  }
}

TEST_F( SafetyPositionControllerTest, CurrentLimitsWriteCompliantWhenEnabled )
{
  initController( {}, /*check_self_collisions=*/false, /*set_current_limits=*/true );
  configureController();

  auto cj = controlled_joints_;
  hw_state_values_.assign( controller_->all_joint_names_.size(), 0.0 );
  hw_cmd_values_.assign( cj.size() * 2, 0.0 );

  cmd_ifaces_.clear();
  state_ifaces_.clear();

  for ( size_t i = 0; i < cj.size(); ++i ) {
    cmd_ifaces_.push_back( hw_cmd_values_.make_command( i, cj[i], "position" ) );
  }
  for ( size_t i = 0; i < cj.size(); ++i ) {
    cmd_ifaces_.push_back( hw_cmd_values_.make_command( cj.size() + i, cj[i], "max_current" ) );
  }
  for ( size_t i = 0; i < controller_->all_joint_names_.size(); ++i ) {
    state_ifaces_.push_back(
        hw_state_values_.make_state( i, controller_->all_joint_names_[i], "position" ) );
  }

  controller_->command_interfaces_.clear();
  controller_->state_interfaces_.clear();
  for ( auto &ci : cmd_ifaces_ ) {
    controller_->command_interfaces_.emplace_back( ci, []() { } );
  }
  for ( auto &si : state_ifaces_ ) { controller_->state_interfaces_.emplace_back( si ); }

  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // Enable compliant mode
  controller_->in_compliant_mode_.store( true );

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  callUpdate();

  // Compliant mode -> current limits should be compliant_limit (3.0)
  for ( size_t i = 0; i < cj.size(); ++i ) {
    EXPECT_DOUBLE_EQ( hw_cmd_values_[cj.size() + i], 3.0 )
        << "Joint " << cj[i] << " should have compliant current limit";
  }
}

// ============================================================================
// Safety Bypass Joint Limit Tolerance Tests
// ============================================================================

TEST_F( SafetyPositionControllerTest, SafetyBypassRelaxesJointLimits )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // Start close to the limit so per-cycle velocity stepping (active also during bypass)
  // does not dominate the test: joint2 max step = 2.0/100 * 1.5 = 0.03.
  hw_state_values_.fill( 0.0 );
  setStateValue( "joint2", 1.5 );

  // joint2 upper limit is 1.5, range = 3.0, tolerance = 3% -> 0.09 extra
  // Without bypass: command beyond 1.5 should clamp to 1.5
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = 1.55;
  hector_test::reference( *controller_, 2 ) = 0.0;

  callUpdate();
  EXPECT_LE( hw_cmd_values_[1], 1.5 ) << "Without bypass, should clamp to upper limit";

  // Enable bypass
  armBypassOn( *controller_ );

  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = 1.55;
  hector_test::reference( *controller_, 2 ) = 0.0;

  callUpdate();

  // With bypass (tolerance = 3% of range 3.0 = 0.09), upper limit becomes 1.59.
  // Bypass keeps velocity/acceleration limits active, so 1.55 is approached smoothly
  // over multiple cycles rather than jumped to.
  for ( int i = 0; i < 100 && hw_cmd_values_[1] <= 1.5; ++i ) {
    setStateValue( "joint2", hw_cmd_values_[1] );
    callUpdate();
  }
  EXPECT_GT( hw_cmd_values_[1], 1.5 )
      << "With bypass, commands slightly beyond normal limits should be allowed";
  for ( int i = 0; i < 100; ++i ) {
    setStateValue( "joint2", hw_cmd_values_[1] );
    callUpdate();
  }
  EXPECT_NEAR( hw_cmd_values_[1], 1.55, 1e-4 );
}

// ============================================================================
// on_activate Validation Tests
// ============================================================================

TEST_F( SafetyPositionControllerCollisionTest, ActivateFailsWhenSafetyZoneLessThanPadding )
{
  // collision_safety_zone (0.01) <= collision_padding (0.05) -> should fail
  initWithCollisions( {}, "test_robot_collision.urdf",
                      { rclcpp::Parameter( "collision_safety_zone", 0.01 ),
                        rclcpp::Parameter( "collision_padding", 0.05 ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );

  // on_activate should fail validation
  rclcpp_lifecycle::State inactive( lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
                                    "inactive" );
  auto cb = controller_->on_activate( inactive );
  EXPECT_EQ( cb, controller_interface::CallbackReturn::ERROR );
}

TEST_F( SafetyPositionControllerCollisionTest, ActivateFailsWhenSafetyZoneEqualsPadding )
{
  initWithCollisions( {}, "test_robot_collision.urdf",
                      { rclcpp::Parameter( "collision_safety_zone", 0.05 ),
                        rclcpp::Parameter( "collision_padding", 0.05 ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );

  rclcpp_lifecycle::State inactive( lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
                                    "inactive" );
  auto cb = controller_->on_activate( inactive );
  EXPECT_EQ( cb, controller_interface::CallbackReturn::ERROR );
}

TEST_F( SafetyPositionControllerCollisionTest, NarrowSafetyZoneStillActivates )
{
  // The tunneling check compares a joint step [rad] against the zone width [m], which
  // only lines up at a ~1 m lever arm — a conservative heuristic that must warn, not
  // block activation (every deployed Athena config trips it).
  initWithCollisions( {}, "test_robot_collision.urdf",
                      { rclcpp::Parameter( "collision_safety_zone", 0.015 ),
                        rclcpp::Parameter( "collision_padding", 0.0 ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );

  rclcpp_lifecycle::State inactive( lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
                                    "inactive" );
  auto cb = controller_->on_activate( inactive );
  EXPECT_EQ( cb, controller_interface::CallbackReturn::SUCCESS );
}

// ============================================================================
// Safety Bypass Skips Collision And Allows Relaxed Limits
// ============================================================================

TEST_F( SafetyPositionControllerCollisionTest, BypassSkipsCollisionButAllowsRelaxedLimits )
{
  initWithCollisions();
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  armBypassOn( *controller_ );

  // Start at a colliding configuration
  setStateValue( "joint1", 0.0 );
  setStateValue( "joint2", M_PI );
  setStateValue( "joint3", -M_PI );

  // Command to the colliding position
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = M_PI;
  hector_test::reference( *controller_, 2 ) = -M_PI;

  auto ret = callUpdate();
  EXPECT_EQ( ret, controller_interface::return_type::OK );

  // With bypass, commands should pass through (no collision blocking, no velocity limiting)
  EXPECT_NEAR( hw_cmd_values_[1], M_PI, 1e-6 )
      << "Bypass should allow commands even in colliding configuration";
}

// ============================================================================
// Collision Checker Inf Input Test
// ============================================================================

TEST_F( SafetyPositionControllerCollisionTest, InfInputDetectedAsCollision )
{
  initWithCollisions();
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );

  // Command with infinity — should be treated as collision (safe default)
  hector_test::reference( *controller_, 0 ) = std::numeric_limits<double>::infinity();
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  // First need to call update so collision checker sees the inf
  // The inf is clamped to the position limits (joint1 has limits [-pi, pi])
  // But the collision checker receives cc_positions which includes the clamped value
  // So this tests the controller's overall handling — commands should still be safe
  auto ret = callUpdate();
  EXPECT_EQ( ret, controller_interface::return_type::OK );
}

// ============================================================================
// Collision test: distance-based scaling status fields
// ============================================================================

// ============================================================================
// Safety QP behavior
// ============================================================================

namespace
{
// kUpdateRate = 100 → dt = 0.01. Defaults: acceleration limit 8 rad/s²,
// deceleration_scale 3 → decel 24 rad/s². URDF velocity limits: joint1=1.0,
// joint2=2.0, joint3=1.5.
constexpr double kDt = 0.01;
constexpr double kAccPerCycle = 8.0 * kDt;       // max speed-up per cycle
constexpr double kDecPerCycle = 3.0 * 8.0 * kDt; // max brake per cycle
} // namespace

TEST_F( SafetyPositionControllerCollisionTest, TransientUncontrolledJointGlitchDoesNotLatchCollision )
{
  // A one-cycle NaN on an UNCONTROLLED joint (joint4 has a state interface but is not
  // commanded) must not freeze the arm. With the movement cache enabled, a latched
  // "assume collision" result served for the unchanged configuration would zero the
  // tracking demand forever: the arm never moves, so the cache would never invalidate.
  initWithCollisions( {}, "test_robot_collision.urdf",
                      { rclcpp::Parameter( "collision_cache_epsilon", 1e-6 ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );

  // Settle at a collision-free target so the configuration is stationary.
  hector_test::reference( *controller_, 0 ) = 0.5;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;
  for ( int cycle = 0; cycle < 300; ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    setStateValue( "joint1", hw_cmd_values_[0] );
  }
  ASSERT_NEAR( hw_cmd_values_[0], 0.5, 1e-4 );

  // One glitched cycle: the collision state is unobservable -> brake, latch nothing.
  setStateValue( "joint4", std::numeric_limits<double>::quiet_NaN() );
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_EQ( controller_->collision_observer_->lastMinDistance(), std::numeric_limits<double>::max() )
      << "an unobservable cycle must not report the pre-glitch distance as current";
  setStateValue( "joint4", 0.0 );

  // A new reference after the recovery must be tracked again.
  hector_test::reference( *controller_, 0 ) = 0.2;
  for ( int cycle = 0; cycle < 300; ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    setStateValue( "joint1", hw_cmd_values_[0] );
  }
  EXPECT_NEAR( hw_cmd_values_[0], 0.2, 1e-3 );
}

TEST_F( SafetyPositionControllerCollisionTest, ProlongedUncontrolledJointOutageParksOnRecovery )
{
  // joint4 is observed for collision checking but not controlled, so it never reaches
  // read_current_positions(). A dead encoder there makes the collision state
  // unobservable: the arm brakes, and on recovery it must park rather than jump-start
  // toward the still-live reference — the same contract as a controlled-joint outage.
  initWithCollisions();
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  int publishes = 0;
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).WillRepeatedly( [&publishes]( auto & ) {
    ++publishes;
  } );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 0.5;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  for ( int i = 0; i < 5; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    setStateValue( "joint1", hw_cmd_values_[0] );
  }
  ASSERT_GT( hw_cmd_values_[0], 0.0 );

  // default state_read_timeout is 0.1 s = 10 cycles at the 100 Hz test rate
  setStateValue( "joint4", std::numeric_limits<double>::quiet_NaN() );
  publishes = 0;
  for ( int i = 0; i < 15; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    controller_->publish_events();
    setStateValue( "joint1", hw_cmd_values_[0] );
  }
  EXPECT_LE( publishes, 2 ) << "the fault is an event, not a per-cycle publish";

  // A loaded limb sags away from its command while the fault lasts. Rebasing onto the
  // measurement every cycle would turn the hold into "follow the sag".
  const double held_during_outage = hw_cmd_values_[0];
  for ( int i = 0; i < 20; ++i ) {
    setStateValue( "joint1", hw_cmd_values_[0] - 0.05 ); // simulated sag under gravity
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    ASSERT_NEAR( hw_cmd_values_[0], held_during_outage, 1e-9 )
        << "the command must hold, not follow the measurement (cycle " << i << ")";
  }
  setStateValue( "joint1", held_during_outage );
  setStateValue( "joint4", 0.0 );

  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  controller_->publish_events();
  EXPECT_TRUE( controller_->pipeline_->parked() )
      << "an uncontrolled-joint outage must park on recovery like a controlled one";
  EXPECT_NEAR( hw_cmd_values_[0], held_during_outage, 1e-9 )
      << "the hold must not have drifted toward the (sagging) measurement";

  publishes = 0;
  for ( int i = 0; i < 20; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    controller_->publish_events();
  }
  EXPECT_EQ( publishes, 0 ) << "the recovery park publishes once, not every cycle";
}

TEST_F( SafetyPositionControllerCollisionTest, QpModeRampsAndReachesTarget )
{
  // End-to-end regression for the jump bug: a far target is approached with bounded
  // velocity AND bounded acceleration, and is still reached (later).
  initWithCollisions();
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );

  // joint1 rotates the whole chain about z → no collision along the way
  hector_test::reference( *controller_, 0 ) = 0.5;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  double prev_cmd = 0.0, prev_v = 0.0, max_dv = 0.0, max_v = 0.0;
  int reached_at = -1;
  for ( int cycle = 0; cycle < 300; ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    const double cmd = hw_cmd_values_[0];
    const double v = ( cmd - prev_cmd ) / kDt;
    max_dv = std::max( max_dv, std::abs( v - prev_v ) );
    max_v = std::max( max_v, std::abs( v ) );
    prev_cmd = cmd;
    prev_v = v;
    // hardware follows the command
    setStateValue( "joint1", cmd );
    if ( reached_at < 0 && std::abs( cmd - 0.5 ) < 1e-4 ) {
      reached_at = cycle;
    }
  }

  EXPECT_GE( reached_at, 50 ) << "cannot be faster than the velocity limit";
  EXPECT_GT( reached_at, 0 ) << "target never reached";
  EXPECT_LE( max_v, 1.0 + 1e-6 ) << "velocity limit violated";
  EXPECT_LE( max_dv, kDecPerCycle + 1e-6 ) << "acceleration limit violated";
}

TEST_F( SafetyPositionControllerCollisionTest, QpModeStopsAtCollisionAndReportsStall )
{
  // Command straight into a self-collision: the damper must stop the motion at the
  // boundary (no penetration of the commanded configuration) and report 'stalled'.
  initWithCollisions();
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );

  // joint2 = pi folds link4 into link1 → collision on the way
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = M_PI;
  hector_test::reference( *controller_, 2 ) = 0.0;

  for ( int cycle = 0; cycle < 500; ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    for ( size_t j = 0; j < 3; ++j ) { setStateValue( controlled_joints_[j], hw_cmd_values_[j] ); }
    // The commanded configuration must never penetrate (padding = 0 in this fixture;
    // small negative tolerance for the linearization sag on curved geometry)
    ASSERT_GT( controller_->collision_observer_->lastMinDistance(), -5e-3 )
        << "commanded configuration in collision at cycle " << cycle;
  }

  EXPECT_TRUE( controller_->pipeline_->stalled() ) << "head-on block must be reported as stalled";
  EXPECT_LT( hw_cmd_values_[1], M_PI - 0.1 ) << "should have stopped before the fold";
  EXPECT_GT( hw_cmd_values_[1], 0.1 ) << "should have moved toward the target first";

  // ---- Bypass: the fold must proceed, but still velocity/acceleration limited ----
  armBypassOn( *controller_ );

  const double stalled_cmd = hw_cmd_values_[1];
  double prev_cmd = stalled_cmd, prev_v = 0.0, max_dv = 0.0, max_v = 0.0;
  for ( int cycle = 0; cycle < 500; ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    const double cmd = hw_cmd_values_[1];
    const double v = ( cmd - prev_cmd ) / kDt;
    max_dv = std::max( max_dv, std::abs( v - prev_v ) );
    max_v = std::max( max_v, std::abs( v ) );
    prev_cmd = cmd;
    prev_v = v;
    for ( size_t j = 0; j < 3; ++j ) { setStateValue( controlled_joints_[j], hw_cmd_values_[j] ); }
  }

  EXPECT_GT( hw_cmd_values_[1], stalled_cmd + 0.5 ) << "bypass should allow the fold to proceed";
  EXPECT_LE( max_v, 2.0 + 1e-6 ) << "velocity limit must hold during bypass (joint2 limit 2.0)";
  EXPECT_LE( max_dv, kDecPerCycle + 1e-6 )
      << "acceleration limit must hold during bypass (the original jump bug)";
}

TEST_F( SafetyPositionControllerCollisionTest, QpModeParksAfterStallAndResumesOnNewReference )
{
  // A limb stalled past stall_park_timeout must abandon the stale reference and hold
  // position (no delayed motion when the blockage clears), resuming only on a NEW
  // command (reference change).
  initWithCollisions( {}, "test_robot_collision.urdf",
                      { rclcpp::Parameter( "stall_park_timeout", 2.0 ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );

  // joint2 = pi folds into a self-collision → the QP stalls at the boundary
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = M_PI;
  hector_test::reference( *controller_, 2 ) = 0.0;

  for ( int cycle = 0; cycle < 600 && !controller_->pipeline_->parked(); ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    for ( size_t j = 0; j < 3; ++j ) { setStateValue( controlled_joints_[j], hw_cmd_values_[j] ); }
  }
  ASSERT_TRUE( controller_->pipeline_->parked() ) << "did not park within 600 cycles";
  EXPECT_TRUE( controller_->pipeline_->stalled() );

  // While parked: tracking demand is zeroed even though the reference is still far away
  // — the guarantee that clearing the blockage cannot cause delayed motion.
  const double parked_cmd = hw_cmd_values_[1];
  for ( int cycle = 0; cycle < 100; ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    for ( size_t j = 0; j < 3; ++j ) { setStateValue( controlled_joints_[j], hw_cmd_values_[j] ); }
    EXPECT_LT( controller_->pipeline_->qpInput().v_des.cwiseAbs().maxCoeff(), 1e-9 );
  }
  EXPECT_TRUE( controller_->pipeline_->parked() );
  EXPECT_NEAR( hw_cmd_values_[1], parked_cmd, 1e-6 ) << "parked limb must not creep";

  // A NEW reference (retract away from the collision) releases the park and is tracked
  hector_test::reference( *controller_, 1 ) = 0.3;
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_FALSE( controller_->pipeline_->parked() );

  for ( int cycle = 0; cycle < 500; ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    for ( size_t j = 0; j < 3; ++j ) { setStateValue( controlled_joints_[j], hw_cmd_values_[j] ); }
  }
  EXPECT_NEAR( hw_cmd_values_[1], 0.3, 1e-3 );
}

TEST_F( SafetyPositionControllerCollisionTest, ParkEventPublishesTheParkedState )
{
  // The park event is the only status publication in status_publish_rate=0 mode, so it
  // has to carry this cycle's state and not the snapshot from before the pipeline ran.
  initWithCollisions( {}, "test_robot_collision.urdf",
                      { rclcpp::Parameter( "stall_park_timeout", 2.0 ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();

  SafetyPositionControllerStatus captured;
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) )
      .WillRepeatedly( [&captured]( const auto &msg ) { captured = msg; } );

  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = M_PI; // folds into a self-collision
  hector_test::reference( *controller_, 2 ) = 0.0;

  for ( int cycle = 0; cycle < 600 && !controller_->pipeline_->parked(); ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    for ( size_t j = 0; j < 3; ++j ) { setStateValue( controlled_joints_[j], hw_cmd_values_[j] ); }
  }
  ASSERT_TRUE( controller_->pipeline_->parked() ) << "did not park within 600 cycles";
  controller_->publish_events();
  EXPECT_TRUE( captured.stalled );
  EXPECT_TRUE( captured.parked ) << "the park event must publish parked=true";
}

TEST_F( SafetyPositionControllerCollisionTest, LeavingThePaddingPublishesTheStatus )
{
  // Without a status timer the last event would keep reporting the contact
  constexpr double kPadding = 0.01; // below the constant base_link<->link1 clearance
  initWithCollisions( {}, "test_robot_collision.urdf",
                      { rclcpp::Parameter( "collision_padding", kPadding ),
                        rclcpp::Parameter( "status_publish_rate", 0.0 ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  SafetyPositionControllerStatus captured;
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) )
      .WillRepeatedly( [&captured]( const auto &msg ) { captured = msg; } );
  activateController();

  hw_state_values_.fill( 0.0 );
  const auto run = [this]( double joint2_reference ) {
    hector_test::reference( *controller_, 0 ) = 0.0;
    hector_test::reference( *controller_, 1 ) = joint2_reference;
    hector_test::reference( *controller_, 2 ) = 0.0;
    for ( int cycle = 0; cycle < 300; ++cycle ) {
      ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
      controller_->publish_events();
      for ( size_t j = 0; j < 3; ++j ) {
        setStateValue( controlled_joints_[j], hw_cmd_values_[j] );
      }
    }
  };
  run( M_PI ); // folds into a self-collision, the QP holds at the padding
  ASSERT_LT( captured.min_collision_distance, kPadding + 1e-3 );
  EXPECT_DOUBLE_EQ( captured.min_collision_distance_padding, kPadding );
  run( 0.0 );
  EXPECT_GT( captured.min_collision_distance,
             kPadding + safety_position_controller::CollisionObserver::kContactReleaseMargin );
}

TEST_F( SafetyPositionControllerCollisionTest, SafetyEventsAreLoggedOffTheControlThread )
{
  // Logging allocates and can block, so the update only records the events
  initWithCollisions( {}, "test_robot_collision.urdf",
                      { rclcpp::Parameter( "collision_padding", 0.01 ),
                        rclcpp::Parameter( "stall_park_timeout", 2.0 ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 0.0;
  hector_test::reference( *controller_, 1 ) = M_PI; // folds into a self-collision
  hector_test::reference( *controller_, 2 ) = 0.0;
  hector_test::LogCapture log;
  for ( int cycle = 0; cycle < 600 && !controller_->pipeline_->parked(); ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    for ( size_t j = 0; j < 3; ++j ) { setStateValue( controlled_joints_[j], hw_cmd_values_[j] ); }
  }
  ASSERT_TRUE( controller_->pipeline_->parked() ) << "did not park within 600 cycles";
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_WARN ), 0u ) << log.text( RCUTILS_LOG_SEVERITY_WARN );

  controller_->diagnostics_->logEvents();
  const std::string warnings = log.text( RCUTILS_LOG_SEVERITY_WARN );
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_WARN, "Padding contact: '" ), 1u ) << warnings;
  // Stall and park take one line each, naming the blocked joint and pair
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_WARN, "Motion stalled" ), 1u ) << warnings;
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_WARN, "parking" ), 1u ) << warnings;
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_WARN, "joint2[+] blocked by '" ), 2u ) << warnings;
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_WARN ), 3u ) << warnings;
}

TEST_F( SafetyPositionControllerCollisionTest, QpModeJointDeviationBoxWiring )
{
  // The per-joint deviation box must be centered on the LEASHED reference and widened
  // to include the current command (one-sided: prevents drifting, never pulls).
  initWithCollisions( {}, "test_robot_collision.urdf",
                      { rclcpp::Parameter( "joint_deviation_limits.joint1.limit", 0.1 ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 0.5; // leash: v_max(1.0) * 0.3 s → leashed ref 0.3
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );

  // joint1 (limit 0.1): box = [min(0.3-0.1, cmd~0), 0.3+0.1] = [0.0, 0.4]
  EXPECT_NEAR( controller_->pipeline_->qpInput().q_hi[0], 0.4, 1e-6 );
  EXPECT_NEAR( controller_->pipeline_->qpInput().q_lo[0], 0.0, 1e-6 );
  // joint2 (default limit 0.25, ref 0): box = [-0.25, 0.25] within URDF [-pi, pi]
  EXPECT_NEAR( controller_->pipeline_->qpInput().q_hi[1], 0.25, 1e-6 );
  EXPECT_NEAR( controller_->pipeline_->qpInput().q_lo[1], -0.25, 1e-6 );
}

TEST_F( SafetyPositionControllerCollisionTest, QpModeWorksWithoutCollisionChecker )
{
  // check_self_collisions=false: no collision constraints, but
  // velocity/acceleration/position limits still apply (pure smoothing mode).
  initWithCollisions( {}, "test_robot_collision.urdf",
                      { rclcpp::Parameter( "check_self_collisions", false ) } );
  configureWithSrdf();
  setupHardwareInterfaces();
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  EXPECT_TRUE( controller_->collision_checker_ == nullptr );

  hw_state_values_.fill( 0.0 );
  hector_test::reference( *controller_, 0 ) = 0.3;
  hector_test::reference( *controller_, 1 ) = 0.0;
  hector_test::reference( *controller_, 2 ) = 0.0;

  double prev_cmd = 0.0, prev_v = 0.0, max_dv = 0.0;
  for ( int cycle = 0; cycle < 200; ++cycle ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    const double cmd = hw_cmd_values_[0];
    const double v = ( cmd - prev_cmd ) / kDt;
    max_dv = std::max( max_dv, std::abs( v - prev_v ) );
    prev_cmd = cmd;
    prev_v = v;
    setStateValue( "joint1", cmd );
  }

  EXPECT_NEAR( hw_cmd_values_[0], 0.3, 1e-4 );
  EXPECT_LE( max_dv, kDecPerCycle + 1e-6 );
}

// ============================================================================
// main
// ============================================================================

// ============================================================================
// Allocation-free control loop
// ============================================================================

// Counts heap allocations of the current thread while enabled. Replacing malloc and
// friends catches operator new, Eigen and the C libraries alike.
namespace allocation_counter
{
thread_local bool counting = false;
thread_local long count = 0;
} // namespace allocation_counter

// The sanitizer runtimes own malloc, there the counts stay zero
#if !defined( __SANITIZE_ADDRESS__ ) && !defined( __SANITIZE_THREAD__ )
extern "C" {
void *__libc_malloc( size_t );
void *__libc_calloc( size_t, size_t );
void *__libc_realloc( void *, size_t );
void *__libc_memalign( size_t, size_t );

void *malloc( size_t size )
{
  allocation_counter::count += allocation_counter::counting ? 1 : 0;
  return __libc_malloc( size );
}
void *calloc( size_t n, size_t size )
{
  allocation_counter::count += allocation_counter::counting ? 1 : 0;
  return __libc_calloc( n, size );
}
void *realloc( void *p, size_t size )
{
  allocation_counter::count += allocation_counter::counting ? 1 : 0;
  return __libc_realloc( p, size );
}
int posix_memalign( void **out, size_t align, size_t size )
{
  allocation_counter::count += allocation_counter::counting ? 1 : 0;
  *out = __libc_memalign( align, size );
  return *out ? 0 : ENOMEM;
}
void *aligned_alloc( size_t align, size_t size )
{
  allocation_counter::count += allocation_counter::counting ? 1 : 0;
  return __libc_memalign( align, size );
}
}
#endif

class SafetyPositionControllerAllocationTest
    : public SafetyPositionControllerTest,
      public ::testing::WithParamInterface<std::tuple<bool, bool>>
{
public:
  /// Init with collision checking, debug output and broadphase as the parameters say.
  /// @return false if this build cannot be allocation-free
  bool initForAllocationTest( const std::vector<rclcpp::Parameter> &extra_params = {},
                              const std::string &command_interface = "position" )
  {
    const bool debug = std::get<0>( GetParam() );
    const bool broadphase = std::get<1>( GetParam() );
#ifndef NDEBUG
    if ( broadphase ) {
      // pinocchio's BroadPhaseManager::update() asserts a validity check that copies its
      // object list, only builds with NDEBUG are allocation-free
      return false;
    }
#endif
    std::vector<rclcpp::Parameter> params = {
        rclcpp::Parameter( "publish_qp_debug", debug ),
        rclcpp::Parameter( "publish_debug_joint_states", debug ),
        rclcpp::Parameter( "debug_visualize_collisions", debug ),
        rclcpp::Parameter( "collision_visualization_rate", 0.0 ),
        rclcpp::Parameter( "use_broadphase", broadphase ),
        rclcpp::Parameter( "collision_safety_zone", 0.5 ) };
    params.insert( params.end(), extra_params.begin(), extra_params.end() );
    initController( {}, true, false, "test_robot_collision.urdf", params );
    configureController();
    setupHardwareInterfaces( {}, command_interface );
    findMocks();
    EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
    activateController();
    return true;
  }

  /// One update with the hardware following its command. @return its heap allocations
  long countedUpdate()
  {
    allocation_counter::count = 0;
    allocation_counter::counting = true;
    const auto result = callUpdate();
    allocation_counter::counting = false;
    EXPECT_EQ( result, controller_interface::return_type::OK );
    if ( controller_->velocity_mode_ ) {
      followVelocityCommands();
    } else {
      followCommands();
    }
    // Off the control thread, so outside the count
    if ( std::get<0>( GetParam() ) ) {
      controller_->diagnostics_->publishDebug();
    }
    controller_->publish_events();
    return allocation_counter::count;
  }
};

TEST_P( SafetyPositionControllerAllocationTest, SteadyStateUpdateDoesNotAllocate )
{
  // The update runs on the realtime thread: an allocation can take a lock or a page
  // fault and miss the cycle deadline. Collision checking, the QP and the debug capture
  // must all reuse storage sized at activation. The first cycles may still size it.
  if ( !initForAllocationTest() ) {
    GTEST_SKIP() << "broadphase is allocation-free only with NDEBUG";
  }
  int allocating_cycles = 0;
  for ( int i = 0; i < 600; ++i ) {
    const double t = 0.02 * i;
    hector_test::reference( *controller_, 0 ) = 0.8 * std::sin( t );
    hector_test::reference( *controller_, 1 ) = 0.8 * std::cos( 0.7 * t );
    hector_test::reference( *controller_, 2 ) = 0.5 * std::sin( 1.3 * t );
    const long allocations = countedUpdate();
    allocating_cycles += i >= 50 && allocations > 0 ? 1 : 0;
  }
  EXPECT_EQ( allocating_cycles, 0 );
}

TEST_P( SafetyPositionControllerAllocationTest, VelocityModeUpdateDoesNotAllocate )
{
  // Velocity mode adds the reference consumption to every cycle
  if ( !initForAllocationTest( { rclcpp::Parameter( "interface_type", "velocity" ) },
                               "velocity" ) ) {
    GTEST_SKIP() << "broadphase is allocation-free only with NDEBUG";
  }
  int allocating_cycles = 0;
  for ( int i = 0; i < 600; ++i ) {
    const double t = 0.02 * i;
    hector_test::reference( *controller_, 0 ) = 0.8 * std::cos( t );
    hector_test::reference( *controller_, 1 ) = 0.8 * std::sin( 0.7 * t );
    hector_test::reference( *controller_, 2 ) = 0.5 * std::cos( 1.3 * t );
    const long allocations = countedUpdate();
    allocating_cycles += i >= 50 && allocations > 0 ? 1 : 0;
  }
  EXPECT_EQ( allocating_cycles, 0 );
}

TEST_P( SafetyPositionControllerAllocationTest, SafetyEventsDoNotAllocate )
{
  // Contact, stall, park and their releases happen on the control thread too
  if ( !initForAllocationTest( { rclcpp::Parameter( "collision_padding", 0.01 ),
                                 rclcpp::Parameter( "collision_safety_zone", 0.05 ),
                                 rclcpp::Parameter( "stall_park_timeout", 2.0 ) } ) ) {
    GTEST_SKIP() << "broadphase is allocation-free only with NDEBUG";
  }
  hector_test::LogCapture log;
  int allocating_cycles = 0;
  int cycle = 0;
  const auto step = [&]( double joint2_reference ) {
    hector_test::reference( *controller_, 0 ) = 0.0;
    hector_test::reference( *controller_, 1 ) = joint2_reference;
    hector_test::reference( *controller_, 2 ) = 0.0;
    const long allocations = countedUpdate();
    allocating_cycles += cycle++ >= 50 && allocations > 0 ? 1 : 0;
  };
  // Fold into a self-collision until it stalls, then back off
  while ( !controller_->pipeline_->stalled() && cycle < 500 ) { step( M_PI ); }
  for ( int i = 0; i < 300; ++i ) { step( 0.0 ); }
  // Fold again until it parks, then release it with a new reference
  while ( !controller_->pipeline_->parked() && cycle < 1500 ) { step( M_PI ); }
  for ( int i = 0; i < 300; ++i ) { step( 0.0 ); }
  EXPECT_EQ( allocating_cycles, 0 );

  // Every event path was taken
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_WARN, "Padding contact:" ), 2u );
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_WARN, "Motion stalled" ), 2u );
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_INFO, "Motion resumed" ), 1u );
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_WARN, "parking" ), 1u );
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_INFO, "New reference" ), 1u );
  EXPECT_EQ( log.count( RCUTILS_LOG_SEVERITY_INFO, "Padding contact cleared" ), 2u );
}

INSTANTIATE_TEST_SUITE_P( DebugAndBroadphase, SafetyPositionControllerAllocationTest,
                          ::testing::Combine( ::testing::Bool(), ::testing::Bool() ) );

// ============================================================================
// Velocity mode: velocity references in, velocity commands out
// ============================================================================

namespace
{
const std::vector<rclcpp::Parameter> kVelocityMode{
    rclcpp::Parameter( "interface_type", "velocity" ) };
} // namespace

TEST_F( SafetyPositionControllerTest, VelocityModeExportsAndClaimsVelocityInterfaces )
{
  initController( {}, false, false, "test_robot.urdf", kVelocityMode );
  configureController();

  const auto commands = controller_->command_interface_configuration();
  EXPECT_THAT( commands.names,
               ::testing::ElementsAre( "joint1/velocity", "joint2/velocity", "joint3/velocity" ) );
  // The collision check and the rebase need positions
  const auto states = controller_->state_interface_configuration();
  EXPECT_THAT( states.names, ::testing::Each( ::testing::EndsWith( "/position" ) ) );

  const auto &refs = controller_->ordered_exported_reference_interfaces_;
  ASSERT_EQ( refs.size(), controlled_joints_.size() );
  for ( const auto &ref : refs ) { EXPECT_EQ( ref->get_interface_name(), "velocity" ); }
}

TEST_F( SafetyPositionControllerTest, VelocityModeDropsTheBoundsThatNeedAPositionTarget )
{
  initController( {}, false, false, "test_robot.urdf", kVelocityMode );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  // The defaults are all non-zero, so this is the parameters being ignored, not unset.
  ASSERT_GT( controller_->params_.tracking_leash, 0.0 );
  ASSERT_GT( controller_->params_.reference_leash_time, 0.0 );
  const auto &config = controller_->pipeline_->config();
  EXPECT_EQ( config.tracking_leash, 0.0 );
  EXPECT_EQ( config.reference_leash_time, 0.0 );
  EXPECT_THAT( config.deviation_limits, ::testing::Each( 0.0 ) );
  EXPECT_TRUE( config.velocity_mode );
}

TEST_F( SafetyPositionControllerTest, VelocityModeWritesTheCommandedVelocity )
{
  initController( {}, false, false, "test_robot.urdf", kVelocityMode );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  std::vector<double> position( controlled_joints_.size(), 0.0 );
  for ( int i = 0; i < 100; ++i ) {
    hector_test::reference( *controller_, 0 ) = 0.5;
    hector_test::reference( *controller_, 1 ) = 0.0;
    hector_test::reference( *controller_, 2 ) = 0.0;
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    for ( size_t j = 0; j < position.size(); ++j ) {
      position[j] += hw_cmd_values_[j] * 0.01; // the hardware integrates
      setStateValue( controlled_joints_[j], position[j] );
    }
  }
  EXPECT_NEAR( hw_cmd_values_[0], 0.5, 1e-6 ) << "the written command is a velocity";
  EXPECT_NEAR( hw_cmd_values_[1], 0.0, 1e-9 );
  // 1 s at 0.5 rad/s less the ramp's v^2 / (2 * a_acc), within the ramp's v * dt / 2
  EXPECT_NEAR( position[0], 0.5 * 1.0 - 0.5 * 0.5 / ( 2.0 * 8.0 ), 0.5 * 0.01 );
}

TEST_F( SafetyPositionControllerTest, VelocityModeConsumesTheReferenceEveryCycle )
{
  // The chained path. A demand that is not renewed must not run twice.
  initController( {}, false, false, "test_robot.urdf", kVelocityMode );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  hector_test::reference( *controller_, 0 ) = 0.5;
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_GT( hw_cmd_values_[0], 0.0 ) << "the demand is executed on the cycle it arrives";
  EXPECT_TRUE( std::isnan( static_cast<double>( hector_test::reference( *controller_, 0 ) ) ) );

  // Upstream goes silent: the joint brakes instead of running on.
  double previous = hw_cmd_values_[0];
  for ( int i = 0; i < 20; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    ASSERT_LE( static_cast<double>( hw_cmd_values_[0] ), previous + 1e-9 ) << "cycle " << i;
    previous = hw_cmd_values_[0];
  }
  EXPECT_NEAR( hw_cmd_values_[0], 0.0, 1e-9 );
}

TEST_F( SafetyPositionControllerTest, VelocityModeTopicCommandAgesOut )
{
  initController( {}, false, false, "test_robot.urdf",
                  { rclcpp::Parameter( "interface_type", "velocity" ),
                    rclcpp::Parameter( "velocity_command_timeout", 0.2 ) } );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  ASSERT_FALSE( controller_->is_in_chained_mode() );

  // Pins the exact cycle the demand lapses, not just moving early and stopped later
  sendCommand( { 0.5, 0.0, 0.0 } );
  ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  for ( int i = 0; i < 20; ++i ) {
    ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  }
  ASSERT_NEAR( hw_cmd_values_[0], 0.5, 1e-6 ) << "still at speed while the demand counts";

  // Braking takes 0.24 rad/s off on the lapse cycle, well clear of the solver's slack
  int lapsed_at = -1;
  for ( int i = 21; i < 60 && lapsed_at < 0; ++i ) {
    ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
    if ( hw_cmd_values_[0] < 0.4 ) {
      lapsed_at = i;
    }
  }
  EXPECT_EQ( lapsed_at, 20 + 1 ) << "0.2 s at 100 Hz is 20 cycles of demand after arrival";
  for ( int i = 0; i < 10; ++i ) {
    ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  }
  EXPECT_NEAR( hw_cmd_values_[0], 0.0, 1e-9 );

  // A new message revives it.
  sendCommand( { 0.5, 0.0, 0.0 } );
  ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  EXPECT_GT( hw_cmd_values_[0], 0.0 );
}

TEST_F( SafetyPositionControllerTest, VelocityModeSubCycleTimeoutStillTimesOut )
{
  // A timeout shorter than one cycle must not fail open
  initController( {}, false, false, "test_robot.urdf",
                  { rclcpp::Parameter( "interface_type", "velocity" ),
                    rclcpp::Parameter( "velocity_command_timeout", 0.004 ) } );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  sendCommand( { 0.5, 0.0, 0.0 } );
  ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  ASSERT_GT( hw_cmd_values_[0], 0.0 ) << "the message is applied on the cycle it arrives";
  for ( int i = 0; i < 20; ++i ) {
    ASSERT_EQ( callFullUpdate(), controller_interface::return_type::OK );
  }
  EXPECT_NEAR( hw_cmd_values_[0], 0.0, 1e-9 );
}

TEST_F( SafetyPositionControllerTest, VelocityModeUnreadableStateWritesZero )
{
  // A skipped cycle holds a position servo but leaves a velocity servo running
  initController( {}, false, false, "test_robot.urdf", kVelocityMode );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  for ( int i = 0; i < 20; ++i ) {
    hector_test::reference( *controller_, 0 ) = 0.5;
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  }
  ASSERT_NEAR( hw_cmd_values_[0], 0.5, 1e-6 );

  setStateValue( "joint1", std::numeric_limits<double>::quiet_NaN() );
  hector_test::reference( *controller_, 0 ) = 0.5;
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_NEAR( hw_cmd_values_[0], 0.0, 1e-9 );
  EXPECT_NEAR( hw_cmd_values_[1], 0.0, 1e-9 );

  // Recovered within state_read_timeout, so it must accelerate from the written stop
  setStateValue( "joint1", 0.0 );
  hector_test::reference( *controller_, 0 ) = 0.5;
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_LE( hw_cmd_values_[0], 8.0 * 0.01 + 1e-9 ) << "one acceleration step, not a jump";
}

TEST_F( SafetyPositionControllerTest, VelocityModeDebugJointStatesCarryVelocities )
{
  // A velocity in the position field would plot as a joint sitting at 0.5 rad
  initController( {}, false, false, "test_robot.urdf",
                  { rclcpp::Parameter( "interface_type", "velocity" ),
                    rclcpp::Parameter( "publish_debug_joint_states", true ) } );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();
  const auto node_name = std::string( controller_->get_node()->get_fully_qualified_name() );
  auto in_mock = rtest::findPublisher<sensor_msgs::msg::JointState>(
      controller_->get_node(), node_name + "/debug_in_joint_states" );
  auto out_mock = rtest::findPublisher<sensor_msgs::msg::JointState>(
      controller_->get_node(), node_name + "/debug_out_joint_states" );
  ASSERT_TRUE( in_mock && out_mock );
  sensor_msgs::msg::JointState in_msg, out_msg;
  EXPECT_CALL( *in_mock, publish( ::testing::_ ) ).WillOnce( ::testing::SaveArg<0>( &in_msg ) );
  EXPECT_CALL( *out_mock, publish( ::testing::_ ) ).WillOnce( ::testing::SaveArg<0>( &out_msg ) );

  for ( int i = 0; i < 20; ++i ) {
    hector_test::reference( *controller_, 0 ) = 0.5;
    hector_test::reference( *controller_, 1 ) = 0.0;
    hector_test::reference( *controller_, 2 ) = 0.0;
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  }
  controller_->diagnostics_->publishDebug();

  EXPECT_TRUE( in_msg.position.empty() );
  ASSERT_EQ( in_msg.velocity.size(), controlled_joints_.size() );
  EXPECT_NEAR( in_msg.velocity[0], 0.5, 1e-9 );

  EXPECT_TRUE( out_msg.position.empty() );
  ASSERT_EQ( out_msg.velocity.size(), controlled_joints_.size() );
  EXPECT_NEAR( out_msg.velocity[0], 0.5, 1e-6 );
}

TEST_F( SafetyPositionControllerTest, VelocityModeDeactivationStopsTheJoints )
{
  // Released interfaces keep their value, which for a velocity servo means moving
  initController( {}, false, false, "test_robot.urdf", kVelocityMode );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  for ( int i = 0; i < 20; ++i ) {
    hector_test::reference( *controller_, 0 ) = 0.5;
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  }
  ASSERT_NEAR( hw_cmd_values_[0], 0.5, 1e-6 );

  deactivateController();
  EXPECT_NEAR( hw_cmd_values_[0], 0.0, 1e-9 );
  EXPECT_NEAR( hw_cmd_values_[1], 0.0, 1e-9 );
  EXPECT_NEAR( hw_cmd_values_[2], 0.0, 1e-9 );
}

TEST_F( SafetyPositionControllerTest, VelocityModeBusyReferenceIsNoDemand )
{
  // Last cycle's demand was consumed, so a busy reference must brake, not replay it
  initController( {}, false, false, "test_robot.urdf", kVelocityMode );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  for ( int i = 0; i < 20; ++i ) {
    hector_test::reference( *controller_, 0 ) = 0.5;
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followVelocityCommands();
  }
  ASSERT_NEAR( hw_cmd_values_[0], 0.5, 1e-6 );

  hector_test::reference( *controller_, 0 ) = 0.5;
  {
    std::unique_lock<std::shared_mutex> busy(
        controller_->ordered_exported_reference_interfaces_[0]->get_mutex() );
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  }
  EXPECT_LT( hw_cmd_values_[0], 0.5 - 0.01 ) << "the joint brakes";
}

TEST_F( SafetyPositionControllerTest, VelocityModeStateWatchdogParksUntilTheDemandRestarts )
{
  // A stick held through the outage resends the abandoned demand
  initController( {}, false, false, "test_robot.urdf", kVelocityMode );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  const auto drive = [&]( const double demand, const int cycles ) {
    for ( int i = 0; i < cycles; ++i ) {
      hector_test::reference( *controller_, 0 ) = demand;
      ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
      followVelocityCommands();
    }
  };
  drive( 0.5, 20 );
  ASSERT_NEAR( hw_cmd_values_[0], 0.5, 1e-6 );

  const double position = hw_state_values_[static_cast<size_t>( controller_->joint_index_[0] )];
  setStateValue( "joint1", std::numeric_limits<double>::quiet_NaN() );
  for ( int i = 0; i < 20; ++i ) {
    hector_test::reference( *controller_, 0 ) = 0.5;
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  }
  setStateValue( "joint1", position );

  drive( 0.5, 30 );
  EXPECT_TRUE( controller_->pipeline_->parked() );
  EXPECT_NEAR( hw_cmd_values_[0], 0.0, 1e-9 ) << "a held demand must not restart the motion";

  drive( 0.0, 1 );
  drive( 0.5, 20 );
  EXPECT_NEAR( hw_cmd_values_[0], 0.5, 1e-6 ) << "letting go and asking again resumes";
}

TEST_F( SafetyPositionControllerTest, VelocityModeTopicTimeoutCountsMeasuredTime )
{
  // 0.2 s of 20 ms cycles is 10 cycles, counting at the nominal 100 Hz would allow 20
  initController( {}, false, false, "test_robot.urdf",
                  { rclcpp::Parameter( "interface_type", "velocity" ),
                    rclcpp::Parameter( "velocity_command_timeout", 0.2 ) } );
  configureController();
  setupHardwareInterfaces( {}, "velocity" );
  findMocks();
  EXPECT_CALL( *status_pub_mock_, publish( ::testing::_ ) ).Times( ::testing::AnyNumber() );
  activateController();

  const std::chrono::milliseconds period( 20 );
  sendCommand( { 0.5, 0.0, 0.0 } );
  ASSERT_EQ( callFullUpdate( period ), controller_interface::return_type::OK );
  int lapsed_at = -1;
  for ( int i = 1; i < 40 && lapsed_at < 0; ++i ) {
    ASSERT_EQ( callFullUpdate( period ), controller_interface::return_type::OK );
    if ( i > 5 && hw_cmd_values_[0] < 0.4 ) {
      lapsed_at = i;
    }
  }
  EXPECT_EQ( lapsed_at, 10 + 1 );
}

int main( int argc, char **argv )
{
  testing::InitGoogleMock( &argc, argv );
  rclcpp::init( argc, argv );
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  // Use _exit to avoid double-free in global destructors caused by rtest
  // mocked rclcpp context + pinocchio/hpp-fcl library cleanup ordering issues.
  // All test resources are cleaned up in TearDown before reaching this point.
#if defined( __GNUC__ )
  if ( __gcov_dump )
    __gcov_dump(); // Flush coverage data before _exit
#endif
  _exit( result );
}
