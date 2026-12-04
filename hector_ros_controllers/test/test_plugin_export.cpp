#include <gmock/gmock.h>

#include "controller_interface/chainable_controller_interface.hpp"
#include "log_capture.hpp"
#include "pluginlib/class_loader.hpp"

namespace
{
// pluginlib warns on every load when the manifest names the library with its lib prefix
TEST( PluginExport, a_controller_loads_without_a_library_name_warning )
{
  pluginlib::ClassLoader<controller_interface::ChainableControllerInterface> loader(
      "controller_interface", "controller_interface::ChainableControllerInterface" );
  std::shared_ptr<controller_interface::ChainableControllerInterface> controller;
  std::string warnings;
  {
    const hector_test::LogCapture log;
    controller = loader.createSharedInstance( "safety_forward_controller/SafetyForwardController" );
    warnings = log.text( RCUTILS_LOG_SEVERITY_WARN );
  }
  EXPECT_NE( controller, nullptr );
  EXPECT_EQ( warnings, "" );
}
} // namespace
