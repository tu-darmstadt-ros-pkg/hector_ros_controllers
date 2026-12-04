#include <gmock/gmock.h>

#include <cstdarg>
#include <cstdio>
#include <string>

#include "controller_interface/chainable_controller_interface.hpp"
#include "pluginlib/class_loader.hpp"
#include "rcutils/logging.h"

namespace
{
std::string warnings;

void capture_warnings( const rcutils_log_location_t *, int severity, const char *,
                       rcutils_time_point_value_t, const char *format, va_list *args )
{
  if ( severity < RCUTILS_LOG_SEVERITY_WARN ) {
    return;
  }
  char line[1024];
  va_list copy;
  va_copy( copy, *args );
  std::vsnprintf( line, sizeof( line ), format, copy );
  va_end( copy );
  warnings += std::string( line ) + "\n";
}

// pluginlib warns on every load when the manifest names the library with its lib prefix
TEST( PluginExport, a_controller_loads_without_a_library_name_warning )
{
  pluginlib::ClassLoader<controller_interface::ChainableControllerInterface> loader(
      "controller_interface", "controller_interface::ChainableControllerInterface" );
  const auto previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler( capture_warnings );
  const auto controller =
      loader.createSharedInstance( "safety_forward_controller/SafetyForwardController" );
  rcutils_logging_set_output_handler( previous );
  EXPECT_NE( controller, nullptr );
  EXPECT_EQ( warnings, "" );
}
} // namespace
