#pragma once

#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

#include <rcutils/logging.h>

namespace hector_test
{

/// Records every log line of the process while alive, replacing the output handler.
class LogCapture
{
public:
  struct Line {
    int severity;
    std::string message;
  };

  LogCapture() : previous_( rcutils_logging_get_output_handler() )
  {
    lines_.clear();
    rcutils_logging_set_output_handler( &LogCapture::record );
  }
  ~LogCapture() { rcutils_logging_set_output_handler( previous_ ); }
  LogCapture( const LogCapture & ) = delete;
  LogCapture &operator=( const LogCapture & ) = delete;

  const std::vector<Line> &lines() const { return lines_; }

  /// Lines of exactly @p severity that contain @p needle.
  std::size_t count( int severity, const std::string &needle = "" ) const
  {
    std::size_t n = 0;
    for ( const auto &line : lines_ ) {
      n += line.severity == severity && line.message.find( needle ) != std::string::npos ? 1 : 0;
    }
    return n;
  }

  /// All lines of @p severity, one per row, for failure messages.
  std::string text( int severity ) const
  {
    std::string text;
    for ( const auto &line : lines_ ) {
      if ( line.severity == severity ) {
        text += line.message + "\n";
      }
    }
    return text;
  }

  void clear() { lines_.clear(); }

private:
  static void record( const rcutils_log_location_t *, int severity, const char *,
                      rcutils_time_point_value_t, const char *format, va_list *args )
  {
    char line[1024];
    va_list copy;
    va_copy( copy, *args );
    std::vsnprintf( line, sizeof( line ), format, copy );
    va_end( copy );
    lines_.push_back( { severity, line } );
  }

  static inline std::vector<Line> lines_;
  rcutils_logging_output_handler_t previous_;
};

} // namespace hector_test
