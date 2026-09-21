#ifndef TOOLS__LOGGER_HPP
#define TOOLS__LOGGER_HPP

#include <chrono>
#include <cctype>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <optional>
#include <ostream>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace tools
{
class Logger
{
public:
  template <typename... Args>
  void debug(std::string_view fmt, Args &&... args)
  {
    log(std::cout, "DEBUG", fmt, std::forward<Args>(args)...);
  }

  template <typename... Args>
  void info(std::string_view fmt, Args &&... args)
  {
    log(std::cout, "INFO", fmt, std::forward<Args>(args)...);
  }

  template <typename... Args>
  void warn(std::string_view fmt, Args &&... args)
  {
    log(std::cerr, "WARN", fmt, std::forward<Args>(args)...);
  }

  template <typename... Args>
  void error(std::string_view fmt, Args &&... args)
  {
    log(std::cerr, "ERROR", fmt, std::forward<Args>(args)...);
  }

private:
  static std::optional<int> parse_precision(std::string_view spec)
  {
    if (spec.size() < 4 || spec.front() != ':' || spec[1] != '.') {
      return std::nullopt;
    }
    if (spec.back() != 'f' && spec.back() != 'g') {
      return std::nullopt;
    }
    int precision = 0;
    for (size_t i = 2; i + 1 < spec.size(); ++i) {
      const unsigned char ch = static_cast<unsigned char>(spec[i]);
      if (!std::isdigit(ch)) {
        return std::nullopt;
      }
      precision = precision * 10 + (spec[i] - '0');
    }
    return precision;
  }

  template <typename T>
  static void append_value(std::ostringstream & message_stream, std::string_view spec, T && value)
  {
    std::ostringstream value_stream;
    if constexpr (std::is_floating_point_v<std::decay_t<T>>) {
      if (const auto precision = parse_precision(spec)) {
        value_stream << std::fixed << std::setprecision(*precision);
      }
    }
    value_stream << std::forward<T>(value);
    message_stream << value_stream.str();
  }

  static void format_into(std::ostringstream & message_stream, std::string_view fmt)
  {
    message_stream << fmt;
  }

  template <typename T, typename... Args>
  static void append_remaining(std::ostringstream & message_stream, T && value, Args &&... args)
  {
    message_stream << ' ' << std::forward<T>(value);
    ((message_stream << ' ' << std::forward<Args>(args)), ...);
  }

  template <typename T, typename... Args>
  static void format_into(
    std::ostringstream & message_stream, std::string_view fmt, T && value, Args &&... args)
  {
    const auto open = fmt.find('{');
    if (open == std::string_view::npos) {
      message_stream << fmt;
      ((message_stream << ' ' << std::forward<Args>(args)), ...);
      return;
    }

    message_stream << fmt.substr(0, open);
    const auto close = fmt.find('}', open + 1);
    if (close == std::string_view::npos) {
      message_stream << fmt.substr(open);
      append_remaining(message_stream, std::forward<T>(value), std::forward<Args>(args)...);
      return;
    }

    append_value(message_stream, fmt.substr(open + 1, close - open - 1), std::forward<T>(value));
    format_into(message_stream, fmt.substr(close + 1), std::forward<Args>(args)...);
  }

  template <typename... Args>
  void log(std::ostream & os, const char * level, std::string_view fmt, Args &&... args)
  {
    const auto now = std::chrono::system_clock::now();
    const auto tt = std::chrono::system_clock::to_time_t(now);

    std::tm tm {};
    localtime_r(&tt, &tm);

    char ts[20] = {0};
    std::strftime(ts, sizeof(ts), "%F %T", &tm);

    std::ostringstream message_stream;
    format_into(message_stream, fmt, std::forward<Args>(args)...);
    const std::string message = message_stream.str();

    std::lock_guard<std::mutex> lock(mutex_);
    os << "[" << ts << "] [" << level << "] " << message << std::endl;
  }

  std::mutex mutex_;
};

inline Logger * logger()
{
  static Logger logger_instance;
  return &logger_instance;
}

}  // namespace tools

#endif  // TOOLS__LOGGER_HPP
