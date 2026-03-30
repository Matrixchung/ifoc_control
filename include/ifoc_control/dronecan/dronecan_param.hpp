#pragma once

#include <cstdint>
#include <sstream>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <variant>

namespace ifoc_control
{

enum class DroneCANParamType : std::uint8_t
{
  Empty,
  Integer,
  Real,
  Boolean,
  String
};

using DroneCANParamValue = std::variant<std::monostate, std::int64_t, float, bool, std::string>;
using DroneCANParamEntry = std::pair<DroneCANParamType, DroneCANParamValue>;
using DroneCANParamMap = std::unordered_map<std::string, DroneCANParamEntry>;

inline std::string to_string(DroneCANParamType type)
{
  switch (type) {
    case DroneCANParamType::Empty:
      return "empty";
    case DroneCANParamType::Integer:
      return "integer";
    case DroneCANParamType::Real:
      return "real";
    case DroneCANParamType::Boolean:
      return "boolean";
    case DroneCANParamType::String:
      return "string";
  }

  return "unknown";
}

inline std::string format_dronecan_param_value(const DroneCANParamValue & value)
{
  return std::visit(
    [](const auto & current_value) -> std::string {
      using ValueType = std::decay_t<decltype(current_value)>;

      if constexpr (std::is_same_v<ValueType, std::monostate>) {
        return "<empty>";
      } else if constexpr (std::is_same_v<ValueType, bool>) {
        return current_value ? "true" : "false";
      } else if constexpr (std::is_same_v<ValueType, std::string>) {
        return current_value;
      } else {
        std::ostringstream stream;
        stream << current_value;
        return stream.str();
      }
    },
    value);
}

inline std::string format_dronecan_param_entry(const DroneCANParamEntry & entry)
{
  return to_string(entry.first) + "=" + format_dronecan_param_value(entry.second);
}

}  // namespace ifoc_control
