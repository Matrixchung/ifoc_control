#include "ifoc_control/config/runtime_config_loader.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>

#include "yaml-cpp/yaml.h"

namespace ifoc_control
{

namespace
{

#ifdef IFOC_CONTROL_DEFAULT_CONFIG_PATH
constexpr const char * kDefaultConfigPath = IFOC_CONTROL_DEFAULT_CONFIG_PATH;
#else
constexpr const char * kDefaultConfigPath = IFOC_ROS2_CONTROL_DEFAULT_CONFIG_PATH;
#endif

std::string to_lower_copy(std::string value)
{
  std::transform(
    value.begin(),
    value.end(),
    value.begin(),
    [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
  return value;
}

CANBackend parse_backend(const YAML::Node & can_node)
{
  const std::string backend_name = to_lower_copy(can_node["backend"].as<std::string>());
  if (backend_name == "hcan") {
    return CANBackend::HCAN;
  }
  if (backend_name == "socketcan") {
    return CANBackend::SocketCAN;
  }

  throw std::runtime_error("Unsupported CAN backend in YAML: " + backend_name);
}

std::string resolve_default_config_path()
{
  if (const char * environment_path = std::getenv("IFOC_CONTROL_CONFIG")) {
    return environment_path;
  }

  if (const char * environment_path = std::getenv("IFOC_ROS2_CONTROL_CONFIG")) {
    return environment_path;
  }

  const std::filesystem::path local_path = std::filesystem::current_path() / "config" / "config.yaml";
  if (std::filesystem::exists(local_path)) {
    return local_path.string();
  }

  return kDefaultConfigPath;
}

template<typename T>
void assign_if_present(const YAML::Node & node, const char * key, T & target)
{
  if (node[key]) {
    target = node[key].as<T>();
  }
}

}  // namespace

RuntimeConfig load_runtime_config()
{
  return load_runtime_config(resolve_default_config_path());
}

RuntimeConfig load_runtime_config(const std::string & config_path)
{
  const YAML::Node root = YAML::LoadFile(config_path);
  const YAML::Node can_node = root["can"];
  if (!can_node) {
    throw std::runtime_error("Missing required 'can' node in YAML config: " + config_path);
  }

  RuntimeConfig config;
  config.config_path = config_path;
  config.can.backend = parse_backend(can_node);
  config.can.enable_can_fd = can_node["can_fd"].as<bool>();
  config.can.bitrate = can_node["bitrate"].as<std::uint32_t>();
  if (config.can.enable_can_fd) {
    if (!can_node["data_bitrate"]) {
      throw std::runtime_error("Missing required 'data_bitrate' in YAML when can.can_fd is true");
    }
    config.can.data_bitrate = can_node["data_bitrate"].as<std::uint32_t>();
  } else {
    config.can.data_bitrate = 0U;
  }

  if (can_node["poll_timeout_ms"]) {
    config.poll_timeout = std::chrono::milliseconds(can_node["poll_timeout_ms"].as<int>());
  }
  assign_if_present(can_node, "device_index", config.can.device_index);
  assign_if_present(can_node, "channel_index", config.can.channel_index);
  assign_if_present(can_node, "channel_name", config.can.channel_name);
  if (config.poll_timeout.count() < 0) {
    throw std::runtime_error("poll_timeout_ms must be >= 0");
  }

  const YAML::Node dronecan_node = root["dronecan"];
  if (dronecan_node) {
    assign_if_present(dronecan_node, "master_node_id", config.dronecan.master_node_id);
  }
  if (
    config.dronecan.master_node_id < 1U ||
    config.dronecan.master_node_id > 127U)
  {
    throw std::runtime_error("dronecan.master_node_id must be in range [1, 127]");
  }

  const YAML::Node backend_server_node = root["backend_server"];
  if (backend_server_node) {
    assign_if_present(
      backend_server_node,
      "command_endpoint",
      config.backend_server.command_endpoint);
    assign_if_present(
      backend_server_node,
      "telemetry_endpoint",
      config.backend_server.telemetry_endpoint);
  }

  return config;
}

}  // namespace ifoc_control
