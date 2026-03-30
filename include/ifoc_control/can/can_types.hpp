#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <string>

namespace ifoc_control
{

enum class CANBackend
{
  HCAN,
  SocketCAN
};

enum class CANFrameType
{
  Data,
  Remote
};

enum class CANFDMode
{
  ClassicCAN = 0,
  IsoCANFD = 1,
  NonIsoCANFD = 2
};

struct CANFrame
{
  std::uint32_t id {0};
  std::uint8_t dlc {0};
  std::array<std::uint8_t, 64> data {};
  bool is_extended {false};
  bool is_fd {false};
  bool bitrate_switch {false};
  bool error_state_indicator {false};
  CANFrameType frame_type {CANFrameType::Data};
};

struct CANDeviceConfig
{
  CANBackend backend {CANBackend::HCAN};
  std::uint32_t device_index {0};
  std::uint32_t channel_index {0};
  std::string channel_name {"can0"};
  std::uint32_t bitrate {500000};
  std::uint32_t data_bitrate {2000000};
  bool enable_can_fd {false};
  bool loopback {false};
  bool listen_only {false};
  bool receive_own_messages {false};
  bool berr_reporting {true};
  std::uint32_t restart_ms {100};
  bool enable_termination {true};
  bool offline_wakeup {true};
  bool auto_retransmission {true};
  std::uint16_t prescaler {0};
  std::uint8_t tseg1 {0};
  std::uint8_t tseg2 {0};
  std::uint8_t sjw {0};
  std::uint8_t data_prescaler {0};
  std::uint8_t data_tseg1 {0};
  std::uint8_t data_tseg2 {0};
  std::uint8_t data_sjw {0};
  CANFDMode canfd_mode {CANFDMode::IsoCANFD};
  bool configure_filter {true};
  std::uint8_t filter_number {0};
  std::uint8_t filter_type {0};
  std::uint32_t filter_id {0};
  std::uint32_t filter_mask {0};
  bool filter_enabled {true};
};

struct DroneCANConfig
{
  std::uint8_t master_node_id {126};
};

struct BackendServerConfig
{
  std::string command_endpoint {"auto"};
  std::string telemetry_endpoint {"auto"};
};

struct RuntimeConfig
{
  CANDeviceConfig can {};
  std::chrono::milliseconds poll_timeout {100};
  DroneCANConfig dronecan {};
  BackendServerConfig backend_server {};
  std::string config_path {};
};

std::string format_frame(const CANFrame & frame);

}  // namespace ifoc_control
