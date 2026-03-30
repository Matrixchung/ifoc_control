#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "ifoc_control/can/can_types.hpp"
#include "ifoc_control/dronecan/dronecan_event.hpp"
#include "ifoc_control/dronecan/dronecan_param.hpp"

struct ifoc_GetClearErrorRequest;
struct ifoc_GetClearErrorIndexRequest;
struct ifoc_GetCurrentMotionRequest;
struct ifoc_GetEncodersRequest;
struct ifoc_GetOSStatsRequest;
struct ifoc_GetTargetMotionRequest;
struct ifoc_GetTaskStatsRequest;
struct ifoc_SetControlModeRequest;
struct ifoc_SetDebugCmdRequest;
struct ifoc_SetMITTargetRequest;
struct ifoc_SetMotorStateRequest;
struct ifoc_SetPosTargetRequest;
struct ifoc_SetRefFrameRequest;
struct ifoc_SetTorqueTargetRequest;
struct ifoc_SetTrajTargetRequest;
struct ifoc_SetVelTargetRequest;

namespace ifoc_control
{

class CANDeviceWorker;

struct DroneCANNodeInfo
{
  bool available {false};
  std::string name {};
  std::uint8_t software_major {0};
  std::uint8_t software_minor {0};
  std::uint8_t software_flags {0};
  std::uint32_t software_vcs_commit {0};
  std::uint64_t software_image_crc {0};
  std::uint8_t hardware_major {0};
  std::uint8_t hardware_minor {0};
  std::array<std::uint8_t, 16> unique_id {};
};

struct DroneCANNodeState
{
  std::uint8_t node_id {0};
  std::uint32_t uptime_sec {0};
  std::uint8_t health {0};
  std::uint8_t mode {0};
  std::uint8_t sub_mode {0};
  std::uint16_t vendor_specific_status_code {0};
  DroneCANNodeInfo info {};
  DroneCANParamMap parameters {};
  bool parameters_fetched {false};
};

struct DroneCANMasterConfig
{
  std::uint8_t master_node_id {126};
  bool use_can_fd {false};
  std::chrono::milliseconds heartbeat_period {1000};
  std::chrono::milliseconds offline_timeout {2000};
  std::chrono::milliseconds get_info_retry_interval {100};
  std::size_t max_get_info_retries {100};
};

class DroneCANMaster
{
public:
  explicit DroneCANMaster(const DroneCANMasterConfig & config = {});
  ~DroneCANMaster();

  DroneCANMaster(const DroneCANMaster &) = delete;
  DroneCANMaster & operator=(const DroneCANMaster &) = delete;
  DroneCANMaster(DroneCANMaster &&) noexcept;
  DroneCANMaster & operator=(DroneCANMaster &&) noexcept;

  void handle_received_frame(
    const CANFrame & frame,
    std::chrono::steady_clock::time_point timestamp = std::chrono::steady_clock::now());
  void update(
    std::chrono::steady_clock::time_point now,
    const std::function<void(const CANFrame &)> & transmit);
  void start(CANDeviceWorker & worker);
  void stop();
  bool is_running() const;
  void register_event_callback(DroneCANEventType type, DroneCANEventCallback callback);
  const std::vector<DroneCANNodeState> & get_nodes() const;
  std::string get_last_error() const;
  bool send_get_clear_error_request(
    std::uint8_t node_id,
    const ifoc_GetClearErrorRequest & request);
  bool send_get_clear_error_index_request(
    std::uint8_t node_id,
    const ifoc_GetClearErrorIndexRequest & request);
  bool send_get_current_motion_request(std::uint8_t node_id);
  bool send_get_encoders_request(std::uint8_t node_id);
  bool send_get_os_stats_request(std::uint8_t node_id);
  bool send_get_target_motion_request(std::uint8_t node_id);
  bool send_get_task_stats_request(std::uint8_t node_id);
  bool send_set_control_mode_request(
    std::uint8_t node_id,
    const ifoc_SetControlModeRequest & request);
  bool send_set_debug_cmd_request(std::uint8_t node_id, const ifoc_SetDebugCmdRequest & request);
  bool send_set_mit_target_request(std::uint8_t node_id, const ifoc_SetMITTargetRequest & request);
  bool send_set_motor_state_request(
    std::uint8_t node_id,
    const ifoc_SetMotorStateRequest & request);
  bool send_set_pos_target_request(std::uint8_t node_id, const ifoc_SetPosTargetRequest & request);
  bool send_set_ref_frame_request(std::uint8_t node_id, const ifoc_SetRefFrameRequest & request);
  bool send_set_torque_target_request(
    std::uint8_t node_id,
    const ifoc_SetTorqueTargetRequest & request);
  bool send_set_traj_target_request(
    std::uint8_t node_id,
    const ifoc_SetTrajTargetRequest & request);
  bool send_set_vel_target_request(std::uint8_t node_id, const ifoc_SetVelTargetRequest & request);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

std::string format_dronecan_node_state(const DroneCANNodeState & node);

}  // namespace ifoc_control
