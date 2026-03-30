#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "ifoc_control/dronecan/dronecan_param.hpp"

struct ifoc_GetClearErrorResponse;
struct ifoc_GetClearErrorIndexResponse;
struct ifoc_GetCurrentMotionResponse;
struct ifoc_GetEncodersResponse;
struct ifoc_GetOSStatsResponse;
struct ifoc_GetTargetMotionResponse;
struct ifoc_GetTaskStatsResponse;
struct ifoc_SetControlModeResponse;
struct ifoc_SetMotorStateResponse;
struct ifoc_SetRefFrameResponse;

namespace ifoc_control
{

struct DroneCANNodeState;

struct DroneCANCompactFeedbackMessage
{
  std::uint8_t state {0};
  std::uint8_t control_mode {0};
  bool has_error {false};
  bool is_armed {false};
  std::uint16_t output_single_round {0};
  std::int16_t output_velocity_rpm {0};
  std::int16_t phase_q_current_amp {0};
};

struct DroneCANMiscFeedbackMessage
{
  std::uint16_t dc_bus_voltage {0};
  std::int16_t dc_bus_current {0};
  std::int16_t core_temp_celsius {0};
  std::int16_t mosfet_temp_celsius {0};
  std::int16_t motor_temp_celsius {0};
  std::uint8_t rt_task_time_us {0};
};

enum class DroneCANEventType
{
  NewNode,
  NodeHeartbeat,
  NodeInfoUpdated,
  NodeParametersFetched,
  NodeBroadcastReceived,
  NodeResponseReceived,
  NodeOffline
};

// The pointers in these argument structs are only valid for the duration of the callback.
struct DroneCANNewNodeEventArgs
{
  const DroneCANNodeState * node {nullptr};
};

struct DroneCANNodeInfoUpdatedEventArgs
{
  const DroneCANNodeState * node {nullptr};
};

struct DroneCANNodeHeartbeatEventArgs
{
  const DroneCANNodeState * node {nullptr};
};

struct DroneCANNodeParametersFetchedEventArgs
{
  const DroneCANNodeState * node {nullptr};
  const DroneCANParamMap * parameters {nullptr};
};

struct DroneCANNodeBroadcastReceivedEventArgs
{
  std::uint16_t message_id {0};
  const DroneCANCompactFeedbackMessage * compact_feedback {nullptr};
  const DroneCANMiscFeedbackMessage * misc_feedback {nullptr};
};

struct DroneCANNodeResponseReceivedEventArgs
{
  std::uint16_t response_id {0};
  const ifoc_GetClearErrorResponse * get_clear_error {nullptr};
  const ifoc_GetClearErrorIndexResponse * get_clear_error_index {nullptr};
  const ifoc_GetCurrentMotionResponse * get_current_motion {nullptr};
  const ifoc_GetEncodersResponse * get_encoders {nullptr};
  const ifoc_GetOSStatsResponse * get_os_stats {nullptr};
  const ifoc_GetTargetMotionResponse * get_target_motion {nullptr};
  const ifoc_GetTaskStatsResponse * get_task_stats {nullptr};
  const ifoc_SetControlModeResponse * set_control_mode {nullptr};
  const ifoc_SetMotorStateResponse * set_motor_state {nullptr};
  const ifoc_SetRefFrameResponse * set_ref_frame {nullptr};
};

struct DroneCANNodeOfflineEventArgs
{
  const DroneCANNodeState * node {nullptr};
};

using DroneCANEventCallback = std::function<void(std::uint8_t node_id, std::size_t argc, void * argv)>;

}  // namespace ifoc_control
