#pragma once

#include <cstddef>
#include <cstdint>

namespace ifoc_control
{

constexpr std::uint32_t kBackendFrameMagic = 0x434F4649U;  // "IFOC"
constexpr std::uint16_t kBackendProtocolVersion = 1U;
constexpr std::size_t kBackendMotorNameCapacity = 64U;
constexpr std::size_t kBackendMotorVersionCapacity = 32U;

enum class BackendFrameType : std::uint16_t
{
  TopologySnapshot = 1,
  MotorState = 2,
  PingRequest = 10,
  PingResponse = 11,
  ListMotorsRequest = 12,
  CommandStatus = 13,
  SetControlMode = 100,
  SetDebugCmd = 101,
  SetMITTarget = 102,
  SetMotorState = 103,
  SetPosTarget = 104,
  SetRefFrame = 105,
  SetTorqueTarget = 106,
  SetTrajTarget = 107,
  SetVelTarget = 108
};

#pragma pack(push, 1)

struct BackendFrameHeader
{
  std::uint32_t magic {kBackendFrameMagic};
  std::uint16_t version {kBackendProtocolVersion};
  std::uint16_t type {0};
  std::uint32_t payload_size {0};
};

struct BackendTopologySnapshotHeader
{
  std::uint32_t count {0};
};

struct BackendPingRequest
{
  std::uint64_t client_time_us {0};
};

struct BackendPingResponse
{
  std::uint64_t client_time_us {0};
  std::uint64_t server_time_us {0};
};

struct BackendListMotorsRequest
{
  std::uint8_t reserved {0};
};

struct BackendCommandStatus
{
  std::uint16_t request_type {0};
  std::uint8_t node_id {0};
  std::uint8_t ok {0};
};

struct BackendMotorDescriptorWire
{
  std::uint8_t node_id {0};
  std::uint32_t uptime_sec {0};
  std::uint32_t uuid {0};
  std::uint8_t param_available {0};
  char name[kBackendMotorNameCapacity] {};
  char sw_version[kBackendMotorVersionCapacity] {};
};

struct BackendMotorStateWire
{
  std::uint8_t node_id {0};
  std::uint32_t uuid {0};
  std::uint32_t uptime_sec {0};
  std::uint8_t state {0};
  std::uint8_t control_mode {0};
  std::uint8_t has_error {0};
  std::uint8_t is_armed {0};
  std::uint8_t rt_task_time_us {0};
  std::int16_t core_temp_celsius {0};
  std::int16_t mosfet_temp_celsius {0};
  std::int16_t motor_temp_celsius {0};
  float q_axis_current {0.0F};
  float dc_bus_voltage {0.0F};
  float dc_bus_current {0.0F};
  float output_single_round_rad {0.0F};
  float output_velocity_rpm {0.0F};
  float output_torque_nm {0.0F};
  std::int32_t output_full_rotations {0};
  double output_multi_round_rad {0.0};
};

struct BackendSetControlModeCommand
{
  std::uint8_t node_id {0};
  std::uint8_t set_mode {0};
};

struct BackendSetDebugCmdCommand
{
  std::uint8_t node_id {0};
  float phase_a_duty {0.0F};
  float phase_b_duty {0.0F};
  float phase_c_duty {0.0F};
};

struct BackendSetMITTargetCommand
{
  std::uint8_t node_id {0};
  std::int16_t position_pu {0};
  std::int16_t velocity_pu {0};
  std::uint16_t kp_pu {0};
  std::uint16_t kd_pu {0};
  std::int16_t torque_pu {0};
};

struct BackendSetMotorStateCommand
{
  std::uint8_t node_id {0};
  std::uint8_t set_state {0};
};

struct BackendSetPosTargetCommand
{
  std::uint8_t node_id {0};
  float target {0.0F};
  std::int16_t velocity_pu {0};
  std::int16_t torque_pu {0};
  std::uint8_t relative {0};
  std::uint8_t rel_curr_based {0};
  std::uint8_t vel_tor_ff {0};
};

struct BackendSetRefFrameCommand
{
  std::uint8_t node_id {0};
  std::uint8_t reference {0};
  std::uint8_t torque_unit {0};
  std::uint8_t speed_unit {0};
  std::uint8_t pos_unit {0};
};

struct BackendSetTorqueTargetCommand
{
  std::uint8_t node_id {0};
  float target {0.0F};
};

struct BackendSetTrajTargetCommand
{
  std::uint8_t node_id {0};
  float target {0.0F};
  std::uint8_t relative {0};
  std::uint8_t rel_curr_based {0};
  std::uint8_t s_curve {0};
};

struct BackendSetVelTargetCommand
{
  std::uint8_t node_id {0};
  float target {0.0F};
  std::int16_t torque_pu {0};
  std::uint8_t torque_ff {0};
};

#pragma pack(pop)

}  // namespace ifoc_control
