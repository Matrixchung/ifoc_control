#include "ifoc_control/core/motor_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string_view>

#include "ifoc/CompactFeedback.h"
#include "ifoc/GetCurrentMotion_response.h"
#include "ifoc/ReferenceFrame.h"
#include "ifoc/MiscFeedback.h"
#include "ifoc/SetControlMode_request.h"
#include "ifoc/SetDebugCmd_request.h"
#include "ifoc/SetMITTarget_request.h"
#include "ifoc/SetMotorState_request.h"
#include "ifoc/SetPosTarget_request.h"
#include "ifoc/SetRefFrame_request.h"
#include "ifoc/SetTorqueTarget_request.h"
#include "ifoc/SetTrajTarget_request.h"
#include "ifoc/SetVelTarget_request.h"
#include <cmath>

namespace ifoc_control
{

namespace
{

constexpr char kMotorNamePrefix[] = "com.ifoc.";
constexpr char kBootloaderMarker[] = "bootloader";
constexpr float kPi = 3.14159265358979323846F;
constexpr float kPi2 = 6.283185307179586476925286766559f;

float normalize_rad(const float rad)
{
    const float a = fmodf(rad, kPi2);
    return a >= 0 ? a : (a + kPi2);
}

}  // namespace

MotorController::MotorController(DroneCANMaster & master)
: master_(master)
{
  register_callbacks();
}

std::vector<Motor> MotorController::get_motors() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return motors_;
}

bool MotorController::set_control_mode(std::uint8_t node_id, std::uint8_t set_mode)
{
  if (!is_motor_writable(node_id)) {
    return false;
  }

  ifoc_SetControlModeRequest request {};
  request.set_mode = set_mode;
  return master_.send_set_control_mode_request(node_id, request);
}

bool MotorController::set_debug_cmd(
  std::uint8_t node_id,
  float phase_a_duty,
  float phase_b_duty,
  float phase_c_duty)
{
  if (!is_motor_writable(node_id)) {
    return false;
  }

  ifoc_SetDebugCmdRequest request {};
  request.phase_a_duty = phase_a_duty;
  request.phase_b_duty = phase_b_duty;
  request.phase_c_duty = phase_c_duty;
  return master_.send_set_debug_cmd_request(node_id, request);
}

bool MotorController::set_mit_target(
  std::uint8_t node_id,
  std::int16_t position_pu,
  std::int16_t velocity_pu,
  std::uint16_t kp_pu,
  std::uint16_t kd_pu,
  std::int16_t torque_pu)
{
  if (!is_motor_writable(node_id)) {
    return false;
  }

  ifoc_SetMITTargetRequest request {};
  request.position_pu = position_pu;
  request.velocity_pu = velocity_pu;
  request.kp_pu = kp_pu;
  request.kd_pu = kd_pu;
  request.torque_pu = torque_pu;
  return master_.send_set_mit_target_request(node_id, request);
}

bool MotorController::set_motor_state(std::uint8_t node_id, std::uint8_t set_state)
{
  if (!is_motor_writable(node_id)) {
    return false;
  }

  ifoc_SetMotorStateRequest request {};
  request.set_state = set_state;
  return master_.send_set_motor_state_request(node_id, request);
}

bool MotorController::set_pos_target(
  std::uint8_t node_id,
  float target,
  std::int16_t velocity_pu,
  std::int16_t torque_pu,
  bool relative,
  bool rel_curr_based,
  bool vel_tor_ff)
{
  if (!is_motor_writable(node_id)) {
    return false;
  }

  ifoc_SetPosTargetRequest request {};
  request.target = target;
  request.velocity_pu = velocity_pu;
  request.torque_pu = torque_pu;
  request.relative = relative;
  request.rel_curr_based = rel_curr_based;
  request.vel_tor_ff = vel_tor_ff;
  return master_.send_set_pos_target_request(node_id, request);
}

bool MotorController::set_ref_frame(
  std::uint8_t node_id,
  std::uint8_t reference,
  bool torque_unit,
  std::uint8_t speed_unit,
  std::uint8_t pos_unit)
{
  if (!is_motor_writable(node_id)) {
    return false;
  }

  ifoc_SetRefFrameRequest request {};
  request.set_ref.reference = reference;
  request.set_ref.torque_unit = torque_unit;
  request.set_ref.speed_unit = speed_unit;
  request.set_ref.pos_unit = pos_unit;
  return master_.send_set_ref_frame_request(node_id, request);
}

bool MotorController::set_torque_target(std::uint8_t node_id, float target)
{
  if (!is_motor_writable(node_id)) {
    return false;
  }

  ifoc_SetTorqueTargetRequest request {};
  request.target = target;
  return master_.send_set_torque_target_request(node_id, request);
}

bool MotorController::set_traj_target(
  std::uint8_t node_id,
  float target,
  bool relative,
  bool rel_curr_based,
  bool s_curve)
{
  if (!is_motor_writable(node_id)) {
    return false;
  }

  ifoc_SetTrajTargetRequest request {};
  request.target = target;
  request.relative = relative;
  request.rel_curr_based = rel_curr_based;
  request.s_curve = s_curve;
  return master_.send_set_traj_target_request(node_id, request);
}

bool MotorController::set_vel_target(
  std::uint8_t node_id,
  float target,
  std::int16_t torque_pu,
  bool torque_ff)
{
  if (!is_motor_writable(node_id)) {
    return false;
  }

  ifoc_SetVelTargetRequest request {};
  request.target = target;
  request.torque_pu = torque_pu;
  request.torque_ff = torque_ff;
  return master_.send_set_vel_target_request(node_id, request);
}

void MotorController::register_callbacks()
{
  master_.register_event_callback(
    DroneCANEventType::NodeHeartbeat,
    [this](std::uint8_t node_id, std::size_t argc, void * argv) {
      on_node_heartbeat(node_id, argc, argv);
    });
  master_.register_event_callback(
    DroneCANEventType::NodeParametersFetched,
    [this](std::uint8_t node_id, std::size_t argc, void * argv) {
      on_node_parameters_fetched(node_id, argc, argv);
    });
  master_.register_event_callback(
    DroneCANEventType::NodeBroadcastReceived,
    [this](std::uint8_t node_id, std::size_t argc, void * argv) {
      on_node_broadcast_received(node_id, argc, argv);
    });
  master_.register_event_callback(
    DroneCANEventType::NodeResponseReceived,
    [this](std::uint8_t node_id, std::size_t argc, void * argv) {
      on_node_response_received(node_id, argc, argv);
    });
  master_.register_event_callback(
    DroneCANEventType::NodeOffline,
    [this](std::uint8_t node_id, std::size_t argc, void * argv) {
      on_node_offline(node_id, argc, argv);
    });
}

void MotorController::on_node_heartbeat(std::uint8_t, std::size_t argc, void * argv)
{
  if (argc != 1U || argv == nullptr) {
    return;
  }

  const auto * args = static_cast<const DroneCANNodeHeartbeatEventArgs *>(argv);
  if (args->node == nullptr || !is_supported_motor_node(*args->node)) {
    return;
  }

  bool needs_initialization = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto uuid = make_uuid(args->node->info);
    auto iterator = find_motor(args->node->node_id);
    if (iterator == motors_.end()) {
      motors_.push_back(build_motor(*args->node));
      needs_initialization = true;
    } else if (iterator->uuid == uuid) {
      iterator->uptime_sec = args->node->uptime_sec;
      needs_initialization = !iterator->current_motion_received;
    } else {
      *iterator = build_motor(*args->node);
      needs_initialization = true;
    }
  }

  if (needs_initialization) {
    initialize_motor(args->node->node_id);
  }
}

void MotorController::on_node_parameters_fetched(std::uint8_t node_id, std::size_t argc, void * argv)
{
  if (argc != 1U || argv == nullptr) {
    return;
  }

  const auto * args = static_cast<const DroneCANNodeParametersFetchedEventArgs *>(argv);
  if (args->parameters == nullptr) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  auto iterator = find_motor(node_id);
  if (iterator == motors_.end()) {
    return;
  }

  iterator->parameters = *args->parameters;
  update_param_available(*iterator);
}

void MotorController::on_node_broadcast_received(std::uint8_t node_id, std::size_t argc, void * argv)
{
  if (argc != 1U || argv == nullptr) {
    return;
  }

  const auto * args = static_cast<const DroneCANNodeBroadcastReceivedEventArgs *>(argv);
  std::lock_guard<std::mutex> lock(mutex_);
  auto iterator = find_motor(node_id);
  if (iterator == motors_.end()) {
    return;
  }

  if (args->message_id == IFOC_COMPACTFEEDBACK_ID && args->compact_feedback != nullptr) {
    iterator->state.state = args->compact_feedback->state;
    iterator->state.control_mode = args->compact_feedback->control_mode;
    iterator->state.has_error = args->compact_feedback->has_error;
    iterator->state.is_armed = args->compact_feedback->is_armed;
    if(iterator->current_motion_received)
    {
        const float last_output_single_round_rad = iterator->state.output_single_round_rad;
        iterator->state.output_single_round_rad =
            static_cast<float>(args->compact_feedback->output_single_round) * 0.0055F * kPi / 180.0F;
        iterator->state.output_single_round_rad = normalize_rad(iterator->state.output_single_round_rad);
        if (last_output_single_round_rad >= 0.0F) 
        {
            float delta = iterator->state.output_single_round_rad - last_output_single_round_rad;
            if (delta > kPi) {
                iterator->state.output_full_rotations--;
                delta -= kPi2;
            } else if (delta < -kPi) {
                iterator->state.output_full_rotations++;
                delta += kPi2;
            }
            iterator->state.output_multi_round_rad =
                static_cast<double>(iterator->state.output_full_rotations) * static_cast<double>(kPi2) +
                static_cast<double>(iterator->state.output_single_round_rad);
        }
        else
        {
            infer_output_full_rotations(iterator->state);
            iterator->state.output_multi_round_rad =
                static_cast<double>(iterator->state.output_full_rotations) * static_cast<double>(kPi2) +
                static_cast<double>(iterator->state.output_single_round_rad);
        }
    }

    // if (!iterator->param_available) {
    //   iterator->state.q_axis_current = 0.0F;
    //   iterator->state.output_velocity_rpm = 0.0F;
    //   iterator->state.output_torque_nm = 0.0F;
    //   return;
    // }

    const auto * deduction_ratio = find_float_parameter(iterator->parameters, "motor.deduction_ratio");
    const auto * max_current = find_float_parameter(iterator->parameters, "motor.max_current");
    const auto * max_output_speed_rpm =
      find_float_parameter(iterator->parameters, "motor.max_output_speed_rpm");
    const auto * torque_constant = find_float_parameter(iterator->parameters, "motor.torque_constant");

    if(max_output_speed_rpm)
    {
        const float velocity_scale =
            IFOC_COMPACTFEEDBACK_RPM_AMP_RANGE_RATIO * (*max_output_speed_rpm) * 2.0F / 65535.0F;
        iterator->state.output_velocity_rpm =
            static_cast<float>(args->compact_feedback->output_velocity_rpm) * velocity_scale;
    }
    else iterator->state.output_velocity_rpm = 0.0F;

    if(max_current)
    {
        const float current_scale =
            IFOC_COMPACTFEEDBACK_RPM_AMP_RANGE_RATIO * (*max_current) * 2.0F / 65535.0F;
        const float phase_q_current_amp =
            static_cast<float>(args->compact_feedback->phase_q_current_amp) * current_scale;
        iterator->state.q_axis_current = phase_q_current_amp;
        if(deduction_ratio && torque_constant)
        {
            iterator->state.output_torque_nm =
                phase_q_current_amp * (*torque_constant) * (*deduction_ratio);
        }
        else iterator->state.output_torque_nm = 0.0f;
    }
    else
    {
        iterator->state.q_axis_current = 0.0f;
        iterator->state.output_torque_nm = 0.0f;
    }
    
    return;
  }

  if (args->message_id == IFOC_MISCFEEDBACK_ID && args->misc_feedback != nullptr) {
    iterator->state.core_temp_celsius = args->misc_feedback->core_temp_celsius;
    iterator->state.mosfet_temp_celsius = args->misc_feedback->mosfet_temp_celsius;
    iterator->state.motor_temp_celsius = args->misc_feedback->motor_temp_celsius;
    iterator->state.rt_task_time_us = args->misc_feedback->rt_task_time_us;
    iterator->state.dc_bus_voltage =
      static_cast<float>(args->misc_feedback->dc_bus_voltage) * IFOC_MISCFEEDBACK_VOLT_PER_LSB;
    iterator->state.dc_bus_current =
      static_cast<float>(args->misc_feedback->dc_bus_current) * IFOC_MISCFEEDBACK_AMPERE_PER_LSB;
  }
}

void MotorController::on_node_offline(std::uint8_t node_id, std::size_t argc, void * argv)
{
  (void)argc;
  (void)argv;

  std::lock_guard<std::mutex> lock(mutex_);
  motors_.erase(
    std::remove_if(
      motors_.begin(),
      motors_.end(),
      [node_id](const Motor & motor) { return motor.node_id == node_id; }),
    motors_.end());
}

void MotorController::on_node_response_received(std::uint8_t node_id, std::size_t argc, void * argv)
{
  if (argc != 1U || argv == nullptr) {
    return;
  }

  const auto * args = static_cast<const DroneCANNodeResponseReceivedEventArgs *>(argv);
  if (
    args->response_id != IFOC_GETCURRENTMOTION_RESPONSE_ID ||
    args->get_current_motion == nullptr)
  {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  auto iterator = find_motor(node_id);
  if (iterator == motors_.end()) {
    return;
  }

  iterator->current_motion_received = true;
  iterator->state.output_multi_round_rad =
    static_cast<double>(args->get_current_motion->current.pos) * static_cast<double>(kPi) / 180.0;
  infer_output_full_rotations(iterator->state);
  update_param_available(*iterator);
}

bool MotorController::is_supported_motor_node(const DroneCANNodeState & node)
{
  if (!node.info.available || node.info.name.empty()) {
    return false;
  }

  const std::string_view name = node.info.name;
  if (name.rfind(kMotorNamePrefix, 0) != 0) {
    return false;
  }

  return name.find(kBootloaderMarker) == std::string_view::npos;
}

std::uint32_t MotorController::make_uuid(const DroneCANNodeInfo & info)
{
  std::uint32_t uuid = 0;
  std::memcpy(&uuid, info.unique_id.data(), sizeof(uuid));
  return uuid;
}

std::string MotorController::make_motor_name(const DroneCANNodeInfo & info)
{
  return info.name.substr(std::char_traits<char>::length(kMotorNamePrefix));
}

std::string MotorController::make_sw_version(const DroneCANNodeInfo & info)
{
  char buffer[32] = {};
  std::snprintf(
    buffer,
    sizeof(buffer),
    "%u.%u.%x",
    info.software_major,
    info.software_minor,
    info.software_vcs_commit);
  return std::string(buffer);
}

bool MotorController::has_required_parameters(const DroneCANParamMap & parameters)
{
  const auto * deduction_ratio = find_float_parameter(parameters, "motor.deduction_ratio");
  const auto * max_current = find_float_parameter(parameters, "motor.max_current");
  const auto * max_output_speed_rpm = find_float_parameter(parameters, "motor.max_output_speed_rpm");
  const auto * torque_constant_valid = find_bool_parameter(parameters, "motor.torque_constant_valid");
  const auto * torque_constant = find_float_parameter(parameters, "motor.torque_constant");

  return
    deduction_ratio != nullptr &&
    *deduction_ratio >= 1.0F &&
    max_current != nullptr &&
    max_output_speed_rpm != nullptr &&
    torque_constant_valid != nullptr &&
    *torque_constant_valid &&
    torque_constant != nullptr &&
    *torque_constant > 0.0F;
}

void MotorController::infer_output_full_rotations(MotorState & state)
{
  if (state.output_single_round_rad < 0.0F) {
    return;
  }

  const double estimated_rotations =
    (state.output_multi_round_rad - static_cast<double>(state.output_single_round_rad)) /
    static_cast<double>(kPi2);
  state.output_full_rotations = static_cast<int>(std::llround(estimated_rotations));
}

const float * MotorController::find_float_parameter(const DroneCANParamMap & parameters, const char * name)
{
  const auto iterator = parameters.find(name);
  if (iterator == parameters.end() || iterator->second.first != DroneCANParamType::Real) {
    return nullptr;
  }

  return std::get_if<float>(&iterator->second.second);
}

const bool * MotorController::find_bool_parameter(const DroneCANParamMap & parameters, const char * name)
{
  const auto iterator = parameters.find(name);
  if (iterator == parameters.end() || iterator->second.first != DroneCANParamType::Boolean) {
    return nullptr;
  }

  return std::get_if<bool>(&iterator->second.second);
}

Motor MotorController::build_motor(const DroneCANNodeState & node)
{
  Motor motor {};
  motor.node_id = node.node_id;
  motor.uptime_sec = node.uptime_sec;
  motor.uuid = make_uuid(node.info);
  motor.name = make_motor_name(node.info);
  motor.sw_version = make_sw_version(node.info);
  motor.parameters = node.parameters;
  update_param_available(motor);
  return motor;
}

std::vector<Motor>::iterator MotorController::find_motor(std::uint8_t node_id)
{
  return std::find_if(
    motors_.begin(),
    motors_.end(),
      [node_id](const Motor & motor) { return motor.node_id == node_id; });
}

bool MotorController::is_motor_writable(std::uint8_t node_id) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto iterator = std::find_if(
    motors_.begin(),
    motors_.end(),
    [node_id](const Motor & motor) { return motor.node_id == node_id; });
  return iterator != motors_.end() && iterator->param_available;
}

void MotorController::update_param_available(Motor & motor)
{
  motor.param_available =
    has_required_parameters(motor.parameters) &&
    motor.current_motion_received;
}

void MotorController::initialize_motor(std::uint8_t node_id)
{
  ifoc_SetRefFrameRequest request {};
  request.set_ref.reference = IFOC_REFERENCEFRAME_REFERENCE_OUTPUT;
  request.set_ref.torque_unit = IFOC_REFERENCEFRAME_TORQUE_UNIT_AMP;
  request.set_ref.speed_unit = IFOC_REFERENCEFRAME_SPEED_UNIT_RPM;
  request.set_ref.pos_unit = IFOC_REFERENCEFRAME_POS_UNIT_DEG;
  (void)master_.send_set_ref_frame_request(node_id, request);
  (void)master_.send_get_current_motion_request(node_id);
}

}  // namespace ifoc_control
