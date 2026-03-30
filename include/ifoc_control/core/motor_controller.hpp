#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "ifoc_control/dronecan/dronecan_master.hpp"

namespace ifoc_control
{

struct MotorState
{
  std::uint8_t state {0};
  std::uint8_t control_mode {0};
  bool has_error {false};
  bool is_armed {false};
  std::uint8_t rt_task_time_us {0};
  std::int16_t core_temp_celsius {0};
  std::int16_t mosfet_temp_celsius {0};
  std::int16_t motor_temp_celsius {0};
  float q_axis_current {0.0F};
  float dc_bus_voltage {0.0F};
  float dc_bus_current {0.0F};
  float output_single_round_rad {-1.0F};
  float output_velocity_rpm {0.0F};
  float output_torque_nm {0.0F};
  int output_full_rotations {0};
  double output_multi_round_rad {0.0};
};

struct Motor
{
  std::uint8_t node_id {0};
  std::uint32_t uptime_sec {0};
  std::uint32_t uuid {0};
  std::string name {};
  std::string sw_version {};
  DroneCANParamMap parameters {};
  bool current_motion_received {false};
  bool param_available {false};
  MotorState state {};
};

class MotorController
{
public:
  explicit MotorController(DroneCANMaster & master);

  std::vector<Motor> get_motors() const;
  bool set_control_mode(std::uint8_t node_id, std::uint8_t set_mode);
  bool set_debug_cmd(
    std::uint8_t node_id,
    float phase_a_duty,
    float phase_b_duty,
    float phase_c_duty);
  bool set_mit_target(
    std::uint8_t node_id,
    std::int16_t position_pu,
    std::int16_t velocity_pu,
    std::uint16_t kp_pu,
    std::uint16_t kd_pu,
    std::int16_t torque_pu);
  bool set_motor_state(std::uint8_t node_id, std::uint8_t set_state);
  bool set_pos_target(
    std::uint8_t node_id,
    float target,
    std::int16_t velocity_pu,
    std::int16_t torque_pu,
    bool relative,
    bool rel_curr_based,
    bool vel_tor_ff);
  bool set_ref_frame(
    std::uint8_t node_id,
    std::uint8_t reference,
    bool torque_unit,
    std::uint8_t speed_unit,
    std::uint8_t pos_unit);
  bool set_torque_target(std::uint8_t node_id, float target);
  bool set_traj_target(
    std::uint8_t node_id,
    float target,
    bool relative,
    bool rel_curr_based,
    bool s_curve);
  bool set_vel_target(
    std::uint8_t node_id,
    float target,
    std::int16_t torque_pu,
    bool torque_ff);

private:
  void register_callbacks();
  void on_node_heartbeat(std::uint8_t node_id, std::size_t argc, void * argv);
  void on_node_parameters_fetched(std::uint8_t node_id, std::size_t argc, void * argv);
  void on_node_broadcast_received(std::uint8_t node_id, std::size_t argc, void * argv);
  void on_node_response_received(std::uint8_t node_id, std::size_t argc, void * argv);
  void on_node_offline(std::uint8_t node_id, std::size_t argc, void * argv);

  static bool is_supported_motor_node(const DroneCANNodeState & node);
  static std::uint32_t make_uuid(const DroneCANNodeInfo & info);
  static std::string make_motor_name(const DroneCANNodeInfo & info);
  static std::string make_sw_version(const DroneCANNodeInfo & info);
  static bool has_required_parameters(const DroneCANParamMap & parameters);
  static void infer_output_full_rotations(MotorState & state);
  static const float * find_float_parameter(const DroneCANParamMap & parameters, const char * name);
  static const bool * find_bool_parameter(const DroneCANParamMap & parameters, const char * name);
  static void update_param_available(Motor & motor);
  static Motor build_motor(const DroneCANNodeState & node);

  std::vector<Motor>::iterator find_motor(std::uint8_t node_id);
  bool is_motor_writable(std::uint8_t node_id) const;
  void initialize_motor(std::uint8_t node_id);

  DroneCANMaster & master_;
  mutable std::mutex mutex_ {};
  std::vector<Motor> motors_ {};
};

}  // namespace ifoc_control
