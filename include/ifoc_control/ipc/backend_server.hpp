#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "ifoc_control/can/can_types.hpp"
#include "ifoc_control/core/motor_controller.hpp"

namespace ifoc_control
{

class BackendServer
{
public:
  BackendServer(MotorController & motor_controller, const BackendServerConfig & config);
  ~BackendServer();

  BackendServer(const BackendServer &) = delete;
  BackendServer & operator=(const BackendServer &) = delete;
  BackendServer(BackendServer &&) = delete;
  BackendServer & operator=(BackendServer &&) = delete;

  bool start();
  void stop();
  bool is_running() const;
  std::string get_last_error() const;

private:
  struct Impl;

  MotorController & motor_controller_;
  BackendServerConfig config_ {};
  mutable std::mutex mutex_ {};
  std::unordered_map<std::uint8_t, Motor> last_motor_snapshot_ {};
  std::atomic<bool> running_ {false};
  std::string last_error_ {};
  std::unique_ptr<Impl> impl_ {};
  std::thread command_rx_thread_ {};
  std::thread telemetry_tx_thread_ {};

  bool start_command_endpoint();
  bool start_telemetry_endpoint();
  void run_command_loop();
  void run_telemetry_loop();
  void publish_topology_snapshot(const std::vector<Motor> & motors);
  void publish_motor_states(const std::vector<Motor> & motors);
  bool topology_changed(const std::vector<Motor> & motors);
  void set_last_error(std::string message);
};

}  // namespace ifoc_control
