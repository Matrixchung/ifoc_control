#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include "ifoc_control/config/runtime_config_loader.hpp"
#include "ifoc_control/core/can_device_worker.hpp"
#include "ifoc_control/core/motor_controller.hpp"
#include "ifoc_control/dronecan/dronecan_master.hpp"
#include "ifoc_control/ipc/backend_server.hpp"
#include "ifoc_control/hal/can_device_factory.hpp"
#include "ifoc_control/hal/hcan_device.hpp"

namespace
{

volatile std::sig_atomic_t g_running = 1;

void signal_handler(int)
{
  g_running = 0;
}

void print_hcan_scan_report(const ifoc_control::HCANDevice & device)
{
  const auto devices = device.scan_devices();
  std::cout << "HCAN scan result: " << devices.size() << " device entries found\n";
  for (const auto & info : devices) {
    std::cout << "  scanned_index=" << info.scanned_index
              << " device_index=" << info.device_index
              << " channel_index=" << info.channel_index
              << " channels=" << info.channel_count
              << " type=" << info.device_type
              << " clock=" << info.device_clock_hz
              << " HW_Type=" << info.hardware_type
              << " SN=" << info.hardware_serial
              << " HW_Ver=" << info.hardware_version
              << " FW_Ver=" << info.firmware_version
              << " MF_Date=" << info.manufacture_date << '\n';
  }
}

void on_new_node(std::uint8_t node_id, std::size_t argc, void * argv)
{
  if (argc != 1U || argv == nullptr) {
    return;
  }

  std::cout << "DroneCAN node online: node=" << static_cast<int>(node_id) << '\n';
}

void on_node_offline(std::uint8_t node_id, std::size_t argc, void * argv)
{
  if (argc != 1U || argv == nullptr) {
    return;
  }

  std::cout << "DroneCAN node offline: node=" << static_cast<int>(node_id) << '\n';
}

std::string format_motor_summary(const ifoc_control::Motor & motor)
{
  std::ostringstream stream;
  stream << "node_id=" << static_cast<int>(motor.node_id)
         << " name=" << motor.name
         << " " << motor.state.output_multi_round_rad
         << " " << motor.state.output_velocity_rpm 
         << " " << motor.state.dc_bus_voltage;
  return stream.str();
}

}  // namespace

int main(int, char **)
{
  std::cout << std::unitbuf;

  ifoc_control::RuntimeConfig runtime_config;
  try {
    runtime_config = ifoc_control::load_runtime_config();
  } catch (const std::exception & exception) {
    std::cerr << "Failed to load config.yaml: " << exception.what() << '\n';
    return 1;
  }

  std::cout << "Loaded runtime config from " << runtime_config.config_path << '\n';

  std::unique_ptr<ifoc_control::ICANDevice> device;
  std::string factory_error;
  if (runtime_config.can.backend == ifoc_control::CANBackend::HCAN) {
    auto hcan_device = std::make_unique<ifoc_control::HCANDevice>();
    print_hcan_scan_report(*hcan_device);
    device = std::move(hcan_device);
  } else {
    device = ifoc_control::create_can_device(runtime_config.can.backend, factory_error);
  }

  if (device == nullptr) {
    std::cerr << "Failed to create CAN backend: " << factory_error << '\n';
    return 1;
  }

  if (!device->initialize(runtime_config.can)) {
    std::cerr << "Failed to initialize CAN device: " << device->get_last_error() << '\n';
    return 1;
  }

  ifoc_control::CANDeviceWorker worker(std::move(device), runtime_config.poll_timeout);
  ifoc_control::DroneCANMaster master(
    ifoc_control::DroneCANMasterConfig {
      runtime_config.dronecan.master_node_id,
      runtime_config.can.enable_can_fd});
  ifoc_control::MotorController motor_controller(master);
  ifoc_control::BackendServer backend_server(
    motor_controller,
    runtime_config.backend_server);
  master.register_event_callback(ifoc_control::DroneCANEventType::NewNode, on_new_node);
  master.register_event_callback(ifoc_control::DroneCANEventType::NodeOffline, on_node_offline);
  worker.start();
  master.start(worker);
  if (!backend_server.start()) {
    std::cerr << "Failed to start BackendServer: " << backend_server.get_last_error() << '\n';
    master.stop();
    worker.stop();
    return 1;
  }

  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  std::cout << "Running DroneCAN master with backend "
            << (runtime_config.can.backend == ifoc_control::CANBackend::HCAN ? "hcan" : "socketcan")
            << " at " << runtime_config.can.bitrate
            << " bps, master_node_id=" << static_cast<int>(runtime_config.dronecan.master_node_id)
            << '\n';

  std::string last_worker_error;
  std::string last_master_error;
  auto next_motor_report_at = std::chrono::steady_clock::now();

  while (g_running != 0) {
    const auto now = std::chrono::steady_clock::now();

    const auto worker_error = worker.get_last_error();
    if (!worker_error.empty() && worker_error != last_worker_error) {
      last_worker_error = worker_error;
      std::cerr << "CAN worker warning: " << worker_error << '\n';
    }

    const auto master_error = master.get_last_error();
    if (!master_error.empty() && master_error != last_master_error) {
      last_master_error = master_error;
      std::cerr << "DroneCAN warning: " << master_error << '\n';
    }

    // if (now >= next_motor_report_at) {
    //   const auto motors = motor_controller.get_motors();
    //   if (!motors.empty()) 
    //   {
    //     for (const auto & motor : motors) {
    //       std::cout << format_motor_summary(motor) << '\n';
    //     }
    //     std::cout << '\n';
    //   }
    //   next_motor_report_at = now + std::chrono::milliseconds(100);
    // }

    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  backend_server.stop();
  master.stop();
  worker.stop();
  return 0;
}
