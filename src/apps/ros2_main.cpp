#include <atomic>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "ifoc_control/config/runtime_config_loader.hpp"
#include "ifoc_control/core/can_device_worker.hpp"
#include "ifoc_control/core/motor_controller.hpp"
#include "ifoc_control/dronecan/dronecan_master.hpp"
#include "ifoc_control/hal/can_device_factory.hpp"
#include "ifoc_control/hal/hcan_device.hpp"

namespace ifoc_control
{

namespace
{

void log_hcan_scan_report(rclcpp::Logger logger, const HCANDevice & device)
{
  const auto devices = device.scan_devices();
  RCLCPP_INFO(logger, "HCAN scan result: %zu device entries found", devices.size());
  for (const auto & info : devices) {
    RCLCPP_INFO(
      logger,
      "scanned_index=%u device_index=%u channel_index=%u channels=%u type=%d clock=%d HW_Type=%s SN=%s HW_Ver=%s FW_Ver=%s MF_Date=%s",
      info.scanned_index,
      info.device_index,
      info.channel_index,
      info.channel_count,
      info.device_type,
      info.device_clock_hz,
      info.hardware_type.c_str(),
      info.hardware_serial.c_str(),
      info.hardware_version.c_str(),
      info.firmware_version.c_str(),
      info.manufacture_date.c_str());
  }
}

}  // namespace

class CANReaderNode final : public rclcpp::Node
{
public:
  CANReaderNode()
  : Node("ifoc_control"),
    running_(true)
  {
    runtime_config_ = load_runtime_config();
    RCLCPP_INFO(get_logger(), "Loaded runtime config from %s", runtime_config_.config_path.c_str());

    std::string factory_error;
    if (runtime_config_.can.backend == CANBackend::HCAN) {
      auto hcan_device = std::make_unique<HCANDevice>();
      log_hcan_scan_report(get_logger(), *hcan_device);
      device_ = std::move(hcan_device);
    } else {
      device_ = create_can_device(runtime_config_.can.backend, factory_error);
    }

    if (device_ == nullptr) {
      throw std::runtime_error("Failed to create CAN backend: " + factory_error);
    }

    if (!device_->initialize(runtime_config_.can)) {
      throw std::runtime_error("Failed to initialize CAN device: " + device_->get_last_error());
    }

    dronecan_master_ = std::make_unique<DroneCANMaster>(
      DroneCANMasterConfig {
        runtime_config_.dronecan.master_node_id,
        runtime_config_.can.enable_can_fd});
    motor_controller_ = std::make_unique<MotorController>(*dronecan_master_);
    dronecan_master_->register_event_callback(
      DroneCANEventType::NewNode,
      [this](std::uint8_t node_id, std::size_t argc, void * argv) {
        if (argc != 1U || argv == nullptr) {
          return;
        }

        RCLCPP_INFO(get_logger(), "DroneCAN node online: node=%u", node_id);
      });
    dronecan_master_->register_event_callback(
      DroneCANEventType::NodeInfoUpdated,
      [this](std::uint8_t node_id, std::size_t argc, void * argv) {
        (void)node_id;

        if (argc != 1U || argv == nullptr) {
          return;
        }

        const auto * args = static_cast<const DroneCANNodeInfoUpdatedEventArgs *>(argv);
        if (args->node == nullptr) {
          return;
        }

        const auto message = format_dronecan_node_state(*args->node);
        RCLCPP_INFO(get_logger(), "DroneCAN node info updated: %s", message.c_str());
      });
    dronecan_master_->register_event_callback(
      DroneCANEventType::NodeParametersFetched,
      [this](std::uint8_t node_id, std::size_t argc, void * argv) {
        if (argc != 1U || argv == nullptr) {
          return;
        }

        const auto * args = static_cast<const DroneCANNodeParametersFetchedEventArgs *>(argv);
        if (args->parameters == nullptr) {
          return;
        }

        RCLCPP_INFO(get_logger(), "DroneCAN node parameters fetched: node=%u", node_id);
        for (const auto & [name, entry] : *args->parameters) {
          const auto type = to_string(entry.first);
          const auto value = format_dronecan_param_value(entry.second);
          RCLCPP_INFO(
            get_logger(),
            "  %s [%s] = %s",
            name.c_str(),
            type.c_str(),
            value.c_str());
        }
      });
    dronecan_master_->register_event_callback(
      DroneCANEventType::NodeOffline,
      [this](std::uint8_t node_id, std::size_t argc, void * argv) {
        if (argc != 1U || argv == nullptr) {
          return;
        }

        RCLCPP_INFO(get_logger(), "DroneCAN node offline: node=%u", node_id);
      });
    worker_ = std::make_unique<CANDeviceWorker>(std::move(device_), runtime_config_.poll_timeout);
    worker_->start();
    dronecan_master_->start(*worker_);
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() { monitor_runtime(); });
  }

  ~CANReaderNode() override
  {
    running_.store(false);
    if (dronecan_master_ != nullptr) {
      dronecan_master_->stop();
    }
    if (worker_ != nullptr) {
      worker_->stop();
    }
  }

private:
  void monitor_runtime()
  {
    if (!running_.load() || worker_ == nullptr || dronecan_master_ == nullptr) {
      return;
    }

    static bool logged_startup = false;
    if (!logged_startup) {
      logged_startup = true;
      const auto * device = worker_->get_device();
      if (device != nullptr) {
        RCLCPP_INFO(
          get_logger(),
          "Running DroneCAN master with backend %s at %u bps, master_node_id=%u",
          runtime_config_.can.backend == CANBackend::HCAN ? "hcan" : "socketcan",
          device->get_config().bitrate,
          runtime_config_.dronecan.master_node_id);
      }
    }

    const auto worker_error = worker_->get_last_error();
    if (!worker_error.empty() && worker_error != last_worker_error_) {
      last_worker_error_ = worker_error;
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "CAN worker warning: %s",
        worker_error.c_str());
    }

    const auto master_error = dronecan_master_->get_last_error();
    if (!master_error.empty() && master_error != last_master_error_) {
      last_master_error_ = master_error;
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "DroneCAN warning: %s",
        master_error.c_str());
    }
  }

  RuntimeConfig runtime_config_ {};
  std::unique_ptr<ICANDevice> device_ {};
  std::unique_ptr<CANDeviceWorker> worker_ {};
  std::unique_ptr<DroneCANMaster> dronecan_master_ {};
  std::unique_ptr<MotorController> motor_controller_ {};
  std::atomic<bool> running_;
  rclcpp::TimerBase::SharedPtr timer_ {};
  std::string last_worker_error_ {};
  std::string last_master_error_ {};
};

}  // namespace ifoc_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<ifoc_control::CANReaderNode>();
    rclcpp::spin(node);
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(rclcpp::get_logger("ifoc_control"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
