#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "ifoc_control/can/ican_device.hpp"
#include "ifoc_control/core/obj_kfifo.hpp"

namespace ifoc_control
{

class CANDeviceWorker
{
public:
  explicit CANDeviceWorker(
    std::unique_ptr<ICANDevice> device,
    std::chrono::milliseconds read_timeout,
    std::chrono::milliseconds write_timeout = std::chrono::milliseconds(1));
  ~CANDeviceWorker();

  void start();
  void stop();

  bool try_pop_received_frame(CANFrame & frame);
  void enqueue_transmit_frame(const CANFrame & frame);
  bool is_running() const;
  std::string get_last_error() const;
  const ICANDevice * get_device() const;

private:
  void read_loop();
  void write_loop();
  void set_last_error(const std::string & error_message);

  std::unique_ptr<ICANDevice> device_;
  ObjKFifo<CANFrame> receive_queue_;
  ObjKFifo<CANFrame> transmit_queue_;
  std::chrono::milliseconds read_timeout_ {1};
  std::chrono::milliseconds write_timeout_ {1};
  std::atomic<bool> running_ {false};
  std::thread read_thread_;
  std::thread write_thread_;
  std::string last_error_;
};

}  // namespace ifoc_control
