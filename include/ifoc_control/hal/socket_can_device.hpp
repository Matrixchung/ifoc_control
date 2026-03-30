#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "ifoc_control/can/ican_device.hpp"

namespace ifoc_control
{

class SocketCANDevice final : public ICANDevice
{
public:
  SocketCANDevice() = default;
  ~SocketCANDevice() override;

  bool initialize(const CANDeviceConfig & config) override;
  bool read(CANFrame & frame, std::chrono::milliseconds timeout) override;
  bool read_batch(
    std::vector<CANFrame> & frames,
    std::size_t max_frames,
    std::chrono::milliseconds timeout) override;
  bool write(const CANFrame & frame, std::chrono::milliseconds timeout) override;
  std::size_t write_batch(
    const std::vector<CANFrame> & frames,
    std::chrono::milliseconds timeout) override;
  void shutdown() override;
  bool is_initialized() const override;
  const CANDeviceConfig & get_config() const override;
  const std::string & get_last_error() const override;

private:
  bool configure_interface(const CANDeviceConfig & config);
  bool open_socket(const CANDeviceConfig & config);
  bool wait_until_ready(bool read_ready, std::chrono::milliseconds timeout) const;
  bool validate_frame(const CANFrame & frame) const;
  void set_last_error(std::string error_message);

  int socket_fd_ {-1};
  CANDeviceConfig config_ {};
  std::string last_error_;
};

}  // namespace ifoc_control
