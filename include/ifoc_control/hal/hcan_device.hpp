#pragma once

#include <string>
#include <vector>

#include "ifoc_control/can/ican_device.hpp"

namespace ifoc_control
{

struct HCANDeviceInfo
{
  std::uint32_t scanned_index {0};
  std::uint32_t device_index {0};
  std::uint32_t channel_index {0};
  std::uint32_t channel_count {1};
  int device_type {-1};
  int device_clock_hz {-1};
  std::string hardware_type {};
  std::string hardware_serial {};
  std::string hardware_version {};
  std::string firmware_version {};
  std::string manufacture_date {};
};

class HCANDevice final : public ICANDevice
{
public:
  HCANDevice() = default;
  ~HCANDevice() override;

  std::vector<HCANDeviceInfo> scan_devices() const;
  bool read_device_info(std::uint32_t scanned_index, HCANDeviceInfo & info) const;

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
  bool open_device();
  bool initialize_channel();
  bool configure_filter();
  bool ensure_device_available();
  void set_last_error(std::string message);

  bool opened_ {false};
  bool initialized_ {false};
  CANDeviceConfig config_ {};
  std::string last_error_;
};

}  // namespace ifoc_control
