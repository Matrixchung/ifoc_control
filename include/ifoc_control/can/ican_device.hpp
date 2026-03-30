#pragma once

#include <chrono>
#include <cstddef>
#include <string>
#include <vector>

#include "ifoc_control/can/can_types.hpp"

namespace ifoc_control
{

class ICANDevice
{
public:
  virtual ~ICANDevice() = default;

  virtual bool initialize(const CANDeviceConfig & config) = 0;
  virtual bool read(CANFrame & frame, std::chrono::milliseconds timeout) = 0;
  virtual bool read_batch(
    std::vector<CANFrame> & frames,
    std::size_t max_frames,
    std::chrono::milliseconds timeout) = 0;
  virtual bool write(const CANFrame & frame, std::chrono::milliseconds timeout) = 0;
  virtual std::size_t write_batch(
    const std::vector<CANFrame> & frames,
    std::chrono::milliseconds timeout) = 0;
  virtual void shutdown() = 0;
  virtual bool is_initialized() const = 0;
  virtual const CANDeviceConfig & get_config() const = 0;
  virtual const std::string & get_last_error() const = 0;
};

}  // namespace ifoc_control
