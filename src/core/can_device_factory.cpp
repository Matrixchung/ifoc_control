#include "ifoc_control/hal/can_device_factory.hpp"

#include "ifoc_control/hal/hcan_device.hpp"

#if defined(__linux__)
#include "ifoc_control/hal/socket_can_device.hpp"
#endif

namespace ifoc_control
{

std::unique_ptr<ICANDevice> create_can_device(CANBackend backend, std::string & error_message)
{
  error_message.clear();

  switch (backend) {
    case CANBackend::HCAN:
      return std::make_unique<HCANDevice>();

    case CANBackend::SocketCAN:
#if defined(__linux__)
      return std::make_unique<SocketCANDevice>();
#else
      error_message = "SocketCAN backend is supported on Linux only";
      return nullptr;
#endif
  }

  error_message = "Unsupported backend selection";
  return nullptr;
}

}  // namespace ifoc_control
