#pragma once

#include <memory>
#include <string>

#include "ifoc_control/can/can_types.hpp"
#include "ifoc_control/can/ican_device.hpp"

namespace ifoc_control
{

std::unique_ptr<ICANDevice> create_can_device(CANBackend backend, std::string & error_message);

}  // namespace ifoc_control
