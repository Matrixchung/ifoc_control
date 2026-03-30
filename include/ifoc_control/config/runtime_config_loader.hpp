#pragma once

#include <string>

#include "ifoc_control/can/can_types.hpp"

namespace ifoc_control
{

RuntimeConfig load_runtime_config();
RuntimeConfig load_runtime_config(const std::string & config_path);

}  // namespace ifoc_control
