#include "ifoc_control/can/can_types.hpp"

#include <iomanip>
#include <sstream>

namespace ifoc_control
{

std::string format_frame(const CANFrame & frame)
{
  std::ostringstream stream;
  stream << "id=0x" << std::hex << std::uppercase << frame.id
         << " dlc=" << std::dec << static_cast<int>(frame.dlc)
         << " type=" << (frame.is_fd ? "CANFD" : "CAN")
         << " frame=" << (frame.frame_type == CANFrameType::Remote ? "RTR" : "DATA")
         << " data=[";

  for (std::uint8_t index = 0; index < frame.dlc; ++index) {
    if (index != 0) {
      stream << ' ';
    }

    stream << std::setw(2) << std::setfill('0') << std::hex
           << static_cast<int>(frame.data[index]);
  }

  stream << "]";
  return stream.str();
}

}  // namespace ifoc_control
