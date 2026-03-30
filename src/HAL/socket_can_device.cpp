#include "ifoc_control/hal/socket_can_device.hpp"

#if defined(__linux__)

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <utility>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

namespace ifoc_control
{

namespace
{

std::uint32_t make_raw_can_id(const CANFrame & frame)
{
  std::uint32_t can_id = frame.id;
  if (frame.is_extended) {
    can_id |= CAN_EFF_FLAG;
  }
  if (frame.frame_type == CANFrameType::Remote) {
    can_id |= CAN_RTR_FLAG;
  }
  return can_id;
}

bool write_raw_frame(int socket_fd, const CANFrame & frame, std::string & error_message)
{
  const std::uint32_t can_id = make_raw_can_id(frame);
  if (frame.is_fd) {
    canfd_frame raw_frame {};
    raw_frame.can_id = can_id;
    raw_frame.len = frame.dlc;
    raw_frame.flags = 0;
    if (frame.bitrate_switch) {
      raw_frame.flags |= CANFD_BRS;
    }
    if (frame.error_state_indicator) {
      raw_frame.flags |= CANFD_ESI;
    }

    std::copy(frame.data.begin(), frame.data.begin() + frame.dlc, raw_frame.data);
    const ssize_t bytes_written = ::write(socket_fd, &raw_frame, sizeof(raw_frame));
    if (bytes_written != static_cast<ssize_t>(sizeof(raw_frame))) {
      error_message = "Failed to write CAN FD frame: " + std::string(std::strerror(errno));
      return false;
    }
    return true;
  }

  can_frame raw_frame {};
  raw_frame.can_id = can_id;
  raw_frame.can_dlc = frame.dlc;
  std::copy(frame.data.begin(), frame.data.begin() + frame.dlc, raw_frame.data);

  const ssize_t bytes_written = ::write(socket_fd, &raw_frame, sizeof(raw_frame));
  if (bytes_written != static_cast<ssize_t>(sizeof(raw_frame))) {
    error_message = "Failed to write CAN frame: " + std::string(std::strerror(errno));
    return false;
  }

  return true;
}

bool decode_raw_frame(const canfd_frame & raw_frame, bool is_fd, CANFrame & frame)
{
  const std::uint32_t raw_id = raw_frame.can_id;
  frame.id = (raw_id & CAN_EFF_FLAG) != 0U ? (raw_id & CAN_EFF_MASK) : (raw_id & CAN_SFF_MASK);
  frame.dlc = raw_frame.len;
  frame.is_extended = (raw_id & CAN_EFF_FLAG) != 0U;
  frame.is_fd = is_fd;
  frame.bitrate_switch = is_fd && (raw_frame.flags & CANFD_BRS) != 0U;
  frame.error_state_indicator = is_fd && (raw_frame.flags & CANFD_ESI) != 0U;
  frame.frame_type = (raw_id & CAN_RTR_FLAG) != 0U ? CANFrameType::Remote : CANFrameType::Data;
  std::fill(frame.data.begin(), frame.data.end(), 0U);
  std::copy(raw_frame.data, raw_frame.data + frame.dlc, frame.data.begin());
  return true;
}

bool is_valid_interface_name(const std::string & interface_name)
{
  if (interface_name.empty() || interface_name.size() >= IFNAMSIZ) {
    return false;
  }

  return std::all_of(
    interface_name.begin(),
    interface_name.end(),
    [](unsigned char value) {
      return std::isalnum(value) != 0 || value == '_' || value == '-';
    });
}

std::string on_off(bool enabled)
{
  return enabled ? "on" : "off";
}

}  // namespace

SocketCANDevice::~SocketCANDevice()
{
  shutdown();
}

bool SocketCANDevice::initialize(const CANDeviceConfig & config)
{
  shutdown();
  config_ = config;
  last_error_.clear();

  if (!configure_interface(config)) {
    return false;
  }

  if (!open_socket(config)) {
    shutdown();
    return false;
  }

  return true;
}

bool SocketCANDevice::read(CANFrame & frame, std::chrono::milliseconds timeout)
{
  std::vector<CANFrame> frames;
  frames.reserve(1);
  if (!read_batch(frames, 1U, timeout)) {
    return false;
  }

  frame = std::move(frames.front());
  return true;
}

bool SocketCANDevice::read_batch(
  std::vector<CANFrame> & frames,
  std::size_t max_frames,
  std::chrono::milliseconds timeout)
{
  frames.clear();
  last_error_.clear();
  if (!is_initialized()) {
    set_last_error("SocketCAN device is not initialized");
    return false;
  }

  if (max_frames == 0U) {
    return false;
  }

  frames.reserve(max_frames);
  for (std::size_t frame_index = 0; frame_index < max_frames; ++frame_index) {
    const auto wait_timeout = frame_index == 0U ? timeout : std::chrono::milliseconds(0);
    if (!wait_until_ready(true, wait_timeout)) {
      return !frames.empty();
    }

    canfd_frame raw_frame {};
    const ssize_t bytes_read = ::read(socket_fd_, &raw_frame, sizeof(raw_frame));
    if (bytes_read != static_cast<ssize_t>(sizeof(can_frame)) &&
        bytes_read != static_cast<ssize_t>(sizeof(canfd_frame))) {
      set_last_error("Failed to read CAN frame: " + std::string(std::strerror(errno)));
      return false;
    }

    CANFrame frame {};
    const bool is_fd = bytes_read == static_cast<ssize_t>(sizeof(canfd_frame));
    decode_raw_frame(raw_frame, is_fd, frame);
    frames.push_back(std::move(frame));
  }

  return !frames.empty();
}

bool SocketCANDevice::write(const CANFrame & frame, std::chrono::milliseconds timeout)
{
  const std::vector<CANFrame> frames {frame};
  return write_batch(frames, timeout) == 1U;
}

std::size_t SocketCANDevice::write_batch(
  const std::vector<CANFrame> & frames,
  std::chrono::milliseconds timeout)
{
  last_error_.clear();
  if (!is_initialized()) {
    set_last_error("SocketCAN device is not initialized");
    return 0U;
  }

  if (frames.empty()) {
    return 0U;
  }

  std::size_t sent_count = 0U;
  for (std::size_t frame_index = 0; frame_index < frames.size(); ++frame_index) {
    const auto & frame = frames[frame_index];
    if (!validate_frame(frame)) {
      return sent_count;
    }

    const auto wait_timeout = frame_index == 0U ? timeout : std::chrono::milliseconds(0);
    if (!wait_until_ready(false, wait_timeout)) {
      return sent_count;
    }

    std::string error_message;
    if (!write_raw_frame(socket_fd_, frame, error_message)) {
      set_last_error(std::move(error_message));
      return sent_count;
    }

    ++sent_count;
  }

  return sent_count;
}

void SocketCANDevice::shutdown()
{
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
}

bool SocketCANDevice::is_initialized() const
{
  return socket_fd_ >= 0;
}

const CANDeviceConfig & SocketCANDevice::get_config() const
{
  return config_;
}

const std::string & SocketCANDevice::get_last_error() const
{
  return last_error_;
}

bool SocketCANDevice::configure_interface(const CANDeviceConfig & config)
{
  if (!is_valid_interface_name(config.channel_name)) {
    set_last_error("Invalid CAN interface name: " + config.channel_name);
    return false;
  }

  std::ostringstream down_command;
  down_command << "ip link set " << config.channel_name << " down";
  if (std::system(down_command.str().c_str()) != 0) {
    set_last_error("Failed to bring interface down: " + config.channel_name);
    return false;
  }

  std::ostringstream type_command;
  type_command << "ip link set " << config.channel_name
               << " type can bitrate " << config.bitrate
               << " restart-ms " << config.restart_ms
               << " listen-only " << on_off(config.listen_only)
               << " berr-reporting " << on_off(config.berr_reporting);

  if (config.enable_can_fd) {
    type_command << " fd on dbitrate " << config.data_bitrate;
  }

  if (std::system(type_command.str().c_str()) != 0) {
    set_last_error("Failed to configure bitrate for interface: " + config.channel_name);
    return false;
  }

  std::ostringstream up_command;
  up_command << "ip link set " << config.channel_name << " up";
  if (std::system(up_command.str().c_str()) != 0) {
    set_last_error("Failed to bring interface up: " + config.channel_name);
    return false;
  }

  return true;
}

bool SocketCANDevice::open_socket(const CANDeviceConfig & config)
{
  socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd_ < 0) {
    set_last_error("Failed to create CAN socket: " + std::string(std::strerror(errno)));
    return false;
  }

  if (config.enable_can_fd) {
    const int enable_fd = 1;
    if (setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_fd, sizeof(enable_fd)) < 0) {
      set_last_error("Failed to enable CAN FD support: " + std::string(std::strerror(errno)));
      return false;
    }
  }

  const int loopback = config.loopback ? 1 : 0;
  if (setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &loopback, sizeof(loopback)) < 0) {
    set_last_error("Failed to set loopback option: " + std::string(std::strerror(errno)));
    return false;
  }

  const int receive_own_messages = config.receive_own_messages ? 1 : 0;
  if (setsockopt(
        socket_fd_,
        SOL_CAN_RAW,
        CAN_RAW_RECV_OWN_MSGS,
        &receive_own_messages,
        sizeof(receive_own_messages)) < 0) {
    set_last_error("Failed to set receive-own-messages option: " + std::string(std::strerror(errno)));
    return false;
  }

  ifreq ifr {};
  std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", config.channel_name.c_str());

  if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
    set_last_error("Failed to query CAN interface index: " + std::string(std::strerror(errno)));
    return false;
  }

  sockaddr_can address {};
  address.can_family = AF_CAN;
  address.can_ifindex = ifr.ifr_ifindex;

  if (bind(socket_fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
    set_last_error("Failed to bind CAN socket: " + std::string(std::strerror(errno)));
    return false;
  }

  return true;
}

bool SocketCANDevice::wait_until_ready(bool read_ready, std::chrono::milliseconds timeout) const
{
  fd_set file_descriptors;
  FD_ZERO(&file_descriptors);
  FD_SET(socket_fd_, &file_descriptors);

  timeval tv {};
  tv.tv_sec = static_cast<long>(timeout.count() / 1000);
  tv.tv_usec = static_cast<long>((timeout.count() % 1000) * 1000);

  const int ready = select(
    socket_fd_ + 1,
    read_ready ? &file_descriptors : nullptr,
    read_ready ? nullptr : &file_descriptors,
    nullptr,
    &tv);

  if (ready == 0) {
    return false;
  }

  if (ready < 0) {
    const_cast<SocketCANDevice *>(this)->set_last_error(
      std::string("select() failed: ") + std::strerror(errno));
    return false;
  }

  return FD_ISSET(socket_fd_, &file_descriptors);
}

bool SocketCANDevice::validate_frame(const CANFrame & frame) const
{
  if (frame.is_fd && !config_.enable_can_fd) {
    const_cast<SocketCANDevice *>(this)->set_last_error("CAN FD frame requested but CAN FD is disabled");
    return false;
  }

  const std::uint8_t max_payload = frame.is_fd ? 64 : 8;
  if (frame.dlc > max_payload) {
    std::ostringstream error;
    error << "Invalid DLC " << static_cast<int>(frame.dlc)
          << " for " << (frame.is_fd ? "CAN FD" : "classic CAN");
    const_cast<SocketCANDevice *>(this)->set_last_error(error.str());
    return false;
  }

  return true;
}

void SocketCANDevice::set_last_error(std::string error_message)
{
  last_error_ = std::move(error_message);
}

}  // namespace ifoc_control

#else

namespace ifoc_control
{

SocketCANDevice::~SocketCANDevice() = default;
bool SocketCANDevice::initialize(const CANDeviceConfig &) { return false; }
bool SocketCANDevice::read(CANFrame &, std::chrono::milliseconds) { return false; }
bool SocketCANDevice::read_batch(std::vector<CANFrame> &, std::size_t, std::chrono::milliseconds)
{
  return false;
}
bool SocketCANDevice::write(const CANFrame &, std::chrono::milliseconds) { return false; }
std::size_t SocketCANDevice::write_batch(const std::vector<CANFrame> &, std::chrono::milliseconds)
{
  return 0U;
}
void SocketCANDevice::shutdown() {}
bool SocketCANDevice::is_initialized() const { return false; }
const CANDeviceConfig & SocketCANDevice::get_config() const { return config_; }
const std::string & SocketCANDevice::get_last_error() const { return last_error_; }

}  // namespace ifoc_control

#endif
