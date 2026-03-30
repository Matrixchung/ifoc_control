#include "ifoc_control/hal/hcan_device.hpp"

#include <algorithm>
#include <cstring>
#include <limits>
#include <sstream>
#include <utility>

#if defined(_WIN32)
#include "HCanbus.h"
#else
#include "Hcanbus.h"
#endif

namespace ifoc_control
{

namespace
{

constexpr std::uint8_t kCanFdFlag = 0x04;
constexpr std::uint8_t kCanFdBrsFlag = 0x08;
constexpr std::uint8_t kMaxClassicCanPayload = 8;
constexpr std::uint8_t kMaxCanFdPayload = 64;
constexpr std::size_t kMaxVendorReceiveBatchSize = 2500;
constexpr std::size_t kMaxVendorTransmitBatchSize = 100;

constexpr std::uint8_t kFdLengthByDlc[16] = {
  0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

int to_timeout_ms(std::chrono::milliseconds timeout)
{
  if (timeout.count() <= 0) {
    return 0;
  }

  if (timeout.count() > std::numeric_limits<int>::max()) {
    return std::numeric_limits<int>::max();
  }

  return static_cast<int>(timeout.count());
}

std::uint8_t payload_length_to_dlc(std::uint8_t length)
{
  for (std::uint8_t dlc = 0; dlc < 16; ++dlc) {
    if (kFdLengthByDlc[dlc] >= length) {
      return dlc;
    }
  }

  return 15;
}

std::uint8_t dlc_to_payload_length(std::uint8_t dlc)
{
  return dlc < 16 ? kFdLengthByDlc[dlc] : kMaxCanFdPayload;
}

std::uint8_t make_hcan_config_flags(const CANDeviceConfig & config)
{
  std::uint8_t flags = 0;
  if (config.enable_termination) {
    flags |= 0x01;
  }
  if (config.offline_wakeup) {
    flags |= 0x02;
  }
  if (config.auto_retransmission) {
    flags |= 0x04;
  }
  return flags;
}

std::uint8_t make_hcan_model(const CANDeviceConfig & config)
{
  if (config.loopback && config.listen_only) {
    return 3;
  }
  if (config.loopback) {
    return 1;
  }
  if (config.listen_only) {
    return 2;
  }
  return 0;
}

bool is_valid_classic_can_frame(const CANFrame & frame)
{
  return frame.dlc <= kMaxClassicCanPayload;
}

bool is_valid_canfd_frame(const CANFrame & frame)
{
  return frame.dlc <= kMaxCanFdPayload;
}

void convert_vendor_can_frame(const Can_Msg & vendor_frame, CANFrame & frame)
{
  std::fill(frame.data.begin(), frame.data.end(), 0U);
  frame.id = vendor_frame.ID;
  frame.dlc = vendor_frame.DataLen;
  frame.is_extended = vendor_frame.ExternFlag != 0;
  frame.is_fd = false;
  frame.bitrate_switch = false;
  frame.error_state_indicator = false;
  frame.frame_type = vendor_frame.RemoteFlag != 0 ? CANFrameType::Remote : CANFrameType::Data;
  std::copy(vendor_frame.Data, vendor_frame.Data + frame.dlc, frame.data.begin());
}

void convert_vendor_canfd_frame(const CanFD_Msg & vendor_frame, CANFrame & frame)
{
  std::fill(frame.data.begin(), frame.data.end(), 0U);
  frame.id = vendor_frame.ID;
  frame.dlc = dlc_to_payload_length(vendor_frame.DLC);
  frame.is_extended = vendor_frame.ExternFlag != 0;
  frame.is_fd = true;
  frame.bitrate_switch = (vendor_frame.FrameType & kCanFdBrsFlag) != 0;
  frame.error_state_indicator = false;
  frame.frame_type = vendor_frame.RemoteFlag != 0 ? CANFrameType::Remote : CANFrameType::Data;
  std::copy(vendor_frame.Data, vendor_frame.Data + frame.dlc, frame.data.begin());
}

void convert_to_vendor_can_frame(const CANFrame & frame, Can_Msg & vendor_frame)
{
  vendor_frame = Can_Msg {};
  vendor_frame.ID = frame.id;
  vendor_frame.FrameType = 0;
  vendor_frame.DataLen = frame.dlc;
  vendor_frame.ExternFlag = static_cast<unsigned char>(frame.is_extended);
  vendor_frame.RemoteFlag = static_cast<unsigned char>(frame.frame_type == CANFrameType::Remote);
  std::copy(frame.data.begin(), frame.data.begin() + frame.dlc, vendor_frame.Data);
}

void convert_to_vendor_canfd_frame(const CANFrame & frame, CanFD_Msg & vendor_frame)
{
  vendor_frame = CanFD_Msg {};
  vendor_frame.ID = frame.id;
  vendor_frame.FrameType = frame.bitrate_switch ? kCanFdBrsFlag | kCanFdFlag : kCanFdFlag;
  vendor_frame.DLC = payload_length_to_dlc(frame.dlc);
  vendor_frame.ExternFlag = static_cast<unsigned char>(frame.is_extended);
  vendor_frame.RemoteFlag = static_cast<unsigned char>(frame.frame_type == CANFrameType::Remote);
  std::copy(frame.data.begin(), frame.data.begin() + frame.dlc, vendor_frame.Data);
}

std::string format_vendor_error(const char * operation, int result)
{
  std::ostringstream stream;
  stream << operation << " failed with vendor return code " << result;
  return stream.str();
}

std::string to_std_string(const char * source)
{
  return source == nullptr ? std::string() : std::string(source);
}

#if defined(_WIN32)

unsigned int vendor_device_index(const CANDeviceConfig & config)
{
  return config.device_index * 2U + config.channel_index;
}

int vendor_open(const CANDeviceConfig & config)
{
  return CAN_OpenDevice(vendor_device_index(config));
}

int vendor_close(const CANDeviceConfig & config)
{
  return CAN_CloseDevice(vendor_device_index(config));
}

int vendor_set_filter(const CANDeviceConfig & config)
{
  return CAN_SetFilter(
    vendor_device_index(config),
    static_cast<char>(config.filter_number),
    static_cast<char>(config.filter_type),
    config.filter_id,
    config.filter_mask,
    static_cast<char>(config.filter_enabled ? 1 : 0));
}

int vendor_init_can(const CANDeviceConfig & config, Can_Config * init_config)
{
  return CAN_Init(vendor_device_index(config), init_config);
}

int vendor_init_canfd(const CANDeviceConfig & config, CanFD_Config * init_config)
{
  return CANFD_Init(vendor_device_index(config), init_config);
}

int vendor_receive_can(const CANDeviceConfig & config, Can_Msg * message, int timeout_ms)
{
  return CAN_Receive(vendor_device_index(config), message, 1, timeout_ms);
}

int vendor_receive_can_batch(const CANDeviceConfig & config, Can_Msg * messages, int len, int timeout_ms)
{
  return CAN_Receive(vendor_device_index(config), messages, len, timeout_ms);
}

int vendor_receive_canfd(const CANDeviceConfig & config, CanFD_Msg * message, int timeout_ms)
{
  return CANFD_Receive(vendor_device_index(config), message, 1, timeout_ms);
}

int vendor_receive_canfd_batch(
  const CANDeviceConfig & config,
  CanFD_Msg * messages,
  unsigned int len,
  int timeout_ms)
{
  return CANFD_Receive(vendor_device_index(config), messages, len, timeout_ms);
}

int vendor_transmit_can(const CANDeviceConfig & config, Can_Msg * message, int timeout_ms)
{
  return CAN_Transmit(vendor_device_index(config), message, 1, timeout_ms);
}

int vendor_transmit_can_batch(
  const CANDeviceConfig & config,
  Can_Msg * messages,
  unsigned int len,
  int timeout_ms)
{
  return CAN_Transmit(vendor_device_index(config), messages, len, timeout_ms);
}

int vendor_transmit_canfd(const CANDeviceConfig & config, CanFD_Msg * message, int timeout_ms)
{
  return CANFD_Transmit(vendor_device_index(config), message, 1, timeout_ms);
}

int vendor_transmit_canfd_batch(
  const CANDeviceConfig & config,
  CanFD_Msg * messages,
  unsigned int len,
  int timeout_ms)
{
  return CANFD_Transmit(vendor_device_index(config), messages, len, timeout_ms);
}

#else

int vendor_open(const CANDeviceConfig & config)
{
  return CAN_OpenDevice(config.device_index, config.channel_index);
}

int vendor_close(const CANDeviceConfig & config)
{
  return CAN_CloseDevice(config.device_index, config.channel_index);
}

int vendor_set_filter(const CANDeviceConfig & config)
{
  return CAN_SetFilter(
    config.device_index,
    config.channel_index,
    static_cast<char>(config.filter_number),
    static_cast<char>(config.filter_type),
    config.filter_id,
    config.filter_mask,
    static_cast<char>(config.filter_enabled ? 1 : 0));
}

int vendor_init_can(const CANDeviceConfig & config, Can_Config * init_config)
{
  return CAN_Init(config.device_index, config.channel_index, init_config);
}

int vendor_init_canfd(const CANDeviceConfig & config, CanFD_Config * init_config)
{
  return CANFD_Init(config.device_index, config.channel_index, init_config);
}

int vendor_receive_can(const CANDeviceConfig & config, Can_Msg * message, int timeout_ms)
{
  return CAN_Receive(config.device_index, config.channel_index, message, 1, timeout_ms);
}

int vendor_receive_can_batch(const CANDeviceConfig & config, Can_Msg * messages, int len, int timeout_ms)
{
  return CAN_Receive(config.device_index, config.channel_index, messages, len, timeout_ms);
}

int vendor_receive_canfd(const CANDeviceConfig & config, CanFD_Msg * message, int timeout_ms)
{
  return CANFD_Receive(config.device_index, config.channel_index, message, 1, timeout_ms);
}

int vendor_receive_canfd_batch(
  const CANDeviceConfig & config,
  CanFD_Msg * messages,
  int len,
  int timeout_ms)
{
  return CANFD_Receive(config.device_index, config.channel_index, messages, len, timeout_ms);
}

int vendor_transmit_can(const CANDeviceConfig & config, Can_Msg * message, int timeout_ms)
{
  return CAN_Transmit(config.device_index, config.channel_index, message, 1, timeout_ms);
}

int vendor_transmit_can_batch(
  const CANDeviceConfig & config,
  Can_Msg * messages,
  unsigned int len,
  int timeout_ms)
{
  return CAN_Transmit(config.device_index, config.channel_index, messages, len, timeout_ms);
}

int vendor_transmit_canfd(const CANDeviceConfig & config, CanFD_Msg * message, int timeout_ms)
{
  return CANFD_Transmit(config.device_index, config.channel_index, message, 1, timeout_ms);
}

int vendor_transmit_canfd_batch(
  const CANDeviceConfig & config,
  CanFD_Msg * messages,
  unsigned int len,
  int timeout_ms)
{
  return CANFD_Transmit(config.device_index, config.channel_index, messages, len, timeout_ms);
}

#endif

}  // namespace

HCANDevice::~HCANDevice()
{
  shutdown();
}

std::vector<HCANDeviceInfo> HCANDevice::scan_devices() const
{
  std::vector<HCANDeviceInfo> devices;
  const int scanned_devices = CAN_ScanDevice();
  if (scanned_devices <= 0) {
    return devices;
  }

  devices.reserve(static_cast<std::size_t>(scanned_devices));
  for (int scanned_index = 0; scanned_index < scanned_devices; ++scanned_index) {
    HCANDeviceInfo info;
    if (read_device_info(static_cast<std::uint32_t>(scanned_index), info)) {
      devices.push_back(std::move(info));
    }
  }

  return devices;
}

bool HCANDevice::read_device_info(std::uint32_t scanned_index, HCANDeviceInfo & info) const
{
  Dev_Info vendor_info {};
  if (CAN_ReadDevInfo(scanned_index, &vendor_info) != 0) {
    return false;
  }

  info.scanned_index = scanned_index;
#if defined(_WIN32)
  info.device_index = scanned_index / 2U;
  info.channel_index = scanned_index % 2U;
  info.channel_count = 1;
#else
  info.device_index = scanned_index;
  info.channel_index = 0;
  info.channel_count = 2;
#endif
  info.device_type = CAN_GetDevType(scanned_index);
  info.device_clock_hz = CAN_GetDevPlck(scanned_index);
  info.hardware_type = to_std_string(vendor_info.HW_Type);
  info.hardware_serial = to_std_string(vendor_info.HW_Ser);
  info.hardware_version = to_std_string(vendor_info.HW_Ver);
  info.firmware_version = to_std_string(vendor_info.FW_Ver);
  info.manufacture_date = to_std_string(vendor_info.MF_Date);
  return true;
}

bool HCANDevice::initialize(const CANDeviceConfig & config)
{
  shutdown();
  config_ = config;
  last_error_.clear();

  if (!ensure_device_available()) {
    return false;
  }

  if (!open_device()) {
    shutdown();
    return false;
  }

  if (!initialize_channel()) {
    shutdown();
    return false;
  }

  if (!configure_filter()) {
    shutdown();
    return false;
  }

  initialized_ = true;
  return true;
}

bool HCANDevice::read(CANFrame & frame, std::chrono::milliseconds timeout)
{
  std::vector<CANFrame> frames;
  frames.reserve(1);
  if (!read_batch(frames, 1U, timeout)) {
    return false;
  }

  frame = std::move(frames.front());
  return true;
}

bool HCANDevice::read_batch(
  std::vector<CANFrame> & frames,
  std::size_t max_frames,
  std::chrono::milliseconds timeout)
{
  frames.clear();
  last_error_.clear();
  if (!initialized_) {
    set_last_error("HCAN device is not initialized");
    return false;
  }

  const auto requested_frames = static_cast<int>(std::min<std::size_t>(max_frames, kMaxVendorReceiveBatchSize));
  if (requested_frames <= 0) {
    return false;
  }

  const int timeout_ms = to_timeout_ms(timeout);
  if (config_.enable_can_fd) {
    std::vector<CanFD_Msg> vendor_frames(static_cast<std::size_t>(requested_frames));
    const int result = vendor_receive_canfd_batch(
      config_,
      vendor_frames.data(),
      static_cast<unsigned int>(requested_frames),
      timeout_ms);
    if (result < 0) {
      set_last_error(format_vendor_error("CANFD_Receive", result));
      return false;
    }
    if (result == 0) {
      return false;
    }

    frames.reserve(static_cast<std::size_t>(result));
    for (int index = 0; index < result; ++index) {
      CANFrame frame {};
      convert_vendor_canfd_frame(vendor_frames[static_cast<std::size_t>(index)], frame);
      frames.push_back(std::move(frame));
    }
    return true;
  }

  std::vector<Can_Msg> vendor_frames(static_cast<std::size_t>(requested_frames));
  const int result = vendor_receive_can_batch(config_, vendor_frames.data(), requested_frames, timeout_ms);
  if (result < 0) {
    set_last_error(format_vendor_error("CAN_Receive", result));
    return false;
  }
  if (result == 0) {
    return false;
  }

  frames.reserve(static_cast<std::size_t>(result));
  for (int index = 0; index < result; ++index) {
    CANFrame frame {};
    convert_vendor_can_frame(vendor_frames[static_cast<std::size_t>(index)], frame);
    frames.push_back(std::move(frame));
  }
  return true;
}

bool HCANDevice::write(const CANFrame & frame, std::chrono::milliseconds timeout)
{
  const std::vector<CANFrame> frames {frame};
  return write_batch(frames, timeout) == 1U;
}

std::size_t HCANDevice::write_batch(
  const std::vector<CANFrame> & frames,
  std::chrono::milliseconds timeout)
{
  last_error_.clear();
  if (!initialized_) {
    set_last_error("HCAN device is not initialized");
    return 0U;
  }

  if (frames.empty()) {
    return 0U;
  }

  const int timeout_ms = to_timeout_ms(timeout);
  const bool transmit_can_fd = frames.front().is_fd;
  const std::size_t batch_size = std::min(frames.size(), kMaxVendorTransmitBatchSize);
  std::size_t prefix_count = 0U;
  while (prefix_count < batch_size && frames[prefix_count].is_fd == transmit_can_fd) {
    ++prefix_count;
  }

  if (transmit_can_fd) {
    if (!config_.enable_can_fd) {
      set_last_error("CAN FD frame requested while device is configured for classic CAN");
      return 0U;
    }

    std::vector<CanFD_Msg> vendor_frames(prefix_count);
    for (std::size_t index = 0; index < prefix_count; ++index) {
      if (!is_valid_canfd_frame(frames[index])) {
        set_last_error("CAN FD payload length exceeds 64 bytes");
        return 0U;
      }
      convert_to_vendor_canfd_frame(frames[index], vendor_frames[index]);
    }

    const int result = vendor_transmit_canfd_batch(
      config_,
      vendor_frames.data(),
      static_cast<unsigned int>(vendor_frames.size()),
      timeout_ms);
    if (result < 0) {
      set_last_error(format_vendor_error("CANFD_Transmit", result));
      return 0U;
    }
    return static_cast<std::size_t>(result);
  }

  std::vector<Can_Msg> vendor_frames(prefix_count);
  for (std::size_t index = 0; index < prefix_count; ++index) {
    if (!is_valid_classic_can_frame(frames[index])) {
      set_last_error("Classic CAN payload length exceeds 8 bytes");
      return 0U;
    }
    convert_to_vendor_can_frame(frames[index], vendor_frames[index]);
  }

  const int result = vendor_transmit_can_batch(
    config_,
    vendor_frames.data(),
    static_cast<unsigned int>(vendor_frames.size()),
    timeout_ms);
  if (result < 0) {
    set_last_error(format_vendor_error("CAN_Transmit", result));
    return 0U;
  }
  return static_cast<std::size_t>(result);
}

void HCANDevice::shutdown()
{
  if (opened_) {
    vendor_close(config_);
  }

  opened_ = false;
  initialized_ = false;
}

bool HCANDevice::is_initialized() const
{
  return initialized_;
}

const CANDeviceConfig & HCANDevice::get_config() const
{
  return config_;
}

const std::string & HCANDevice::get_last_error() const
{
  return last_error_;
}

bool HCANDevice::open_device()
{
  const int result = vendor_open(config_);
  if (result != 0) {
    set_last_error(format_vendor_error("CAN_OpenDevice", result));
    return false;
  }

  opened_ = true;
  return true;
}

bool HCANDevice::initialize_channel()
{
  if (config_.enable_can_fd) {
    CanFD_Config init_config {};
    init_config.NomBaud = config_.bitrate;
    init_config.DatBaud = config_.data_bitrate;
    init_config.NomPre = config_.prescaler;
    init_config.NomTseg1 = config_.tseg1;
    init_config.NomTseg2 = config_.tseg2;
    init_config.NomSJW = config_.sjw;
    init_config.DatPre = config_.data_prescaler;
    init_config.DatTseg1 = config_.data_tseg1;
    init_config.DatTseg2 = config_.data_tseg2;
    init_config.DatSJW = config_.data_sjw;
    init_config.Config = make_hcan_config_flags(config_);
    init_config.Model = make_hcan_model(config_);
    init_config.Cantype = static_cast<unsigned char>(config_.canfd_mode);

    const int result = vendor_init_canfd(config_, &init_config);
    if (result != 0) {
      set_last_error(format_vendor_error("CANFD_Init", result));
      return false;
    }

    config_.bitrate = init_config.NomBaud;
    config_.data_bitrate = init_config.DatBaud;
    return true;
  }

  Can_Config init_config {};
  init_config.Baudrate = config_.bitrate;
  init_config.Pres = config_.prescaler;
  init_config.Tseg1 = config_.tseg1;
  init_config.Tseg2 = config_.tseg2;
  init_config.SJW = config_.sjw;
  init_config.Config = make_hcan_config_flags(config_);
  init_config.Model = make_hcan_model(config_);

  const int result = vendor_init_can(config_, &init_config);
  if (result != 0) {
    set_last_error(format_vendor_error("CAN_Init", result));
    return false;
  }

  config_.bitrate = init_config.Baudrate;
  return true;
}

bool HCANDevice::configure_filter()
{
  if (!config_.configure_filter) {
    return true;
  }

  const int result = vendor_set_filter(config_);
  if (result != 0) {
    set_last_error(format_vendor_error("CAN_SetFilter", result));
    return false;
  }

  return true;
}

bool HCANDevice::ensure_device_available()
{
  const int scanned_devices = CAN_ScanDevice();
  if (scanned_devices <= 0) {
    set_last_error("CAN_ScanDevice did not find any HCAN device");
    return false;
  }

#if defined(_WIN32)
  const unsigned int requested_device = vendor_device_index(config_);
  if (requested_device >= static_cast<unsigned int>(scanned_devices)) {
    std::ostringstream message;
    message << "Requested Windows HCAN device index " << requested_device
            << " but only " << scanned_devices << " device slots were scanned";
    set_last_error(message.str());
    return false;
  }
#else
  if (config_.device_index >= static_cast<unsigned int>(scanned_devices)) {
    std::ostringstream message;
    message << "Requested Linux HCAN device index " << config_.device_index
            << " but only " << scanned_devices << " device(s) were scanned";
    set_last_error(message.str());
    return false;
  }
  if (config_.channel_index > 1U) {
    set_last_error("HCAN Linux backend only supports channel indices 0 and 1");
    return false;
  }
#endif

  return true;
}

void HCANDevice::set_last_error(std::string message)
{
  last_error_ = std::move(message);
}

}  // namespace ifoc_control
