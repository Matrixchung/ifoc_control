#include "ifoc_control/dronecan/dronecan_master.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

#include "canard_dronecan.h"
#include "ifoc_control/core/can_device_worker.hpp"
#include "ifoc/CompactFeedback.h"
#include "ifoc/GetClearError.h"
#include "ifoc/GetClearErrorIndex.h"
#include "ifoc/GetCurrentMotion.h"
#include "ifoc/GetEncoders.h"
#include "ifoc/GetOSStats.h"
#include "ifoc/GetTargetMotion.h"
#include "ifoc/GetTaskStats.h"
#include "ifoc/MiscFeedback.h"
#include "ifoc/SetControlMode.h"
#include "ifoc/SetDebugCmd.h"
#include "ifoc/SetMITTarget.h"
#include "ifoc/SetMotorState.h"
#include "ifoc/SetPosTarget.h"
#include "ifoc/SetRefFrame.h"
#include "ifoc/SetTorqueTarget.h"
#include "ifoc/SetTrajTarget.h"
#include "ifoc/SetVelTarget.h"
#include "uavcan/protocol/GetNodeInfo.h"
#include "uavcan/protocol/NodeStatus.h"
#include "uavcan/protocol/param/GetSet.h"

// Match the signature overrides used by the embedded iFOC DroneCAN implementation.
#define IFOC_GETOSSTATS_SIGNATURE_OVERRIDE (0x16E27DA430C78667ULL)
#define IFOC_GETTASKSTATS_SIGNATURE_OVERRIDE (0xAC9B145FEDF47CA4ULL)
#define IFOC_GETCLEARERRORINDEX_SIGNATURE_OVERRIDE (0x62BB476F3E79FA2CULL)
#define IFOC_GETENCODERS_SIGNATURE_OVERRIDE (0x3057F54C149920A3ULL)
#define IFOC_GETCURRENTMOTION_SIGNATURE_OVERRIDE (0x50b27b206e23f7f2ULL)
#define IFOC_GETTARGETMOTION_SIGNATURE_OVERRIDE (0x6d9bc70fcf68b846ULL)
#define IFOC_SETREFFRAME_SIGNATURE_OVERRIDE (0x1D8A09F14B68E511ULL)
#define IFOC_SETMOTORSTATE_SIGNATURE_OVERRIDE (0x75B84757CA4943CBULL)
#define IFOC_SETCONTROLMODE_SIGNATURE_OVERRIDE (0xA7A844F501BA1097ULL)
#define IFOC_SETMITTARGET_SIGNATURE_OVERRIDE (0x2263B1BC574F3145ULL)
#define IFOC_SETTRAJTARGET_SIGNATURE_OVERRIDE (0x1B7941F7D9387E1AULL)
#define IFOC_SETPOSTARGET_SIGNATURE_OVERRIDE (0x8936246D79F9D46FULL)
#define IFOC_SETVELTARGET_SIGNATURE_OVERRIDE (0x2C78B99B3B1BD8E0ULL)
#define IFOC_SETTORQUETARGET_SIGNATURE_OVERRIDE (0x6B5D8A788D7C2B4FULL)
#define IFOC_SETDEBUGCMD_SIGNATURE_OVERRIDE (0x5AA8F22D46113408ULL)

#undef IFOC_GETOSSTATS_SIGNATURE
#define IFOC_GETOSSTATS_SIGNATURE IFOC_GETOSSTATS_SIGNATURE_OVERRIDE
#undef IFOC_GETTASKSTATS_SIGNATURE
#define IFOC_GETTASKSTATS_SIGNATURE IFOC_GETTASKSTATS_SIGNATURE_OVERRIDE
#undef IFOC_GETCLEARERRORINDEX_SIGNATURE
#define IFOC_GETCLEARERRORINDEX_SIGNATURE IFOC_GETCLEARERRORINDEX_SIGNATURE_OVERRIDE
#undef IFOC_GETENCODERS_SIGNATURE
#define IFOC_GETENCODERS_SIGNATURE IFOC_GETENCODERS_SIGNATURE_OVERRIDE
#undef IFOC_GETCURRENTMOTION_SIGNATURE
#define IFOC_GETCURRENTMOTION_SIGNATURE IFOC_GETCURRENTMOTION_SIGNATURE_OVERRIDE
#undef IFOC_GETTARGETMOTION_SIGNATURE
#define IFOC_GETTARGETMOTION_SIGNATURE IFOC_GETTARGETMOTION_SIGNATURE_OVERRIDE
#undef IFOC_SETREFFRAME_SIGNATURE
#define IFOC_SETREFFRAME_SIGNATURE IFOC_SETREFFRAME_SIGNATURE_OVERRIDE
#undef IFOC_SETMOTORSTATE_SIGNATURE
#define IFOC_SETMOTORSTATE_SIGNATURE IFOC_SETMOTORSTATE_SIGNATURE_OVERRIDE
#undef IFOC_SETCONTROLMODE_SIGNATURE
#define IFOC_SETCONTROLMODE_SIGNATURE IFOC_SETCONTROLMODE_SIGNATURE_OVERRIDE
#undef IFOC_SETMITTARGET_SIGNATURE
#define IFOC_SETMITTARGET_SIGNATURE IFOC_SETMITTARGET_SIGNATURE_OVERRIDE
#undef IFOC_SETTRAJTARGET_SIGNATURE
#define IFOC_SETTRAJTARGET_SIGNATURE IFOC_SETTRAJTARGET_SIGNATURE_OVERRIDE
#undef IFOC_SETPOSTARGET_SIGNATURE
#define IFOC_SETPOSTARGET_SIGNATURE IFOC_SETPOSTARGET_SIGNATURE_OVERRIDE
#undef IFOC_SETVELTARGET_SIGNATURE
#define IFOC_SETVELTARGET_SIGNATURE IFOC_SETVELTARGET_SIGNATURE_OVERRIDE
#undef IFOC_SETTORQUETARGET_SIGNATURE
#define IFOC_SETTORQUETARGET_SIGNATURE IFOC_SETTORQUETARGET_SIGNATURE_OVERRIDE
#undef IFOC_SETDEBUGCMD_SIGNATURE
#define IFOC_SETDEBUGCMD_SIGNATURE IFOC_SETDEBUGCMD_SIGNATURE_OVERRIDE

namespace ifoc_control
{

namespace
{

using SteadyClock = std::chrono::steady_clock;
using TimePoint = SteadyClock::time_point;

constexpr std::size_t kCanardMemoryPoolSize = 65536;
constexpr char kMasterNodeName[] = "com.ifoc.ros2_control";
constexpr char kBootloaderMarker[] = "bootloader";
constexpr auto kTransferCleanupInterval = std::chrono::seconds(1);
constexpr auto kReceiveLoopInterval = std::chrono::microseconds(10);
constexpr std::uint8_t kServiceRequestPriority = CANARD_TRANSFER_PRIORITY_LOWEST - 1U;

constexpr bool is_status_only_node(std::uint8_t node_id)
{
  return node_id == CANARD_MAX_NODE_ID;
}

constexpr std::size_t event_type_to_index(DroneCANEventType type)
{
  switch (type) {
    case DroneCANEventType::NewNode:
      return 0U;
    case DroneCANEventType::NodeHeartbeat:
      return 1U;
    case DroneCANEventType::NodeInfoUpdated:
      return 2U;
    case DroneCANEventType::NodeParametersFetched:
      return 3U;
    case DroneCANEventType::NodeBroadcastReceived:
      return 4U;
    case DroneCANEventType::NodeResponseReceived:
      return 5U;
    case DroneCANEventType::NodeOffline:
      return 6U;
  }

  return 0U;
}

std::uint32_t make_service_transfer_key(std::uint8_t node_id, std::uint16_t data_type_id)
{
  return (static_cast<std::uint32_t>(node_id) << 16U) | static_cast<std::uint32_t>(data_type_id);
}

std::uint64_t to_usec(TimePoint time_point)
{
  return static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::microseconds>(time_point.time_since_epoch()).count());
}

TimePoint from_usec(std::uint64_t usec)
{
  return TimePoint(std::chrono::microseconds(usec));
}

std::string make_canard_error(const char * operation, int result)
{
  std::ostringstream stream;
  stream << operation << " failed with libcanard return code " << result;
  return stream.str();
}

std::string format_unique_id(const std::array<std::uint8_t, 16> & unique_id)
{
  std::ostringstream stream;
  stream << std::hex << std::uppercase;
  for (const auto byte : unique_id) {
    stream.width(2);
    stream.fill('0');
    stream << static_cast<int>(byte);
  }
  return stream.str();
}

std::string copy_name_string(const std::uint8_t * data, std::uint8_t length)
{
  return std::string(reinterpret_cast<const char *>(data), reinterpret_cast<const char *>(data) + length);
}

bool is_parameter_fetch_allowed(const DroneCANNodeState & node)
{
  return !is_status_only_node(node.node_id) &&
         node.info.name.find(kBootloaderMarker) == std::string::npos;
}

DroneCANParamType to_param_type(const uavcan_protocol_param_Value & value)
{
  switch (value.union_tag) {
    case UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE:
      return DroneCANParamType::Integer;
    case UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE:
      return DroneCANParamType::Real;
    case UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE:
      return DroneCANParamType::Boolean;
    case UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE:
      return DroneCANParamType::String;
    case UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY:
    default:
      return DroneCANParamType::Empty;
  }
}

DroneCANParamValue to_param_value(const uavcan_protocol_param_Value & value)
{
  switch (value.union_tag) {
    case UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE:
      return value.integer_value;
    case UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE:
      return value.real_value;
    case UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE:
      return value.boolean_value != 0;
    case UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE:
      return copy_name_string(value.string_value.data, value.string_value.len);
    case UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY:
    default:
      return std::monostate {};
  }
}

DroneCANCompactFeedbackMessage to_compact_feedback_message(const ifoc_CompactFeedback & feedback)
{
  DroneCANCompactFeedbackMessage message {};
  message.state = feedback.state;
  message.control_mode = feedback.control_mode;
  message.has_error = feedback.has_error;
  message.is_armed = feedback.is_armed;
  message.output_single_round = feedback.output_single_round;
  message.output_velocity_rpm = feedback.output_velocity_rpm;
  message.phase_q_current_amp = feedback.phase_q_current_amp;
  return message;
}

DroneCANMiscFeedbackMessage to_misc_feedback_message(const ifoc_MiscFeedback & feedback)
{
  DroneCANMiscFeedbackMessage message {};
  message.dc_bus_voltage = feedback.dc_bus_voltage;
  message.dc_bus_current = feedback.dc_bus_current;
  message.core_temp_celsius = feedback.core_temp_celsius;
  message.mosfet_temp_celsius = feedback.mosfet_temp_celsius;
  message.motor_temp_celsius = feedback.motor_temp_celsius;
  message.rt_task_time_us = feedback.rt_task_time_us;
  return message;
}

uavcan_protocol_NodeStatus build_local_node_status(TimePoint now, TimePoint start_time)
{
  const auto uptime = std::chrono::duration_cast<std::chrono::seconds>(now - start_time).count();

  uavcan_protocol_NodeStatus status {};
  status.uptime_sec = static_cast<std::uint32_t>(std::min<std::int64_t>(
    uptime < 0 ? 0 : uptime,
    std::numeric_limits<std::uint32_t>::max()));
  status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
  status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
  status.sub_mode = 0;
  status.vendor_specific_status_code = 0;
  return status;
}

DroneCAN::CanardCANFrame to_canard_frame(const CANFrame & frame)
{
  DroneCAN::CanardCANFrame canard_frame {};
  canard_frame.id = frame.id;
  if (frame.is_extended) {
    canard_frame.id |= CANARD_CAN_FRAME_EFF;
  }
  if (frame.frame_type == CANFrameType::Remote) {
    canard_frame.id |= CANARD_CAN_FRAME_RTR;
  }

  canard_frame.data_len = static_cast<std::uint8_t>(std::min<std::size_t>(frame.dlc, sizeof(canard_frame.data)));
  canard_frame.iface_id = 0;
#if CANARD_ENABLE_CANFD
  canard_frame.canfd = frame.is_fd;
#endif
  const auto payload_length = std::min<std::size_t>(frame.dlc, sizeof(canard_frame.data));
  std::copy_n(frame.data.begin(), payload_length, canard_frame.data);
  return canard_frame;
}

CANFrame to_can_frame(const DroneCAN::CanardCANFrame & frame)
{
  CANFrame can_frame {};
  can_frame.id = frame.id & CANARD_CAN_EXT_ID_MASK;
  can_frame.dlc = static_cast<std::uint8_t>(std::min<std::size_t>(frame.data_len, can_frame.data.size()));
  can_frame.is_extended = (frame.id & CANARD_CAN_FRAME_EFF) != 0U;
  can_frame.frame_type =
    (frame.id & CANARD_CAN_FRAME_RTR) != 0U ? CANFrameType::Remote : CANFrameType::Data;
#if CANARD_ENABLE_CANFD
  can_frame.is_fd = frame.canfd;
#else
  can_frame.is_fd = false;
#endif
  can_frame.bitrate_switch = false;
  can_frame.error_state_indicator = false;
  std::fill(can_frame.data.begin(), can_frame.data.end(), 0U);
  std::copy_n(frame.data, std::min<std::size_t>(frame.data_len, can_frame.data.size()), can_frame.data.begin());
  return can_frame;
}

void configure_transfer(DroneCAN::CanardTxTransfer & transfer, bool use_can_fd)
{
#if CANARD_ENABLE_CANFD
  transfer.canfd = use_can_fd;
#else
  (void)use_can_fd;
#endif
#if CANARD_ENABLE_TAO_OPTION
  transfer.tao = true;
#endif
}

#define IFOC_TYPED_REQUEST_LIST(X) \
  X( \
    send_get_clear_error_request, ifoc_GetClearErrorRequest, IFOC_GETCLEARERROR_SIGNATURE, \
    IFOC_GETCLEARERROR_ID, IFOC_GETCLEARERROR_REQUEST_MAX_SIZE, ifoc_GetClearErrorRequest_encode, \
    "GetClearError request") \
  X( \
    send_get_clear_error_index_request, ifoc_GetClearErrorIndexRequest, \
    IFOC_GETCLEARERRORINDEX_SIGNATURE, IFOC_GETCLEARERRORINDEX_ID, \
    IFOC_GETCLEARERRORINDEX_REQUEST_MAX_SIZE, ifoc_GetClearErrorIndexRequest_encode, \
    "GetClearErrorIndex request") \
  X( \
    send_set_control_mode_request, ifoc_SetControlModeRequest, IFOC_SETCONTROLMODE_SIGNATURE, \
    IFOC_SETCONTROLMODE_ID, IFOC_SETCONTROLMODE_REQUEST_MAX_SIZE, ifoc_SetControlModeRequest_encode, \
    "SetControlMode request") \
  X( \
    send_set_debug_cmd_request, ifoc_SetDebugCmdRequest, IFOC_SETDEBUGCMD_SIGNATURE, \
    IFOC_SETDEBUGCMD_ID, IFOC_SETDEBUGCMD_REQUEST_MAX_SIZE, ifoc_SetDebugCmdRequest_encode, \
    "SetDebugCmd request") \
  X( \
    send_set_mit_target_request, ifoc_SetMITTargetRequest, IFOC_SETMITTARGET_SIGNATURE, \
    IFOC_SETMITTARGET_ID, IFOC_SETMITTARGET_REQUEST_MAX_SIZE, ifoc_SetMITTargetRequest_encode, \
    "SetMITTarget request") \
  X( \
    send_set_motor_state_request, ifoc_SetMotorStateRequest, IFOC_SETMOTORSTATE_SIGNATURE, \
    IFOC_SETMOTORSTATE_ID, IFOC_SETMOTORSTATE_REQUEST_MAX_SIZE, ifoc_SetMotorStateRequest_encode, \
    "SetMotorState request") \
  X( \
    send_set_pos_target_request, ifoc_SetPosTargetRequest, IFOC_SETPOSTARGET_SIGNATURE, \
    IFOC_SETPOSTARGET_ID, IFOC_SETPOSTARGET_REQUEST_MAX_SIZE, ifoc_SetPosTargetRequest_encode, \
    "SetPosTarget request") \
  X( \
    send_set_ref_frame_request, ifoc_SetRefFrameRequest, IFOC_SETREFFRAME_SIGNATURE, \
    IFOC_SETREFFRAME_ID, IFOC_SETREFFRAME_REQUEST_MAX_SIZE, ifoc_SetRefFrameRequest_encode, \
    "SetRefFrame request") \
  X( \
    send_set_torque_target_request, ifoc_SetTorqueTargetRequest, IFOC_SETTORQUETARGET_SIGNATURE, \
    IFOC_SETTORQUETARGET_ID, IFOC_SETTORQUETARGET_REQUEST_MAX_SIZE, ifoc_SetTorqueTargetRequest_encode, \
    "SetTorqueTarget request") \
  X( \
    send_set_traj_target_request, ifoc_SetTrajTargetRequest, IFOC_SETTRAJTARGET_SIGNATURE, \
    IFOC_SETTRAJTARGET_ID, IFOC_SETTRAJTARGET_REQUEST_MAX_SIZE, ifoc_SetTrajTargetRequest_encode, \
    "SetTrajTarget request") \
  X( \
    send_set_vel_target_request, ifoc_SetVelTargetRequest, IFOC_SETVELTARGET_SIGNATURE, \
    IFOC_SETVELTARGET_ID, IFOC_SETVELTARGET_REQUEST_MAX_SIZE, ifoc_SetVelTargetRequest_encode, \
    "SetVelTarget request")

#define IFOC_EMPTY_REQUEST_LIST(X) \
  X( \
    send_get_current_motion_request, ifoc_GetCurrentMotionRequest, IFOC_GETCURRENTMOTION_SIGNATURE, \
    IFOC_GETCURRENTMOTION_ID, IFOC_GETCURRENTMOTION_REQUEST_MAX_SIZE, \
    ifoc_GetCurrentMotionRequest_encode, "GetCurrentMotion request") \
  X( \
    send_get_encoders_request, ifoc_GetEncodersRequest, IFOC_GETENCODERS_SIGNATURE, \
    IFOC_GETENCODERS_ID, IFOC_GETENCODERS_REQUEST_MAX_SIZE, ifoc_GetEncodersRequest_encode, \
    "GetEncoders request") \
  X( \
    send_get_os_stats_request, ifoc_GetOSStatsRequest, IFOC_GETOSSTATS_SIGNATURE, \
    IFOC_GETOSSTATS_ID, IFOC_GETOSSTATS_REQUEST_MAX_SIZE, ifoc_GetOSStatsRequest_encode, \
    "GetOSStats request") \
  X( \
    send_get_target_motion_request, ifoc_GetTargetMotionRequest, IFOC_GETTARGETMOTION_SIGNATURE, \
    IFOC_GETTARGETMOTION_ID, IFOC_GETTARGETMOTION_REQUEST_MAX_SIZE, \
    ifoc_GetTargetMotionRequest_encode, "GetTargetMotion request") \
  X( \
    send_get_task_stats_request, ifoc_GetTaskStatsRequest, IFOC_GETTASKSTATS_SIGNATURE, \
    IFOC_GETTASKSTATS_ID, IFOC_GETTASKSTATS_REQUEST_MAX_SIZE, ifoc_GetTaskStatsRequest_encode, \
    "GetTaskStats request")

#define IFOC_NONEMPTY_RESPONSE_LIST(X) \
  X( \
    IFOC_GETCLEARERROR_ID, IFOC_GETCLEARERROR_SIGNATURE, ifoc_GetClearErrorResponse, \
    ifoc_GetClearErrorResponse_decode, handle_get_clear_error_response, \
    notify_node_response_received_get_clear_error, get_clear_error, "ifoc.GetClearError response") \
  X( \
    IFOC_GETCLEARERRORINDEX_ID, IFOC_GETCLEARERRORINDEX_SIGNATURE, ifoc_GetClearErrorIndexResponse, \
    ifoc_GetClearErrorIndexResponse_decode, handle_get_clear_error_index_response, \
    notify_node_response_received_get_clear_error_index, get_clear_error_index, \
    "ifoc.GetClearErrorIndex response") \
  X( \
    IFOC_SETREFFRAME_ID, IFOC_SETREFFRAME_SIGNATURE, ifoc_SetRefFrameResponse, \
    ifoc_SetRefFrameResponse_decode, handle_set_ref_frame_response, \
    notify_node_response_received_set_ref_frame, set_ref_frame, "ifoc.SetRefFrame response") \
  X( \
    IFOC_SETMOTORSTATE_ID, IFOC_SETMOTORSTATE_SIGNATURE, ifoc_SetMotorStateResponse, \
    ifoc_SetMotorStateResponse_decode, handle_set_motor_state_response, \
    notify_node_response_received_set_motor_state, set_motor_state, "ifoc.SetMotorState response") \
  X( \
    IFOC_SETCONTROLMODE_ID, IFOC_SETCONTROLMODE_SIGNATURE, ifoc_SetControlModeResponse, \
    ifoc_SetControlModeResponse_decode, handle_set_control_mode_response, \
    notify_node_response_received_set_control_mode, set_control_mode, \
    "ifoc.SetControlMode response") \
  X( \
    IFOC_GETTARGETMOTION_ID, IFOC_GETTARGETMOTION_SIGNATURE, ifoc_GetTargetMotionResponse, \
    ifoc_GetTargetMotionResponse_decode, handle_get_target_motion_response, \
    notify_node_response_received_get_target_motion, get_target_motion, \
    "ifoc.GetTargetMotion response") \
  X( \
    IFOC_GETCURRENTMOTION_ID, IFOC_GETCURRENTMOTION_SIGNATURE, ifoc_GetCurrentMotionResponse, \
    ifoc_GetCurrentMotionResponse_decode, handle_get_current_motion_response, \
    notify_node_response_received_get_current_motion, get_current_motion, \
    "ifoc.GetCurrentMotion response") \
  X( \
    IFOC_GETENCODERS_ID, IFOC_GETENCODERS_SIGNATURE, ifoc_GetEncodersResponse, \
    ifoc_GetEncodersResponse_decode, handle_get_encoders_response, \
    notify_node_response_received_get_encoders, get_encoders, "ifoc.GetEncoders response") \
  X( \
    IFOC_GETTASKSTATS_ID, IFOC_GETTASKSTATS_SIGNATURE, ifoc_GetTaskStatsResponse, \
    ifoc_GetTaskStatsResponse_decode, handle_get_task_stats_response, \
    notify_node_response_received_get_task_stats, get_task_stats, "ifoc.GetTaskStats response") \
  X( \
    IFOC_GETOSSTATS_ID, IFOC_GETOSSTATS_SIGNATURE, ifoc_GetOSStatsResponse, \
    ifoc_GetOSStatsResponse_decode, handle_get_os_stats_response, \
    notify_node_response_received_get_os_stats, get_os_stats, "ifoc.GetOSStats response")

}  // namespace

struct DroneCANMaster::Impl
{
  struct NodeEntry
  {
    DroneCANNodeState state {};
    TimePoint last_heartbeat {};
    TimePoint last_get_info_request {};
    TimePoint last_param_get_set_request {};
    std::size_t get_info_attempts {0};
    std::size_t param_get_set_attempts {0};
    bool awaiting_info_response {false};
    bool should_request_info {true};
    bool awaiting_param_get_set_response {false};
    bool should_request_parameters {false};
    bool parameters_fetched {false};
    std::uint8_t next_get_info_transfer_id {0};
    std::uint8_t next_param_get_set_transfer_id {0};
    std::uint16_t next_param_get_set_index {0};
  };

  explicit Impl(const DroneCANMasterConfig & master_config)
  : config(master_config),
    start_time(SteadyClock::now()),
    last_heartbeat_publish(start_time - config.heartbeat_period),
    last_cleanup(start_time)
  {
    if (config.master_node_id < CANARD_MIN_NODE_ID || config.master_node_id > CANARD_MAX_NODE_ID) {
      throw std::runtime_error("dronecan.master_node_id must be in range [1, 127]");
    }
    if (config.heartbeat_period.count() <= 0) {
      throw std::runtime_error("DroneCAN heartbeat period must be > 0");
    }
    if (config.offline_timeout.count() <= 0) {
      throw std::runtime_error("DroneCAN offline timeout must be > 0");
    }
    if (config.get_info_retry_interval.count() <= 0) {
      throw std::runtime_error("DroneCAN GetInfo retry interval must be > 0");
    }
    if (config.max_get_info_retries == 0) {
      throw std::runtime_error("DroneCAN max_get_info_retries must be > 0");
    }

    DroneCAN::canardInit(
      &canard,
      memory_pool.data(),
      memory_pool.size(),
      [this](DroneCAN::CanardInstance * instance, DroneCAN::CanardRxTransfer * transfer) {
        on_transfer_received(instance, transfer);
      },
      [this](
        const DroneCAN::CanardInstance * instance,
        std::uint64_t * out_data_type_signature,
        std::uint16_t data_type_id,
        DroneCAN::CanardTransferType transfer_type,
        std::uint8_t source_node_id) {
        return should_accept_transfer(
          instance,
          out_data_type_signature,
          data_type_id,
          transfer_type,
          source_node_id);
      },
      nullptr);
    DroneCAN::canardSetLocalNodeID(&canard, config.master_node_id);
  }

  void handle_received_frame(const CANFrame & frame, TimePoint timestamp)
  {
    std::lock_guard<std::recursive_mutex> lock(canard_mutex_);

    if (!frame.is_extended || frame.frame_type != CANFrameType::Data) {
      return;
    }

    const auto canard_frame = to_canard_frame(frame);
    const int result = DroneCAN::canardHandleRxFrame(&canard, &canard_frame, to_usec(timestamp));
    if (
      result == CANARD_OK ||
      result == -CANARD_ERROR_RX_INCOMPATIBLE_PACKET ||
      result == -CANARD_ERROR_RX_WRONG_ADDRESS ||
      result == -CANARD_ERROR_RX_NOT_WANTED)
    {
      return;
    }

    set_last_error(make_canard_error("canardHandleRxFrame", result));
  }

  void update(TimePoint now, const std::function<void(const CANFrame &)> & transmit)
  {
    std::lock_guard<std::recursive_mutex> lock(canard_mutex_);

    if ((now - last_heartbeat_publish) >= config.heartbeat_period) {
      send_node_status(now);
      last_heartbeat_publish = now;
    }

    if ((now - last_cleanup) >= kTransferCleanupInterval) {
      DroneCAN::canardCleanupStaleTransfers(&canard, to_usec(now));
      last_cleanup = now;
    }

    remove_offline_nodes(now);
    retry_get_info_requests(now);
    retry_param_get_set_requests(now);
    flush_tx_queue(transmit);
  }

  void start(CANDeviceWorker & worker)
  {
    if (running_.exchange(true)) {
      return;
    }

    worker_ = &worker;
    worker_thread_ = std::thread([this]() { run_loop(); });
  }

  void stop()
  {
    if (!running_.exchange(false)) {
      return;
    }

    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }

    worker_ = nullptr;
  }

  bool is_running() const
  {
    return running_.load();
  }

  void register_event_callback(DroneCANEventType type, DroneCANEventCallback callback)
  {
    callbacks[event_type_to_index(type)].push_back(std::move(callback));
  }

  const std::vector<DroneCANNodeState> & get_nodes() const
  {
    return nodes;
  }

  std::string get_last_error() const
  {
    std::lock_guard<std::mutex> lock(last_error_mutex_);
    return last_error;
  }

#define DEFINE_TYPED_REQUEST_METHOD(method_name, request_type, signature, service_id, max_size, encode_fn, label) \
  bool method_name(std::uint8_t node_id, const request_type & request) \
  { \
    return send_service_request<request_type, max_size>( \
      node_id, request, signature, service_id, kServiceRequestPriority, encode_fn, label); \
  }

#define DEFINE_EMPTY_REQUEST_METHOD(method_name, request_type, signature, service_id, max_size, encode_fn, label) \
  bool method_name(std::uint8_t node_id) \
  { \
    request_type request {}; \
    return send_service_request<request_type, max_size>( \
      node_id, request, signature, service_id, kServiceRequestPriority, encode_fn, label); \
  }

  IFOC_TYPED_REQUEST_LIST(DEFINE_TYPED_REQUEST_METHOD)
  IFOC_EMPTY_REQUEST_LIST(DEFINE_EMPTY_REQUEST_METHOD)

#undef DEFINE_TYPED_REQUEST_METHOD
#undef DEFINE_EMPTY_REQUEST_METHOD

  void on_transfer_received(DroneCAN::CanardInstance *, DroneCAN::CanardRxTransfer * transfer)
  {
    const auto received_at = from_usec(transfer->timestamp_usec);

    switch (transfer->data_type_id) {
      case UAVCAN_PROTOCOL_NODESTATUS_ID: {
        switch (transfer->transfer_type) {
          case DroneCAN::CanardTransferTypeBroadcast: {
            uavcan_protocol_NodeStatus status {};
            if (uavcan_protocol_NodeStatus_decode(transfer, &status)) {
              set_last_error("Failed to decode uavcan.protocol.NodeStatus");
              return;
            }
            handle_node_status(*transfer, status, received_at);
            return;
          }

          default:
            return;
        }
      }

      case UAVCAN_PROTOCOL_GETNODEINFO_ID: {
        switch (transfer->transfer_type) {
          case DroneCAN::CanardTransferTypeResponse: {
            uavcan_protocol_GetNodeInfoResponse response {};
            if (uavcan_protocol_GetNodeInfoResponse_decode(transfer, &response)) {
              set_last_error("Failed to decode uavcan.protocol.GetNodeInfo response");
              return;
            }
            handle_get_node_info_response(*transfer, response, received_at);
            return;
          }

          case DroneCAN::CanardTransferTypeRequest: {
            if (transfer->source_node_id == CANARD_BROADCAST_NODE_ID) {
              return;
            }

            uavcan_protocol_GetNodeInfoRequest request {};
            if (uavcan_protocol_GetNodeInfoRequest_decode(transfer, &request)) {
              set_last_error("Failed to decode uavcan.protocol.GetNodeInfo request");
              return;
            }
            DroneCAN::canardReleaseRxTransferPayload(&canard, transfer);
            send_get_node_info_response(*transfer, received_at);
            return;
          }

          default:
            return;
        }
      }

      case UAVCAN_PROTOCOL_PARAM_GETSET_ID: {
        switch (transfer->transfer_type) {
          case DroneCAN::CanardTransferTypeResponse: {
            uavcan_protocol_param_GetSetResponse response {};
            if (uavcan_protocol_param_GetSetResponse_decode(transfer, &response)) {
              set_last_error("Failed to decode uavcan.protocol.param.GetSet response");
              return;
            }
            handle_param_get_set_response(*transfer, response, received_at);
            return;
          }

          default:
            return;
        }
      }

      case IFOC_COMPACTFEEDBACK_ID: {
        switch (transfer->transfer_type) {
          case DroneCAN::CanardTransferTypeBroadcast: {
            ifoc_CompactFeedback feedback {};
            if (ifoc_CompactFeedback_decode(transfer, &feedback)) {
              set_last_error("Failed to decode ifoc.CompactFeedback");
              return;
            }
            handle_compact_feedback(*transfer, feedback);
            return;
          }

          default:
            return;
        }
      }

      case IFOC_MISCFEEDBACK_ID: {
        switch (transfer->transfer_type) {
          case DroneCAN::CanardTransferTypeBroadcast: {
            ifoc_MiscFeedback feedback {};
            if (ifoc_MiscFeedback_decode(transfer, &feedback)) {
              set_last_error("Failed to decode ifoc.MiscFeedback");
              return;
            }
            handle_misc_feedback(*transfer, feedback);
            return;
          }

          default:
            return;
        }
      }

#define HANDLE_NONEMPTY_RESPONSE_CASE( \
    service_id, service_signature, response_type, decode_fn, handler_name, notify_name, field_name, label) \
      case service_id: { \
        switch (transfer->transfer_type) { \
          case DroneCAN::CanardTransferTypeResponse: { \
            response_type response {}; \
            if (decode_fn(transfer, &response)) { \
              set_last_error("Failed to decode " label); \
              return; \
            } \
            handler_name(*transfer, response, received_at); \
            return; \
          } \
 \
          default: \
            return; \
        } \
      }

        IFOC_NONEMPTY_RESPONSE_LIST(HANDLE_NONEMPTY_RESPONSE_CASE)

#undef HANDLE_NONEMPTY_RESPONSE_CASE

      default:
        return;
    }
  }

  bool should_accept_transfer(
    const DroneCAN::CanardInstance *,
    std::uint64_t * out_data_type_signature,
    std::uint16_t data_type_id,
    DroneCAN::CanardTransferType transfer_type,
    std::uint8_t)
  {
    switch (data_type_id) {
      case UAVCAN_PROTOCOL_NODESTATUS_ID:
        switch (transfer_type) {
          case DroneCAN::CanardTransferTypeBroadcast:
            *out_data_type_signature = UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE;
            return true;

          default:
            return false;
        }

      case UAVCAN_PROTOCOL_GETNODEINFO_ID:
        switch (transfer_type) {
          case DroneCAN::CanardTransferTypeRequest:
          case DroneCAN::CanardTransferTypeResponse:
            *out_data_type_signature = UAVCAN_PROTOCOL_GETNODEINFO_SIGNATURE;
            return true;

          default:
            return false;
        }

      case UAVCAN_PROTOCOL_PARAM_GETSET_ID:
        switch (transfer_type) {
          case DroneCAN::CanardTransferTypeResponse:
            *out_data_type_signature = UAVCAN_PROTOCOL_PARAM_GETSET_SIGNATURE;
            return true;

          default:
            return false;
        }

      case IFOC_COMPACTFEEDBACK_ID:
        switch (transfer_type) {
          case DroneCAN::CanardTransferTypeBroadcast:
            *out_data_type_signature = IFOC_COMPACTFEEDBACK_SIGNATURE;
            return true;

          default:
            return false;
        }

      case IFOC_MISCFEEDBACK_ID:
        switch (transfer_type) {
          case DroneCAN::CanardTransferTypeBroadcast:
            *out_data_type_signature = IFOC_MISCFEEDBACK_SIGNATURE;
            return true;

          default:
            return false;
        }

#define ACCEPT_NONEMPTY_RESPONSE_CASE( \
    service_id, service_signature, response_type, decode_fn, handler_name, notify_name, field_name, label) \
      case service_id: \
        switch (transfer_type) { \
          case DroneCAN::CanardTransferTypeResponse: \
            *out_data_type_signature = service_signature; \
            return true; \
 \
          default: \
            return false; \
        }

        IFOC_NONEMPTY_RESPONSE_LIST(ACCEPT_NONEMPTY_RESPONSE_CASE)

#undef ACCEPT_NONEMPTY_RESPONSE_CASE

      default:
        return false;
    }
  }

  void handle_node_status(
    const DroneCAN::CanardRxTransfer & transfer,
    const uavcan_protocol_NodeStatus & status,
    TimePoint received_at)
  {
    if (
      transfer.source_node_id == CANARD_BROADCAST_NODE_ID ||
      transfer.source_node_id == config.master_node_id)
    {
      return;
    }

    auto * entry = find_entry(transfer.source_node_id);
    const bool is_new = entry == nullptr;
    if (entry == nullptr) {
      entries.emplace_back();
      entry = &entries.back();
      entry->state.node_id = transfer.source_node_id;
      entry->should_request_info = !is_status_only_node(transfer.source_node_id);
    }

    if (!is_new && status.uptime_sec < entry->state.uptime_sec) {
      entry->state.info = DroneCANNodeInfo {};
      entry->state.parameters.clear();
      entry->state.parameters_fetched = false;
      entry->get_info_attempts = 0;
      entry->awaiting_info_response = false;
      entry->should_request_info = !is_status_only_node(transfer.source_node_id);
      entry->param_get_set_attempts = 0;
      entry->awaiting_param_get_set_response = false;
      entry->should_request_parameters = false;
      entry->parameters_fetched = false;
      entry->next_param_get_set_index = 0;
    }

    entry->last_heartbeat = received_at;
    entry->state.uptime_sec = status.uptime_sec;
    entry->state.health = status.health;
    entry->state.mode = status.mode;
    entry->state.sub_mode = status.sub_mode;
    entry->state.vendor_specific_status_code = status.vendor_specific_status_code;

    const DroneCANNodeState node_snapshot = entry->state;
    sync_nodes();
    if (is_new) {
      notify_new_node(node_snapshot);
    }
    notify_node_heartbeat(node_snapshot);
  }

  void handle_get_node_info_response(
    const DroneCAN::CanardRxTransfer & transfer,
    const uavcan_protocol_GetNodeInfoResponse & response,
    TimePoint received_at)
  {
    if (
      transfer.source_node_id == CANARD_BROADCAST_NODE_ID ||
      transfer.source_node_id == config.master_node_id)
    {
      return;
    }

    auto * entry = find_entry(transfer.source_node_id);
    if (entry == nullptr) {
      entries.emplace_back();
      entry = &entries.back();
      entry->state.node_id = transfer.source_node_id;
      entry->last_heartbeat = received_at;
    }

    if (received_at > entry->last_heartbeat) {
      entry->last_heartbeat = received_at;
    }
    const auto previous_info = entry->state.info;
    const bool had_info = previous_info.available;
    entry->awaiting_info_response = false;
    entry->should_request_info = false;
    entry->get_info_attempts = 0;
    entry->state.uptime_sec = response.status.uptime_sec;
    entry->state.health = response.status.health;
    entry->state.mode = response.status.mode;
    entry->state.sub_mode = response.status.sub_mode;
    entry->state.vendor_specific_status_code = response.status.vendor_specific_status_code;
    entry->state.info.available = true;
    entry->state.info.name = copy_name_string(response.name.data, response.name.len);
    entry->state.info.software_major = response.software_version.major;
    entry->state.info.software_minor = response.software_version.minor;
    entry->state.info.software_flags = response.software_version.optional_field_flags;
    entry->state.info.software_vcs_commit = response.software_version.vcs_commit;
    entry->state.info.software_image_crc = response.software_version.image_crc;
    entry->state.info.hardware_major = response.hardware_version.major;
    entry->state.info.hardware_minor = response.hardware_version.minor;
    std::copy_n(
      response.hardware_version.unique_id,
      entry->state.info.unique_id.size(),
      entry->state.info.unique_id.begin());

    const bool info_changed =
      !had_info ||
      previous_info.name != entry->state.info.name ||
      previous_info.software_major != entry->state.info.software_major ||
      previous_info.software_minor != entry->state.info.software_minor ||
      previous_info.software_flags != entry->state.info.software_flags ||
      previous_info.software_vcs_commit != entry->state.info.software_vcs_commit ||
      previous_info.software_image_crc != entry->state.info.software_image_crc ||
      previous_info.hardware_major != entry->state.info.hardware_major ||
      previous_info.hardware_minor != entry->state.info.hardware_minor ||
      previous_info.unique_id != entry->state.info.unique_id;
    const bool identity_changed = had_info && previous_info.unique_id != entry->state.info.unique_id;

    if (identity_changed) {
      entry->state.parameters.clear();
      entry->state.parameters_fetched = false;
      entry->parameters_fetched = false;
      entry->awaiting_param_get_set_response = false;
      entry->param_get_set_attempts = 0;
      entry->next_param_get_set_index = 0;
    }

    if (is_parameter_fetch_allowed(entry->state) && entry->state.parameters.empty() && !entry->parameters_fetched) {
      entry->awaiting_param_get_set_response = false;
      entry->should_request_parameters = true;
      entry->param_get_set_attempts = 0;
      entry->next_param_get_set_index = 0;
      entry->state.parameters_fetched = false;
    } else if (!is_parameter_fetch_allowed(entry->state)) {
      entry->state.parameters.clear();
      entry->state.parameters_fetched = false;
      entry->awaiting_param_get_set_response = false;
      entry->should_request_parameters = false;
      entry->param_get_set_attempts = 0;
      entry->parameters_fetched = false;
      entry->next_param_get_set_index = 0;
    }

    const DroneCANNodeState node_snapshot = entry->state;
    sync_nodes();
    if (info_changed) {
      notify_node_info_updated(node_snapshot);
    }
  }

  void handle_param_get_set_response(
    const DroneCAN::CanardRxTransfer & transfer,
    const uavcan_protocol_param_GetSetResponse & response,
    TimePoint received_at)
  {
    if (
      transfer.source_node_id == CANARD_BROADCAST_NODE_ID ||
      transfer.source_node_id == config.master_node_id ||
      is_status_only_node(transfer.source_node_id))
    {
      return;
    }

    auto * entry = find_entry(transfer.source_node_id);
    if (entry == nullptr || !entry->awaiting_param_get_set_response) {
      return;
    }

    if (received_at > entry->last_heartbeat) {
      entry->last_heartbeat = received_at;
    }

    entry->awaiting_param_get_set_response = false;
    entry->param_get_set_attempts = 0;

    if (response.name.len == 0U) {
      entry->should_request_parameters = false;
      entry->parameters_fetched = true;
      entry->state.parameters_fetched = true;

      const DroneCANNodeState node_snapshot = entry->state;
      sync_nodes();
      notify_node_parameters_fetched(node_snapshot);
      return;
    }

    const auto parameter_name = copy_name_string(response.name.data, response.name.len);
    entry->state.parameters[parameter_name] = DroneCANParamEntry {
      to_param_type(response.value),
      to_param_value(response.value)};
    entry->state.parameters_fetched = false;
    ++entry->next_param_get_set_index;
    entry->should_request_parameters = true;

    sync_nodes();
  }

  void handle_compact_feedback(
    const DroneCAN::CanardRxTransfer & transfer,
    const ifoc_CompactFeedback & feedback)
  {
    if (
      transfer.source_node_id == CANARD_BROADCAST_NODE_ID ||
      transfer.source_node_id == config.master_node_id)
    {
      return;
    }

    const auto message = to_compact_feedback_message(feedback);
    notify_node_broadcast_received(transfer.source_node_id, IFOC_COMPACTFEEDBACK_ID, message);
  }

  void handle_misc_feedback(
    const DroneCAN::CanardRxTransfer & transfer,
    const ifoc_MiscFeedback & feedback)
  {
    if (
      transfer.source_node_id == CANARD_BROADCAST_NODE_ID ||
      transfer.source_node_id == config.master_node_id)
    {
      return;
    }

    const auto message = to_misc_feedback_message(feedback);
    notify_node_broadcast_received(transfer.source_node_id, IFOC_MISCFEEDBACK_ID, message);
  }

  bool should_ignore_remote_transfer(const DroneCAN::CanardRxTransfer & transfer) const
  {
    return
      transfer.source_node_id == CANARD_BROADCAST_NODE_ID ||
      transfer.source_node_id == config.master_node_id;
  }

  void touch_known_node(std::uint8_t node_id, TimePoint received_at)
  {
    auto * entry = find_entry(node_id);
    if (entry != nullptr && received_at > entry->last_heartbeat) {
      entry->last_heartbeat = received_at;
    }
  }

#define DEFINE_RESPONSE_HANDLER( \
    service_id, service_signature, response_type, decode_fn, handler_name, notify_name, field_name, label) \
  void handler_name( \
    const DroneCAN::CanardRxTransfer & transfer, \
    const response_type & response, \
    TimePoint received_at) \
  { \
    if (should_ignore_remote_transfer(transfer)) { \
      return; \
    } \
    touch_known_node(transfer.source_node_id, received_at); \
    notify_name(transfer.source_node_id, service_id, response); \
  } \
 \
  void notify_name(std::uint8_t node_id, std::uint16_t response_id, const response_type & response) \
  { \
    DroneCANNodeResponseReceivedEventArgs args {}; \
    args.response_id = response_id; \
    args.field_name = &response; \
    notify_callbacks(DroneCANEventType::NodeResponseReceived, node_id, 1U, &args); \
  }

  IFOC_NONEMPTY_RESPONSE_LIST(DEFINE_RESPONSE_HANDLER)

#undef DEFINE_RESPONSE_HANDLER

  void send_get_node_info_response(const DroneCAN::CanardRxTransfer & request, TimePoint now)
  {
    uavcan_protocol_GetNodeInfoResponse response {};
    response.status = build_local_node_status(now, start_time);
    response.software_version.major = 1;
    response.software_version.minor = 0;
    response.software_version.optional_field_flags = 0;
    response.software_version.vcs_commit = 0;
    response.software_version.image_crc = 0;
    response.hardware_version.major = 1;
    response.hardware_version.minor = 0;
    response.hardware_version.certificate_of_authenticity.len = 0;
    response.name.len = static_cast<std::uint8_t>(
      std::min<std::size_t>(sizeof(kMasterNodeName) - 1U, sizeof(response.name.data)));
    std::memcpy(response.name.data, kMasterNodeName, response.name.len);

    std::array<std::uint8_t, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE> payload {};
    const auto payload_length = static_cast<std::uint16_t>(
      uavcan_protocol_GetNodeInfoResponse_encode(
        &response,
        payload.data()
#if CANARD_ENABLE_TAO_OPTION
        ,
        true
#endif
      ));

    auto transfer_id = request.transfer_id;
    DroneCAN::CanardTxTransfer transfer {};
    DroneCAN::canardInitTxTransfer(&transfer);
    transfer.transfer_type = DroneCAN::CanardTransferTypeResponse;
    transfer.data_type_signature = UAVCAN_PROTOCOL_GETNODEINFO_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_ID;
    transfer.inout_transfer_id = &transfer_id;
    transfer.priority = request.priority;
    transfer.payload = payload.data();
    transfer.payload_len = payload_length;
    configure_transfer(transfer, config.use_can_fd);

    const int result = DroneCAN::canardRequestOrRespondObj(&canard, request.source_node_id, &transfer);
    if (result < 0) {
      set_last_error(make_canard_error("canardRequestOrRespondObj(GetNodeInfo response)", result));
    }
  }

  void send_node_status(TimePoint now)
  {
    const auto status = build_local_node_status(now, start_time);
    auto mutable_status = status;

    std::array<std::uint8_t, UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE> payload {};
    const auto payload_length = static_cast<std::uint16_t>(
      uavcan_protocol_NodeStatus_encode(
        &mutable_status,
        payload.data()
#if CANARD_ENABLE_TAO_OPTION
        ,
        true
#endif
      ));

    DroneCAN::CanardTxTransfer transfer {};
    DroneCAN::canardInitTxTransfer(&transfer);
    transfer.transfer_type = DroneCAN::CanardTransferTypeBroadcast;
    transfer.data_type_signature = UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID;
    transfer.inout_transfer_id = &next_node_status_transfer_id;
    transfer.priority = CANARD_TRANSFER_PRIORITY_LOW;
    transfer.payload = payload.data();
    transfer.payload_len = payload_length;
    configure_transfer(transfer, config.use_can_fd);

    const int result = DroneCAN::canardBroadcastObj(&canard, &transfer);
    if (result < 0) {
      set_last_error(make_canard_error("canardBroadcastObj(NodeStatus)", result));
    }
  }

  void retry_get_info_requests(TimePoint now)
  {
    for (auto & entry : entries) {
      if (is_status_only_node(entry.state.node_id)) {
        entry.awaiting_info_response = false;
        entry.should_request_info = false;
        continue;
      }
      if (entry.state.info.available) {
        continue;
      }
      if (entry.get_info_attempts >= config.max_get_info_retries) {
        continue;
      }
      if (
        entry.get_info_attempts > 0 &&
        (now - entry.last_get_info_request) < config.get_info_retry_interval)
      {
        continue;
      }
      if (!entry.should_request_info && !entry.awaiting_info_response) {
        continue;
      }

      request_get_node_info(entry, now);
    }
  }

  void retry_param_get_set_requests(TimePoint now)
  {
    for (auto & entry : entries) {
      if (
        !is_parameter_fetch_allowed(entry.state) ||
        !entry.state.info.available ||
        entry.parameters_fetched)
      {
        entry.awaiting_param_get_set_response = false;
        entry.should_request_parameters = false;
        continue;
      }
      if (entry.param_get_set_attempts >= config.max_get_info_retries) {
        std::ostringstream stream;
        stream << "ParamGetSet retries exhausted for node " << static_cast<int>(entry.state.node_id)
               << " at index " << entry.next_param_get_set_index;
        set_last_error(stream.str());
        entry.param_get_set_attempts = 0;
      }
      if (
        entry.param_get_set_attempts > 0 &&
        (now - entry.last_param_get_set_request) < config.get_info_retry_interval)
      {
        continue;
      }
      if (!entry.should_request_parameters && !entry.awaiting_param_get_set_response) {
        continue;
      }

      request_param_get_set(entry, now);
    }
  }

  void request_get_node_info(NodeEntry & entry, TimePoint now)
  {
    if (is_status_only_node(entry.state.node_id)) {
      entry.awaiting_info_response = false;
      entry.should_request_info = false;
      return;
    }

    uavcan_protocol_GetNodeInfoRequest request {};
    std::array<std::uint8_t, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_MAX_SIZE> payload {};
    const auto payload_length = static_cast<std::uint16_t>(
      uavcan_protocol_GetNodeInfoRequest_encode(
        &request,
        payload.data()
#if CANARD_ENABLE_TAO_OPTION
        ,
        true
#endif
      ));

    DroneCAN::CanardTxTransfer transfer {};
    DroneCAN::canardInitTxTransfer(&transfer);
    transfer.transfer_type = DroneCAN::CanardTransferTypeRequest;
    transfer.data_type_signature = UAVCAN_PROTOCOL_GETNODEINFO_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_ID;
    transfer.inout_transfer_id = &entry.next_get_info_transfer_id;
    transfer.priority = CANARD_TRANSFER_PRIORITY_LOWEST - 1U;
    transfer.payload = payload.data();
    transfer.payload_len = payload_length;
    configure_transfer(transfer, config.use_can_fd);

    entry.last_get_info_request = now;
    const int result = DroneCAN::canardRequestOrRespondObj(&canard, entry.state.node_id, &transfer);
    if (result < 0) {
      entry.awaiting_info_response = false;
      entry.should_request_info = true;
      set_last_error(make_canard_error("canardRequestOrRespondObj(GetNodeInfo request)", result));
      return;
    }

    entry.awaiting_info_response = true;
    entry.should_request_info = true;
    ++entry.get_info_attempts;
  }

  void request_param_get_set(NodeEntry & entry, TimePoint now)
  {
    if (!is_parameter_fetch_allowed(entry.state)) {
      entry.awaiting_param_get_set_response = false;
      entry.should_request_parameters = false;
      return;
    }

    uavcan_protocol_param_GetSetRequest request {};
    request.index = entry.next_param_get_set_index;
    request.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY;
    request.name.len = 0;

    std::array<std::uint8_t, UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_MAX_SIZE> payload {};
    const auto payload_length = static_cast<std::uint16_t>(
      uavcan_protocol_param_GetSetRequest_encode(
        &request,
        payload.data()
#if CANARD_ENABLE_TAO_OPTION
        ,
        true
#endif
      ));

    DroneCAN::CanardTxTransfer transfer {};
    DroneCAN::canardInitTxTransfer(&transfer);
    transfer.transfer_type = DroneCAN::CanardTransferTypeRequest;
    transfer.data_type_signature = UAVCAN_PROTOCOL_PARAM_GETSET_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_PARAM_GETSET_ID;
    transfer.inout_transfer_id = &entry.next_param_get_set_transfer_id;
    transfer.priority = CANARD_TRANSFER_PRIORITY_LOWEST - 1U;
    transfer.payload = payload.data();
    transfer.payload_len = payload_length;
    configure_transfer(transfer, config.use_can_fd);

    entry.last_param_get_set_request = now;
    const int result = DroneCAN::canardRequestOrRespondObj(&canard, entry.state.node_id, &transfer);
    if (result < 0) {
      entry.awaiting_param_get_set_response = false;
      entry.should_request_parameters = true;
      set_last_error(make_canard_error("canardRequestOrRespondObj(ParamGetSet request)", result));
      return;
    }

    entry.awaiting_param_get_set_response = true;
    entry.should_request_parameters = false;
    ++entry.param_get_set_attempts;
  }

  template<typename Request, std::size_t BufferSize>
  bool send_service_request(
    std::uint8_t node_id,
    const Request & request,
    std::uint64_t data_type_signature,
    std::uint16_t data_type_id,
    std::uint8_t priority,
    std::uint32_t (*encode_fn)(
      Request *,
      std::uint8_t *
#if CANARD_ENABLE_TAO_OPTION
      , bool
#endif
    ),
    const char * operation)
  {
    if (node_id == CANARD_BROADCAST_NODE_ID || is_status_only_node(node_id)) {
      std::ostringstream stream;
      stream << operation << " rejected for non-addressable node "
             << static_cast<int>(node_id);
      set_last_error(stream.str());
      return false;
    }

    if (node_id == config.master_node_id) {
      std::ostringstream stream;
      stream << operation << " rejected for local node "
             << static_cast<int>(node_id);
      set_last_error(stream.str());
      return false;
    }

    std::lock_guard<std::recursive_mutex> lock(canard_mutex_);

    Request mutable_request = request;
    std::array<std::uint8_t, BufferSize> payload {};
    const auto payload_length = static_cast<std::uint16_t>(
      encode_fn(
        &mutable_request,
        payload.data()
#if CANARD_ENABLE_TAO_OPTION
        ,
        true
#endif
      ));

    auto & transfer_id = next_service_transfer_ids[make_service_transfer_key(node_id, data_type_id)];

    DroneCAN::CanardTxTransfer transfer {};
    DroneCAN::canardInitTxTransfer(&transfer);
    transfer.transfer_type = DroneCAN::CanardTransferTypeRequest;
    transfer.data_type_signature = data_type_signature;
    transfer.data_type_id = data_type_id;
    transfer.inout_transfer_id = &transfer_id;
    transfer.priority = priority;
    transfer.payload = payload.data();
    transfer.payload_len = payload_length;
    configure_transfer(transfer, config.use_can_fd);

    const int result = DroneCAN::canardRequestOrRespondObj(&canard, node_id, &transfer);
    if (result < 0) {
      std::ostringstream stream;
      stream << "canardRequestOrRespondObj(" << operation << ')';
      set_last_error(make_canard_error(stream.str().c_str(), result));
      return false;
    }

    return true;
  }

  void flush_tx_queue(const std::function<void(const CANFrame &)> & transmit)
  {
    while (auto * queued_frame = DroneCAN::canardPeekTxQueue(&canard)) {
      transmit(to_can_frame(*queued_frame));
      DroneCAN::canardPopTxQueue(&canard);
    }
  }

  void remove_offline_nodes(TimePoint now)
  {
    bool changed = false;
    std::vector<DroneCANNodeState> offline_nodes;
    auto iterator = entries.begin();
    while (iterator != entries.end()) {
      if ((now - iterator->last_heartbeat) > config.offline_timeout) {
        offline_nodes.push_back(iterator->state);
        iterator = entries.erase(iterator);
        changed = true;
        continue;
      }
      ++iterator;
    }

    if (changed) {
      sync_nodes();
      for (const auto & node : offline_nodes) {
        notify_node_offline(node);
      }
    }
  }

  NodeEntry * find_entry(std::uint8_t node_id)
  {
    auto iterator = std::find_if(
      entries.begin(),
      entries.end(),
      [node_id](const NodeEntry & entry) { return entry.state.node_id == node_id; });
    return iterator == entries.end() ? nullptr : &(*iterator);
  }

  void notify_new_node(const DroneCANNodeState & node)
  {
    DroneCANNewNodeEventArgs args {};
    args.node = &node;
    notify_callbacks(DroneCANEventType::NewNode, node.node_id, 1U, &args);
  }

  void notify_node_info_updated(const DroneCANNodeState & node)
  {
    DroneCANNodeInfoUpdatedEventArgs args {};
    args.node = &node;
    notify_callbacks(DroneCANEventType::NodeInfoUpdated, node.node_id, 1U, &args);
  }

  void notify_node_heartbeat(const DroneCANNodeState & node)
  {
    DroneCANNodeHeartbeatEventArgs args {};
    args.node = &node;
    notify_callbacks(DroneCANEventType::NodeHeartbeat, node.node_id, 1U, &args);
  }

  void notify_node_parameters_fetched(const DroneCANNodeState & node)
  {
    DroneCANNodeParametersFetchedEventArgs args {};
    args.node = &node;
    args.parameters = &node.parameters;
    notify_callbacks(DroneCANEventType::NodeParametersFetched, node.node_id, 1U, &args);
  }

  void notify_node_broadcast_received(
    std::uint8_t node_id,
    std::uint16_t message_id,
    const DroneCANCompactFeedbackMessage & message)
  {
    DroneCANNodeBroadcastReceivedEventArgs args {};
    args.message_id = message_id;
    args.compact_feedback = &message;
    args.misc_feedback = nullptr;
    notify_callbacks(DroneCANEventType::NodeBroadcastReceived, node_id, 1U, &args);
  }

  void notify_node_broadcast_received(
    std::uint8_t node_id,
    std::uint16_t message_id,
    const DroneCANMiscFeedbackMessage & message)
  {
    DroneCANNodeBroadcastReceivedEventArgs args {};
    args.message_id = message_id;
    args.compact_feedback = nullptr;
    args.misc_feedback = &message;
    notify_callbacks(DroneCANEventType::NodeBroadcastReceived, node_id, 1U, &args);
  }

  void notify_node_offline(const DroneCANNodeState & node)
  {
    DroneCANNodeOfflineEventArgs args {};
    args.node = &node;
    notify_callbacks(DroneCANEventType::NodeOffline, node.node_id, 1U, &args);
  }

  void notify_callbacks(
    DroneCANEventType type,
    std::uint8_t node_id,
    std::size_t argc,
    void * argv)
  {
    for (const auto & callback : callbacks[event_type_to_index(type)]) {
      callback(node_id, argc, argv);
    }
  }

  void sync_nodes()
  {
    nodes.clear();
    nodes.reserve(entries.size());
    for (const auto & entry : entries) {
      nodes.push_back(entry.state);
    }

    std::sort(
      nodes.begin(),
      nodes.end(),
      [](const DroneCANNodeState & lhs, const DroneCANNodeState & rhs) {
        return lhs.node_id < rhs.node_id;
      });
  }

  void set_last_error(std::string error_message)
  {
    std::lock_guard<std::mutex> lock(last_error_mutex_);
    last_error = std::move(error_message);
  }

  void run_loop()
  {
    while (running_.load()) {
      if (worker_ != nullptr) {
        CANFrame frame;
        while (worker_->try_pop_received_frame(frame)) {
          handle_received_frame(frame, SteadyClock::now());
        }
        update(
          SteadyClock::now(),
          [this](const CANFrame & transmit_frame) {
            if (worker_ != nullptr) {
              worker_->enqueue_transmit_frame(transmit_frame);
            }
          });
      }
      std::this_thread::sleep_for(kReceiveLoopInterval);
    }
  }

  DroneCANMasterConfig config {};
  std::array<std::uint8_t, kCanardMemoryPoolSize> memory_pool {};
  DroneCAN::CanardInstance canard {};
  std::vector<NodeEntry> entries {};
  std::vector<DroneCANNodeState> nodes {};
  std::array<std::vector<DroneCANEventCallback>, 7> callbacks {};
  std::unordered_map<std::uint32_t, std::uint8_t> next_service_transfer_ids {};
  CANDeviceWorker * worker_ {nullptr};
  TimePoint start_time {};
  TimePoint last_heartbeat_publish {};
  TimePoint last_cleanup {};
  mutable std::recursive_mutex canard_mutex_ {};
  mutable std::mutex last_error_mutex_ {};
  std::string last_error {};
  std::atomic<bool> running_ {false};
  std::thread worker_thread_ {};
  std::uint8_t next_node_status_transfer_id {0};
};

DroneCANMaster::DroneCANMaster(const DroneCANMasterConfig & config)
: impl_(std::make_unique<Impl>(config))
{
}

DroneCANMaster::~DroneCANMaster()
{
  stop();
}
DroneCANMaster::DroneCANMaster(DroneCANMaster &&) noexcept = default;
DroneCANMaster & DroneCANMaster::operator=(DroneCANMaster &&) noexcept = default;

void DroneCANMaster::handle_received_frame(const CANFrame & frame, TimePoint timestamp)
{
  impl_->handle_received_frame(frame, timestamp);
}

void DroneCANMaster::update(TimePoint now, const std::function<void(const CANFrame &)> & transmit)
{
  impl_->update(now, transmit);
}

void DroneCANMaster::start(CANDeviceWorker & worker)
{
  impl_->start(worker);
}

void DroneCANMaster::stop()
{
  impl_->stop();
}

bool DroneCANMaster::is_running() const
{
  return impl_->is_running();
}

void DroneCANMaster::register_event_callback(DroneCANEventType type, DroneCANEventCallback callback)
{
  impl_->register_event_callback(type, std::move(callback));
}

const std::vector<DroneCANNodeState> & DroneCANMaster::get_nodes() const
{
  return impl_->get_nodes();
}

std::string DroneCANMaster::get_last_error() const
{
  return impl_->get_last_error();
}

#define DEFINE_PUBLIC_TYPED_REQUEST_METHOD( \
    method_name, request_type, signature, service_id, max_size, encode_fn, label) \
  bool DroneCANMaster::method_name(std::uint8_t node_id, const request_type & request) \
  { \
    return impl_->method_name(node_id, request); \
  }

#define DEFINE_PUBLIC_EMPTY_REQUEST_METHOD( \
    method_name, request_type, signature, service_id, max_size, encode_fn, label) \
  bool DroneCANMaster::method_name(std::uint8_t node_id) \
  { \
    return impl_->method_name(node_id); \
  }

IFOC_TYPED_REQUEST_LIST(DEFINE_PUBLIC_TYPED_REQUEST_METHOD)
IFOC_EMPTY_REQUEST_LIST(DEFINE_PUBLIC_EMPTY_REQUEST_METHOD)

#undef DEFINE_PUBLIC_TYPED_REQUEST_METHOD
#undef DEFINE_PUBLIC_EMPTY_REQUEST_METHOD

std::string format_dronecan_node_state(const DroneCANNodeState & node)
{
  std::ostringstream stream;
  stream << "node=" << static_cast<int>(node.node_id)
         << " uptime=" << node.uptime_sec << "s"
         << " health=" << static_cast<int>(node.health)
         << " mode=" << static_cast<int>(node.mode)
         << " sub_mode=" << static_cast<int>(node.sub_mode)
         << " vendor=0x" << std::hex << std::uppercase << node.vendor_specific_status_code;

  if (node.info.available) {
    stream << std::dec
           << " name=\"" << node.info.name << "\""
           << " sw=" << static_cast<int>(node.info.software_major)
           << '.' << static_cast<int>(node.info.software_minor)
           << " hw=" << static_cast<int>(node.info.hardware_major)
           << '.' << static_cast<int>(node.info.hardware_minor)
           << " uid=" << format_unique_id(node.info.unique_id);
  }

  return stream.str();
}

#undef IFOC_NONEMPTY_RESPONSE_LIST
#undef IFOC_EMPTY_REQUEST_LIST
#undef IFOC_TYPED_REQUEST_LIST

}  // namespace ifoc_control
