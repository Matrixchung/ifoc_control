#include "ifoc_control/ipc/backend_server.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string_view>
#include <type_traits>
#include <vector>

#include "ifoc_control/ipc/backend_protocol.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

namespace ifoc_control
{

namespace
{

using SteadyClock = std::chrono::steady_clock;

constexpr std::string_view kUnixCommandDefault = "unix:/tmp/ifoc/command.sock";
constexpr std::string_view kUnixTelemetryDefault = "unix:/tmp/ifoc/telemetry.sock";
constexpr std::string_view kTcpCommandDefault = "tcp://127.0.0.1:46000";
constexpr std::string_view kTcpTelemetryDefault = "tcp://127.0.0.1:46001";
constexpr std::size_t kMaxFrameSize = 64U * 1024U;
constexpr auto kTelemetryPublishInterval = std::chrono::microseconds(100);

enum class EndpointKind
{
  Unix,
  Tcp
};

struct ResolvedEndpoint
{
  EndpointKind kind {EndpointKind::Unix};
  std::string host {};
  std::uint16_t port {0};
  std::string path {};
};

#ifdef _WIN32
using socket_handle_t = SOCKET;
constexpr socket_handle_t kInvalidSocket = INVALID_SOCKET;
#else
using socket_handle_t = int;
constexpr socket_handle_t kInvalidSocket = -1;
#endif

#ifdef _WIN32
struct WinsockGuard
{
  WinsockGuard()
  {
    WSADATA data {};
    initialized = (WSAStartup(MAKEWORD(2, 2), &data) == 0);
  }

  ~WinsockGuard()
  {
    if (initialized) {
      WSACleanup();
    }
  }

  bool initialized {false};
};
#endif

template<typename T>
void append_pod(std::vector<std::uint8_t> & buffer, const T & value)
{
  static_assert(std::is_trivially_copyable_v<T>);
  const auto * bytes = reinterpret_cast<const std::uint8_t *>(&value);
  buffer.insert(buffer.end(), bytes, bytes + sizeof(T));
}

void copy_truncated_string(char * destination, std::size_t capacity, const std::string & source)
{
  if (capacity == 0U) {
    return;
  }

  const auto length = std::min<std::size_t>(capacity - 1U, source.size());
  std::memset(destination, 0, capacity);
  std::memcpy(destination, source.data(), length);
}

BackendMotorDescriptorWire to_descriptor_wire(const Motor & motor)
{
  BackendMotorDescriptorWire wire {};
  wire.node_id = motor.node_id;
  wire.uptime_sec = motor.uptime_sec;
  wire.uuid = motor.uuid;
  wire.param_available = motor.param_available ? 1U : 0U;
  copy_truncated_string(wire.name, sizeof(wire.name), motor.name);
  copy_truncated_string(wire.sw_version, sizeof(wire.sw_version), motor.sw_version);
  return wire;
}

BackendMotorStateWire to_state_wire(const Motor & motor)
{
  BackendMotorStateWire wire {};
  wire.node_id = motor.node_id;
  wire.uuid = motor.uuid;
  wire.uptime_sec = motor.uptime_sec;
  wire.state = motor.state.state;
  wire.control_mode = motor.state.control_mode;
  wire.has_error = motor.state.has_error ? 1U : 0U;
  wire.is_armed = motor.state.is_armed ? 1U : 0U;
  wire.rt_task_time_us = motor.state.rt_task_time_us;
  wire.core_temp_celsius = motor.state.core_temp_celsius;
  wire.mosfet_temp_celsius = motor.state.mosfet_temp_celsius;
  wire.motor_temp_celsius = motor.state.motor_temp_celsius;
  wire.q_axis_current = motor.state.q_axis_current;
  wire.dc_bus_voltage = motor.state.dc_bus_voltage;
  wire.dc_bus_current = motor.state.dc_bus_current;
  wire.output_single_round_rad = motor.state.output_single_round_rad;
  wire.output_velocity_rpm = motor.state.output_velocity_rpm;
  wire.output_torque_nm = motor.state.output_torque_nm;
  wire.output_full_rotations = motor.state.output_full_rotations;
  wire.output_multi_round_rad = motor.state.output_multi_round_rad;
  return wire;
}

std::vector<std::uint8_t> build_message(BackendFrameType type, const void * payload, std::uint32_t payload_size)
{
  BackendFrameHeader header {};
  header.type = static_cast<std::uint16_t>(type);
  header.payload_size = payload_size;

  std::vector<std::uint8_t> buffer;
  buffer.reserve(sizeof(header) + payload_size);
  append_pod(buffer, header);
  if (payload_size > 0U && payload != nullptr) {
    const auto * bytes = static_cast<const std::uint8_t *>(payload);
    buffer.insert(buffer.end(), bytes, bytes + payload_size);
  }
  return buffer;
}

std::uint64_t steady_clock_now_usec()
{
  return static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::microseconds>(
      SteadyClock::now().time_since_epoch()).count());
}

std::vector<std::uint8_t> build_topology_payload(const std::vector<Motor> & motors)
{
  BackendTopologySnapshotHeader snapshot_header {};
  snapshot_header.count = static_cast<std::uint32_t>(motors.size());

  std::vector<std::uint8_t> payload;
  payload.reserve(sizeof(snapshot_header) + motors.size() * sizeof(BackendMotorDescriptorWire));
  append_pod(payload, snapshot_header);
  for (const auto & motor : motors) {
    const auto descriptor = to_descriptor_wire(motor);
    append_pod(payload, descriptor);
  }
  return payload;
}

std::vector<std::uint8_t> build_topology_message(const std::vector<Motor> & motors)
{
  const auto payload = build_topology_payload(motors);
  return build_message(
    BackendFrameType::TopologySnapshot,
    payload.data(),
    static_cast<std::uint32_t>(payload.size()));
}

std::string default_endpoint_for(
  const std::string & configured,
  bool telemetry)
{
  if (configured != "auto") {
    return configured;
  }

#ifdef _WIN32
  return std::string(telemetry ? kTcpTelemetryDefault : kTcpCommandDefault);
#else
  return std::string(telemetry ? kUnixTelemetryDefault : kUnixCommandDefault);
#endif
}

bool starts_with(std::string_view value, std::string_view prefix)
{
  return value.rfind(prefix, 0U) == 0U;
}

bool parse_port(const std::string & value, std::uint16_t & port)
{
  try {
    const auto parsed = std::stoul(value);
    if (parsed > 65535U) {
      return false;
    }
    port = static_cast<std::uint16_t>(parsed);
    return true;
  } catch (...) {
    return false;
  }
}

bool resolve_endpoint(const std::string & configured, bool telemetry, ResolvedEndpoint & endpoint)
{
  const std::string resolved = default_endpoint_for(configured, telemetry);
  if (starts_with(resolved, "unix:")) {
#ifdef _WIN32
    (void)endpoint;
    return false;
#else
    endpoint.kind = EndpointKind::Unix;
    endpoint.path = resolved.substr(5);
    return !endpoint.path.empty();
#endif
  }

  if (starts_with(resolved, "tcp://")) {
    endpoint.kind = EndpointKind::Tcp;
    const auto address = resolved.substr(6);
    const auto separator = address.rfind(':');
    if (separator == std::string::npos) {
      return false;
    }
    endpoint.host = address.substr(0, separator);
    return parse_port(address.substr(separator + 1U), endpoint.port);
  }

  return false;
}

void close_socket(socket_handle_t & fd)
{
  if (fd != kInvalidSocket) {
#ifdef _WIN32
    ::closesocket(fd);
#else
    ::close(fd);
#endif
    fd = kInvalidSocket;
  }
}

bool send_all(socket_handle_t fd, const std::uint8_t * data, std::size_t length)
{
  std::size_t sent = 0U;
  while (sent < length) {
    const auto result = ::send(
      fd,
      reinterpret_cast<const char *>(data + sent),
      static_cast<int>(length - sent),
      0);
    if (result <= 0) {
      return false;
    }
    sent += static_cast<std::size_t>(result);
  }
  return true;
}

bool recv_exact(socket_handle_t fd, std::uint8_t * data, std::size_t length)
{
  std::size_t received = 0U;
  while (received < length) {
    const auto result = ::recv(
      fd,
      reinterpret_cast<char *>(data + received),
      static_cast<int>(length - received),
      0);
    if (result <= 0) {
      return false;
    }
    received += static_cast<std::size_t>(result);
  }
  return true;
}

bool send_message(
  socket_handle_t fd,
  EndpointKind kind,
  const std::vector<std::uint8_t> & message)
{
#ifndef _WIN32
  if (kind == EndpointKind::Unix) {
    const auto result = ::send(
      fd,
      reinterpret_cast<const char *>(message.data()),
      static_cast<int>(message.size()),
      0);
    return result == static_cast<ssize_t>(message.size());
  }
#else
  (void)kind;
#endif

  return send_all(fd, message.data(), message.size());
}

bool receive_message(
  socket_handle_t fd,
  EndpointKind kind,
  std::vector<std::uint8_t> & message)
{
  message.clear();

#ifndef _WIN32
  if (kind == EndpointKind::Unix) {
    message.resize(kMaxFrameSize);
    const auto result = ::recv(
      fd,
      reinterpret_cast<char *>(message.data()),
      static_cast<int>(message.size()),
      0);
    if (result <= 0) {
      message.clear();
      return false;
    }
    message.resize(static_cast<std::size_t>(result));
    return true;
  }
#else
  (void)kind;
#endif

  BackendFrameHeader header {};
  if (!recv_exact(fd, reinterpret_cast<std::uint8_t *>(&header), sizeof(header))) {
    return false;
  }
  if (
    header.magic != kBackendFrameMagic ||
    header.version != kBackendProtocolVersion ||
    header.payload_size > (kMaxFrameSize - sizeof(header)))
  {
    return false;
  }

  message.resize(sizeof(header) + header.payload_size);
  std::memcpy(message.data(), &header, sizeof(header));
  if (header.payload_size > 0U) {
    if (!recv_exact(fd, message.data() + sizeof(header), header.payload_size)) {
      message.clear();
      return false;
    }
  }

  return true;
}

bool create_listener(const ResolvedEndpoint & endpoint, socket_handle_t & listen_fd, std::string & error)
{
  close_socket(listen_fd);

  if (endpoint.kind == EndpointKind::Unix) {
#ifdef _WIN32
    error = "AF_UNIX is not supported on Windows in BackendServer";
    return false;
#else
    listen_fd = ::socket(AF_UNIX, SOCK_SEQPACKET, 0);
    if (listen_fd < 0) {
      error = "Failed to create AF_UNIX socket";
      return false;
    }

    std::filesystem::create_directories(std::filesystem::path(endpoint.path).parent_path());
    ::unlink(endpoint.path.c_str());

    sockaddr_un address {};
    address.sun_family = AF_UNIX;
    std::snprintf(address.sun_path, sizeof(address.sun_path), "%s", endpoint.path.c_str());
    if (::bind(listen_fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
      error = "Failed to bind AF_UNIX socket: " + endpoint.path;
      close_socket(listen_fd);
      return false;
    }
    if (::listen(listen_fd, 1) < 0) {
      error = "Failed to listen on AF_UNIX socket: " + endpoint.path;
      close_socket(listen_fd);
      return false;
    }
    return true;
#endif
  }

  listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd == kInvalidSocket) {
    error = "Failed to create TCP socket";
    return false;
  }

  int reuse = 1;
  ::setsockopt(
    listen_fd,
    SOL_SOCKET,
    SO_REUSEADDR,
    reinterpret_cast<const char *>(&reuse),
    sizeof(reuse));

  sockaddr_in address {};
  address.sin_family = AF_INET;
  address.sin_port = htons(endpoint.port);
  if (::inet_pton(AF_INET, endpoint.host.c_str(), &address.sin_addr) != 1) {
    error = "Invalid TCP host: " + endpoint.host;
    close_socket(listen_fd);
    return false;
  }
  if (::bind(listen_fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
    error = "Failed to bind TCP socket";
    close_socket(listen_fd);
    return false;
  }
  if (::listen(listen_fd, 1) < 0) {
    error = "Failed to listen on TCP socket";
    close_socket(listen_fd);
    return false;
  }
  return true;
}

socket_handle_t accept_client(socket_handle_t listen_fd)
{
  return ::accept(listen_fd, nullptr, nullptr);
}

}  // namespace

struct BackendServer::Impl
{
#ifdef _WIN32
  WinsockGuard winsock {};
#endif
  ResolvedEndpoint command_endpoint {};
  ResolvedEndpoint telemetry_endpoint {};
  socket_handle_t command_listen_fd {kInvalidSocket};
  socket_handle_t telemetry_listen_fd {kInvalidSocket};
  socket_handle_t command_client_fd {kInvalidSocket};
  socket_handle_t telemetry_client_fd {kInvalidSocket};
};

BackendServer::BackendServer(MotorController & motor_controller, const BackendServerConfig & config)
: motor_controller_(motor_controller),
  config_(config),
  impl_(std::make_unique<Impl>())
{
}

BackendServer::~BackendServer()
{
  stop();
}

bool BackendServer::start()
{
  if (running_.exchange(true)) {
    return true;
  }

  if (!start_command_endpoint() || !start_telemetry_endpoint()) {
    running_.store(false);
    stop();
    return false;
  }

  command_rx_thread_ = std::thread([this]() { run_command_loop(); });
  telemetry_tx_thread_ = std::thread([this]() { run_telemetry_loop(); });
  return true;
}

void BackendServer::stop()
{
  if (!running_.exchange(false)) {
    return;
  }

  close_socket(impl_->command_client_fd);
  close_socket(impl_->telemetry_client_fd);
  close_socket(impl_->command_listen_fd);
  close_socket(impl_->telemetry_listen_fd);
  if (!impl_->command_endpoint.path.empty() && impl_->command_endpoint.kind == EndpointKind::Unix) {
#ifndef _WIN32
    ::unlink(impl_->command_endpoint.path.c_str());
#endif
  }
  if (!impl_->telemetry_endpoint.path.empty() && impl_->telemetry_endpoint.kind == EndpointKind::Unix) {
#ifndef _WIN32
    ::unlink(impl_->telemetry_endpoint.path.c_str());
#endif
  }

  if (command_rx_thread_.joinable()) {
    command_rx_thread_.join();
  }
  if (telemetry_tx_thread_.joinable()) {
    telemetry_tx_thread_.join();
  }
}

bool BackendServer::is_running() const
{
  return running_.load();
}

std::string BackendServer::get_last_error() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

bool BackendServer::start_command_endpoint()
{
#ifdef _WIN32
  if (!impl_->winsock.initialized) {
    set_last_error("WSAStartup failed");
    return false;
  }
#endif
  if (!resolve_endpoint(config_.command_endpoint, false, impl_->command_endpoint)) {
    set_last_error("Invalid command_endpoint: " + config_.command_endpoint);
    return false;
  }

  std::string error;
  if (!create_listener(impl_->command_endpoint, impl_->command_listen_fd, error)) {
    set_last_error(error);
    return false;
  }
  return true;
}

bool BackendServer::start_telemetry_endpoint()
{
#ifdef _WIN32
  if (!impl_->winsock.initialized) {
    set_last_error("WSAStartup failed");
    return false;
  }
#endif
  if (!resolve_endpoint(config_.telemetry_endpoint, true, impl_->telemetry_endpoint)) {
    set_last_error("Invalid telemetry_endpoint: " + config_.telemetry_endpoint);
    return false;
  }

  std::string error;
  if (!create_listener(impl_->telemetry_endpoint, impl_->telemetry_listen_fd, error)) {
    set_last_error(error);
    return false;
  }
  return true;
}

void BackendServer::run_command_loop()
{
  std::vector<std::uint8_t> message;
  while (running_.load()) {
    if (impl_->command_client_fd == kInvalidSocket) {
      impl_->command_client_fd = accept_client(impl_->command_listen_fd);
      if (impl_->command_client_fd == kInvalidSocket) {
        if (running_.load()) {
          set_last_error("Failed to accept command client");
        }
        continue;
      }
    }

    if (!receive_message(impl_->command_client_fd, impl_->command_endpoint.kind, message)) {
      close_socket(impl_->command_client_fd);
      continue;
    }

    if (message.size() < sizeof(BackendFrameHeader)) {
      continue;
    }

    const auto * header = reinterpret_cast<const BackendFrameHeader *>(message.data());
    if (
      header->magic != kBackendFrameMagic ||
      header->version != kBackendProtocolVersion ||
      message.size() != sizeof(BackendFrameHeader) + header->payload_size)
    {
      continue;
    }

    const auto * payload = message.data() + sizeof(BackendFrameHeader);
    const auto send_command_status = [this](
      BackendFrameType request_type,
      std::uint8_t node_id,
      bool ok) {
        const BackendCommandStatus status {
          static_cast<std::uint16_t>(request_type),
          node_id,
          static_cast<std::uint8_t>(ok ? 1U : 0U)};
        const auto reply = build_message(
          BackendFrameType::CommandStatus,
          &status,
          static_cast<std::uint32_t>(sizeof(status)));
        if (!send_message(impl_->command_client_fd, impl_->command_endpoint.kind, reply)) {
          close_socket(impl_->command_client_fd);
        }
      };

    switch (static_cast<BackendFrameType>(header->type)) {
      case BackendFrameType::PingRequest:
        if (header->payload_size == sizeof(BackendPingRequest)) {
          const auto * request = reinterpret_cast<const BackendPingRequest *>(payload);
          const BackendPingResponse response {
            request->client_time_us,
            steady_clock_now_usec()};
          const auto reply = build_message(
            BackendFrameType::PingResponse,
            &response,
            static_cast<std::uint32_t>(sizeof(response)));
          if (!send_message(impl_->command_client_fd, impl_->command_endpoint.kind, reply)) {
            close_socket(impl_->command_client_fd);
          }
        }
        break;

      case BackendFrameType::ListMotorsRequest:
        if (header->payload_size == sizeof(BackendListMotorsRequest)) {
          const auto reply = build_topology_message(motor_controller_.get_motors());
          if (!send_message(impl_->command_client_fd, impl_->command_endpoint.kind, reply)) {
            close_socket(impl_->command_client_fd);
          }
        }
        break;

      case BackendFrameType::SetControlMode:
        if (header->payload_size == sizeof(BackendSetControlModeCommand)) {
          const auto * command = reinterpret_cast<const BackendSetControlModeCommand *>(payload);
          send_command_status(
            BackendFrameType::SetControlMode,
            command->node_id,
            motor_controller_.set_control_mode(command->node_id, command->set_mode));
        }
        break;

      case BackendFrameType::SetDebugCmd:
        if (header->payload_size == sizeof(BackendSetDebugCmdCommand)) {
          const auto * command = reinterpret_cast<const BackendSetDebugCmdCommand *>(payload);
          motor_controller_.set_debug_cmd(
            command->node_id,
            command->phase_a_duty,
            command->phase_b_duty,
            command->phase_c_duty);
        }
        break;

      case BackendFrameType::SetMITTarget:
        if (header->payload_size == sizeof(BackendSetMITTargetCommand)) {
          const auto * command = reinterpret_cast<const BackendSetMITTargetCommand *>(payload);
          motor_controller_.set_mit_target(
            command->node_id,
            command->position_pu,
            command->velocity_pu,
            command->kp_pu,
            command->kd_pu,
            command->torque_pu);
        }
        break;

      case BackendFrameType::SetMotorState:
        if (header->payload_size == sizeof(BackendSetMotorStateCommand)) {
          const auto * command = reinterpret_cast<const BackendSetMotorStateCommand *>(payload);
          send_command_status(
            BackendFrameType::SetMotorState,
            command->node_id,
            motor_controller_.set_motor_state(command->node_id, command->set_state));
        }
        break;

      case BackendFrameType::SetPosTarget:
        if (header->payload_size == sizeof(BackendSetPosTargetCommand)) {
          const auto * command = reinterpret_cast<const BackendSetPosTargetCommand *>(payload);
          motor_controller_.set_pos_target(
            command->node_id,
            command->target,
            command->velocity_pu,
            command->torque_pu,
            command->relative != 0U,
            command->rel_curr_based != 0U,
            command->vel_tor_ff != 0U);
        }
        break;

      case BackendFrameType::SetRefFrame:
        if (header->payload_size == sizeof(BackendSetRefFrameCommand)) {
          const auto * command = reinterpret_cast<const BackendSetRefFrameCommand *>(payload);
          send_command_status(
            BackendFrameType::SetRefFrame,
            command->node_id,
            motor_controller_.set_ref_frame(
              command->node_id,
              command->reference,
              command->torque_unit != 0U,
              command->speed_unit,
              command->pos_unit));
        }
        break;

      case BackendFrameType::SetTorqueTarget:
        if (header->payload_size == sizeof(BackendSetTorqueTargetCommand)) {
          const auto * command = reinterpret_cast<const BackendSetTorqueTargetCommand *>(payload);
          motor_controller_.set_torque_target(command->node_id, command->target);
        }
        break;

      case BackendFrameType::SetTrajTarget:
        if (header->payload_size == sizeof(BackendSetTrajTargetCommand)) {
          const auto * command = reinterpret_cast<const BackendSetTrajTargetCommand *>(payload);
          motor_controller_.set_traj_target(
            command->node_id,
            command->target,
            command->relative != 0U,
            command->rel_curr_based != 0U,
            command->s_curve != 0U);
        }
        break;

      case BackendFrameType::SetVelTarget:
        if (header->payload_size == sizeof(BackendSetVelTargetCommand)) {
          const auto * command = reinterpret_cast<const BackendSetVelTargetCommand *>(payload);
          motor_controller_.set_vel_target(
            command->node_id,
            command->target,
            command->torque_pu,
            command->torque_ff != 0U);
        }
        break;

      default:
        break;
    }
  }
}

void BackendServer::run_telemetry_loop()
{
  while (running_.load()) {
    if (impl_->telemetry_client_fd == kInvalidSocket) {
      impl_->telemetry_client_fd = accept_client(impl_->telemetry_listen_fd);
      if (impl_->telemetry_client_fd == kInvalidSocket) {
        if (running_.load()) {
          set_last_error("Failed to accept telemetry client");
        }
        continue;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      last_motor_snapshot_.clear();
    }

    const auto next_publish_at = SteadyClock::now() + kTelemetryPublishInterval;
    const auto motors = motor_controller_.get_motors();
    if (topology_changed(motors)) {
      publish_topology_snapshot(motors);
    }
    publish_motor_states(motors);
    std::this_thread::sleep_until(next_publish_at);
  }
}

void BackendServer::publish_topology_snapshot(const std::vector<Motor> & motors)
{
  const auto message = build_topology_message(motors);
  if (!send_message(impl_->telemetry_client_fd, impl_->telemetry_endpoint.kind, message)) {
    close_socket(impl_->telemetry_client_fd);
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  last_motor_snapshot_.clear();
  for (const auto & motor : motors) {
    last_motor_snapshot_[motor.node_id] = motor;
  }
}

void BackendServer::publish_motor_states(const std::vector<Motor> & motors)
{
  for (const auto & motor : motors) {
    const auto state = to_state_wire(motor);
    const auto message = build_message(
      BackendFrameType::MotorState,
      &state,
      static_cast<std::uint32_t>(sizeof(state)));
    if (!send_message(impl_->telemetry_client_fd, impl_->telemetry_endpoint.kind, message)) {
      close_socket(impl_->telemetry_client_fd);
      return;
    }
  }
}

bool BackendServer::topology_changed(const std::vector<Motor> & motors)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (motors.size() != last_motor_snapshot_.size()) {
    return true;
  }

  for (const auto & motor : motors) {
    const auto iterator = last_motor_snapshot_.find(motor.node_id);
    if (iterator == last_motor_snapshot_.end()) {
      return true;
    }
    if (
      iterator->second.uuid != motor.uuid ||
      iterator->second.param_available != motor.param_available ||
      iterator->second.name != motor.name ||
      iterator->second.sw_version != motor.sw_version)
    {
      return true;
    }
  }

  return false;
}

void BackendServer::set_last_error(std::string message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  last_error_ = std::move(message);
}

}  // namespace ifoc_control
