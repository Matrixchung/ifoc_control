from __future__ import annotations

import threading
import time
from enum import IntEnum
from dataclasses import dataclass

from . import protocol
from .transport import Transport, resolve_endpoint


class Ref(IntEnum):
    ELEC = 0
    BASE = 1
    OUTPUT = 2


class TorqueUnit(IntEnum):
    AMP = 0
    NM = 1


class SpeedUnit(IntEnum):
    RADS = 0
    DEGS = 1
    REVS = 2
    RPM = 3
    HZ = 4


class PosUnit(IntEnum):
    RAD = 0
    DEG = 1
    REV = 2


class MotorStateCommand(IntEnum):
    IDLE = 0
    STARTUP_SEQUENCE = 1
    BASIC_PARAM_CALIBRATION = 2
    ENCODER_INDEX_SEARCH = 3
    ENCODER_CALIBRATION = 4
    EXTEND_PARAM_CALIBRATION = 5
    SENSORED_CLOSED_LOOP_CONTROL = 6
    SENSORLESS_CLOSED_LOOP_CONTROL = 7
    OPEN_LOOP_VELOCITY_CONTROL = 8


class MotorControlMode(IntEnum):
    CTRL_MODE_POSITION = 0
    CTRL_MODE_VELOCITY = 1
    CTRL_MODE_CURRENT = 2
    CTRL_MODE_HYBRID = 3


@dataclass
class MotorState:
    state: int = 0
    control_mode: int = 0
    has_error: bool = False
    is_armed: bool = False
    rt_task_time_us: int = 0
    core_temp_celsius: int = 0
    mosfet_temp_celsius: int = 0
    motor_temp_celsius: int = 0
    q_axis_current: float = 0.0
    dc_bus_voltage: float = 0.0
    dc_bus_current: float = 0.0
    output_single_round_rad: float = 0.0
    output_velocity_rpm: float = 0.0
    output_torque_nm: float = 0.0
    output_full_rotations: int = 0
    output_multi_round_rad: float = 0.0


class Motor:
    def __init__(
        self,
        system: "System",
        node_id: int,
        uptime_sec: int,
        uuid: int,
        name: str,
        sw_version: str,
        param_available: bool,
    ) -> None:
        self._system = system
        self.node_id = node_id
        self.uptime_sec = uptime_sec
        self.uuid = uuid
        self.name = name
        self.sw_version = sw_version
        self.param_available = param_available
        self.state = MotorState()

    def set_control_mode(self, set_mode: MotorControlMode) -> bool:
        set_mode_value = MotorControlMode(set_mode)
        payload = protocol.SET_CONTROL_MODE.pack(self.node_id, int(set_mode_value))
        return self._system._send_management_command(
            protocol.FrameType.SET_CONTROL_MODE, payload, self.node_id
        )

    def set_debug_cmd(self, phase_a_duty: float, phase_b_duty: float, phase_c_duty: float) -> None:
        payload = protocol.SET_DEBUG_CMD.pack(self.node_id, phase_a_duty, phase_b_duty, phase_c_duty)
        self._system._send_command(protocol.FrameType.SET_DEBUG_CMD, payload)

    def set_mit_target(
        self,
        position_pu: int,
        velocity_pu: int,
        kp_pu: int,
        kd_pu: int,
        torque_pu: int,
    ) -> None:
        payload = protocol.SET_MIT_TARGET.pack(
            self.node_id, position_pu, velocity_pu, kp_pu, kd_pu, torque_pu
        )
        self._system._send_command(protocol.FrameType.SET_MIT_TARGET, payload)

    def set_motor_state(self, set_state: MotorStateCommand) -> bool:
        set_state_value = MotorStateCommand(set_state)
        payload = protocol.SET_MOTOR_STATE.pack(self.node_id, int(set_state_value))
        return self._system._send_management_command(
            protocol.FrameType.SET_MOTOR_STATE, payload, self.node_id
        )

    def set_pos_target(
        self,
        target: float,
        velocity_pu: int,
        torque_pu: int,
        relative: bool,
        rel_curr_based: bool,
        vel_tor_ff: bool,
    ) -> None:
        payload = protocol.SET_POS_TARGET.pack(
            self.node_id,
            target,
            velocity_pu,
            torque_pu,
            int(relative),
            int(rel_curr_based),
            int(vel_tor_ff),
        )
        self._system._send_command(protocol.FrameType.SET_POS_TARGET, payload)

    def set_ref_frame(
        self,
        reference: Ref,
        torque_unit: TorqueUnit,
        speed_unit: SpeedUnit,
        pos_unit: PosUnit,
    ) -> bool:
        reference_value = Ref(reference)
        torque_unit_value = TorqueUnit(torque_unit)
        speed_unit_value = SpeedUnit(speed_unit)
        pos_unit_value = PosUnit(pos_unit)
        payload = protocol.SET_REF_FRAME.pack(
            self.node_id,
            int(reference_value),
            int(torque_unit_value),
            int(speed_unit_value),
            int(pos_unit_value),
        )
        return self._system._send_management_command(
            protocol.FrameType.SET_REF_FRAME, payload, self.node_id
        )

    def set_torque_target(self, target: float) -> None:
        payload = protocol.SET_TORQUE_TARGET.pack(self.node_id, target)
        self._system._send_command(protocol.FrameType.SET_TORQUE_TARGET, payload)

    def set_traj_target(self, target: float, relative: bool, rel_curr_based: bool, s_curve: bool) -> None:
        payload = protocol.SET_TRAJ_TARGET.pack(
            self.node_id,
            target,
            int(relative),
            int(rel_curr_based),
            int(s_curve),
        )
        self._system._send_command(protocol.FrameType.SET_TRAJ_TARGET, payload)

    def set_vel_target(self, target: float, torque_pu: int, torque_ff: bool) -> None:
        payload = protocol.SET_VEL_TARGET.pack(self.node_id, target, torque_pu, int(torque_ff))
        self._system._send_command(protocol.FrameType.SET_VEL_TARGET, payload)


class System:
    def __init__(self, command_endpoint: str = "auto", telemetry_endpoint: str = "auto") -> None:
        self._command = Transport(resolve_endpoint(command_endpoint, telemetry=False))
        self._telemetry = Transport(resolve_endpoint(telemetry_endpoint, telemetry=True))
        self._lock = threading.Lock()
        self._command_lock = threading.Lock()
        self._running = False
        self._thread: threading.Thread | None = None
        self._motors_by_node_id: dict[int, Motor] = {}
        self._motors_by_name: dict[str, Motor] = {}
        self._motor_instances_by_identity: dict[tuple[int, int], Motor] = {}
        self.motors: list[Motor] = []

    def connect(self) -> "System":
        self._command.connect()
        self._telemetry.connect()
        self._running = True
        self._thread = threading.Thread(target=self._telemetry_loop, daemon=True)
        self._thread.start()
        self.list_motors()
        return self

    def close(self) -> None:
        self._running = False
        self._telemetry.close()
        self._command.close()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def ping(self) -> int:
        client_time_us = time.monotonic_ns() // 1000
        payload = protocol.PING_REQUEST.pack(client_time_us)
        with self._command_lock:
            self._command.send_message(protocol.FrameType.PING_REQUEST, payload)
            frame_type, response_payload = self._command.receive_message()
        if frame_type != protocol.FrameType.PING_RESPONSE:
            raise RuntimeError(f"unexpected response frame: {frame_type}")
        _, server_time_us = protocol.PING_RESPONSE.unpack(response_payload)
        return server_time_us

    def list_motors(self) -> list[Motor]:
        payload = protocol.LIST_MOTORS_REQUEST.pack(0)
        with self._command_lock:
            self._command.send_message(protocol.FrameType.LIST_MOTORS_REQUEST, payload)
            frame_type, response_payload = self._command.receive_message()
        if frame_type != protocol.FrameType.TOPOLOGY_SNAPSHOT:
            raise RuntimeError(f"unexpected response frame: {frame_type}")
        self._handle_topology_snapshot(response_payload)
        with self._lock:
            return list(self.motors)

    def get_motor_by_node_id(self, node_id: int) -> Motor | None:
        with self._lock:
            return self._motors_by_node_id.get(node_id)

    def get_motor_by_name(self, name: str) -> Motor | None:
        with self._lock:
            return self._motors_by_name.get(name)

    def _send_command(self, frame_type: protocol.FrameType, payload: bytes) -> None:
        with self._command_lock:
            self._command.send_message(frame_type, payload)

    def _send_management_command(
        self,
        frame_type: protocol.FrameType,
        payload: bytes,
        node_id: int,
    ) -> bool:
        with self._command_lock:
            self._command.send_message(frame_type, payload)
            response_type, response_payload = self._command.receive_message()
        if response_type != protocol.FrameType.COMMAND_STATUS:
            raise RuntimeError(f"unexpected response frame: {response_type}")
        request_type, response_node_id, ok = protocol.COMMAND_STATUS.unpack(response_payload)
        if request_type != int(frame_type) or response_node_id != node_id:
            raise RuntimeError("mismatched command status response")
        return bool(ok)

    def _telemetry_loop(self) -> None:
        while self._running:
            try:
                frame_type, payload = self._telemetry.receive_message()
            except OSError:
                return
            except ConnectionError:
                return
            if frame_type == protocol.FrameType.TOPOLOGY_SNAPSHOT:
                self._handle_topology_snapshot(payload)
            elif frame_type == protocol.FrameType.MOTOR_STATE:
                self._handle_motor_state(payload)

    def _handle_topology_snapshot(self, payload: bytes) -> None:
        count = protocol.TOPOLOGY_HEADER.unpack_from(payload, 0)[0]
        offset = protocol.TOPOLOGY_HEADER.size
        next_by_node_id: dict[int, Motor] = {}
        next_by_name: dict[str, Motor] = {}
        motors: list[Motor] = []

        with self._lock:
            for _ in range(count):
                fields = protocol.MOTOR_DESCRIPTOR.unpack_from(payload, offset)
                offset += protocol.MOTOR_DESCRIPTOR.size
                node_id, uptime_sec, uuid, param_available, raw_name, raw_sw_version = fields
                name = raw_name.split(b"\x00", 1)[0].decode("utf-8", errors="ignore")
                sw_version = raw_sw_version.split(b"\x00", 1)[0].decode("utf-8", errors="ignore")

                identity = (node_id, uuid)
                motor = self._motor_instances_by_identity.get(identity)
                if motor is None:
                    motor = Motor(
                        self,
                        node_id=node_id,
                        uptime_sec=uptime_sec,
                        uuid=uuid,
                        name=name,
                        sw_version=sw_version,
                        param_available=bool(param_available),
                    )
                    self._motor_instances_by_identity[identity] = motor

                motor.uptime_sec = uptime_sec
                motor.name = name
                motor.sw_version = sw_version
                motor.param_available = bool(param_available)

                next_by_node_id[node_id] = motor
                next_by_name[name] = motor
                motors.append(motor)

            motors.sort(key=lambda item: item.node_id)
            self._motors_by_node_id = next_by_node_id
            self._motors_by_name = next_by_name
            self.motors = motors

    def _handle_motor_state(self, payload: bytes) -> None:
        fields = protocol.MOTOR_STATE.unpack(payload)
        (
            node_id,
            uuid,
            uptime_sec,
            state,
            control_mode,
            has_error,
            is_armed,
            rt_task_time_us,
            core_temp_celsius,
            mosfet_temp_celsius,
            motor_temp_celsius,
            q_axis_current,
            dc_bus_voltage,
            dc_bus_current,
            output_single_round_rad,
            output_velocity_rpm,
            output_torque_nm,
            output_full_rotations,
            output_multi_round_rad,
        ) = fields

        with self._lock:
            motor = self._motors_by_node_id.get(node_id)
            if motor is None or motor.uuid != uuid:
                return
            motor.uptime_sec = uptime_sec
            motor.state.state = state
            motor.state.control_mode = control_mode
            motor.state.has_error = bool(has_error)
            motor.state.is_armed = bool(is_armed)
            motor.state.rt_task_time_us = rt_task_time_us
            motor.state.core_temp_celsius = core_temp_celsius
            motor.state.mosfet_temp_celsius = mosfet_temp_celsius
            motor.state.motor_temp_celsius = motor_temp_celsius
            motor.state.q_axis_current = q_axis_current
            motor.state.dc_bus_voltage = dc_bus_voltage
            motor.state.dc_bus_current = dc_bus_current
            motor.state.output_single_round_rad = output_single_round_rad
            motor.state.output_velocity_rpm = output_velocity_rpm
            motor.state.output_torque_nm = output_torque_nm
            motor.state.output_full_rotations = output_full_rotations
            motor.state.output_multi_round_rad = output_multi_round_rad


def connect(command_endpoint: str = "auto", telemetry_endpoint: str = "auto") -> System:
    return System(command_endpoint=command_endpoint, telemetry_endpoint=telemetry_endpoint).connect()
