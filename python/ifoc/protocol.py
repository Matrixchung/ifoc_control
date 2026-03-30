from __future__ import annotations

import enum
import struct


MAGIC = 0x434F4649
VERSION = 1


class FrameType(enum.IntEnum):
    TOPOLOGY_SNAPSHOT = 1
    MOTOR_STATE = 2
    PING_REQUEST = 10
    PING_RESPONSE = 11
    LIST_MOTORS_REQUEST = 12
    COMMAND_STATUS = 13
    SET_CONTROL_MODE = 100
    SET_DEBUG_CMD = 101
    SET_MIT_TARGET = 102
    SET_MOTOR_STATE = 103
    SET_POS_TARGET = 104
    SET_REF_FRAME = 105
    SET_TORQUE_TARGET = 106
    SET_TRAJ_TARGET = 107
    SET_VEL_TARGET = 108


HEADER = struct.Struct("<IHHI")
TOPOLOGY_HEADER = struct.Struct("<I")
PING_REQUEST = struct.Struct("<Q")
PING_RESPONSE = struct.Struct("<QQ")
LIST_MOTORS_REQUEST = struct.Struct("<B")
COMMAND_STATUS = struct.Struct("<HBB")
MOTOR_DESCRIPTOR = struct.Struct("<BIIB64s32s")
MOTOR_STATE = struct.Struct("<BIIBBBBBhhhffffffid")

SET_CONTROL_MODE = struct.Struct("<BB")
SET_DEBUG_CMD = struct.Struct("<Bfff")
SET_MIT_TARGET = struct.Struct("<BhhHHh")
SET_MOTOR_STATE = struct.Struct("<BB")
SET_POS_TARGET = struct.Struct("<BfhhBBB")
SET_REF_FRAME = struct.Struct("<BBBBB")
SET_TORQUE_TARGET = struct.Struct("<Bf")
SET_TRAJ_TARGET = struct.Struct("<BfBBB")
SET_VEL_TARGET = struct.Struct("<BfhB")


def build_message(frame_type: FrameType, payload: bytes) -> bytes:
    header = HEADER.pack(MAGIC, VERSION, int(frame_type), len(payload))
    return header + payload
