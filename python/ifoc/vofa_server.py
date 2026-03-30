from __future__ import annotations

import socket
import struct
import threading
from typing import Final

_JUSTFLOAT_TAIL: Final[bytes] = b"\x00\x00\x80\x7f"
_DEFAULT_HOST: Final[str] = "127.0.0.1"
_DEFAULT_PORT: Final[int] = 1347

_lock = threading.Lock()
_socket: socket.socket | None = None
_target_host: str = _DEFAULT_HOST
_target_port: int = _DEFAULT_PORT
_channels: list[float] = []


def start(host: str = _DEFAULT_HOST, port: int = _DEFAULT_PORT) -> None:
    global _socket, _target_host, _target_port

    if port < 0 or port > 65535:
        raise ValueError("port must be in range [0, 65535]")

    with _lock:
        if _socket is not None:
            _socket.close()

        udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp_socket.setblocking(True)
        _socket = udp_socket
        _target_host = host
        _target_port = port


def stop() -> None:
    global _socket

    with _lock:
        if _socket is not None:
            _socket.close()
            _socket = None


def set(index: int, data: float) -> None:
    if index < 0:
        raise ValueError("index must be >= 0")

    with _lock:
        required_size = index + 1
        if len(_channels) < required_size:
            _channels.extend(0.0 for _ in range(required_size - len(_channels)))
        _channels[index] = float(data)


def send() -> None:
    with _lock:
        if _socket is None:
            raise RuntimeError("vofa_server is not started")

        channel_count = len(_channels)
        if channel_count == 0:
            payload = _JUSTFLOAT_TAIL
        else:
            payload = struct.pack(f"<{channel_count}f", *_channels) + _JUSTFLOAT_TAIL

        _socket.sendto(payload, (_target_host, _target_port))
