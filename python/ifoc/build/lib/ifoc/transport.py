from __future__ import annotations

import socket
import sys
from dataclasses import dataclass

from . import protocol


@dataclass(frozen=True)
class Endpoint:
    kind: str
    host: str | None = None
    port: int | None = None
    path: str | None = None


def resolve_endpoint(configured: str, telemetry: bool) -> Endpoint:
    if configured == "auto":
        configured = _default_endpoint(telemetry)

    if configured.startswith("unix:"):
        return Endpoint(kind="unix", path=configured[5:])

    if configured.startswith("tcp://"):
        address = configured[6:]
        host, port_text = address.rsplit(":", 1)
        return Endpoint(kind="tcp", host=host, port=int(port_text))

    raise ValueError(f"unsupported endpoint: {configured}")


def _default_endpoint(telemetry: bool) -> str:
    if sys.platform.startswith("linux"):
        if telemetry:
            return "unix:/tmp/ifoc/telemetry.sock"
        return "unix:/tmp/ifoc/command.sock"

    if telemetry:
        return "tcp://127.0.0.1:46001"
    return "tcp://127.0.0.1:46000"


class Transport:
    def __init__(self, endpoint: Endpoint) -> None:
        self._endpoint = endpoint
        self._socket: socket.socket | None = None

    def connect(self) -> None:
        if self._endpoint.kind == "unix":
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            sock.connect(self._endpoint.path)
        else:
            sock = socket.create_connection((self._endpoint.host, self._endpoint.port))
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._socket = sock

    def close(self) -> None:
        if self._socket is not None:
            self._socket.close()
            self._socket = None

    def send_message(self, frame_type: protocol.FrameType, payload: bytes) -> None:
        if self._socket is None:
            raise RuntimeError("transport is not connected")
        message = protocol.build_message(frame_type, payload)
        if self._endpoint.kind == "unix":
            sent = self._socket.send(message)
            if sent != len(message):
                raise ConnectionError("partial SOCK_SEQPACKET send")
            return
        self._socket.sendall(message)

    def receive_message(self) -> tuple[protocol.FrameType, bytes]:
        if self._socket is None:
            raise RuntimeError("transport is not connected")

        if self._endpoint.kind == "unix":
            message = self._socket.recv(64 * 1024)
            if not message:
                raise ConnectionError("socket closed")
            return _decode_message(message)

        header = _recv_exact(self._socket, protocol.HEADER.size)
        magic, version, frame_type, payload_size = protocol.HEADER.unpack(header)
        if magic != protocol.MAGIC or version != protocol.VERSION:
            raise ConnectionError("invalid protocol header")
        payload = _recv_exact(self._socket, payload_size)
        return protocol.FrameType(frame_type), payload


def _decode_message(message: bytes) -> tuple[protocol.FrameType, bytes]:
    if len(message) < protocol.HEADER.size:
        raise ConnectionError("short message")
    magic, version, frame_type, payload_size = protocol.HEADER.unpack_from(message, 0)
    if magic != protocol.MAGIC or version != protocol.VERSION:
        raise ConnectionError("invalid protocol header")
    payload = message[protocol.HEADER.size:]
    if len(payload) != payload_size:
        raise ConnectionError("payload length mismatch")
    return protocol.FrameType(frame_type), payload


def _recv_exact(sock: socket.socket, size: int) -> bytes:
    chunks = bytearray()
    while len(chunks) < size:
        data = sock.recv(size - len(chunks))
        if not data:
            raise ConnectionError("socket closed")
        chunks.extend(data)
    return bytes(chunks)
