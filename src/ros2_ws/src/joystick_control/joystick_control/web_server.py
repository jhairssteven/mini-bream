"""HTTP page and WebSocket server for the virtual joystick.

The browser is the only client. Commands are stored here and published on
the ROS timer so this thread never calls rclpy.
"""

from __future__ import annotations

import base64
import hashlib
import json
import select
import socket
import struct
import threading
import time
from dataclasses import dataclass
from typing import Optional

from joystick_control.mix import motor_command

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


@dataclass(frozen=True)
class StickState:
    """Latest stick command from the owning browser."""

    armed: bool
    left: float
    right: float
    scale: float
    last_rx: float


def accept_key(sec_websocket_key: str) -> str:
    """RFC 6455 Sec-WebSocket-Accept value for a client key."""
    digest = hashlib.sha1((sec_websocket_key + WS_GUID).encode("ascii")).digest()
    return base64.b64encode(digest).decode("ascii")


def encode_frame(opcode: int, payload: bytes) -> bytes:
    """Encode one unmasked server WebSocket frame."""
    if len(payload) < 126:
        header = bytes([0x80 | opcode, len(payload)])
    elif len(payload) <= 65535:
        header = bytes([0x80 | opcode, 126]) + struct.pack("!H", len(payload))
    else:
        raise ValueError("payload too large")
    return header + payload


def decode_frame(buf: bytes) -> Optional[tuple[int, bytes, int]]:
    """Decode one frame from ``buf``.

    Returns ``(opcode, payload, bytes_consumed)``, or None when ``buf`` does
    not yet contain a full frame. Raises ValueError on a frame this server
    refuses (fragmented, or larger than 64 KiB).
    """
    if len(buf) < 2:
        return None
    first, second = buf[0], buf[1]
    if (first & 0x80) == 0:
        raise ValueError("fragmented frame")
    opcode = first & 0x0F
    masked = (second & 0x80) != 0
    length = second & 0x7F
    offset = 2
    if length == 126:
        if len(buf) < 4:
            return None
        length = struct.unpack("!H", buf[2:4])[0]
        offset = 4
    elif length == 127:
        if len(buf) < 10:
            return None
        length = struct.unpack("!Q", buf[2:10])[0]
        offset = 10
    if length > 65536:
        raise ValueError("frame too large")
    mask_len = 4 if masked else 0
    total = offset + mask_len + length
    if len(buf) < total:
        return None
    data = buf[offset + mask_len:total]
    if masked:
        mask = buf[offset:offset + 4]
        data = bytes(byte ^ mask[index % 4] for index, byte in enumerate(data))
    return opcode, data, total


class TeleopWebServer:
    """Serve the joystick page and accept stick messages from one driver."""

    def __init__(self, host: str, port: int, html: str, max_thrust: float) -> None:
        """Bind the listen socket. Call ``start`` to accept browsers."""
        self._host = host
        self._html = html.encode("utf-8")
        self._max_thrust = max(0.0, min(1.0, max_thrust))
        self._lock = threading.Lock()
        self._armed = False
        self._owner: Optional[int] = None
        self._left = 0.0
        self._right = 0.0
        self._scale = 1.0
        self._last_rx = 0.0
        self._next_id = 1
        self._stop = threading.Event()
        self._clients: set[socket.socket] = set()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((host, port))
        self._sock.listen(8)
        self._sock.setblocking(False)
        self.port = self._sock.getsockname()[1]
        self._thread = threading.Thread(target=self._serve, name="joystick-http", daemon=True)

    def start(self) -> None:
        """Begin accepting connections."""
        self._thread.start()

    def close(self) -> None:
        """Stop the server and drop open browsers."""
        self._stop.set()
        with self._lock:
            clients = list(self._clients)
        for conn in clients:
            try:
                conn.close()
            except OSError:
                pass
        try:
            self._sock.close()
        except OSError:
            pass
        self._thread.join(timeout=2.0)

    def snapshot(self) -> StickState:
        """Return a copy of the current command."""
        with self._lock:
            return StickState(
                armed=self._armed,
                left=self._left,
                right=self._right,
                scale=self._scale,
                last_rx=self._last_rx,
            )

    def disarm(self) -> None:
        """Drop the driver and zero the stick, after a timeout or shutdown."""
        with self._lock:
            self._armed = False
            self._owner = None
            self._left = 0.0
            self._right = 0.0
            self._last_rx = time.monotonic()

    def _serve(self) -> None:
        while not self._stop.is_set():
            try:
                readable, _, _ = select.select([self._sock], [], [], 0.2)
            except (OSError, ValueError):
                break
            if not readable:
                continue
            try:
                conn, _addr = self._sock.accept()
            except BlockingIOError:
                continue
            except OSError:
                break
            conn.setblocking(True)
            threading.Thread(
                target=self._handle,
                args=(conn,),
                name="joystick-client",
                daemon=True,
            ).start()

    def _handle(self, conn: socket.socket) -> None:
        with self._lock:
            client_id = self._next_id
            self._next_id += 1
            self._clients.add(conn)
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(2.0)
            if not self._handshake(conn):
                return
            self._send_status(conn, client_id)
            conn.settimeout(0.5)
            self._client_loop(conn, client_id)
        finally:
            self._drop_owner(client_id)
            with self._lock:
                self._clients.discard(conn)
            try:
                conn.close()
            except OSError:
                pass

    def _handshake(self, conn: socket.socket) -> bool:
        data = b""
        while b"\r\n\r\n" not in data:
            chunk = conn.recv(1024)
            if not chunk:
                return False
            data += chunk
            if len(data) > 16384:
                return False
        head, _rest = data.split(b"\r\n\r\n", 1)
        lines = head.decode("iso-8859-1", "replace").split("\r\n")
        if not lines or " " not in lines[0]:
            return False
        method, path, _version = lines[0].split(" ", 2)
        headers = {}
        for line in lines[1:]:
            if ":" in line:
                key, value = line.split(":", 1)
                headers[key.strip().lower()] = value.strip()
        target = path.split("?", 1)[0]
        if method != "GET":
            self._send_http(conn, 405, b"method not allowed", "text/plain")
            return False
        if headers.get("upgrade", "").lower() == "websocket" and target == "/ws":
            key = headers.get("sec-websocket-key", "")
            if not key:
                self._send_http(conn, 400, b"missing websocket key", "text/plain")
                return False
            accept = accept_key(key)
            response = (
                "HTTP/1.1 101 Switching Protocols\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Accept: {accept}\r\n"
                "\r\n"
            )
            conn.sendall(response.encode("ascii"))
            return True
        if target in ("/", "/index.html"):
            self._send_http(conn, 200, self._html, "text/html; charset=utf-8")
            return False
        self._send_http(conn, 404, b"not found", "text/plain")
        return False

    def _send_http(self, conn: socket.socket, status: int, body: bytes, content_type: str) -> None:
        reasons = {
            200: "OK",
            400: "Bad Request",
            404: "Not Found",
            405: "Method Not Allowed",
        }
        reason = reasons[status]
        header = (
            f"HTTP/1.1 {status} {reason}\r\n"
            f"Content-Type: {content_type}\r\n"
            f"Content-Length: {len(body)}\r\n"
            "Cache-Control: no-store\r\n"
            "Connection: close\r\n"
            "\r\n"
        )
        conn.sendall(header.encode("ascii") + body)

    def _client_loop(self, conn: socket.socket, client_id: int) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = conn.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            if not chunk:
                return
            buf += chunk
            while True:
                try:
                    decoded = decode_frame(buf)
                except ValueError:
                    return
                if decoded is None:
                    break
                opcode, payload, used = decoded
                buf = buf[used:]
                if opcode == 0x8:
                    return
                if opcode == 0x9:
                    try:
                        conn.sendall(encode_frame(0xA, payload))
                    except OSError:
                        return
                    continue
                if opcode == 0x1:
                    self._on_text(client_id, payload.decode("utf-8", "replace"), conn)

    def _on_text(self, client_id: int, text: str, conn: socket.socket) -> None:
        try:
            msg = json.loads(text)
        except json.JSONDecodeError:
            return
        if not isinstance(msg, dict) or not isinstance(msg.get("armed"), bool):
            return
        try:
            stick_left = max(-1.0, min(1.0, float(msg.get("left", 0.0))))
            stick_right = max(-1.0, min(1.0, float(msg.get("right", 0.0))))
            scale = max(0.0, min(1.0, float(msg.get("scale", 1.0))))
        except (TypeError, ValueError):
            return
        armed = bool(msg["armed"])
        busy = False
        with self._lock:
            if armed:
                if self._owner in (None, client_id):
                    self._owner = client_id
                    self._armed = True
                    self._left = stick_left
                    self._right = stick_right
                    self._scale = scale
                    self._last_rx = time.monotonic()
                else:
                    busy = True
            elif self._owner in (None, client_id):
                self._owner = None
                self._armed = False
                self._left = 0.0
                self._right = 0.0
                self._last_rx = time.monotonic()
        self._send_status(conn, client_id, busy=busy)

    def _drop_owner(self, client_id: int) -> None:
        with self._lock:
            if self._owner == client_id:
                self._owner = None
                self._armed = False
                self._left = 0.0
                self._right = 0.0
                self._last_rx = time.monotonic()

    def _status_for(self, client_id: int, busy: bool = False) -> dict[str, object]:
        with self._lock:
            owner = self._owner == client_id
            armed = self._armed
            if armed:
                gain = self._max_thrust * self._scale
                left = motor_command(self._left, gain)
                right = motor_command(self._right, gain)
            else:
                left, right = 0.0, 0.0
            someone_else = self._armed and self._owner not in (None, client_id)
        return {
            "armed": armed,
            "owner": owner,
            "busy": busy or someone_else,
            "left": left,
            "right": right,
        }

    def _send_status(self, conn: socket.socket, client_id: int, busy: bool = False) -> None:
        payload = json.dumps(self._status_for(client_id, busy=busy)).encode("utf-8")
        try:
            conn.sendall(encode_frame(0x1, payload))
        except OSError:
            pass
