"""Tests for the joystick WebSocket server."""

import base64
import json
import socket
from pathlib import Path

from joystick_control.web_server import TeleopWebServer, accept_key, decode_frame


def _client_text(payload: str) -> bytes:
    data = payload.encode("utf-8")
    mask = b"\x11\x22\x33\x44"
    masked = bytes(byte ^ mask[index % 4] for index, byte in enumerate(data))
    return bytes([0x81, 0x80 | len(data)]) + mask + masked


def _read_http_head(sock: socket.socket) -> tuple[bytes, bytes]:
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = sock.recv(4096)
        assert chunk
        data += chunk
    head, rest = data.split(b"\r\n\r\n", 1)
    return head, rest


def _read_frame(sock: socket.socket, buf: bytes = b"") -> bytes:
    while True:
        decoded = decode_frame(buf)
        if decoded is not None:
            _opcode, payload, _used = decoded
            return payload
        chunk = sock.recv(4096)
        assert chunk
        buf += chunk


def _connect(port: int) -> socket.socket:
    key = base64.b64encode(b"0123456789abcdef").decode("ascii")
    ws = socket.create_connection(("127.0.0.1", port), timeout=2.0)
    ws.settimeout(2.0)
    ws.sendall(
        (
            "GET /ws HTTP/1.1\r\n"
            "Host: localhost\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            "Sec-WebSocket-Version: 13\r\n"
            "\r\n"
        ).encode("ascii")
    )
    _head, pending = _read_http_head(ws)
    _read_frame(ws, pending)
    return ws


def test_shipped_page_has_the_controls():
    """The page served to phones includes the arm button, stick, and socket."""
    page = Path(__file__).parents[1] / "joystick_control" / "web" / "index.html"
    text = page.read_text(encoding="utf-8")
    assert 'id="arm"' in text
    assert 'id="pad-left"' in text
    assert 'id="pad-right"' in text
    assert "/ws" in text


def test_accept_key_matches_rfc_sample():
    """The handshake accept value matches the RFC 6455 example."""
    assert accept_key("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="


def test_page_and_arm_command():
    """GET / returns the page, and an armed stick updates the server state."""
    page = "<html>Arm the boat</html>"
    server = TeleopWebServer("127.0.0.1", 0, page, max_thrust=1.0)
    server.start()
    try:
        port = server.port
        http = socket.create_connection(("127.0.0.1", port), timeout=2.0)
        http.settimeout(2.0)
        http.sendall(b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        body = b""
        while True:
            chunk = http.recv(4096)
            if not chunk:
                break
            body += chunk
        http.close()
        assert b"Arm the boat" in body

        key = base64.b64encode(b"0123456789abcdef").decode("ascii")
        ws = socket.create_connection(("127.0.0.1", port), timeout=2.0)
        ws.settimeout(2.0)
        ws.sendall(
            (
                "GET /ws HTTP/1.1\r\n"
                "Host: localhost\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {key}\r\n"
                "Sec-WebSocket-Version: 13\r\n"
                "\r\n"
            ).encode("ascii")
        )
        handshake, pending = _read_http_head(ws)
        assert handshake.startswith(b"HTTP/1.1 101")
        assert accept_key(key).encode("ascii") in handshake
        hello = json.loads(_read_frame(ws, pending))
        assert hello["armed"] is False

        ws.sendall(_client_text(json.dumps({
            "armed": True,
            "left": 1.0,
            "right": -0.5,
            "scale": 0.5,
        })))
        status = json.loads(_read_frame(ws))
        assert status["owner"] is True
        assert status["armed"] is True
        assert status["left"] == 0.5
        assert status["right"] == -0.25
        state = server.snapshot()
        assert state.armed is True
        assert state.left == 1.0
        assert state.right == -0.5
        assert state.scale == 0.5

        ws.sendall(_client_text(json.dumps({
            "armed": False,
            "left": 1.0,
            "right": 1.0,
            "scale": 1.0,
        })))
        released = json.loads(_read_frame(ws))
        assert released["armed"] is False
        assert released["left"] == 0.0
        assert released["right"] == 0.0
        assert server.snapshot().armed is False
        ws.close()
    finally:
        server.close()


def test_second_browser_cannot_take_control():
    """A second page cannot drive while the first browser is armed."""
    server = TeleopWebServer("127.0.0.1", 0, "<html></html>", max_thrust=1.0)
    server.start()
    try:
        first = _connect(server.port)
        second = _connect(server.port)
        first.sendall(_client_text(json.dumps({
            "armed": True,
            "left": 0.0,
            "right": 1.0,
            "scale": 1.0,
        })))
        owned = json.loads(_read_frame(first))
        assert owned["owner"] is True
        second.sendall(_client_text(json.dumps({
            "armed": True,
            "left": 1.0,
            "right": 0.0,
            "scale": 1.0,
        })))
        denied = json.loads(_read_frame(second))
        assert denied["busy"] is True
        assert denied["owner"] is False
        state = server.snapshot()
        assert state.left == 0.0
        assert state.right == 1.0
        first.close()
        second.close()
    finally:
        server.close()
