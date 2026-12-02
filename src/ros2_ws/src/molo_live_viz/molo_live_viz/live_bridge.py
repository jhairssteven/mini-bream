#!/usr/bin/env python3
"""Ground-station bridge: /molo_mpc/telemetry → HTTP JSON → browser live plots.

Run on the ground station (same ROS_DOMAIN_ID as the boat):

  ros2 run molo_live_viz live_bridge
  # open http://127.0.0.1:8767/

BEST_EFFORT subscription — WiFi dropouts skip samples; Orin control is unaffected.

Transport is short-poll JSON (/api/history), not EventSource/SSE and not
roslibjs/rosbridge. Polling avoids long-lived response buffering; the page
throttles Plotly redraws so the UI can paint while samples arrive.
"""

from __future__ import annotations

import json
import math
import mimetypes
import socket
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Deque, List, Optional
from urllib.parse import urlparse

import rclpy
from nav_msgs.msg import Path as NavPath
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from molo_msgs.msg import ControllerTelemetry

_PKG_DIR = Path(__file__).resolve().parent
_WEB_DIR = _PKG_DIR / "web"
# live_bridge.py lives at .../src/molo_live_viz/molo_live_viz/ → parents[1] == .../src
_SRC = _PKG_DIR.parents[1]
_VENDOR_ROOTS = (
    _WEB_DIR / "vendor",
    _SRC / "molo_wpt_follower" / "tools" / "vendor",
)

_BE_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    depth=10,
)


def _lan_ip() -> str:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("192.168.0.1", 9))
        return sock.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        sock.close()


def _finite(v: float) -> Optional[float]:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def telem_to_dict(msg: ControllerTelemetry) -> dict:
    return {
        "t": _finite(msg.t),
        "x": _finite(msg.x),
        "y": _finite(msg.y),
        "psi": _finite(msg.psi),
        "u": _finite(msg.u),
        "v": _finite(msg.v),
        "r": _finite(msg.r),
        "xte": _finite(msg.xte),
        "u_cmd": _finite(msg.u_cmd),
        "r_ref": _finite(msg.r_ref),
        "v_ref": _finite(msg.v_ref),
        "kappa": _finite(msg.kappa),
        "approach": msg.approach or "",
        "thrust_l_N": _finite(msg.thrust_l_n),
        "thrust_r_N": _finite(msg.thrust_r_n),
        "u_g": _finite(msg.u_g),
        "u_mpc": _finite(msg.u_mpc),
        "psi_d": _finite(msg.psi_d),
        "X": _finite(msg.x_force),
        "N": _finite(msg.n_moment),
        "u_mpc_ref": _finite(msg.u_mpc_ref),
        "v_mpc_ref": _finite(msg.v_mpc_ref),
        "r_mpc_ref": _finite(msg.r_mpc_ref),
    }


class LiveBridge(Node):
    def __init__(self) -> None:
        super().__init__("molo_live_bridge")
        self.declare_parameter("port", 8767)
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("telemetry_topic", "/molo_mpc/telemetry")
        self.declare_parameter("ref_path_topic", "/molo_mpc/ref_path")
        self.declare_parameter("buffer_size", 4000)

        self._port = int(self.get_parameter("port").value)
        self._host = str(self.get_parameter("host").value)
        telem_topic = str(self.get_parameter("telemetry_topic").value)
        ref_topic = str(self.get_parameter("ref_path_topic").value)
        buf = max(100, int(self.get_parameter("buffer_size").value))

        self._lock = threading.Lock()
        self._samples: Deque[dict] = deque(maxlen=buf)
        self._ref: Optional[dict] = None
        self._seq = 0
        self._last_rx = 0.0

        self.create_subscription(ControllerTelemetry, telem_topic, self._on_telem, _BE_QOS)
        self.create_subscription(NavPath, ref_topic, self._on_ref, _BE_QOS)

        self._httpd = ThreadingHTTPServer((self._host, self._port), self._make_handler())
        self._httpd.daemon_threads = True
        self._http_thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._http_thread.start()
        self.get_logger().info(
            f"Live viz http://{_lan_ip()}:{self._port}/  "
            f"(telemetry {telem_topic}, BEST_EFFORT, poll /api/history)"
        )

    def _on_telem(self, msg: ControllerTelemetry) -> None:
        sample = telem_to_dict(msg)
        with self._lock:
            self._samples.append(sample)
            self._seq += 1
            self._last_rx = time.time()

    def _on_ref(self, msg: NavPath) -> None:
        xs = [float(p.pose.position.x) for p in msg.poses]
        ys = [float(p.pose.position.y) for p in msg.poses]
        if len(xs) < 2:
            return
        with self._lock:
            self._ref = {"x": xs, "y": ys}
            self._seq += 1

    def history_payload(self, *, max_samples: int = 600) -> dict:
        with self._lock:
            samples = list(self._samples)
            if len(samples) > max_samples:
                samples = samples[-max_samples:]
            ref = self._ref
            seq = self._seq
            age = (time.time() - self._last_rx) if self._last_rx else None
            n = len(self._samples)
            approach = self._samples[-1].get("approach") if self._samples else ""
        return {
            "seq": seq,
            "samples": samples,
            "ref": ref,
            "age_s": age,
            "buffered": n,
            "approach": approach,
        }

    def _make_handler(self):
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, fmt: str, *args) -> None:
                bridge.get_logger().debug(fmt % args)

            def _send(self, code: int, body: bytes, ctype: str) -> None:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)
                self.wfile.flush()

            def do_GET(self) -> None:  # noqa: N802
                path = urlparse(self.path).path
                if path in ("/", "/index.html", "/live_results_viewer.html"):
                    page = _WEB_DIR / "live_results_viewer.html"
                    if not page.is_file():
                        self._send(404, b"missing live_results_viewer.html", "text/plain")
                        return
                    self._send(200, page.read_bytes(), "text/html; charset=utf-8")
                    return

                if path.startswith("/vendor/"):
                    name = Path(path).name
                    for root in _VENDOR_ROOTS:
                        f = root / name
                        if f.is_file():
                            ctype = (
                                "application/javascript; charset=utf-8"
                                if f.suffix == ".js"
                                else (mimetypes.guess_type(str(f))[0] or "application/octet-stream")
                            )
                            self._send(200, f.read_bytes(), ctype)
                            return
                    self._send(404, b"vendor missing", "text/plain")
                    return

                if path in ("/api/status", "/api/history"):
                    payload = bridge.history_payload()
                    if path == "/api/status":
                        body = json.dumps(
                            {
                                "samples": payload["buffered"],
                                "age_s": payload["age_s"],
                                "approach": payload["approach"],
                                "seq": payload["seq"],
                            }
                        ).encode()
                    else:
                        body = json.dumps(payload).encode()
                    self._send(200, body, "application/json; charset=utf-8")
                    return

                self._send(404, b"not found", "text/plain")

        return Handler

    def destroy_node(self) -> None:
        try:
            self._httpd.shutdown()
        except Exception:
            pass
        try:
            self._httpd.server_close()
        except Exception:
            pass
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = LiveBridge()
    # spin_once loop yields between waits so the HTTP thread keeps servicing polls.
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
