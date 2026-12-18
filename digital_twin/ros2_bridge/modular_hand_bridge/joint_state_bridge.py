#!/usr/bin/env python3
"""Publish /joint_states from the dashboard backend's read-only twin feed.

Data path:
    firmware / simulator -> dashboard backend (ws://127.0.0.1:8000/ws/twin)
                         -> this bridge -> /joint_states -> robot_state_publisher / RViz2

The bridge only reads telemetry. It never sends motion commands. If telemetry
is lost or stale, it keeps publishing the last known joint state (hold-last),
which is the safe visualization behavior.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .joint_mapper import JointMapper, JointMappingError

try:
    from websockets.sync.client import connect as ws_connect
except Exception:  # pragma: no cover - handled at runtime with a clear message
    ws_connect = None  # type: ignore[assignment]


def default_mapping_path() -> Path:
    env = os.environ.get("MODULAR_HAND_MAPPING")
    if env:
        return Path(env)
    # Source layout: digital_twin/ros2_bridge/modular_hand_bridge/joint_state_bridge.py
    twin_root = Path(__file__).resolve().parents[2]
    for name in ("imported_joint_mapping.yaml", "joint_mapping.yaml"):
        cand = twin_root / name
        if cand.is_file():
            return cand
    # Working directory layout.
    cwd_root = Path.cwd() / "digital_twin"
    for name in ("imported_joint_mapping.yaml", "joint_mapping.yaml"):
        cand = cwd_root / name
        if cand.is_file():
            return cand
    return twin_root / "joint_mapping.yaml"


class JointStateBridge(Node):
    def __init__(self) -> None:
        super().__init__("modular_hand_joint_state_bridge")
        self.declare_parameter("backend_url", "ws://127.0.0.1:8000/ws/twin")
        self.declare_parameter("mapping_file", str(default_mapping_path()))
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("telemetry_timeout_s", 1.0)
        self.declare_parameter("clamp_to_limits", True)
        self.declare_parameter("reconnect_delay_s", 1.0)

        mapping_file = str(self.get_parameter("mapping_file").value)
        self.mapper = JointMapper(
            mapping_file,
            clamp_to_limits=bool(self.get_parameter("clamp_to_limits").value),
        )
        self.backend_url = str(self.get_parameter("backend_url").value)
        self.rate_hz = max(1.0, float(self.get_parameter("rate_hz").value))
        self.telemetry_timeout_s = max(0.1, float(self.get_parameter("telemetry_timeout_s").value))
        self.reconnect_delay_s = max(0.1, float(self.get_parameter("reconnect_delay_s").value))

        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.lock = threading.Lock()
        self.latest_telemetry: Optional[Dict[str, Any]] = None
        self.latest_rx_monotonic: float = 0.0
        self.latest_simulated: Optional[bool] = None
        self.connected = False
        self.stop_event = threading.Event()
        self._last_stale_log = 0.0
        self._last_connect_error_log = 0.0
        self._last_limited_log = 0.0

        self.get_logger().info(
            f"Joint mapping: {mapping_file} ({len(self.mapper.joints)} joints, "
            f"placeholder={self.mapper.placeholder})"
        )
        if self.mapper.placeholder:
            self.get_logger().warn(
                "Using PLACEHOLDER URDF mapping; replace with the real mechanical model before analysis."
            )
        self.rx_thread = threading.Thread(target=self._rx_loop, name="twin-ws-rx", daemon=True)
        self.rx_thread.start()
        self.timer = self.create_timer(1.0 / self.rate_hz, self._publish_state)

    def _log_throttled(self, level: str, message: str, key: str) -> None:
        now = time.monotonic()
        if now - getattr(self, key) >= 5.0:
            setattr(self, key, now)
            getattr(self.get_logger(), level)(message)

    def _rx_loop(self) -> None:
        if ws_connect is None:
            self.get_logger().error(
                "Python package 'websockets' (>=12) is required: pip install 'websockets>=12'"
            )
            return
        while not self.stop_event.is_set() and rclpy.ok():
            try:
                with ws_connect(self.backend_url, open_timeout=2.0, max_size=2**20) as ws:
                    self.connected = True
                    self.get_logger().info(f"Connected to digital twin feed {self.backend_url}")
                    while not self.stop_event.is_set() and rclpy.ok():
                        try:
                            raw = ws.recv(timeout=0.2)
                        except TimeoutError:
                            continue
                        try:
                            message = json.loads(raw)
                        except (TypeError, ValueError):
                            continue
                        if isinstance(message, dict) and message.get("type") == "telemetry":
                            data = message.get("data")
                            if isinstance(data, dict):
                                with self.lock:
                                    self.latest_telemetry = data
                                    self.latest_rx_monotonic = time.monotonic()
                                    self.latest_simulated = bool(data.get("simulated", False))
            except Exception as exc:  # noqa: BLE001 - connection errors are expected during startup
                self._log_throttled(
                    "warn",
                    f"Twin feed {self.backend_url} unavailable ({exc}); retrying in {self.reconnect_delay_s:.1f} s",
                    "_last_connect_error_log",
                )
            finally:
                self.connected = False
            self.stop_event.wait(self.reconnect_delay_s)

    def _publish_state(self) -> None:
        with self.lock:
            telemetry = self.latest_telemetry
            rx_time = self.latest_rx_monotonic
        if telemetry is None:
            return
        now = time.monotonic()
        stale = (now - rx_time) > self.telemetry_timeout_s
        if stale:
            self._log_throttled(
                "warn",
                "Telemetry stale; holding last commanded joint state (no arbitrary targets sent).",
                "_last_stale_log",
            )
        names, positions, clamped = self.mapper.map_telemetry(telemetry)
        if any(clamped):
            self._log_throttled(
                "warn",
                "One or more mapped joint angles exceeded URDF limits and were clamped.",
                "_last_limited_log",
            )
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.mapper.base_frame
        msg.name = names
        msg.position = [float(p) for p in positions]
        msg.velocity = []
        msg.effort = []
        self.publisher.publish(msg)

    def destroy_node(self) -> None:
        self.stop_event.set()
        if self.rx_thread.is_alive():
            self.rx_thread.join(timeout=1.0)
        super().destroy_node()


def main(args: Optional[list[str]] = None) -> int:
    rclpy.init(args=args)
    node: Optional[JointStateBridge] = None
    try:
        node = JointStateBridge()
        rclpy.spin(node)
    except JointMappingError as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(f"modular_hand_bridge: {exc}")
        return 2
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
