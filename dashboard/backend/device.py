"""Device manager: routes dashboard/vision commands to the simulator or a real
controller (USB serial or Wi-Fi TCP) and publishes telemetry/events.

The real-device path uses one worker thread per connection. All blocking I/O
(serial reads, socket reads) happens there; the FastAPI event loop only sees
asyncio futures and queues, so the web server stays responsive.
"""

from __future__ import annotations

import asyncio
import copy
import json
import queue
import select
import socket
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Optional

from sim_hand import SimulatedHand


@dataclass
class DeviceSettings:
    mode: str = "simulate"  # simulate | serial | tcp
    serial_port: str = "COM5"
    baud: int = 115200
    tcp_host: str = "192.168.4.50"
    tcp_port: int = 8765
    reconnect_delay_s: float = 2.0
    telemetry_period_ms: int = 100


def list_serial_ports() -> list[Dict[str, str]]:
    """Enumerate available serial ports without failing if pyserial is absent."""
    try:
        from serial.tools import list_ports

        return [
            {"device": str(p.device), "description": str(p.description or "")}
            for p in sorted(list_ports.comports(), key=lambda item: str(item.device))
        ]
    except Exception:
        return []


def error_response(command: str, code: str, message: str) -> Dict[str, Any]:
    return {"type": "error", "id": None, "ok": False, "command": command, "code": code, "message": message}


class DeviceManager:
    def __init__(
        self,
        settings: DeviceSettings,
        loop: asyncio.AbstractEventLoop,
        outbound: "asyncio.Queue[Dict[str, Any]]",
        robot_config_path: str | Path,
        twin_dir: Optional[str | Path] = None,
    ) -> None:
        self.settings = settings
        self.loop = loop
        self.outbound = outbound
        self.robot_config_path = str(robot_config_path)
        self.twin_dir = twin_dir
        self.simulated = settings.mode == "simulate"
        self.sim: Optional[SimulatedHand] = (
            SimulatedHand(robot_config_path, twin_dir=twin_dir) if self.simulated else None
        )
        self.latest_telemetry: Optional[Dict[str, Any]] = None
        self.last_device_error = ""

        self._sim_task: Optional[asyncio.Task] = None
        self._thread: Optional[threading.Thread] = None
        self._stop_thread = threading.Event()
        self._tx: "queue.Queue[str]" = queue.Queue(maxsize=128)
        self._pending: Dict[int, asyncio.Future] = {}
        self._next_internal_id = 1
        self._real_connected = False
        self._switch_lock = asyncio.Lock()

    # -- lifecycle ---------------------------------------------------------
    async def start(self) -> None:
        if self.simulated:
            self._sim_task = asyncio.create_task(self._sim_loop())
            self._publish_status()
        else:
            self._stop_thread.clear()
            self._thread = threading.Thread(target=self._real_worker, name="device-link", daemon=True)
            self._thread.start()

    async def stop(self) -> None:
        if self._sim_task is not None:
            self._sim_task.cancel()
            try:
                await self._sim_task
            except asyncio.CancelledError:
                pass
            self._sim_task = None
        if self._thread is not None:
            self._stop_thread.set()
            self._thread.join(timeout=3.0)
            self._thread = None
        self._fail_all_pending("DEVICE_OFFLINE", "controller connection closed")

    def status(self) -> Dict[str, Any]:
        if self.simulated:
            desc = "Software simulation (no hardware)"
        elif self.settings.mode == "serial":
            desc = f"USB serial {self.settings.serial_port} @ {self.settings.baud}"
        else:
            desc = f"Wi-Fi TCP {self.settings.tcp_host}:{self.settings.tcp_port}"
        return {
            "connected": True if self.simulated else self._real_connected,
            "simulated": self.simulated,
            "mode": self.settings.mode,
            "description": desc,
            "error": self.last_device_error,
            "telemetry_available": self.latest_telemetry is not None,
            "serial_port": self.settings.serial_port,
            "baud": self.settings.baud,
            "tcp_host": self.settings.tcp_host,
            "tcp_port": self.settings.tcp_port,
        }

    async def switch_connection(
        self,
        *,
        mode: str,
        serial_port: Optional[str] = None,
        baud: Optional[int] = None,
        tcp_host: Optional[str] = None,
        tcp_port: Optional[int] = None,
    ) -> Dict[str, Any]:
        """Stop the active link and switch between simulate, USB serial, or Wi-Fi TCP."""
        norm_mode = str(mode or "").strip().lower()
        if norm_mode == "wifi":
            norm_mode = "tcp"
        if norm_mode not in ("simulate", "serial", "tcp"):
            raise ValueError("mode must be 'simulate', 'serial', or 'tcp'")

        new_serial = self.settings.serial_port if serial_port is None else str(serial_port).strip()
        if norm_mode == "serial" and not new_serial:
            raise ValueError("serial_port is required for serial mode")

        new_baud = self.settings.baud if baud is None else int(baud)
        if not (300 <= new_baud <= 4_000_000):
            raise ValueError("baud must be between 300 and 4000000")

        new_host = self.settings.tcp_host if tcp_host is None else str(tcp_host).strip()
        if norm_mode == "tcp" and (not new_host or any(ch.isspace() for ch in new_host)):
            raise ValueError("tcp_host must be a valid IP address or hostname")

        new_port = self.settings.tcp_port if tcp_port is None else int(tcp_port)
        if not (1 <= new_port <= 65535):
            raise ValueError("tcp_port must be between 1 and 65535")

        async with self._switch_lock:
            await self.stop()
            self._clear_tx_queue()
            self.latest_telemetry = None
            self.last_device_error = ""
            self._real_connected = False
            self.settings = DeviceSettings(
                mode=norm_mode,
                serial_port=new_serial,
                baud=new_baud,
                tcp_host=new_host,
                tcp_port=new_port,
                reconnect_delay_s=self.settings.reconnect_delay_s,
                telemetry_period_ms=self.settings.telemetry_period_ms,
            )
            self.simulated = norm_mode == "simulate"
            self.sim = (
                SimulatedHand(self.robot_config_path, twin_dir=self.twin_dir)
                if self.simulated
                else None
            )
            await self.start()
            if not self.simulated:
                await asyncio.sleep(0.05)
                self._publish_status()
            return self.status()

    # -- outbound helpers --------------------------------------------------
    def _put_outbound(self, envelope: Dict[str, Any]) -> None:
        try:
            self.outbound.put_nowait(envelope)
        except asyncio.QueueFull:
            # Slow browser clients must not block the control/device path.
            try:
                self.outbound.get_nowait()
                self.outbound.put_nowait(envelope)
            except Exception:
                pass

    def _publish_status(self) -> None:
        self._put_outbound({"type": "device_status", "data": self.status()})

    def _emit_sim_events(self) -> None:
        if self.sim is None:
            return
        for event in self.sim.drain_events():
            self._put_outbound({"type": "event", "data": event})

    def _emit_sim_telemetry(self, now_ms: int) -> None:
        if self.sim is None:
            return
        telemetry = self.sim.telemetry(now_ms)
        self.latest_telemetry = telemetry
        self._put_outbound({"type": "telemetry", "data": telemetry})

    # -- simulator loop ----------------------------------------------------
    async def _sim_loop(self) -> None:
        assert self.sim is not None
        last_time = time.monotonic()
        last_telemetry = 0.0
        period_s = self.settings.telemetry_period_ms / 1000.0
        while True:
            now = time.monotonic()
            dt = max(1.0e-4, now - last_time)
            last_time = now
            now_ms = int(now * 1000)
            try:
                self.sim.tick(dt, now_ms)
            except Exception as exc:  # never let a simulator bug kill telemetry
                self.last_device_error = f"simulator error: {exc}"
            self._emit_sim_events()
            if now - last_telemetry >= period_s:
                last_telemetry = now
                self._emit_sim_telemetry(now_ms)
            await asyncio.sleep(0.01)

    # -- request entry point ----------------------------------------------
    async def request(self, message: Dict[str, Any], timeout: float = 1.5) -> Dict[str, Any]:
        if not isinstance(message, dict):
            return error_response("", "INVALID_ARGUMENT", "command must be a JSON object")
        command = str(message.get("command", "")) if isinstance(message.get("command"), str) else ""
        if self.simulated:
            assert self.sim is not None
            now_ms = int(time.monotonic() * 1000)
            response = self.sim.handle_command(message, now_ms)
            self._emit_sim_events()
            if command in ("GET_STATUS", "GET_CURRENT", "SET_MODE", "EMERGENCY_STOP", "CLEAR_ESTOP") and response.get("ok"):
                self._emit_sim_telemetry(now_ms)
            return response

        if not self._real_connected:
            return error_response(command, "DEVICE_OFFLINE", "controller is not connected")

        internal_id = self._next_internal_id
        self._next_internal_id = (self._next_internal_id % 2147483000) + 1
        forward = copy.deepcopy(message)
        forward["id"] = internal_id
        future: asyncio.Future = self.loop.create_future()
        self._pending[internal_id] = future
        try:
            self._tx.put_nowait(json.dumps(forward, separators=(",", ":")))
        except queue.Full:
            self._pending.pop(internal_id, None)
            return error_response(command, "BUSY", "controller send queue is full")
        try:
            response = await asyncio.wait_for(future, timeout=timeout)
        except asyncio.TimeoutError:
            self._pending.pop(internal_id, None)
            return error_response(command, "TIMEOUT", "controller did not answer in time")
        if isinstance(response, dict) and response.get("ok") and isinstance(self.latest_telemetry, dict):
            if command == "SET_MODE" and isinstance(message.get("mode"), str):
                self.latest_telemetry = {**self.latest_telemetry, "mode": str(message["mode"])}
            elif command == "EMERGENCY_STOP":
                self.latest_telemetry = {**self.latest_telemetry, "mode": "SAFE", "estop": True}
        return response

    # -- real-device worker thread ----------------------------------------
    def _real_worker(self) -> None:
        while not self._stop_thread.is_set():
            conn = None
            try:
                conn = self._open_real()
                self._real_connected = True
                self.last_device_error = ""
                self._status_enqueue()
                self._real_session(conn)
            except Exception as exc:
                if not self._stop_thread.is_set():
                    self.last_device_error = f"{type(exc).__name__}: {exc}"
            finally:
                self._real_connected = False
                if conn is not None:
                    try:
                        conn.close()
                    except Exception:
                        pass
                self._clear_tx_queue()
                self._fail_all_pending("DEVICE_OFFLINE", self.last_device_error or "controller disconnected")
                if not self._stop_thread.is_set():
                    self._status_enqueue()
            if not self._stop_thread.is_set():
                self._stop_thread.wait(self.settings.reconnect_delay_s)

    def _open_real(self):
        if self.settings.mode == "serial":
            import serial

            return serial.Serial(self.settings.serial_port, self.settings.baud, timeout=0.02, write_timeout=0.2)
        if self.settings.mode == "tcp":
            sock = socket.create_connection((self.settings.tcp_host, self.settings.tcp_port), timeout=2.0)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(0.02)
            return sock
        raise ValueError(f"unknown device mode: {self.settings.mode}")

    def _real_session(self, conn) -> None:
        buffer = bytearray()
        while not self._stop_thread.is_set():
            # Drain outgoing commands without blocking.
            while True:
                try:
                    line = self._tx.get_nowait()
                except queue.Empty:
                    break
                self._real_write(conn, line + "\n")

            chunk = self._real_read(conn)
            if chunk is None:
                continue
            if chunk == b"":
                raise ConnectionError("controller closed the connection")
            buffer.extend(chunk)
            if len(buffer) > 65536:
                buffer.clear()
                raise ConnectionError("incoming line buffer overflow")
            while b"\n" in buffer:
                raw, _, rest = buffer.partition(b"\n")
                buffer = bytearray(rest)
                text = raw.decode("utf-8", errors="replace").strip()
                if text:
                    self._on_real_line(text)

    def _real_write(self, conn, text: str) -> None:
        data = text.encode("utf-8")
        if self.settings.mode == "serial":
            conn.write(data)
            conn.flush()
        else:
            conn.sendall(data)

    def _real_read(self, conn) -> Optional[bytes]:
        if self.settings.mode == "serial":
            # pyserial timeout=0.02 returns b'' on timeout; a disconnect raises.
            data = conn.read(1024)
            return data if data else None
        readable, _, _ = select.select([conn], [], [], 0.02)
        if not readable:
            return None
        return conn.recv(4096)

    def _clear_tx_queue(self) -> None:
        while True:
            try:
                self._tx.get_nowait()
            except queue.Empty:
                break

    def _status_enqueue(self) -> None:
        try:
            self.loop.call_soon_threadsafe(self._publish_status)
        except RuntimeError:
            pass

    def _on_real_line(self, line: str) -> None:
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            return
        if not isinstance(msg, dict):
            return
        kind = msg.get("type")
        if kind == "telemetry":
            self.latest_telemetry = msg
            self._enqueue_threadsafe({"type": "telemetry", "data": msg})
        elif kind == "event":
            self._enqueue_threadsafe({"type": "event", "data": msg})
        elif "id" in msg:
            try:
                self.loop.call_soon_threadsafe(self._resolve_pending, msg["id"], msg)
            except RuntimeError:
                pass

    def _enqueue_threadsafe(self, envelope: Dict[str, Any]) -> None:
        try:
            self.loop.call_soon_threadsafe(self._put_outbound, envelope)
        except RuntimeError:
            pass

    def _resolve_pending(self, internal_id: Any, msg: Dict[str, Any]) -> None:
        future = self._pending.pop(internal_id, None)
        if future is not None and not future.done():
            future.set_result(msg)

    def _fail_all_pending(self, code: str, message: str) -> None:
        """May be called from the worker thread or the event loop."""
        try:
            running_loop = asyncio.get_running_loop()
        except RuntimeError:
            running_loop = None
        if running_loop is self.loop:
            self._fail_pending_on_loop(code, message)
        else:
            try:
                self.loop.call_soon_threadsafe(self._fail_pending_on_loop, code, message)
            except RuntimeError:
                pass

    def _fail_pending_on_loop(self, code: str, message: str) -> None:
        for internal_id, future in list(self._pending.items()):
            self._pending.pop(internal_id, None)
            if not future.done():
                future.set_result(error_response("", code, message))
