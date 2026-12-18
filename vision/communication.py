"""Non-blocking command links between the vision app and the hand controller.

Three transports share one JSON-lines protocol:
  * BackendLink  - WebSocket to the dashboard backend (recommended hub mode)
  * SerialLink   - USB CDC serial directly to the ESP32-C6
  * TcpLink      - Wi-Fi TCP socket directly to the ESP32-C6

The worker thread owns the socket/serial port. The caller only enqueues
messages, so camera processing never blocks on device I/O. Incoming telemetry,
acks and errors are parsed on the worker thread; the latest error/telemetry is
available through thread-safe getters.
"""

from __future__ import annotations

import base64
import json
import queue
import socket
import threading
import time
from typing import Any, Dict, Optional

import yaml


class VisionLink:
    def __init__(self, heartbeat_s: float = 1.0, reconnect_s: float = 2.0) -> None:
        self.heartbeat_s = float(heartbeat_s)
        self.reconnect_s = float(reconnect_s)
        self._tx: "queue.Queue[Dict[str, Any]]" = queue.Queue(maxsize=64)
        self._stop = threading.Event()
        self._connected = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._preview_lock = threading.Lock()
        self._pending_preview: Optional[Dict[str, Any]] = None
        self._telemetry: Dict[str, Any] = {}
        self._last_error: Optional[Dict[str, Any]] = None
        self._last_error_logged = ""
        self._next_id = 1
        self._buffers: Dict[int, bytearray] = {}

    # -- public API (non-blocking) ----------------------------------------
    @property
    def connected(self) -> bool:
        return self._connected.is_set()

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="vision-link", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        self._connected.clear()

    def telemetry(self) -> Dict[str, Any]:
        with self._lock:
            return dict(self._telemetry)

    def last_error(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return dict(self._last_error) if self._last_error else None

    def pop_new_error(self) -> Optional[Dict[str, Any]]:
        """Return the last error once, so callers can log without spamming."""
        with self._lock:
            err = self._last_error
            if err is None:
                return None
            signature = f"{err.get('command')}:{err.get('code')}:{err.get('message')}"
            if signature == self._last_error_logged:
                return None
            self._last_error_logged = signature
            return dict(err)

    def send_positions(self, positions, confidence: float = 1.0) -> None:
        self._enqueue(
            {
                "command": "SET_POSITIONS",
                "positions": [round(float(p), 4) for p in positions],
                "source": "camera",
                "confidence": round(float(confidence), 3),
            }
        )

    def send_stop(self, reason: str = "vision stop") -> None:
        self._enqueue({"command": "STOP", "source": "camera", "reason": reason})

    def send_emergency_stop(self, reason: str = "vision emergency stop") -> None:
        self._enqueue({"command": "EMERGENCY_STOP", "source": "camera", "reason": reason})

    def send_heartbeat(self) -> None:
        self._enqueue({"command": "PING"})

    def send_preview_frame(self, jpeg_bytes: bytes, meta: Optional[Dict[str, Any]] = None) -> None:
        """Stage latest annotated CV frame for WebSocket relay without blocking commands."""
        if not isinstance(self, BackendLink) or not jpeg_bytes:
            return
        payload: Dict[str, Any] = {
            "type": "vision_frame",
            "jpeg": base64.b64encode(jpeg_bytes).decode("ascii"),
        }
        if meta:
            payload.update(meta)
        with self._preview_lock:
            self._pending_preview = payload

    # -- worker -------------------------------------------------------------
    def _enqueue(self, message: Dict[str, Any]) -> None:
        message = dict(message)
        message.setdefault("id", self._next_id)
        self._next_id = (self._next_id % 2147483000) + 1
        try:
            self._tx.put_nowait(message)
        except queue.Full:
            # Drop the oldest queued command; stale camera targets are useless.
            try:
                self._tx.get_nowait()
            except queue.Empty:
                pass
            try:
                self._tx.put_nowait(message)
            except queue.Full:
                pass

    def _run(self) -> None:
        while not self._stop.is_set():
            conn = None
            try:
                conn = self._open()
                self._connected.set()
                self._on_connected(conn)
                last_hb_time = time.monotonic()
                while not self._stop.is_set():
                    # Drain queued outgoing commands first.
                    while True:
                        try:
                            message = self._tx.get_nowait()
                        except queue.Empty:
                            break
                        self._write(conn, json.dumps(message, separators=(",", ":")) + "\n")
                    preview = None
                    with self._preview_lock:
                        preview = self._pending_preview
                        self._pending_preview = None
                    if preview is not None:
                        self._write(conn, json.dumps(preview, separators=(",", ":")) + "\n")
                    if time.monotonic() - last_hb_time >= self.heartbeat_s:
                        # Always send periodic PING keepalives (even during camera open or disabled fingers).
                        hb = {"command": "PING", "id": self._next_id}
                        self._next_id = (self._next_id % 2147483000) + 1
                        self._write(conn, json.dumps(hb, separators=(",", ":")) + "\n")
                        last_hb_time = time.monotonic()
                    line = self._readline(conn, timeout=0.02)
                    if line:
                        self._handle_line(line)
            except Exception as exc:  # reconnect on any link error
                if not self._stop.is_set():
                    with self._lock:
                        self._last_error = {
                            "command": "LINK",
                            "code": type(exc).__name__,
                            "message": str(exc),
                        }
            finally:
                self._connected.clear()
                with self._lock:
                    self._telemetry = {}
                with self._preview_lock:
                    self._pending_preview = None
                if conn is not None:
                    try:
                        self._close(conn)
                    except Exception:
                        pass
                self._buffers.clear()
            if not self._stop.is_set():
                self._stop.wait(self.reconnect_s)

    def _on_connected(self, conn) -> None:
        return None

    def _open(self):
        raise NotImplementedError

    def _write(self, conn, data: str) -> None:
        raise NotImplementedError

    def _readline(self, conn, timeout: float) -> Optional[str]:
        raise NotImplementedError

    def _close(self, conn) -> None:
        raise NotImplementedError

    def _handle_line(self, line: str) -> None:
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            return
        if not isinstance(msg, dict):
            return
        kind = msg.get("type")
        with self._lock:
            if kind == "telemetry":
                self._telemetry = msg
            elif kind == "pong" and "mode" in msg:
                self._telemetry = {**self._telemetry, "mode": msg["mode"]}
            elif kind == "error":
                self._last_error = msg


class SerialLink(VisionLink):
    def __init__(self, port: str, baud: int = 115200, **kwargs) -> None:
        super().__init__(**kwargs)
        self.port = port
        self.baud = int(baud)
        self._rx = bytearray()

    def _open(self):
        import serial

        return serial.Serial(self.port, self.baud, timeout=0.02, write_timeout=0.05)

    def _write(self, conn, data: str) -> None:
        conn.write(data.encode("utf-8"))
        conn.flush()

    def _readline(self, conn, timeout: float) -> Optional[str]:
        chunk = conn.readline()
        if not chunk:
            return None
        return chunk.decode("utf-8", errors="replace").strip() or None

    def _close(self, conn) -> None:
        conn.close()


class TcpLink(VisionLink):
    def __init__(self, host: str, port: int = 8765, **kwargs) -> None:
        super().__init__(**kwargs)
        self.host = host
        self.port = int(port)
        self._rx = bytearray()

    def _open(self):
        sock = socket.create_connection((self.host, self.port), timeout=1.5)
        sock.settimeout(0.02)
        return sock

    def _write(self, conn, data: str) -> None:
        conn.sendall(data.encode("utf-8"))

    def _readline(self, conn, timeout: float) -> Optional[str]:
        try:
            chunk = conn.recv(4096)
        except socket.timeout:
            return None
        if not chunk:
            raise ConnectionError("controller closed TCP connection")
        self._rx.extend(chunk)
        if b"\n" not in self._rx:
            return None
        raw, _, rest = self._rx.partition(b"\n")
        self._rx = bytearray(rest)
        return raw.decode("utf-8", errors="replace").strip() or None

    def _close(self, conn) -> None:
        self._rx.clear()
        conn.close()


class BackendLink(VisionLink):
    """WebSocket client for the dashboard backend's /ws/vision endpoint."""

    def __init__(self, url: str, simulated: bool = False, managed: bool = False, **kwargs) -> None:
        super().__init__(**kwargs)
        self.url = url
        self.simulated = bool(simulated)
        self.managed = bool(managed)

    def _open(self):
        try:
            from websockets.sync.client import connect
        except ImportError as exc:  # pragma: no cover
            raise RuntimeError("websockets>=12 is required for backend transport") from exc
        return connect(self.url, open_timeout=2.0, close_timeout=0.2, max_size=2**20)

    def _on_connected(self, conn) -> None:
        # Informational only; the backend ignores unknown fields on requests.
        try:
            conn.send(json.dumps({
                "type": "vision_hello",
                "protocol": 1,
                "simulated": self.simulated,
                "managed": self.managed,
            }))
        except Exception:
            pass

    def _write(self, conn, data: str) -> None:
        conn.send(data)

    def _readline(self, conn, timeout: float) -> Optional[str]:
        try:
            message = conn.recv(timeout=timeout)
        except TimeoutError:
            return None
        if isinstance(message, bytes):
            message = message.decode("utf-8", errors="replace")
        return message.strip() or None

    def _close(self, conn) -> None:
        conn.close()


def make_link(config: Dict[str, Any], simulated: bool = False) -> VisionLink:
    """Build a link from the ``transport`` section of config.yaml."""
    mode = str(config.get("mode", "backend")).lower()
    kwargs = {
        "heartbeat_s": float(config.get("heartbeat_s", 1.0)),
        "reconnect_s": float(config.get("reconnect_s", 2.0)),
    }
    if mode == "backend":
        return BackendLink(
            str(config.get("backend_url", "ws://127.0.0.1:8000/ws/vision")),
            simulated=simulated,
            managed=bool(config.get("managed", False)),
            **kwargs,
        )
    if mode == "serial":
        return SerialLink(str(config.get("serial_port", "COM5")), int(config.get("baud", 115200)), **kwargs)
    if mode == "tcp":
        return TcpLink(str(config.get("tcp_host", "192.168.4.50")), int(config.get("tcp_port", 8765)), **kwargs)
    raise ValueError(f"unknown transport mode: {mode}")
