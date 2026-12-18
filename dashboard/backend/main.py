"""FastAPI backend for the manual/gesture/camera dashboard.

Run from the repository root:
    python dashboard/backend/main.py --mode simulate
    python dashboard/backend/main.py --mode serial --serial COM5
    python dashboard/backend/main.py --mode tcp --tcp-host 192.168.4.50

The backend is the single owner of the controller link. Browsers connect to
/ws/dashboard and the vision app connects to /ws/vision. In simulate mode a
firmware-compatible simulator answers the same protocol with simulated=true.
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import json
import math
import os
import subprocess
import sys
import time
from contextlib import asynccontextmanager, suppress
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Optional, Set

import uvicorn
import yaml
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles

BACKEND_DIR = Path(__file__).resolve().parent
REPO_ROOT = Path(__file__).resolve().parents[2]
for _p in (BACKEND_DIR, REPO_ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from device import DeviceManager, DeviceSettings, error_response, list_serial_ports  # noqa: E402
from digital_twin.urdf_importer import (  # noqa: E402
    UrdfImportError,
    active_mapping_path,
    active_urdf_path,
    decode_meshes_payload,
    import_urdf_bundle,
    parse_urdf_summary,
    reset_imported_urdf,
)
from persistence import (  # noqa: E402
    BUILTIN_NAMES,
    POSE_NAME_RE,
    PoseStore,
    SessionLogger,
    compute_finger_health,
    utc_now,
)

VISION_ALLOWED_COMMANDS = {"SET_POSITIONS", "STOP", "EMERGENCY_STOP", "PING"}
MAX_WS_MESSAGE_BYTES = 65536
MAX_VISION_WS_BYTES = 262144


@dataclass
class BackendSettings:
    mode: str = "simulate"
    serial_port: str = "COM5"
    baud: int = 115200
    tcp_host: str = "192.168.4.50"
    tcp_port: int = 8765
    host: str = "127.0.0.1"
    port: int = 8000
    data_dir: Path = field(default_factory=lambda: REPO_ROOT / "dashboard" / "backend" / "data")
    robot_config_path: Path = field(default_factory=lambda: REPO_ROOT / "shared" / "finger_config.yaml")
    gesture_config_path: Path = field(default_factory=lambda: REPO_ROOT / "shared" / "gesture_library" / "builtin_gestures.yaml")
    frontend_dir: Path = field(default_factory=lambda: REPO_ROOT / "dashboard" / "frontend")
    twin_dir: Path = field(default_factory=lambda: REPO_ROOT / "digital_twin")
    log_enabled: bool = True
    auto_vision: bool = False
    vision_source: str = "pc"
    vision_display: bool = False


def load_yaml(path: Path) -> Dict[str, Any]:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def make_app(settings: BackendSettings) -> FastAPI:
    robot_config = load_yaml(Path(settings.robot_config_path))
    gesture_config = load_yaml(Path(settings.gesture_config_path))

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        loop = asyncio.get_running_loop()
        outbound: asyncio.Queue[Dict[str, Any]] = asyncio.Queue(maxsize=2048)
        device_settings = DeviceSettings(
            mode=settings.mode,
            serial_port=settings.serial_port,
            baud=settings.baud,
            tcp_host=settings.tcp_host,
            tcp_port=settings.tcp_port,
        )
        device = DeviceManager(device_settings, loop, outbound, settings.robot_config_path, twin_dir=settings.twin_dir)

        log_path: Optional[Path] = None
        if settings.log_enabled:
            log_dir = Path(settings.data_dir) / "logs"
            log_path = log_dir / f"session_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jsonl"
        logger = SessionLogger(log_path)
        poses = PoseStore(Path(settings.data_dir) / "poses.json")
        dashboards: Set[WebSocket] = set()
        twin_clients: Set[WebSocket] = set()
        vision_clients: Set[WebSocket] = set()

        app.state.device = device
        app.state.logger = logger
        app.state.poses = poses
        app.state.dashboards = dashboards
        app.state.twin_clients = twin_clients
        app.state.vision_clients = vision_clients
        app.state.vision_frame = None
        app.state.vision_proc = None
        app.state.log_path = str(log_path) if log_path else None
        app.state.settings = settings

        def stop_managed_vision() -> None:
            proc = app.state.vision_proc
            app.state.vision_proc = None
            if proc is None:
                return
            try:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=2.5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

        app.state.stop_managed_vision = stop_managed_vision

        async def broadcaster() -> None:
            while True:
                envelope = await outbound.get()
                is_telemetry = isinstance(envelope, dict) and envelope.get("type") == "telemetry"
                if is_telemetry:
                    data = envelope.get("data")
                    if isinstance(data, dict) and data.get("mode") != "CAMERA":
                        app.state.vision_frame = None
                    envelope = {
                        **envelope,
                        "health": compute_finger_health(data),
                        "received_at": utc_now(),
                    }
                logger.log(envelope)
                text = json.dumps(envelope, separators=(",", ":"))
                for clients in (dashboards, twin_clients):
                    dead = []
                    for ws in list(clients):
                        try:
                            await ws.send_text(text)
                        except Exception:
                            dead.append(ws)
                    for ws in dead:
                        clients.discard(ws)

        broadcaster_task = asyncio.create_task(broadcaster())
        await device.start()
        vision_script = REPO_ROOT / "vision" / "main.py"
        if settings.auto_vision and vision_script.is_file():
            cmd_args = [
                sys.executable,
                "-u",
                str(vision_script),
                "--source",
                str(settings.vision_source or "pc"),
                "--transport",
                "backend",
                "--backend-url",
                f"ws://127.0.0.1:{int(settings.port)}/ws/vision",
                "--start-tracking",
                "--managed",
            ]
            if not settings.vision_display:
                cmd_args.append("--no-display")
            try:
                app.state.vision_proc = subprocess.Popen(cmd_args, cwd=str(REPO_ROOT))
            except Exception as exc:
                print(f"[backend] warning: could not auto-start vision tracker: {exc}")
        try:
            yield
        finally:
            stop_managed_vision()
            await device.stop()
            broadcaster_task.cancel()
            with suppress(asyncio.CancelledError, Exception):
                await broadcaster_task
            logger.close()

    app = FastAPI(title="Modular Robotic Hand Dashboard API", version="1.0.0", lifespan=lifespan)

    def initial_state() -> Dict[str, Any]:
        device: DeviceManager = app.state.device
        return {
            "type": "hello",
            "data": {
                "server_time": utc_now(),
                "device": device.status(),
                "config": {"robot": robot_config, "gestures": gesture_config},
                "poses": app.state.poses.list(),
                "log_path": app.state.log_path,
                "vision_commands": sorted(VISION_ALLOWED_COMMANDS),
            },
        }

    async def send_json(ws: WebSocket, payload: Dict[str, Any]) -> None:
        await ws.send_text(json.dumps(payload, separators=(",", ":")))

    def current_controller_mode() -> Optional[str]:
        latest = app.state.device.latest_telemetry
        if isinstance(latest, dict):
            mode = latest.get("mode")
            return str(mode) if mode else None
        return None

    # -- REST API ----------------------------------------------------------
    @app.get("/api/health")
    async def api_health() -> Dict[str, Any]:
        device: DeviceManager = app.state.device
        return {
            "status": "ok",
            "server_time": utc_now(),
            "device": device.status(),
            "log_file": app.state.log_path,
            "simulated": device.simulated,
        }

    @app.get("/api/config")
    async def api_config() -> Dict[str, Any]:
        device: DeviceManager = app.state.device
        return {
            "robot": robot_config,
            "gestures": gesture_config,
            "firmware_version": "1.0.0",
            "simulated": device.simulated,
        }

    @app.get("/api/device")
    async def api_device() -> Dict[str, Any]:
        return {
            "device": app.state.device.status(),
            "serial_ports": list_serial_ports(),
        }

    @app.post("/api/device/connect")
    async def api_device_connect(payload: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(payload, dict):
            raise HTTPException(status_code=400, detail="body must be a JSON object")
        mode = payload.get("mode")
        if not isinstance(mode, str):
            raise HTTPException(status_code=400, detail="mode must be 'simulate', 'serial', or 'tcp'")
        try:
            baud = int(payload["baud"]) if payload.get("baud") is not None else None
            tcp_port = int(payload["tcp_port"]) if payload.get("tcp_port") is not None else None
        except (TypeError, ValueError) as exc:
            raise HTTPException(status_code=400, detail=f"invalid numeric parameter: {exc}") from exc
        app.state.vision_frame = None
        try:
            status = await app.state.device.switch_connection(
                mode=mode,
                serial_port=payload.get("serial_port"),
                baud=baud,
                tcp_host=payload.get("tcp_host"),
                tcp_port=tcp_port,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        app.state.logger.log({"kind": "device_switch", "via": "rest", "device": status})
        return {
            "ok": True,
            "device": status,
            "serial_ports": list_serial_ports(),
        }

    @app.get("/api/telemetry")
    async def api_telemetry() -> Dict[str, Any]:
        device: DeviceManager = app.state.device
        telemetry = device.latest_telemetry
        return {
            "data": telemetry,
            "health": compute_finger_health(telemetry),
            "received_at": utc_now() if telemetry else None,
        }

    @app.get("/api/twin/mapping")
    async def api_twin_mapping() -> Dict[str, Any]:
        twin_dir = Path(settings.twin_dir)
        mapping_path = active_mapping_path(twin_dir)
        mapping = load_yaml(mapping_path)
        if not mapping:
            raise HTTPException(status_code=404, detail="digital_twin/joint_mapping.yaml not found or invalid")
        urdf_file, imported = active_urdf_path(twin_dir)
        summary = None
        if urdf_file.is_file():
            meshes_dir = twin_dir / "robot_description" / ("imported/meshes" if imported else "meshes")
            avail = [p.name for p in meshes_dir.iterdir() if p.is_file()] if meshes_dir.is_dir() else []
            url_prefix = "/twin/description/imported/meshes" if imported else "/twin/description/meshes"
            summary = parse_urdf_summary(
                urdf_file.read_text(encoding="utf-8"),
                available_meshes=avail,
                url_prefix=url_prefix,
                fallback_mesh_dir=twin_dir / "robot_description" / "meshes",
            )
        return {
            "mapping": mapping,
            "source": str(mapping_path),
            "simulated": app.state.device.simulated,
            "imported": imported,
            "urdf_url": "/twin/description/imported/active.urdf" if imported else "/twin/description/urdf/modular_hand.urdf",
            "summary": summary,
        }

    @app.get("/api/twin/urdf")
    async def api_twin_urdf() -> Dict[str, Any]:
        twin_dir = Path(settings.twin_dir)
        mapping_path = active_mapping_path(twin_dir)
        mapping = load_yaml(mapping_path)
        urdf_file, imported = active_urdf_path(twin_dir)
        if not urdf_file.is_file():
            raise HTTPException(status_code=404, detail="active URDF file not found")
        xml_text = urdf_file.read_text(encoding="utf-8")
        meshes_dir = twin_dir / "robot_description" / ("imported/meshes" if imported else "meshes")
        avail = [p.name for p in meshes_dir.iterdir() if p.is_file()] if meshes_dir.is_dir() else []
        url_prefix = "/twin/description/imported/meshes" if imported else "/twin/description/meshes"
        summary = parse_urdf_summary(
            xml_text,
            available_meshes=avail,
            url_prefix=url_prefix,
            fallback_mesh_dir=twin_dir / "robot_description" / "meshes",
        )
        return {
            "imported": imported,
            "urdf_url": "/twin/description/imported/active.urdf" if imported else "/twin/description/urdf/modular_hand.urdf",
            "xml": xml_text,
            "summary": summary,
            "mapping": mapping,
        }

    @app.post("/api/twin/import")
    async def api_twin_import(payload: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(payload, dict) or not isinstance(payload.get("urdf_xml"), str):
            raise HTTPException(status_code=400, detail="body must contain 'urdf_xml' string")
        try:
            meshes = decode_meshes_payload(payload.get("meshes"))
            mapping_yaml = payload.get("mapping_yaml")
            if mapping_yaml is not None and not isinstance(mapping_yaml, str):
                raise UrdfImportError("mapping_yaml must be a string")
            res = import_urdf_bundle(
                payload["urdf_xml"],
                meshes=meshes,
                mapping_yaml_text=mapping_yaml,
                twin_dir=Path(settings.twin_dir),
            )
            if app.state.device.sim is not None:
                app.state.device.sim.reload_collision_model(Path(settings.twin_dir))
            app.state.logger.log({"kind": "twin_urdf_imported", "robot": res["summary"]["robot_name"],
                                  "joints": res["summary"]["movable_joint_count"]})
            return res
        except UrdfImportError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/twin/reset")
    async def api_twin_reset() -> Dict[str, Any]:
        res = reset_imported_urdf(Path(settings.twin_dir))
        if app.state.device.sim is not None:
            app.state.device.sim.reload_collision_model(Path(settings.twin_dir))
        app.state.logger.log({"kind": "twin_urdf_reset"})
        return res

    @app.post("/api/command")
    async def api_command(payload: Dict[str, Any]) -> JSONResponse:
        device: DeviceManager = app.state.device
        logger: SessionLogger = app.state.logger
        if not isinstance(payload, dict):
            raise HTTPException(status_code=400, detail="command must be a JSON object")
        logger.log({"kind": "command", "via": "rest", "message": payload})
        response = await device.request(payload)
        if current_controller_mode() != "CAMERA":
            app.state.vision_frame = None
        logger.log({"kind": "response", "via": "rest", "response": response})
        return JSONResponse(response)

    @app.get("/api/poses")
    async def api_list_poses() -> Dict[str, Any]:
        return {"poses": app.state.poses.list()}

    @app.post("/api/poses")
    async def api_save_pose(payload: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(payload, dict):
            raise HTTPException(status_code=400, detail="body must be a JSON object")
        name = payload.get("name")
        angles = payload.get("angles")
        fractions = payload.get("fractions")
        if not isinstance(name, str) or not POSE_NAME_RE.match(name):
            raise HTTPException(status_code=400, detail="name must match [A-Za-z0-9_-]{1,23}")
        if name in BUILTIN_NAMES:
            raise HTTPException(status_code=400, detail="built-in gesture names are reserved")
        if not isinstance(angles, list) or len(angles) != 5:
            raise HTTPException(status_code=400, detail="angles must be a list of five numbers")
        try:
            clean_angles = [float(a) for a in angles]
        except Exception:
            raise HTTPException(status_code=400, detail="angles must contain only numbers")
        if not all(math.isfinite(a) for a in clean_angles):
            raise HTTPException(status_code=400, detail="angles must be finite")
        try:
            if fractions is None:
                computed = []
                fingers = sorted(robot_config.get("fingers", []), key=lambda f: int(f["id"]))
                for i, angle in enumerate(clean_angles):
                    if i < len(fingers):
                        span = float(fingers[i]["closed_angle"]) - float(fingers[i]["open_angle"])
                        frac = (angle - float(fingers[i]["open_angle"])) / span if abs(span) > 1e-9 else 0.0
                        computed.append(max(0.0, min(1.0, frac)))
                    else:
                        computed.append(0.0)
                fractions = computed
            pose = app.state.poses.save(name, clean_angles, [float(f) for f in fractions], source="dashboard")
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))
        app.state.logger.log({"kind": "pose_saved", "via": "rest", "pose": pose})
        return {"ok": True, "pose": pose}

    @app.delete("/api/poses/{name}")
    async def api_delete_pose(name: str) -> Dict[str, Any]:
        if not app.state.poses.delete(name):
            raise HTTPException(status_code=404, detail="pose not found")
        app.state.logger.log({"kind": "pose_deleted", "via": "rest", "name": name})
        return {"ok": True}

    @app.get("/api/vision/status")
    async def api_vision_status() -> Dict[str, Any]:
        vf = app.state.vision_frame
        connected = bool(app.state.vision_clients)
        ctrl_mode = current_controller_mode()
        if ctrl_mode != "CAMERA":
            return {
                "active": False,
                "connected": connected,
                "camera_mode": False,
                "mode": ctrl_mode or "UNKNOWN",
                "age_ms": None,
                "hand": False,
                "pose": "STANDBY",
                "occluded": False,
                "wrist": None,
                "flexions": None,
                "tips": [],
            }
        if not vf:
            return {
                "active": False,
                "connected": connected,
                "camera_mode": True,
                "mode": ctrl_mode,
                "age_ms": None,
                "hand": False,
                "pose": "OFFLINE",
            }
        age_ms = round((time.monotonic() - vf["updated_at"]) * 1000.0, 1)
        active = age_ms < 2500.0
        return {
            "active": active,
            "connected": connected,
            "camera_mode": True,
            "mode": ctrl_mode,
            "age_ms": age_ms,
            **vf.get("meta", {}),
        }

    @app.get("/api/vision/frame")
    async def api_vision_frame() -> Response:
        if current_controller_mode() != "CAMERA":
            return Response(status_code=204, headers={"Cache-Control": "no-store"})
        vf = app.state.vision_frame
        if not vf or (time.monotonic() - vf["updated_at"]) > 5.0:
            return Response(status_code=204, headers={"Cache-Control": "no-store"})
        return Response(content=vf["jpeg"], media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/api/vision/stream")
    async def api_vision_stream() -> StreamingResponse:
        async def generate():
            last_ts = 0.0
            while True:
                if current_controller_mode() != "CAMERA":
                    await asyncio.sleep(0.1)
                    continue
                vf = app.state.vision_frame
                if vf and vf["updated_at"] != last_ts:
                    last_ts = vf["updated_at"]
                    jpg = vf["jpeg"]
                    yield (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                        + jpg
                        + b"\r\n"
                    )
                await asyncio.sleep(0.05)
        return StreamingResponse(generate(), media_type="multipart/x-mixed-replace; boundary=frame")

    # -- WebSocket: dashboard ---------------------------------------------
    @app.websocket("/ws/dashboard")
    async def ws_dashboard(ws: WebSocket) -> None:
        device: DeviceManager = app.state.device
        logger: SessionLogger = app.state.logger
        dashboards: Set[WebSocket] = app.state.dashboards
        await ws.accept()
        dashboards.add(ws)
        logger.log({"kind": "dashboard_connected", "via": "ws"})
        try:
            await send_json(ws, initial_state())
            telemetry = device.latest_telemetry
            if telemetry is not None:
                await send_json(ws, {
                    "type": "telemetry",
                    "data": telemetry,
                    "health": compute_finger_health(telemetry),
                    "received_at": utc_now(),
                })
            await send_json(ws, {"type": "device_status", "data": device.status()})

            while True:
                raw = await ws.receive_text()
                if len(raw.encode("utf-8", errors="replace")) > MAX_WS_MESSAGE_BYTES:
                    await send_json(ws, {"type": "response", "request_id": None,
                                         "response": error_response("", "INVALID_ARGUMENT", "message too large")})
                    continue
                try:
                    frame = json.loads(raw)
                except json.JSONDecodeError as exc:
                    await send_json(ws, {"type": "response", "request_id": None,
                                         "response": error_response("", "INVALID_JSON", str(exc))})
                    continue
                if not isinstance(frame, dict):
                    await send_json(ws, {"type": "response", "request_id": None,
                                         "response": error_response("", "INVALID_JSON", "frame must be an object")})
                    continue
                kind = frame.get("type")
                request_id = frame.get("request_id")
                if kind == "ping":
                    await send_json(ws, {"type": "pong", "time": utc_now()})
                    continue
                if kind != "command":
                    await send_json(ws, {"type": "response", "request_id": request_id,
                                         "response": error_response("", "INVALID_COMMAND", "expected type=command")})
                    continue
                message = frame.get("message")
                if not isinstance(message, dict):
                    message = {k: v for k, v in frame.items() if k not in ("type", "request_id")}
                logger.log({"kind": "command", "via": "dashboard", "request_id": request_id, "message": message})
                response = await device.request(message)
                if current_controller_mode() != "CAMERA":
                    app.state.vision_frame = None
                logger.log({"kind": "response", "via": "dashboard", "request_id": request_id, "response": response})
                await send_json(ws, {"type": "response", "request_id": request_id, "response": response})
        except WebSocketDisconnect:
            pass
        except Exception as exc:
            logger.log({"kind": "dashboard_error", "via": "ws", "error": str(exc)})
        finally:
            dashboards.discard(ws)

    # -- WebSocket: vision camera channel ---------------------------------
    @app.websocket("/ws/vision")
    async def ws_vision(ws: WebSocket) -> None:
        device: DeviceManager = app.state.device
        logger: SessionLogger = app.state.logger
        vision_clients: Set[WebSocket] = app.state.vision_clients
        await ws.accept()
        vision_clients.add(ws)
        logger.log({"kind": "vision_connected", "via": "ws"})
        try:
            while True:
                raw = await ws.receive_text()
                if len(raw.encode("utf-8", errors="replace")) > MAX_VISION_WS_BYTES:
                    await send_json(ws, error_response("", "INVALID_ARGUMENT", "message too large"))
                    continue
                try:
                    frame = json.loads(raw)
                except json.JSONDecodeError as exc:
                    await send_json(ws, error_response("", "INVALID_JSON", str(exc)))
                    continue
                if not isinstance(frame, dict):
                    await send_json(ws, error_response("", "INVALID_JSON", "frame must be an object"))
                    continue
                kind = frame.get("type")
                if kind == "vision_hello":
                    if not frame.get("managed"):
                        app.state.stop_managed_vision()
                    logger.log({"kind": "vision_hello", "via": "ws", "simulated": bool(frame.get("simulated")),
                                "managed": bool(frame.get("managed"))})
                    continue
                if kind == "vision_frame":
                    if current_controller_mode() != "CAMERA":
                        app.state.vision_frame = None
                        continue
                    if device.simulated and device.sim is not None:
                        device.sim._camera_ok("camera", int(time.monotonic() * 1000))
                    b64 = frame.get("jpeg")
                    if isinstance(b64, str) and b64:
                        try:
                            jpeg_bytes = base64.b64decode(b64, validate=True)
                            meta = {k: v for k, v in frame.items() if k not in ("type", "jpeg")}
                            app.state.vision_frame = {
                                "jpeg": jpeg_bytes,
                                "meta": meta,
                                "updated_at": time.monotonic(),
                            }
                        except Exception:
                            pass
                    continue
                if len(raw.encode("utf-8", errors="replace")) > MAX_WS_MESSAGE_BYTES:
                    await send_json(ws, error_response("", "INVALID_ARGUMENT", "message too large"))
                    continue
                command = frame.get("command")
                if not isinstance(command, str) or command not in VISION_ALLOWED_COMMANDS:
                    await send_json(ws, error_response(
                        str(command or ""), "INVALID_COMMAND",
                        "vision channel accepts only SET_POSITIONS, STOP, EMERGENCY_STOP or PING"))
                    continue
                forward = dict(frame)
                # The camera channel cannot claim to be a manual operator.
                forward["source"] = "camera"
                logger.log({"kind": "command", "via": "vision", "message": forward})
                response = await device.request(forward)
                if command == "PING" and isinstance(response, dict) and response.get("type") == "pong":
                    latest = device.latest_telemetry
                    if isinstance(latest, dict) and "mode" in latest:
                        response = {**response, "mode": latest["mode"]}
                logger.log({"kind": "response", "via": "vision", "response": response})
                await send_json(ws, response)
        except WebSocketDisconnect:
            pass
        except Exception as exc:
            logger.log({"kind": "vision_error", "via": "ws", "error": str(exc)})
        finally:
            vision_clients.discard(ws)

    # -- WebSocket: read-only digital twin feed ---------------------------
    @app.websocket("/ws/twin")
    async def ws_twin(ws: WebSocket) -> None:
        device: DeviceManager = app.state.device
        logger: SessionLogger = app.state.logger
        twin_clients: Set[WebSocket] = app.state.twin_clients
        await ws.accept()
        twin_clients.add(ws)
        logger.log({"kind": "twin_connected", "via": "ws"})
        try:
            await send_json(ws, {
                "type": "hello",
                "data": {
                    "server_time": utc_now(),
                    "device": device.status(),
                    "read_only": True,
                },
            })
            telemetry = device.latest_telemetry
            if telemetry is not None:
                await send_json(ws, {
                    "type": "telemetry",
                    "data": telemetry,
                    "health": compute_finger_health(telemetry),
                    "received_at": utc_now(),
                })
            await send_json(ws, {"type": "device_status", "data": device.status()})
            while True:
                raw = await ws.receive_text()
                try:
                    frame = json.loads(raw)
                except json.JSONDecodeError:
                    continue
                if isinstance(frame, dict) and frame.get("type") == "ping":
                    await send_json(ws, {"type": "pong", "time": utc_now()})
                else:
                    await send_json(ws, error_response("", "INVALID_COMMAND", "twin feed is read-only"))
        except WebSocketDisconnect:
            pass
        except Exception as exc:
            logger.log({"kind": "twin_error", "via": "ws", "error": str(exc)})
        finally:
            twin_clients.discard(ws)

    # Static assets: URDF/meshes description, digital twin viewer, and main frontend.
    twin_desc = Path(settings.twin_dir) / "robot_description"
    if twin_desc.exists():
        app.mount("/twin/description", StaticFiles(directory=str(twin_desc)), name="twin_description")
    twin_visual = Path(settings.twin_dir) / "visualization"
    if twin_visual.exists():
        app.mount("/twin", StaticFiles(directory=str(twin_visual), html=True), name="twin")
    # Static frontend is mounted last so /api and /ws routes take precedence.
    frontend_dir = Path(settings.frontend_dir)
    if frontend_dir.exists():
        app.mount("/", StaticFiles(directory=str(frontend_dir), html=True), name="frontend")

    return app


def default_settings() -> BackendSettings:
    return BackendSettings()


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Modular robotic hand dashboard backend")
    parser.add_argument("--mode", choices=["simulate", "serial", "tcp"],
                        default=os.environ.get("HAND_DEVICE_MODE", "simulate"),
                        help="controller link: simulate (default), serial, or tcp")
    parser.add_argument("--serial", "--serial-port", dest="serial_port", default="COM5", help="USB serial port")
    parser.add_argument("--baud", type=int, default=115200, help="serial baud rate")
    parser.add_argument("--tcp-host", default="192.168.4.50", help="controller Wi-Fi IP")
    parser.add_argument("--tcp-port", type=int, default=8765, help="controller TCP port")
    parser.add_argument("--host", default="127.0.0.1", help="dashboard bind address (use 0.0.0.0 for LAN)")
    parser.add_argument("--port", type=int, default=8000, help="dashboard HTTP port")
    parser.add_argument("--data-dir", default=str(REPO_ROOT / "dashboard" / "backend" / "data"))
    parser.add_argument("--robot-config", default=str(REPO_ROOT / "shared" / "finger_config.yaml"))
    parser.add_argument("--frontend", default=str(REPO_ROOT / "dashboard" / "frontend"))
    parser.add_argument("--twin-dir", default=str(REPO_ROOT / "digital_twin"))
    parser.add_argument("--no-log", action="store_true", help="disable JSONL session logging")
    parser.add_argument("--no-vision", action="store_true", help="disable auto-launching vision/main.py for laptop camera")
    parser.add_argument("--vision-source", default="pc", help="vision camera source (default: pc)")
    parser.add_argument("--vision-display", action="store_true", help="also open OpenCV desktop window for vision")
    return parser.parse_args(argv)


def settings_from_args(args: argparse.Namespace) -> BackendSettings:
    return BackendSettings(
        mode=args.mode,
        serial_port=args.serial_port,
        baud=args.baud,
        tcp_host=args.tcp_host,
        tcp_port=args.tcp_port,
        host=args.host,
        port=args.port,
        data_dir=Path(args.data_dir),
        robot_config_path=Path(args.robot_config),
        frontend_dir=Path(args.frontend),
        twin_dir=Path(args.twin_dir),
        log_enabled=not args.no_log,
        auto_vision=not args.no_vision,
        vision_source=args.vision_source,
        vision_display=bool(args.vision_display),
    )


def main(argv=None) -> int:
    args = parse_args(argv)
    settings = settings_from_args(args)
    app = make_app(settings)
    print(f"[backend] mode={settings.mode} dashboard=http://{settings.host}:{settings.port}")
    if settings.mode == "simulate":
        print("[backend] SIMULATION MODE: all telemetry is simulated=true, no hardware is connected")
    uvicorn.run(app, host=settings.host, port=settings.port, log_level="info")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
