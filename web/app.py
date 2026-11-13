"""
ThermoRadio web capture UI.

  python web/app.py
  # or: uvicorn web.app:app --host 127.0.0.1 --port 8765
"""

from __future__ import annotations

import asyncio
import json
import sys
import threading
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

THERMO_ROOT = Path(__file__).resolve().parents[1]
if str(THERMO_ROOT) not in sys.path:
    sys.path.insert(0, str(THERMO_ROOT))

from ui.preview import (  # noqa: E402
    PreviewHub,
    depth_u16_to_bgr,
    iq_frame_to_bgr,
    thermal_grid_to_bgr,
    thermal_message_bgr,
)
from ui.session import SessionConfig, SessionOrchestrator  # noqa: E402
from web.replay import ReplayController, list_sessions, load_session_index  # noqa: E402

STATIC_DIR = Path(__file__).resolve().parent / "static"
DATA_ROOT = THERMO_ROOT / "data"
EXPERIMENT_PATH = DATA_ROOT / "experiment.json"
DEFAULT_EXPERIMENT = {
    "users": {"0": "user0"},
    "activities": ["sitting", "standing", "walking"],
}

preview_hub = PreviewHub(min_interval_s=0.05)

_orch_lock = threading.Lock()
_orch: Optional[SessionOrchestrator] = None
_status: dict[str, Any] = {
    "running": False,
    "session": None,
    "modalities": {},
    "logs": [],
}
_ws_loop: Optional[asyncio.AbstractEventLoop] = None

# Thermal JPEG encode used to run on the UART capture thread and capped
# collection at ~4.7 Hz. Keep only the latest grid and render on a side thread.
_thermal_preview_lock = threading.Lock()
_thermal_preview_grid: Any = None
_thermal_preview_event = threading.Event()
_thermal_preview_stop = threading.Event()
_thermal_preview_thread: Optional[threading.Thread] = None


def _thermal_preview_worker() -> None:
    global _thermal_preview_grid
    import numpy as np

    while not _thermal_preview_stop.is_set():
        if not _thermal_preview_event.wait(timeout=0.2):
            continue
        _thermal_preview_event.clear()
        with _thermal_preview_lock:
            grid = _thermal_preview_grid
            _thermal_preview_grid = None
        if grid is None:
            continue
        try:
            preview_hub.publish_bgr("thermal", thermal_grid_to_bgr(np.asarray(grid)))
        except Exception as exc:  # noqa: BLE001
            _append_log(f"Thermal preview error: {exc}")


def _ensure_thermal_preview_worker() -> None:
    global _thermal_preview_thread
    if _thermal_preview_thread is not None and _thermal_preview_thread.is_alive():
        return
    _thermal_preview_stop.clear()
    _thermal_preview_thread = threading.Thread(
        target=_thermal_preview_worker,
        name="thermal-preview",
        daemon=True,
    )
    _thermal_preview_thread.start()


def _queue_thermal_preview(grid: Any) -> None:
    global _thermal_preview_grid
    _ensure_thermal_preview_worker()
    with _thermal_preview_lock:
        # latest-wins; drop backlog so capture is never waiting on JPEG
        _thermal_preview_grid = grid
    _thermal_preview_event.set()
_ws_clients: set[WebSocket] = set()
_ws_clients_lock = threading.Lock()

_replay: Optional[ReplayController] = None


def _get_replay() -> ReplayController:
    global _replay
    if _replay is None:
        _replay = ReplayController(
            data_root=DATA_ROOT,
            preview_hub=preview_hub,
            on_status=lambda st: _broadcast({"type": "replay", **st}),
            on_log=_append_log,
        )
    return _replay


@asynccontextmanager
async def lifespan(_app: FastAPI):
    global _ws_loop
    _ws_loop = asyncio.get_running_loop()
    yield


app = FastAPI(title="ThermoRadio", version="0.2", lifespan=lifespan)
app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")


class StartRequest(BaseModel):
    thermal: bool = True
    radar: bool = True
    rgb: bool = True
    depth: bool = True
    radar_cli_port: str = "COM8"
    radar_data_port: str = "COM9"
    # "human5m" (default) | "baseline" | path/filename under radar/configs/
    radar_cfg: str = "human5m"
    thermal_port: str = "COM6"
    realsense_serial: str = ""
    rgb_fps: float = 5.0
    depth_fps: float = 5.0
    radar_fps: float = 5.0
    thermal_fps: float = 4.0
    activity: str = ""
    others: str = ""
    user: int = 0


class ReplayStartRequest(BaseModel):
    session_id: str
    speed: float = 1.0


class ReplaySeekRequest(BaseModel):
    t_rel: float = 0.0


class ReplaySpeedRequest(BaseModel):
    speed: float = 1.0


def _append_log(msg: str) -> None:
    _status["logs"].append(msg)
    if len(_status["logs"]) > 200:
        _status["logs"] = _status["logs"][-200:]
    _broadcast({"type": "log", "message": msg})


def _set_modality_status(modality: str, status: str, extra: dict) -> None:
    _status["modalities"][modality] = {"status": status, **extra}
    _broadcast({"type": "status", "modality": modality, "status": status, **extra})


def _broadcast(message: dict[str, Any]) -> None:
    loop = _ws_loop
    if loop is None:
        return
    payload = json.dumps(message)

    async def _send_all() -> None:
        dead: list[WebSocket] = []
        with _ws_clients_lock:
            clients = list(_ws_clients)
        for ws in clients:
            try:
                await ws.send_text(payload)
            except Exception:
                dead.append(ws)
        if dead:
            with _ws_clients_lock:
                for ws in dead:
                    _ws_clients.discard(ws)

    try:
        asyncio.run_coroutine_threadsafe(_send_all(), loop)
    except Exception:
        pass


def _on_preview(modality: str, payload: Any) -> None:
    try:
        if modality == "rgb":
            preview_hub.publish_bgr("rgb", payload)
        elif modality == "depth":
            preview_hub.publish_bgr("depth", depth_u16_to_bgr(payload))
        elif modality == "radar":
            if isinstance(payload, dict) and "iq" in payload:
                preview_hub.publish_bgr(
                    "radar",
                    iq_frame_to_bgr(payload["iq"], adc=payload.get("adc_params")),
                )
            else:
                preview_hub.publish_bgr("radar", iq_frame_to_bgr(payload))
        elif modality == "thermal":
            if isinstance(payload, dict):
                title = "Thermal ready" if payload.get("ready") else "Thermal not ready"
                bgr = thermal_message_bgr(title, str(payload.get("reason", "")))
                preview_hub.publish_bgr("thermal", bgr, meta=payload)
            else:
                _queue_thermal_preview(payload)
    except Exception as exc:
        _append_log(f"Preview error ({modality}): {exc}")


def _on_preview_fanout(modality: str, frame_payload: dict[str, Any]) -> None:
    _broadcast(
        {
            "type": "frame",
            "modality": modality,
            "seq": frame_payload.get("seq"),
            "jpeg_b64": frame_payload.get("jpeg_b64"),
            "meta": frame_payload.get("meta") or {},
        }
    )


preview_hub.add_listener(_on_preview_fanout)


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(
        STATIC_DIR / "index.html",
        headers={"Cache-Control": "no-store"},
    )


@app.get("/api/state")
async def get_state() -> dict[str, Any]:
    recording = bool(_orch.recording) if _orch is not None else False
    return {
        "running": _status["running"],
        "recording": recording,
        "session": _status["session"],
        "modalities": _status["modalities"],
        "logs": _status["logs"][-50:],
        "previews": {k: {"seq": v["seq"]} for k, v in preview_hub.snapshot().items()},
        "replay": _get_replay().state(),
    }


@app.get("/api/experiment")
async def api_experiment() -> dict[str, Any]:
    return {"ok": True, **load_experiment()}


@app.get("/api/sessions")
async def api_sessions() -> dict[str, Any]:
    return {"sessions": list_sessions(DATA_ROOT)}


@app.get("/api/sessions/{session_id}")
async def api_session_detail(session_id: str) -> dict[str, Any]:
    path = DATA_ROOT / session_id
    if not path.is_dir():
        return {"ok": False, "error": "Session not found"}
    try:
        idx = load_session_index(path)
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": str(exc)}
    return {
        "ok": True,
        "id": idx.session_id,
        "path": str(idx.session_dir),
        "duration_s": idx.duration_s,
        "counts": idx.counts,
        "selected": idx.selected,
        "meta": idx.meta,
    }


@app.post("/api/replay/start")
async def api_replay_start(req: ReplayStartRequest) -> dict[str, Any]:
    if _orch is not None and _orch.running:
        return {"ok": False, "error": "Stop live capture before replaying"}
    try:
        state = _get_replay().start(req.session_id.strip(), speed=req.speed)
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "replay": state}


@app.post("/api/replay/pause")
async def api_replay_pause() -> dict[str, Any]:
    return {"ok": True, "replay": _get_replay().pause()}


@app.post("/api/replay/resume")
async def api_replay_resume() -> dict[str, Any]:
    return {"ok": True, "replay": _get_replay().resume()}


@app.post("/api/replay/stop")
async def api_replay_stop() -> dict[str, Any]:
    return {"ok": True, "replay": _get_replay().stop(join=True)}


@app.post("/api/replay/seek")
async def api_replay_seek(req: ReplaySeekRequest) -> dict[str, Any]:
    return {"ok": True, "replay": _get_replay().seek(req.t_rel)}


@app.post("/api/replay/speed")
async def api_replay_speed(req: ReplaySpeedRequest) -> dict[str, Any]:
    return {"ok": True, "replay": _get_replay().set_speed(req.speed)}


def load_experiment() -> dict[str, Any]:
    if not EXPERIMENT_PATH.is_file():
        EXPERIMENT_PATH.parent.mkdir(parents=True, exist_ok=True)
        EXPERIMENT_PATH.write_text(
            json.dumps(DEFAULT_EXPERIMENT, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return dict(DEFAULT_EXPERIMENT)
    try:
        data = json.loads(EXPERIMENT_PATH.read_text(encoding="utf-8"))
    except Exception:
        return dict(DEFAULT_EXPERIMENT)
    users = data.get("users") or DEFAULT_EXPERIMENT["users"]
    activities = data.get("activities") or DEFAULT_EXPERIMENT["activities"]
    if not isinstance(users, dict):
        users = dict(DEFAULT_EXPERIMENT["users"])
    if not isinstance(activities, list):
        activities = list(DEFAULT_EXPERIMENT["activities"])
    return {
        "users": {str(k): str(v) for k, v in users.items()},
        "activities": [str(a) for a in activities],
    }


def _apply_session_labels(cfg: SessionConfig, req: StartRequest) -> Optional[str]:
    """Copy activity/others/user onto cfg. Return error string if invalid."""
    exp = load_experiment()
    activity = (req.activity or "").strip()
    others = (req.others or "").strip()
    user = int(req.user)
    allowed = {str(a) for a in exp["activities"]}
    if activity and activity not in allowed:
        return f"Unknown activity {activity!r}; allowed: {sorted(allowed)}"
    if str(user) not in exp["users"]:
        return f"Unknown user id {user}; known: {sorted(exp['users'])}"
    cfg.activity = activity
    cfg.others = others
    cfg.user = user
    return None


def _cfg_from_request(req: StartRequest) -> SessionConfig:
    cfg = SessionConfig(
        thermal=req.thermal,
        radar=req.radar,
        rgb=req.rgb,
        depth=req.depth,
        radar_cli_port=req.radar_cli_port.strip() or "COM8",
        radar_data_port=req.radar_data_port.strip() or "COM9",
        radar_cfg=(req.radar_cfg.strip() or "human5m"),
        thermal_port=req.thermal_port.strip() or "COM6",
        realsense_serial=req.realsense_serial.strip(),
        rgb_fps=max(0.1, float(req.rgb_fps)),
        depth_fps=max(0.1, float(req.depth_fps)),
        radar_fps=max(0.1, float(req.radar_fps)),
        thermal_fps=max(0.1, float(req.thermal_fps)),
        data_root=DATA_ROOT,
    )
    err = _apply_session_labels(cfg, req)
    if err:
        raise ValueError(err)
    return cfg


def _make_orchestrator(cfg: SessionConfig) -> SessionOrchestrator:
    def on_status(modality: str, status: str, extra: dict) -> None:
        _set_modality_status(modality, status, extra)

    def on_log(msg: str) -> None:
        _append_log(msg)

    return SessionOrchestrator(
        config=cfg,
        on_status=on_status,
        on_log=on_log,
        on_preview=_on_preview,
    )


def _broadcast_live_state(orch: SessionOrchestrator) -> None:
    session = str(orch.session_dir) if orch.session_dir else None
    _status["running"] = orch.running
    _status["session"] = session
    _broadcast(
        {
            "type": "session",
            "session": session,
            "running": orch.running,
            "recording": orch.recording,
        }
    )


@app.post("/api/preview/start")
async def api_preview_start(req: StartRequest) -> dict[str, Any]:
    """Live display only — no disk until /api/record/start."""
    global _orch
    with _orch_lock:
        if _orch is not None and _orch.running:
            return {"ok": False, "error": "Already running — Stop first, or use Start recording"}
        if _get_replay().active:
            return {"ok": False, "error": "Stop replay before starting live preview"}
        cfg = _cfg_from_request(req)
        if not any((cfg.thermal, cfg.radar, cfg.rgb, cfg.depth)):
            return {"ok": False, "error": "Select at least one modality"}
        preview_hub.clear()
        _status["modalities"] = {}
        _status["logs"] = []
        orch = _make_orchestrator(cfg)
        try:
            orch.start(record=False)
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "error": str(exc)}
        _orch = orch
        _broadcast_live_state(orch)
        _append_log("Preview started (not recording)")
        return {"ok": True, "running": True, "recording": False, "session": None}


@app.post("/api/record/start")
async def api_record_start(req: StartRequest) -> dict[str, Any]:
    """
    Start saving to data/YYYYMMDD_HHMMSS/.
    If preview is already running, arms recording without restarting devices.
    """
    global _orch
    with _orch_lock:
        if _get_replay().active:
            return {"ok": False, "error": "Stop replay before recording"}
        if _orch is not None and _orch.running:
            if _orch.recording:
                return {
                    "ok": True,
                    "running": True,
                    "recording": True,
                    "session": str(_orch.session_dir),
                }
            label_err = _apply_session_labels(_orch.config, req)
            if label_err:
                return {"ok": False, "error": label_err}
            if not (_orch.config.activity or "").strip():
                return {"ok": False, "error": "Select an activity before recording"}
            try:
                session = _orch.start_recording()
            except Exception as exc:  # noqa: BLE001
                return {"ok": False, "error": str(exc)}
            _broadcast_live_state(_orch)
            return {
                "ok": True,
                "running": True,
                "recording": True,
                "session": str(session),
            }

        try:
            cfg = _cfg_from_request(req)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        if not (cfg.activity or "").strip():
            return {"ok": False, "error": "Select an activity before recording"}
        if not any((cfg.thermal, cfg.radar, cfg.rgb, cfg.depth)):
            return {"ok": False, "error": "Select at least one modality"}
        preview_hub.clear()
        _status["modalities"] = {}
        _status["logs"] = []
        orch = _make_orchestrator(cfg)
        try:
            session = orch.start(record=True)
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "error": str(exc)}
        _orch = orch
        _broadcast_live_state(orch)
        return {
            "ok": True,
            "running": True,
            "recording": True,
            "session": str(session) if session else None,
        }


@app.post("/api/start")
async def api_start(req: StartRequest) -> dict[str, Any]:
    """Alias: start recording immediately (legacy)."""
    return await api_record_start(req)


@app.post("/api/stop")
async def api_stop() -> dict[str, Any]:
    global _orch

    def _stop_worker() -> None:
        global _orch
        with _orch_lock:
            orch = _orch
        if orch is None:
            return
        orch.stop(join_timeout=30.0)
        with _orch_lock:
            _orch = None
        _status["running"] = False
        _broadcast(
            {
                "type": "session",
                "session": _status.get("session"),
                "running": False,
                "recording": False,
            }
        )
        _append_log("Stopped.")

    if not (_orch and _orch.running):
        _status["running"] = False
        return {"ok": True, "running": False, "recording": False}

    threading.Thread(target=_stop_worker, daemon=True).start()
    return {"ok": True, "stopping": True}


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket) -> None:
    await ws.accept()
    with _ws_clients_lock:
        _ws_clients.add(ws)
    try:
        await ws.send_text(
            json.dumps(
                {
                    "type": "hello",
                    "running": _status["running"],
                    "recording": bool(_orch.recording) if _orch is not None else False,
                    "session": _status["session"],
                    "modalities": _status["modalities"],
                    "replay": _get_replay().state(),
                }
            )
        )
        # push current preview snapshots
        for modality, payload in preview_hub.snapshot().items():
            await ws.send_text(
                json.dumps(
                    {
                        "type": "frame",
                        "modality": modality,
                        "seq": payload.get("seq"),
                        "jpeg_b64": payload.get("jpeg_b64"),
                        "meta": payload.get("meta") or {},
                    }
                )
            )
        while True:
            # Keep alive; client may send pings as text
            msg = await ws.receive_text()
            if msg == "ping":
                await ws.send_text(json.dumps({"type": "pong"}))
    except WebSocketDisconnect:
        pass
    finally:
        with _ws_clients_lock:
            _ws_clients.discard(ws)


def main() -> None:
    import uvicorn

    uvicorn.run(
        "web.app:app",
        host="127.0.0.1",
        port=8765,
        reload=False,
        log_level="info",
    )


if __name__ == "__main__":
    main()
