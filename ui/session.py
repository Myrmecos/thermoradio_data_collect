"""
Shared multi-modal session folders and threaded orchestrator.

Supports live preview without disk I/O, then arming recording mid-stream.
"""

from __future__ import annotations

import csv
import json
import threading
import time
import traceback
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Optional

THERMO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DATA_ROOT = THERMO_ROOT / "data"
RADAR_CFG_DIR = THERMO_ROOT / "radar" / "configs"

# Preset keys used by web / Tk UI (values are filenames under radar/configs/).
RADAR_CFG_PRESETS: dict[str, str] = {
    "baseline": "iwr1843_lvds.cfg",
    "human5m": "iwr1843_lvds_human5m.cfg",
}
DEFAULT_RADAR_CFG_PRESET = "human5m"

_REALSENSE_STREAM_FPS = (5, 6, 15, 30, 60)


def resolve_radar_cfg(spec: str | Path | None = None) -> Path:
    """Map UI preset name or path to an existing .cfg file."""
    if spec is None or str(spec).strip() == "":
        key = DEFAULT_RADAR_CFG_PRESET
    else:
        key = str(spec).strip()
    lower = key.lower().replace("\\", "/")
    if lower in RADAR_CFG_PRESETS:
        path = RADAR_CFG_DIR / RADAR_CFG_PRESETS[lower]
    elif lower.endswith(".cfg") and "/" not in lower and "\\" not in key:
        path = RADAR_CFG_DIR / key
    else:
        path = Path(key)
        if not path.is_file() and not path.is_absolute():
            cand = RADAR_CFG_DIR / path.name
            if cand.is_file():
                path = cand
    if not path.is_file():
        raise FileNotFoundError(f"Radar config not found: {spec!r} → {path}")
    return path.resolve()


def _pick_realsense_stream_fps(rgb_fps: float, depth_fps: float) -> int:
    need = max(float(rgb_fps or 0), float(depth_fps or 0), 1.0)
    for rate in _REALSENSE_STREAM_FPS:
        if rate + 1e-6 >= need:
            return int(rate)
    return int(_REALSENSE_STREAM_FPS[-1])


StatusCallback = Callable[[str, str, dict], None]
PreviewCallback = Callable[[str, Any], None]


def wall_iso_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def create_session_dir(
    selected: dict[str, bool],
    data_root: Path = DEFAULT_DATA_ROOT,
) -> Path:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    session = Path(data_root) / stamp
    session.mkdir(parents=True, exist_ok=True)
    for key, on in selected.items():
        if on:
            (session / key).mkdir(parents=True, exist_ok=True)
    return session


@dataclass
class RecordGate:
    """Shared preview/record control for worker threads."""

    flag: threading.Event = field(default_factory=threading.Event)
    session_dir: Optional[Path] = None
    t0_perf: float = 0.0
    t0_wall: str = ""

    def enabled(self) -> bool:
        return self.flag.is_set() and self.session_dir is not None

    def clear(self) -> None:
        self.flag.clear()
        self.session_dir = None
        self.t0_perf = 0.0
        self.t0_wall = ""


@dataclass
class SessionConfig:
    thermal: bool = True
    radar: bool = True
    rgb: bool = True
    depth: bool = True
    radar_cli_port: str = "COM8"
    radar_data_port: str = "COM9"
    # Preset key ("human5m" / "baseline") or path to a .cfg under radar/configs/.
    radar_cfg: str = DEFAULT_RADAR_CFG_PRESET
    thermal_port: str = "COM6"
    realsense_serial: str = ""
    rgb_fps: float = 5.0
    depth_fps: float = 5.0
    radar_fps: float = 5.0
    thermal_fps: float = 4.0
    # Written to session info.json when recording starts.
    activity: str = ""
    others: str = ""
    user: int = 0
    data_root: Path = DEFAULT_DATA_ROOT


@dataclass
class SessionOrchestrator:
    config: SessionConfig
    on_status: Optional[StatusCallback] = None
    on_log: Optional[Callable[[str], None]] = None
    on_preview: Optional[PreviewCallback] = None

    session_dir: Optional[Path] = None
    _stop: threading.Event = field(default_factory=threading.Event)
    _record: RecordGate = field(default_factory=RecordGate)
    _threads: list[threading.Thread] = field(default_factory=list)
    _running: bool = False
    _modality_status: dict[str, Any] = field(default_factory=dict)
    t0_perf: float = 0.0
    t0_wall: str = ""

    def _preview(self, modality: str, payload: Any) -> None:
        if self.on_preview is None:
            return
        try:
            self.on_preview(modality, payload)
        except Exception:
            pass

    def _emit(self, modality: str, status: str, **extra: Any) -> None:
        self._modality_status[modality] = {"status": status, **extra}
        if self.on_status:
            self.on_status(modality, status, extra)

    def _log(self, msg: str) -> None:
        if self.on_log:
            self.on_log(msg)

    @property
    def running(self) -> bool:
        return self._running

    @property
    def recording(self) -> bool:
        return self._record.enabled()

    def _selected(self) -> dict[str, bool]:
        return {
            "thermal": self.config.thermal,
            "radar": self.config.radar,
            "rgb": self.config.rgb,
            "depth": self.config.depth,
        }

    def start(self, record: bool = False) -> Optional[Path]:
        """
        Start live streaming for selected modalities.
        If record=False: preview only (no disk). If record=True: create session and save.
        """
        if self._running:
            raise RuntimeError("Session already running")
        selected = self._selected()
        if not any(selected.values()):
            raise RuntimeError("Select at least one modality")

        self._stop.clear()
        self._threads.clear()
        self._modality_status.clear()
        self._record.clear()
        self.session_dir = None
        self.t0_perf = time.perf_counter()
        self.t0_wall = wall_iso_now()
        self._running = True

        if record:
            self._arm_recording(selected)
        else:
            self._log("Preview started (not recording)")

        self._spawn_workers()
        return self.session_dir

    def start_recording(self) -> Path:
        """Arm disk recording; starts preview first if needed."""
        if not self._running:
            self.start(record=True)
            assert self.session_dir is not None
            return self.session_dir
        if self._record.enabled():
            assert self.session_dir is not None
            return self.session_dir
        self._arm_recording(self._selected())
        assert self.session_dir is not None
        return self.session_dir

    def _arm_recording(self, selected: dict[str, bool]) -> None:
        self.session_dir = create_session_dir(selected, self.config.data_root)
        t0 = time.perf_counter()
        t0_wall = wall_iso_now()
        self._record.session_dir = self.session_dir
        self._record.t0_perf = t0
        self._record.t0_wall = t0_wall
        # Keep orchestrator t0 aligned with recording for session.json
        self.t0_perf = t0
        self.t0_wall = t0_wall
        meta = {
            "session_dir": str(self.session_dir),
            "selected": selected,
            "t0_wall": t0_wall,
            "t0_perf": t0,
            "radar_cli_port": self.config.radar_cli_port,
            "radar_data_port": self.config.radar_data_port,
            "radar_cfg": self.config.radar_cfg,
            "radar_cfg_path": str(resolve_radar_cfg(self.config.radar_cfg)),
            "thermal_port": self.config.thermal_port,
            "realsense_serial": self.config.realsense_serial,
            "rates_hz": {
                "rgb": self.config.rgb_fps,
                "depth": self.config.depth_fps,
                "radar": self.config.radar_fps,
                "thermal": self.config.thermal_fps,
            },
            "activity": self.config.activity,
            "others": self.config.others,
            "user": int(self.config.user),
            "recording": True,
            "modalities": {},
        }
        (self.session_dir / "session.json").write_text(
            json.dumps(meta, indent=2), encoding="utf-8"
        )
        info = {
            "activity": str(self.config.activity or ""),
            "others": str(self.config.others or ""),
            "user": int(self.config.user),
        }
        (self.session_dir / "info.json").write_text(
            json.dumps(info, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )
        self._record.flag.set()
        self._log(
            f"Recording armed → {self.session_dir} "
            f"(user={info['user']}, activity={info['activity']!r})"
        )
        for m, on in selected.items():
            if on and self._modality_status.get(m, {}).get("status") not in (
                "error",
                "not_ready",
            ):
                frames = self._modality_status.get(m, {}).get("frames", 0)
                self._emit(m, "recording", frames=frames)

    def _spawn_workers(self) -> None:
        if self.config.rgb or self.config.depth:
            t = threading.Thread(
                target=self._run_realsense, name="realsense-worker", daemon=True
            )
            self._threads.append(t)
            t.start()
        if self.config.radar:
            t = threading.Thread(
                target=self._run_radar, name="radar-worker", daemon=True
            )
            self._threads.append(t)
            t.start()
        if self.config.thermal:
            t = threading.Thread(
                target=self._run_thermal, name="thermal-worker", daemon=True
            )
            self._threads.append(t)
            t.start()

    def stop(self, join_timeout: float = 30.0) -> None:
        if not self._running:
            return
        self._log("Stop requested...")
        self._stop.set()
        for t in self._threads:
            t.join(timeout=join_timeout)
        was_recording = self._record.enabled()
        self._running = False
        if was_recording:
            self._finalize_session_json(stopped=True)
        self._record.clear()
        self._log("Stopped.")

    def _finalize_session_json(self, stopped: bool) -> None:
        if self.session_dir is None:
            return
        path = self.session_dir / "session.json"
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except Exception:
            data = {}
        data["t_stop_wall"] = wall_iso_now()
        data["t_stop_perf"] = time.perf_counter()
        data["stopped"] = stopped
        data["modalities"] = self._modality_status
        path.write_text(json.dumps(data, indent=2), encoding="utf-8")

    def _live_label(self) -> str:
        return "recording" if self._record.enabled() else "live"

    def _run_realsense(self) -> None:
        mods = []
        if self.config.rgb:
            mods.append("rgb")
        if self.config.depth:
            mods.append("depth")
        for m in mods:
            self._emit(m, "starting")
        try:
            from realsense.collect import RealSenseCollector

            cam_fps = _pick_realsense_stream_fps(
                self.config.rgb_fps if self.config.rgb else 0.0,
                self.config.depth_fps if self.config.depth else 0.0,
            )
            collector = RealSenseCollector(
                serial=self.config.realsense_serial or None,
                fps=cam_fps,
                verbose=False,
            )
            collector.connect()
            for m in mods:
                self._emit(m, self._live_label(), frames=0)
            self._log(f"RealSense camera {cam_fps} Hz (preview/record gated)")

            def _rs_frame(counts: dict) -> None:
                label = self._live_label()
                if self.config.rgb:
                    self._emit("rgb", label, frames=counts.get("rgb", 0))
                if self.config.depth:
                    self._emit("depth", label, frames=counts.get("depth", 0))

            counts = collector.stream_to_session(
                save_rgb=self.config.rgb,
                save_depth=self.config.depth,
                stop_event=self._stop,
                record_gate=self._record,
                rgb_fps=self.config.rgb_fps,
                depth_fps=self.config.depth_fps,
                on_frame=_rs_frame,
                on_preview=self._preview if self.on_preview else None,
            )
            for m in mods:
                self._emit(m, "stopped", frames=counts.get(m, 0))
            collector.close()
        except Exception as exc:
            self._log(f"RealSense error: {exc}")
            self._log(traceback.format_exc())
            for m in mods:
                self._emit(m, "error", error=str(exc))

    def _run_radar(self) -> None:
        self._emit("radar", "starting")
        collector = None
        try:
            from radar.collect import RadarIQCollector

            radar_cfg = resolve_radar_cfg(self.config.radar_cfg)
            collector = RadarIQCollector(
                cli_port=self.config.radar_cli_port,
                data_port=self.config.radar_data_port,
                radar_cfg=radar_cfg,
                verbose=False,
            )
            collector.connect()
            period_ms = 1000.0 / max(0.1, float(self.config.radar_fps))
            collector.configure(num_frames=0, frame_period_ms=period_ms)
            self._log(f"Radar cfg {radar_cfg.name}, frame period {period_ms:.1f} ms")
            self._emit("radar", self._live_label(), frames=0)
            n = collector.stream_to_session(
                stop_event=self._stop,
                record_gate=self._record,
                on_frame=lambda i: self._emit(
                    "radar", self._live_label(), frames=i + 1
                ),
                on_preview=self._preview if self.on_preview else None,
            )
            self._emit("radar", "stopped", frames=n)
        except Exception as exc:
            self._log(f"Radar error: {exc}")
            self._log(traceback.format_exc())
            self._emit("radar", "error", error=str(exc))
        finally:
            if collector is not None:
                try:
                    collector.close()
                except Exception as exc:
                    self._log(f"Radar close error: {exc}")

    def _run_thermal(self) -> None:
        self._emit("thermal", "starting")
        try:
            from thermal.collect import ThermalCollector

            collector = ThermalCollector(
                port=self.config.thermal_port,
                verbose=False,
            )

            def _thermal_status(status: str, reason: str) -> None:
                self._emit("thermal", status, error=reason, frames=0)
                if status == "not_ready":
                    self._log(f"Thermal not ready: {reason}")

            def _thermal_frame(i: int, hz: float = 0.0) -> None:
                extra = {"frames": i + 1}
                if hz and hz > 0:
                    extra["hz"] = round(float(hz), 2)
                self._emit("thermal", self._live_label(), **extra)

            result = collector.stream_to_session(
                stop_event=self._stop,
                record_gate=self._record,
                target_fps=self.config.thermal_fps,
                on_frame=_thermal_frame,
                on_status=_thermal_status,
                on_preview=self._preview if self.on_preview else None,
            )
            if result.get("ready"):
                self._emit("thermal", "stopped", frames=result.get("frames", 0))
            elif self._modality_status.get("thermal", {}).get("status") != "not_ready":
                self._emit(
                    "thermal",
                    "not_ready",
                    error=result.get("reason", "Thermal device not ready"),
                    frames=0,
                )
                self._log(f"Thermal not ready: {result.get('reason')}")
        except Exception as exc:
            self._log(f"Thermal error: {exc}")
            self._log(traceback.format_exc())
            self._emit("thermal", "error", error=str(exc))
