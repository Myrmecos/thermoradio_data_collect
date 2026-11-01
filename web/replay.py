"""
Offline replay of multi-modal sessions under data/YYYYMMDD_HHMMSS/.
"""

from __future__ import annotations

import csv
import json
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Optional

import cv2
import numpy as np

from ui.preview import (
    PreviewHub,
    depth_u16_to_bgr,
    iq_frame_to_bgr,
    thermal_grid_to_bgr,
    thermal_message_bgr,
)

PublishFn = Callable[[str, np.ndarray, dict], None]
StatusFn = Callable[[dict[str, Any]], None]
LogFn = Callable[[str], None]

MODALITIES = ("rgb", "depth", "radar", "thermal")


@dataclass
class FrameRef:
    modality: str
    index: int
    session_rel_s: float
    path: Path


@dataclass
class SessionIndex:
    session_id: str
    session_dir: Path
    selected: dict[str, bool]
    frames: dict[str, list[FrameRef]] = field(default_factory=dict)
    duration_s: float = 0.0
    meta: dict[str, Any] = field(default_factory=dict)

    @property
    def counts(self) -> dict[str, int]:
        return {m: len(v) for m, v in self.frames.items()}


def _read_timestamps(path: Path) -> list[tuple[int, float]]:
    if not path.is_file():
        return []
    rows: list[tuple[int, float]] = []
    with path.open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                idx = int(row["index"])
                rel = float(row["session_rel_s"])
            except (KeyError, ValueError, TypeError):
                continue
            rows.append((idx, rel))
    return rows


def _frame_path(session_dir: Path, modality: str, index: int) -> Optional[Path]:
    if modality == "rgb":
        p = session_dir / "rgb" / f"{index:06d}.png"
    elif modality == "depth":
        p = session_dir / "depth" / f"{index:06d}.png"
    elif modality == "radar":
        p = session_dir / "radar" / f"iq_{index:06d}.npy"
    elif modality == "thermal":
        p = session_dir / "thermal" / f"frame_{index:06d}.npy"
    else:
        return None
    return p if p.is_file() else None


def list_sessions(data_root: Path) -> list[dict[str, Any]]:
    data_root = Path(data_root)
    if not data_root.is_dir():
        return []
    out: list[dict[str, Any]] = []
    for d in sorted(data_root.iterdir(), reverse=True):
        if not d.is_dir():
            continue
        if not (d / "session.json").is_file():
            # still allow folders that look like stamped sessions
            if not (
                (d / "rgb").is_dir()
                or (d / "radar").is_dir()
                or (d / "depth").is_dir()
                or (d / "thermal").is_dir()
            ):
                continue
        try:
            idx = load_session_index(d)
        except Exception:
            continue
        if idx.duration_s <= 0 and sum(idx.counts.values()) == 0:
            continue
        out.append(
            {
                "id": idx.session_id,
                "path": str(idx.session_dir),
                "duration_s": round(idx.duration_s, 3),
                "counts": idx.counts,
                "selected": idx.selected,
                "modalities": [m for m in MODALITIES if idx.counts.get(m, 0) > 0],
            }
        )
    return out


def load_session_index(session_dir: Path | str) -> SessionIndex:
    session_dir = Path(session_dir)
    session_id = session_dir.name
    meta: dict[str, Any] = {}
    meta_path = session_dir / "session.json"
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except Exception:
            meta = {}
    selected = dict(meta.get("selected") or {})
    frames: dict[str, list[FrameRef]] = {}
    duration = 0.0
    for mod in MODALITIES:
        ts = _read_timestamps(session_dir / mod / "timestamps.csv")
        refs: list[FrameRef] = []
        for index, rel in ts:
            path = _frame_path(session_dir, mod, index)
            if path is None:
                continue
            refs.append(FrameRef(mod, index, rel, path))
            duration = max(duration, rel)
            selected.setdefault(mod, True)
        if refs:
            frames[mod] = refs
            selected[mod] = True
        else:
            selected.setdefault(mod, False)
    return SessionIndex(
        session_id=session_id,
        session_dir=session_dir,
        selected=selected,
        frames=frames,
        duration_s=duration,
        meta=meta,
    )


def load_frame_bgr(ref: FrameRef) -> Optional[np.ndarray]:
    try:
        if ref.modality == "rgb":
            img = cv2.imread(str(ref.path), cv2.IMREAD_COLOR)
            return img
        if ref.modality == "depth":
            raw = cv2.imread(str(ref.path), cv2.IMREAD_UNCHANGED)
            if raw is None:
                return None
            if raw.ndim == 3:
                raw = raw[:, :, 0]
            return depth_u16_to_bgr(raw)
        if ref.modality == "radar":
            iq = np.load(ref.path)
            adc = None
            meta_path = ref.path.parent / "radar_meta.json"
            if meta_path.is_file():
                try:
                    adc = json.loads(meta_path.read_text(encoding="utf-8")).get(
                        "adc_params"
                    )
                except Exception:
                    adc = None
            return iq_frame_to_bgr(iq, adc=adc)
        if ref.modality == "thermal":
            grid = np.load(ref.path)
            return thermal_grid_to_bgr(grid)
    except Exception:
        return None
    return None


class ReplayController:
    """Threaded chronological replay into PreviewHub."""

    def __init__(
        self,
        data_root: Path,
        preview_hub: PreviewHub,
        on_status: Optional[StatusFn] = None,
        on_log: Optional[LogFn] = None,
    ) -> None:
        self.data_root = Path(data_root)
        self.preview_hub = preview_hub
        self.on_status = on_status
        self.on_log = on_log

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._pause = threading.Event()
        self._pause.set()  # not paused
        self._thread: Optional[threading.Thread] = None

        self._index: Optional[SessionIndex] = None
        self._events: list[FrameRef] = []
        self._cursor = 0
        self._speed = 1.0
        self._playing = False
        self._t_rel = 0.0
        self._latest: dict[str, int] = {}
        self._last_status_emit = 0.0

    def _emit_status(self, force: bool = False) -> None:
        if not self.on_status:
            return
        now = time.perf_counter()
        if not force and (now - self._last_status_emit) < 0.1:
            return
        self._last_status_emit = now
        self.on_status(self.state())

    def _log(self, msg: str) -> None:
        if self.on_log:
            self.on_log(msg)

    def state(self) -> dict[str, Any]:
        with self._lock:
            return {
                "playing": self._playing and not self._stop.is_set(),
                "paused": self._playing and not self._pause.is_set(),
                "session": self._index.session_id if self._index else None,
                "t_rel": round(self._t_rel, 3),
                "duration_s": round(self._index.duration_s, 3) if self._index else 0.0,
                "speed": self._speed,
                "cursor": self._cursor,
                "events": len(self._events),
                "counts": self._index.counts if self._index else {},
                "latest": dict(self._latest),
            }

    @property
    def active(self) -> bool:
        return self._playing and self._thread is not None and self._thread.is_alive()

    def start(self, session_id: str, speed: float = 1.0) -> dict[str, Any]:
        self.stop(join=True)
        session_dir = self.data_root / session_id
        if not session_dir.is_dir():
            raise FileNotFoundError(f"Session not found: {session_id}")
        index = load_session_index(session_dir)
        events: list[FrameRef] = []
        for refs in index.frames.values():
            events.extend(refs)
        events.sort(key=lambda r: (r.session_rel_s, r.modality, r.index))
        if not events:
            raise RuntimeError("Session has no replayable frames")

        with self._lock:
            self._index = index
            self._events = events
            self._cursor = 0
            self._speed = max(0.1, float(speed))
            self._t_rel = 0.0
            self._latest = {}
            self._playing = True
        self._stop.clear()
        self._pause.set()
        self.preview_hub.clear()
        self._log(f"Replay start: {session_id} ({len(events)} events, {index.duration_s:.1f}s)")
        # show first frame of each modality immediately
        self._show_at_time(0.0)
        self._thread = threading.Thread(target=self._run, name="replay-worker", daemon=True)
        self._thread.start()
        self._emit_status(force=True)
        return self.state()

    def pause(self) -> dict[str, Any]:
        self._pause.clear()
        self._emit_status(force=True)
        return self.state()

    def resume(self) -> dict[str, Any]:
        if self._playing:
            self._pause.set()
        self._emit_status(force=True)
        return self.state()

    def stop(self, join: bool = True) -> dict[str, Any]:
        self._stop.set()
        self._pause.set()
        if join and self._thread is not None:
            self._thread.join(timeout=5.0)
        with self._lock:
            self._playing = False
            self._thread = None
        self._emit_status(force=True)
        return self.state()

    def seek(self, t_rel: float) -> dict[str, Any]:
        t_rel = max(0.0, float(t_rel))
        with self._lock:
            if not self._events:
                return self.state()
            # place cursor at first event with time >= t_rel
            i = 0
            while i < len(self._events) and self._events[i].session_rel_s < t_rel - 1e-9:
                i += 1
            self._cursor = i
            self._t_rel = t_rel
        self._show_at_time(t_rel)
        self._emit_status(force=True)
        return self.state()

    def set_speed(self, speed: float) -> dict[str, Any]:
        with self._lock:
            self._speed = max(0.1, float(speed))
        self._emit_status(force=True)
        return self.state()

    def _publish(self, modality: str, bgr: np.ndarray, meta: dict) -> None:
        self.preview_hub.publish_bgr(modality, bgr, meta=meta)

    def _show_at_time(self, t_rel: float) -> None:
        with self._lock:
            index = self._index
            frames = dict(self._frames_snapshot()) if index else {}
        if not index:
            return
        for mod, refs in frames.items():
            # nearest frame with session_rel_s <= t_rel
            chosen: Optional[FrameRef] = None
            for ref in refs:
                if ref.session_rel_s <= t_rel + 1e-9:
                    chosen = ref
                else:
                    break
            if chosen is None and refs:
                chosen = refs[0]
            if chosen is None:
                continue
            bgr = load_frame_bgr(chosen)
            if bgr is None:
                continue
            with self._lock:
                self._latest[mod] = chosen.index
            self._publish(
                mod,
                bgr,
                {"replay": True, "index": chosen.index, "session_rel_s": chosen.session_rel_s},
            )
        # empty modalities message for thermal if folder exists but no frames
        if index and "thermal" not in index.frames:
            thermal_dir = index.session_dir / "thermal"
            if thermal_dir.is_dir():
                reason = "No thermal frames in this session"
                status_path = thermal_dir / "status.json"
                if status_path.is_file():
                    try:
                        reason = json.loads(status_path.read_text(encoding="utf-8")).get(
                            "reason", reason
                        )
                    except Exception:
                        pass
                self._publish(
                    "thermal",
                    thermal_message_bgr("Thermal", str(reason)),
                    {"replay": True},
                )

    def _frames_snapshot(self) -> dict[str, list[FrameRef]]:
        assert self._index is not None
        return self._index.frames

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                self._pause.wait(timeout=0.2)
                if self._stop.is_set():
                    break
                with self._lock:
                    if self._cursor >= len(self._events):
                        done = True
                        events = self._events
                        speed = self._speed
                        cursor = self._cursor
                    else:
                        done = False
                        events = self._events
                        speed = self._speed
                        cursor = self._cursor
                        ref = events[cursor]
                        prev_t = events[cursor - 1].session_rel_s if cursor > 0 else 0.0
                if done:
                    with self._lock:
                        self._t_rel = self._index.duration_s if self._index else self._t_rel
                        self._playing = False
                    self._log("Replay finished.")
                    self._emit_status(force=True)
                    break

                delay = max(0.0, (ref.session_rel_s - prev_t) / max(0.1, speed))
                # sleep in small slices so pause/stop stay responsive
                end = time.perf_counter() + delay
                while time.perf_counter() < end:
                    if self._stop.is_set():
                        break
                    if not self._pause.is_set():
                        time.sleep(0.05)
                        end = time.perf_counter() + max(0.0, end - time.perf_counter())
                        continue
                    time.sleep(min(0.05, end - time.perf_counter()))
                if self._stop.is_set():
                    break

                bgr = load_frame_bgr(ref)
                if bgr is not None:
                    with self._lock:
                        self._latest[ref.modality] = ref.index
                        self._t_rel = ref.session_rel_s
                        self._cursor = cursor + 1
                    self._publish(
                        ref.modality,
                        bgr,
                        {
                            "replay": True,
                            "index": ref.index,
                            "session_rel_s": ref.session_rel_s,
                        },
                    )
                    self._emit_status()
                else:
                    with self._lock:
                        self._cursor = cursor + 1
                        self._t_rel = ref.session_rel_s
        finally:
            with self._lock:
                self._playing = False
            self._emit_status()
