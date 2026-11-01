"""
ThermoRadio RealSense — capture depth + RGB from Intel RealSense (e.g. D455).

Example:
  python realsense/collect.py --frames 30
  python realsense/collect.py --list-devices
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import traceback
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional

import numpy as np

THERMO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT_DIR = THERMO_ROOT / "data" / "realsense"


@dataclass
class CaptureMetadata:
    timestamp_utc: str
    device_name: str
    serial_number: str
    num_frames: int
    color_size: list
    depth_size: list
    depth_scale_m: float
    fps: float
    session_dir: str
    notes: str = (
        "color: BxHxWx3 uint8 BGR PNG frames; "
        "depth: HxW uint16 PNG (raw depth units); "
        "depth_m = depth_raw * depth_scale_m"
    )


def list_devices() -> list[dict[str, str]]:
    import pyrealsense2 as rs

    ctx = rs.context()
    out = []
    for d in ctx.query_devices():
        out.append(
            {
                "name": d.get_info(rs.camera_info.name),
                "serial": d.get_info(rs.camera_info.serial_number),
                "firmware": d.get_info(rs.camera_info.firmware_version),
                "usb": d.get_info(rs.camera_info.usb_type_descriptor)
                if d.supports(rs.camera_info.usb_type_descriptor)
                else "n/a",
            }
        )
    return out


def print_devices() -> None:
    devices = list_devices()
    if not devices:
        print("No RealSense devices found.")
        print("Tips: use a USB3 data cable, plug into a USB3 port (often blue),")
        print("      power-cycle the camera, close RealSense Viewer if open.")
        return
    print(f"Found {len(devices)} RealSense device(s):")
    for i, d in enumerate(devices):
        print(
            f"  [{i}] {d['name']}  SN={d['serial']}  "
            f"FW={d['firmware']}  USB={d['usb']}"
        )


class RealSenseCollector:
    """UI-ready depth+RGB capture API."""

    def __init__(
        self,
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        serial: Optional[str] = None,
        verbose: bool = True,
    ) -> None:
        self.width = width
        self.height = height
        self.fps = fps
        self.serial = serial
        self.verbose = verbose
        self.pipeline = None
        self.align = None
        self.depth_scale = 0.001
        self.device_name = ""
        self.serial_number = ""
        self._frames_color: list[np.ndarray] = []
        self._frames_depth: list[np.ndarray] = []

    def connect(self) -> None:
        import pyrealsense2 as rs

        devices = list_devices()
        if not devices:
            raise RuntimeError(
                "No RealSense device detected. Check USB3 cable/port and drivers."
            )
        if self.serial:
            match = [d for d in devices if d["serial"] == self.serial]
            if not match:
                raise RuntimeError(f"Serial {self.serial} not found among {devices}")
            info = match[0]
        else:
            info = devices[0]
        self.device_name = info["name"]
        self.serial_number = info["serial"]
        if self.verbose:
            print(
                f"Using {self.device_name} SN={self.serial_number} USB={info['usb']}"
            )

        pipeline = rs.pipeline()
        config = rs.config()
        if self.serial:
            config.enable_device(self.serial)
        config.enable_stream(
            rs.stream.depth, self.width, self.height, rs.format.z16, self.fps
        )
        config.enable_stream(
            rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps
        )
        profile = pipeline.start(config)
        depth_sensor = profile.get_device().first_depth_sensor()
        self.depth_scale = float(depth_sensor.get_depth_scale())
        self.align = rs.align(rs.stream.color)
        self.pipeline = pipeline
        # Warm-up
        for _ in range(10):
            pipeline.wait_for_frames()
        if self.verbose:
            print(f"Streaming {self.width}x{self.height}@{self.fps}, depth_scale={self.depth_scale}")

    def capture(self, num_frames: int) -> tuple[list[np.ndarray], list[np.ndarray]]:
        if self.pipeline is None:
            raise RuntimeError("Call connect() first")
        self._frames_color = []
        self._frames_depth = []
        for i in range(num_frames):
            frames = self.pipeline.wait_for_frames()
            frames = self.align.process(frames)
            depth = frames.get_depth_frame()
            color = frames.get_color_frame()
            if not depth or not color:
                continue
            depth_image = np.asanyarray(depth.get_data()).copy()
            color_image = np.asanyarray(color.get_data()).copy()
            self._frames_color.append(color_image)
            self._frames_depth.append(depth_image)
            if self.verbose and (i + 1) % max(1, num_frames // 5) == 0:
                print(f"  captured {i + 1}/{num_frames}")
        if not self._frames_color:
            raise RuntimeError("No frames captured")
        return self._frames_color, self._frames_depth

    def save(self, out_dir: Path | str = DEFAULT_OUT_DIR) -> CaptureMetadata:
        import cv2

        if not self._frames_color or not self._frames_depth:
            raise RuntimeError("No frames in memory; call capture() first")
        out_dir = Path(out_dir)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        session = out_dir / f"capture_{stamp}"
        color_dir = session / "color"
        depth_dir = session / "depth"
        color_dir.mkdir(parents=True, exist_ok=True)
        depth_dir.mkdir(parents=True, exist_ok=True)

        for i, (c, d) in enumerate(zip(self._frames_color, self._frames_depth)):
            cv2.imwrite(str(color_dir / f"{i:05d}.png"), c)
            cv2.imwrite(str(depth_dir / f"{i:05d}.png"), d)

        # Also save stacked numpy for quick loading
        np.save(session / "color.npy", np.stack(self._frames_color, axis=0))
        np.save(session / "depth.npy", np.stack(self._frames_depth, axis=0))

        # Preview: color + colorized depth side by side (first frame)
        preview = self._make_preview(self._frames_color[0], self._frames_depth[0])
        cv2.imwrite(str(session / "preview.png"), preview)

        meta = CaptureMetadata(
            timestamp_utc=stamp,
            device_name=self.device_name,
            serial_number=self.serial_number,
            num_frames=len(self._frames_color),
            color_size=list(self._frames_color[0].shape),
            depth_size=list(self._frames_depth[0].shape),
            depth_scale_m=self.depth_scale,
            fps=float(self.fps),
            session_dir=str(session),
        )
        (session / "metadata.json").write_text(
            json.dumps(asdict(meta), indent=2), encoding="utf-8"
        )
        if self.verbose:
            print("Saved:", session)
            print("Frames:", meta.num_frames, "preview:", session / "preview.png")
        return meta

    @staticmethod
    def _make_preview(color_bgr: np.ndarray, depth_u16: np.ndarray) -> np.ndarray:
        import cv2

        # Map depth to 8-bit for visualization (clip far values)
        depth_vis = depth_u16.astype(np.float32)
        depth_vis[depth_vis == 0] = np.nan
        valid = depth_vis[np.isfinite(depth_vis)]
        if valid.size:
            lo, hi = np.percentile(valid, [5, 95])
            depth_norm = np.clip((depth_vis - lo) / max(hi - lo, 1e-6), 0, 1)
            depth_norm = np.nan_to_num(depth_norm, nan=0.0)
        else:
            depth_norm = np.zeros_like(depth_vis, dtype=np.float32)
        depth_u8 = (depth_norm * 255).astype(np.uint8)
        depth_color = cv2.applyColorMap(depth_u8, cv2.COLORMAP_JET)
        if color_bgr.shape[:2] != depth_color.shape[:2]:
            depth_color = cv2.resize(depth_color, (color_bgr.shape[1], color_bgr.shape[0]))
        return np.hstack([color_bgr, depth_color])

    def stream_to_session(
        self,
        save_rgb: bool,
        save_depth: bool,
        stop_event: Any,
        record_gate: Any,
        on_frame: Optional[Any] = None,
        on_preview: Optional[Any] = None,
        rgb_fps: float = 5.0,
        depth_fps: float = 5.0,
    ) -> dict[str, int]:
        """
        Continuously capture until stop_event is set.
        Previews whenever rate allows; disk writes only while record_gate.enabled().
        on_frame receives {"rgb": n, "depth": n} (saved counts when recording).
        """
        import csv
        from datetime import datetime, timezone

        import cv2

        if self.pipeline is None:
            raise RuntimeError("Call connect() first")
        if not save_rgb and not save_depth:
            return {"rgb": 0, "depth": 0}

        rgb_interval = 1.0 / max(0.1, float(rgb_fps)) if save_rgb else None
        depth_interval = 1.0 / max(0.1, float(depth_fps)) if save_depth else None

        writers: dict = {}
        files: dict = {}
        rgb_dir = depth_dir = None
        meta_written = False
        idx_rgb = 0
        idx_depth = 0
        preview_rgb = 0
        preview_depth = 0
        last_rgb = -1e9
        last_depth = -1e9

        def _ensure_writers() -> bool:
            nonlocal meta_written, rgb_dir, depth_dir
            if not record_gate.enabled():
                return False
            session = Path(record_gate.session_dir)
            if save_rgb and "rgb" not in writers:
                rgb_dir = session / "rgb"
                rgb_dir.mkdir(parents=True, exist_ok=True)
                f = (rgb_dir / "timestamps.csv").open("w", newline="", encoding="utf-8")
                w = csv.writer(f)
                w.writerow(["index", "wall_time_iso", "perf_counter_s", "session_rel_s"])
                writers["rgb"] = w
                files["rgb"] = f
            if save_depth and "depth" not in writers:
                depth_dir = session / "depth"
                depth_dir.mkdir(parents=True, exist_ok=True)
                f = (depth_dir / "timestamps.csv").open("w", newline="", encoding="utf-8")
                w = csv.writer(f)
                w.writerow(["index", "wall_time_iso", "perf_counter_s", "session_rel_s"])
                writers["depth"] = w
                files["depth"] = f
            if not meta_written:
                meta = {
                    "device_name": self.device_name,
                    "serial_number": self.serial_number,
                    "depth_scale_m": self.depth_scale,
                    "width": self.width,
                    "height": self.height,
                    "stream_fps": self.fps,
                    "rgb_fps": float(rgb_fps) if save_rgb else None,
                    "depth_fps": float(depth_fps) if save_depth else None,
                    "save_rgb": save_rgb,
                    "save_depth": save_depth,
                }
                (session / "realsense_meta.json").write_text(
                    json.dumps(meta, indent=2), encoding="utf-8"
                )
                meta_written = True
            return True

        try:
            while not stop_event.is_set():
                try:
                    frames = self.pipeline.wait_for_frames(timeout_ms=1000)
                except RuntimeError:
                    continue
                frames = self.align.process(frames)
                depth = frames.get_depth_frame()
                color = frames.get_color_frame()
                if not depth or not color:
                    continue
                now_perf = time.perf_counter()

                take_rgb = (
                    save_rgb
                    and rgb_interval is not None
                    and (now_perf - last_rgb) >= rgb_interval
                )
                take_depth = (
                    save_depth
                    and depth_interval is not None
                    and (now_perf - last_depth) >= depth_interval
                )
                if not take_rgb and not take_depth:
                    continue

                color_image = np.asanyarray(color.get_data()) if take_rgb else None
                depth_image = np.asanyarray(depth.get_data()) if take_depth else None
                recording = _ensure_writers()
                t0 = float(getattr(record_gate, "t0_perf", now_perf) or now_perf)
                wall = datetime.now(timezone.utc).isoformat()
                rel = now_perf - t0

                if take_rgb and color_image is not None:
                    last_rgb = now_perf
                    if on_preview is not None:
                        try:
                            on_preview("rgb", color_image)
                        except Exception:
                            pass
                    preview_rgb += 1
                    if recording and rgb_dir is not None:
                        cv2.imwrite(str(rgb_dir / f"{idx_rgb:06d}.png"), color_image)
                        writers["rgb"].writerow(
                            [idx_rgb, wall, f"{now_perf:.9f}", f"{rel:.9f}"]
                        )
                        files["rgb"].flush()
                        idx_rgb += 1
                if take_depth and depth_image is not None:
                    last_depth = now_perf
                    if on_preview is not None:
                        try:
                            on_preview("depth", depth_image)
                        except Exception:
                            pass
                    preview_depth += 1
                    if recording and depth_dir is not None:
                        cv2.imwrite(str(depth_dir / f"{idx_depth:06d}.png"), depth_image)
                        writers["depth"].writerow(
                            [idx_depth, wall, f"{now_perf:.9f}", f"{rel:.9f}"]
                        )
                        files["depth"].flush()
                        idx_depth += 1
                if on_frame is not None:
                    on_frame(
                        {
                            "rgb": idx_rgb if recording else preview_rgb,
                            "depth": idx_depth if recording else preview_depth,
                        }
                    )
        finally:
            for f in files.values():
                f.close()

        return {
            "rgb": idx_rgb if save_rgb else 0,
            "depth": idx_depth if save_depth else 0,
        }

    def close(self) -> None:
        if self.pipeline is not None:
            try:
                self.pipeline.stop()
            except Exception:
                pass
            self.pipeline = None


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Capture RealSense depth + RGB.")
    p.add_argument("--list-devices", action="store_true")
    p.add_argument("--frames", type=int, default=30, help="Number of frames to capture")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--serial", default="", help="Optional device serial number")
    p.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    p.add_argument("--quiet", action="store_true")
    return p


def main(argv: Optional[list[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if args.list_devices:
        try:
            print_devices()
            return 0
        except Exception:
            traceback.print_exc()
            return 1

    collector = RealSenseCollector(
        width=args.width,
        height=args.height,
        fps=args.fps,
        serial=args.serial or None,
        verbose=not args.quiet,
    )
    try:
        collector.connect()
        collector.capture(args.frames)
        collector.save(args.out_dir)
        return 0
    except Exception:
        traceback.print_exc()
        return 1
    finally:
        collector.close()


if __name__ == "__main__":
    raise SystemExit(main())
