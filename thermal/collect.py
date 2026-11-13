"""
Thermal + onboard ToF collector for TaTo_Onboard_L7 firmware (ESP32-S3).

Firmware serial protocol (USB UART, 921600 baud), one JSON object per line:
  {"temperature": [768 floats], "distance": [...], "reflectance": [...], "target_status": [...]}

MLX90640 → temperature reshaped to (24, 32). VL53L7CX extras saved alongside.
Arrays in firmware often have a trailing comma; the parser strips those.
"""

from __future__ import annotations

import csv
import json
import re
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional

import numpy as np

DEFAULT_PORT = "COM6"
DEFAULT_BAUD = 921600
MLX40_SHAPE = (24, 32)  # rows, cols
MLX40_N = 24 * 32  # 768


def _fix_trailing_commas(text: str) -> str:
    """Firmware builds arrays as [a,b,c,] which is not valid JSON."""
    return re.sub(r",\s*([}\]])", r"\1", text)


def parse_tato_line(line: str) -> Optional[dict[str, Any]]:
    line = line.strip()
    if not line.startswith("{"):
        return None
    try:
        return json.loads(_fix_trailing_commas(line))
    except json.JSONDecodeError:
        return None


def temperature_to_grid(values: list[float] | np.ndarray) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float32).ravel()
    if arr.size >= MLX40_N:
        return arr[:MLX40_N].reshape(MLX40_SHAPE)
    if arr.size == 192:  # MLX90641 12x16
        return arr.reshape(12, 16)
    raise ValueError(f"Unexpected temperature length {arr.size}")


def _is_missing_temp(values: np.ndarray, abs_eps: float = 0.05) -> np.ndarray:
    """MLX chess-mode unused subpage pixels are typically exactly 0."""
    return np.abs(values) < abs_eps


def fill_thermal_holes(grid: np.ndarray) -> np.ndarray:
    """
    Fill MLX90640 chess-pattern holes from surrounding measured pixels.

    Chess holes have the opposite parity of (row+col), so the four orthogonal
    neighbors are the measured ones — not the diagonals. Uses neighbor averaging
    (1–2 passes cover the chess case), then OpenCV inpaint for any leftovers.
    """
    g = np.asarray(grid, dtype=np.float32)
    if g.ndim != 2:
        raise ValueError(f"Expected 2D grid, got shape {g.shape}")
    missing = _is_missing_temp(g)
    if not missing.any() or bool(missing.all()):
        return g.copy()

    out = g.copy()
    # Orthogonal neighbor mean — correct stencil for chess-pattern holes.
    for _ in range(4):
        miss = _is_missing_temp(out)
        if not miss.any():
            break
        valid = (~miss).astype(np.float32)
        vals = out * valid
        up = np.zeros_like(out)
        down = np.zeros_like(out)
        left = np.zeros_like(out)
        right = np.zeros_like(out)
        cu = np.zeros_like(out)
        cd = np.zeros_like(out)
        cl = np.zeros_like(out)
        cr = np.zeros_like(out)
        up[1:, :] = vals[:-1, :]
        cu[1:, :] = valid[:-1, :]
        down[:-1, :] = vals[1:, :]
        cd[:-1, :] = valid[1:, :]
        left[:, 1:] = vals[:, :-1]
        cl[:, 1:] = valid[:, :-1]
        right[:, :-1] = vals[:, 1:]
        cr[:, :-1] = valid[:, 1:]
        count = cu + cd + cl + cr
        total = up + down + left + right
        fill = miss & (count > 0)
        out[fill] = total[fill] / count[fill]

    still = _is_missing_temp(out)
    if still.any():
        try:
            import cv2

            known = out[~still]
            lo = float(known.min()) if known.size else 0.0
            hi = float(known.max()) if known.size else 1.0
            if hi <= lo:
                hi = lo + 1.0
            u8 = np.clip((out - lo) / (hi - lo), 0, 1)
            u8 = (u8 * 255.0).astype(np.uint8)
            u8[still] = 0
            mask = still.astype(np.uint8) * 255
            fixed = cv2.inpaint(u8, mask, inpaintRadius=2, flags=cv2.INPAINT_TELEA)
            repaired = lo + fixed.astype(np.float32) * ((hi - lo) / 255.0)
            out[still] = repaired[still]
        except Exception:
            # Last resort: nearest valid via simple dilation copy
            ys, xs = np.where(still)
            ok_y, ok_x = np.where(~still)
            if ok_y.size:
                for y, x in zip(ys, xs):
                    d2 = (ok_y - y) ** 2 + (ok_x - x) ** 2
                    j = int(np.argmin(d2))
                    out[y, x] = out[ok_y[j], ok_x[j]]
    return out


# Back-compat alias
fill_thermal_chessboard_bilinear = fill_thermal_holes


def finalize_thermal_grid(grid: np.ndarray) -> np.ndarray:
    """
    Per-frame thermal post-process for preview and disk:
    fill chessboard holes from neighbors, then flip upside-down.
    """
    filled = fill_thermal_holes(np.asarray(grid, dtype=np.float32))
    return np.flipud(filled)


class ThermalCollector:
    """Start/stop interface matching other modalities."""

    def __init__(
        self,
        port: str = DEFAULT_PORT,
        baud: int = DEFAULT_BAUD,
        verbose: bool = True,
    ) -> None:
        self.port = port
        self.baud = baud
        self.verbose = verbose

    def stream_to_session(
        self,
        stop_event: Any,
        record_gate: Any,
        on_frame: Optional[Any] = None,
        on_status: Optional[Any] = None,
        on_preview: Optional[Any] = None,
        target_fps: float = 4.0,
    ) -> dict[str, Any]:
        """
        Stream TaTo JSON frames until stop_event.
        Always previews when ready; writes disk only while record_gate.enabled().
        """
        interval = 1.0 / max(0.1, float(target_fps))

        ready, reason = self._probe_ready()
        status = {
            "ready": ready,
            "reason": reason,
            "port": self.port,
            "baud": self.baud,
            "target_fps": float(target_fps),
            "protocol": "TaTo_Onboard_L7_json",
            "temperature_shape": list(MLX40_SHAPE),
        }

        def _write_status(extra: Optional[dict] = None) -> None:
            if not record_gate.enabled():
                return
            out = Path(record_gate.session_dir) / "thermal"
            out.mkdir(parents=True, exist_ok=True)
            payload = dict(status)
            payload["t0_perf"] = float(getattr(record_gate, "t0_perf", 0.0) or 0.0)
            if extra:
                payload.update(extra)
            (out / "status.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")

        if not ready:
            if self.verbose:
                print(f"Thermal not ready: {reason}")
            if on_status is not None:
                on_status("not_ready", reason)
            if on_preview is not None:
                try:
                    on_preview("thermal", {"ready": False, "reason": reason})
                except Exception:
                    pass
            _write_status()
            while not stop_event.is_set():
                if record_gate.enabled():
                    _write_status()
                time.sleep(min(0.2, interval))
            return {"ready": False, "reason": reason, "frames": 0}

        if on_status is not None:
            on_status("live", reason)

        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("pyserial not installed") from exc

        # Short timeout: read(65536) with timeout=1.0 waits up to 1s to fill the
        # buffer and caps preview at ~1 Hz. Prefer in_waiting + brief poll.
        ser = serial.Serial(self.port, self.baud, timeout=0.05)
        try:
            try:
                ser.set_buffer_size(rx_size=1024 * 1024, tx_size=1024)
            except Exception:
                pass
            time.sleep(0.2)
            ser.reset_input_buffer()

            idx = 0
            preview_n = 0
            last_tick = -1e9
            hz_t0 = time.perf_counter()
            hz_n0 = 0
            meas_hz = 0.0
            buf = ""
            f_ts = None
            writer = None
            out_dir: Optional[Path] = None

            def _ensure_writer() -> bool:
                nonlocal f_ts, writer, out_dir
                if not record_gate.enabled():
                    return False
                if writer is not None:
                    return True
                out_dir = Path(record_gate.session_dir) / "thermal"
                out_dir.mkdir(parents=True, exist_ok=True)
                _write_status()
                f_ts = (out_dir / "timestamps.csv").open("w", newline="", encoding="utf-8")
                writer = csv.writer(f_ts)
                writer.writerow(
                    ["index", "wall_time_iso", "perf_counter_s", "session_rel_s"]
                )
                return True

            try:
                while not stop_event.is_set():
                    waiting = ser.in_waiting
                    if waiting:
                        chunk = ser.read(waiting)
                    else:
                        chunk = ser.read(1)
                    if chunk:
                        buf += chunk.decode("utf-8", errors="replace")
                    # Keep only the newest complete temperature line so a UART
                    # backlog cannot force us to JSON-parse every stale frame.
                    last_nl = buf.rfind("\n")
                    if last_nl < 0:
                        if len(buf) > 2_000_000:
                            buf = buf[-250_000:]
                        continue
                    completed, buf = buf[:last_nl], buf[last_nl + 1 :]
                    line = None
                    for candidate in reversed(completed.split("\n")):
                        if '"temperature"' in candidate and candidate.lstrip().startswith("{"):
                            line = candidate
                            break
                    if line is None:
                        continue
                    now = time.perf_counter()
                    if now - last_tick < interval:
                        continue
                    obj = parse_tato_line(line)
                    if obj is None or "temperature" not in obj:
                        continue
                    try:
                        raw_grid = temperature_to_grid(obj["temperature"])
                        # Per-frame only: fill holes, then flip (same array for preview + disk).
                        grid = finalize_thermal_grid(raw_grid)
                    except ValueError:
                        continue
                    last_tick = now
                    preview_n += 1
                    hz_dt = now - hz_t0
                    if hz_dt >= 0.5:
                        meas_hz = (preview_n - hz_n0) / hz_dt
                        if hz_dt >= 2.0:
                            hz_t0 = now
                            hz_n0 = preview_n
                    if on_preview is not None:
                        try:
                            on_preview("thermal", grid)
                        except Exception:
                            pass
                    if _ensure_writer() and out_dir is not None and writer is not None and f_ts is not None:
                        np.save(out_dir / f"frame_{idx:06d}.npy", grid)
                        tof = {
                            k: np.asarray(obj[k])
                            for k in ("distance", "reflectance", "target_status")
                            if k in obj
                        }
                        if tof:
                            np.savez_compressed(out_dir / f"tof_{idx:06d}.npz", **tof)
                        t0 = float(getattr(record_gate, "t0_perf", now) or now)
                        wall = datetime.now(timezone.utc).isoformat()
                        writer.writerow(
                            [idx, wall, f"{now:.9f}", f"{now - t0:.9f}"]
                        )
                        f_ts.flush()
                        if on_frame is not None:
                            on_frame(idx, meas_hz)
                        idx += 1
                    elif on_frame is not None:
                        on_frame(preview_n - 1, meas_hz)
            finally:
                if f_ts is not None:
                    f_ts.close()
                    _write_status(
                        {
                            "frames": idx,
                            "ready": True,
                            "measured_hz": round(float(meas_hz), 3),
                            "target_fps": float(target_fps),
                        }
                    )
        finally:
            ser.close()

        return {
            "ready": True,
            "reason": reason,
            "frames": idx,
            "measured_hz": round(float(meas_hz), 3),
        }

    def _probe_ready(self) -> tuple[bool, str]:
        try:
            import serial
            import serial.tools.list_ports as lp
        except ImportError:
            return False, "pyserial not installed"

        ports = {p.device for p in lp.comports()}
        if self.port not in ports:
            return (
                False,
                f"Serial port {self.port} not found. "
                "Connect the ESP32 USB data cable (CP210x; often COM6).",
            )

        # Firmware init (VL53 + MLX) can take several seconds after port-open reset.
        text = self._read_brief(self.baud, seconds=12.0, reset_pulse=True)
        if "MLX9064x not detected" in text:
            return False, "Firmware running but MLX9064x not detected on I2C"
        # Require real thermal readiness — boot alone is not enough (VL53 can hang after boot).
        if "MLX9064x connected" in text or '"temperature"' in text:
            return True, "TaTo thermal stream detected on UART"
        if "TaTo_Onboard_L7 boot" in text and "Init VL53L7CX" in text and "MLX9064x connected" not in text:
            return (
                False,
                "Firmware boots then hangs in VL53L7CX init (no thermal stream). "
                "Reflash with ENABLE_TOF=0 (thermal-first build).",
            )

        # Empty-flash ROM chatter is usually visible at 115200 after reset.
        rom_text = self._read_brief(115200, seconds=1.5, reset_pulse=True)
        if rom_text and (
            "invalid header: 0xffffffff" in rom_text or "ESP-ROM:" in rom_text
        ):
            return (
                False,
                "ESP32 still looks like ROM bootloader on UART. "
                "Rebuild/flash TaTo with UART Serial "
                "(ARDUINO_USB_CDC_ON_BOOT=0) to this COM port.",
            )
        if not text.strip() and not rom_text.strip():
            return (
                False,
                f"No serial data from {self.port} @ {self.baud}. "
                "Board may be hung in sensor init, or Serial is on USB-CDC "
                "instead of the CP210x UART — reflash with the updated "
                "TaTo_Onboard_L7 platformio.ini.",
            )
        return (
            False,
            f"Unexpected serial data on {self.port} @ {self.baud}. "
            "Expected TaTo boot lines / JSON temperature frames.",
        )

    def _read_brief(
        self,
        baud: int,
        seconds: float = 1.5,
        reset_pulse: bool = False,
    ) -> str:
        import serial

        try:
            ser = serial.Serial(self.port, baud, timeout=0.3)
        except Exception:
            return ""
        try:
            if reset_pulse:
                try:
                    ser.dtr = False
                    ser.rts = True
                    time.sleep(0.05)
                    ser.rts = False
                except Exception:
                    pass
            time.sleep(0.3)
            ser.reset_input_buffer()
            deadline = time.time() + seconds
            chunks: list[bytes] = []
            while time.time() < deadline:
                data = ser.read(65536)
                if data:
                    chunks.append(data)
                    text_so_far = b"".join(chunks)
                    if (
                        b"temperature" in text_so_far
                        or b"MLX9064x connected" in text_so_far
                        or b"MLX9064x not detected" in text_so_far
                        or b"TaTo streaming" in text_so_far
                    ):
                        break
                else:
                    time.sleep(0.05)
            return b"".join(chunks).decode("utf-8", errors="replace")
        finally:
            ser.close()
