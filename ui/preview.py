"""
Thread-safe latest-frame preview hub + JPEG render helpers for live UI.
"""

from __future__ import annotations

import base64
import threading
import time
from typing import Any, Callable, Optional

import numpy as np


PreviewListener = Callable[[str, dict[str, Any]], None]


class PreviewHub:
    """Keep the newest JPEG preview per modality; notify listeners (WebSocket fan-out)."""

    def __init__(self, min_interval_s: float = 0.08) -> None:
        self.min_interval_s = float(min_interval_s)
        self._lock = threading.Lock()
        self._latest: dict[str, dict[str, Any]] = {}
        self._last_pub: dict[str, float] = {}
        self._listeners: list[PreviewListener] = []
        self._seq = 0

    def clear(self) -> None:
        with self._lock:
            self._latest.clear()
            self._last_pub.clear()

    def add_listener(self, fn: PreviewListener) -> None:
        with self._lock:
            self._listeners.append(fn)

    def remove_listener(self, fn: PreviewListener) -> None:
        with self._lock:
            try:
                self._listeners.remove(fn)
            except ValueError:
                pass

    def publish_jpeg(self, modality: str, jpeg: bytes, meta: Optional[dict] = None) -> bool:
        """Store + notify if throttling allows. Returns True if published."""
        now = time.perf_counter()
        with self._lock:
            last = self._last_pub.get(modality, 0.0)
            if now - last < self.min_interval_s and modality in self._latest:
                return False
            self._seq += 1
            payload = {
                "modality": modality,
                "seq": self._seq,
                "t": now,
                "jpeg_b64": base64.b64encode(jpeg).decode("ascii"),
                "meta": meta or {},
            }
            self._latest[modality] = payload
            self._last_pub[modality] = now
            listeners = list(self._listeners)
        for fn in listeners:
            try:
                fn(modality, payload)
            except Exception:
                pass
        return True

    def publish_bgr(self, modality: str, bgr: np.ndarray, meta: Optional[dict] = None) -> bool:
        jpeg = bgr_to_jpeg(bgr)
        if jpeg is None:
            return False
        return self.publish_jpeg(modality, jpeg, meta)

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {k: dict(v) for k, v in self._latest.items()}


def bgr_to_jpeg(bgr: np.ndarray, quality: int = 70) -> Optional[bytes]:
    import cv2

    if bgr is None or bgr.size == 0:
        return None
    ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        return None
    return buf.tobytes()


def depth_u16_to_bgr(depth: np.ndarray) -> np.ndarray:
    import cv2

    d = depth.astype(np.float32)
    valid = d[d > 0]
    if valid.size:
        lo, hi = np.percentile(valid, [5, 95])
        if hi <= lo:
            hi = lo + 1.0
        norm = np.clip((d - lo) / (hi - lo), 0, 1)
        norm[d <= 0] = 0
    else:
        norm = np.zeros_like(d, dtype=np.float32)
    u8 = (norm * 255).astype(np.uint8)
    return cv2.applyColorMap(u8, cv2.COLORMAP_TURBO)


# Defaults match radar/configs/iwr1843_lvds.cfg (human sensing ~0.5–5 m).
_DEFAULT_RADAR_ADC = {
    "sample_rate": 2000,  # ksps
    "freq_slope": 60.0,  # MHz/us
    "startFreq": 77,
}


def _radar_range_params(num_bins: int, adc: Optional[dict] = None) -> tuple[np.ndarray, float, float]:
    """
    Complex IQ range axis: bin centers, delta-R, and unambiguous R_max = N * dR.
    """
    a = {**_DEFAULT_RADAR_ADC, **(adc or {})}
    c = 3e8
    fs = float(a["sample_rate"]) * 1e3
    slope = float(a["freq_slope"]) * 1e12  # MHz/us → Hz/s
    n = max(1, int(num_bins))
    dr = c * fs / (2.0 * slope * n)
    r_max = c * fs / (2.0 * slope)  # == n * dr
    return np.arange(n, dtype=np.float64) * dr, float(dr), float(r_max)


def iq_frame_to_bgr(
    frame: np.ndarray,
    rx_idx: int = 0,
    chirp_idx: int = 0,
    adc: Optional[dict] = None,
) -> np.ndarray:
    """
    Render one radar frame (chirps, rx, samples) complex as a BGR preview:
    top — I/Q time series; bottom — range FFT magnitude with distance marks.
    """
    import cv2

    if frame.ndim == 4:
        frame = frame[0]
    chirps, rx, samples = frame.shape
    rx_idx = int(np.clip(rx_idx, 0, rx - 1))
    chirp_idx = int(np.clip(chirp_idx, 0, chirps - 1))
    sig = frame[chirp_idx, rx_idx]
    adc_use = {**_DEFAULT_RADAR_ADC, **(adc or {})}
    _ranges, _dr, r_max = _radar_range_params(samples, adc_use)

    w, h = 640, 400
    canvas = np.full((h, w, 3), 18, dtype=np.uint8)
    top_h = h // 2
    plot_left, plot_right = 12, w - 12
    plot_w = plot_right - plot_left

    # --- I/Q strip (top half) ---
    top = canvas[:top_h]
    i_vals = np.real(sig).astype(np.float64)
    q_vals = np.imag(sig).astype(np.float64)
    _draw_polyline(top, i_vals, (80, 200, 255), margin=12)
    _draw_polyline(top, q_vals, (90, 255, 160), margin=12)
    cv2.putText(
        canvas,
        f"I/Q  chirp={chirp_idx} RX={rx_idx}  N={samples}",
        (12, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (200, 200, 200),
        1,
        cv2.LINE_AA,
    )

    # --- Range FFT (bottom): full complex range axis 0..R_max (not N/2) ---
    w_han = np.hanning(samples).astype(np.float32)
    rfft = np.fft.fft(frame * w_han, axis=-1)
    mag = np.mean(np.abs(rfft), axis=(0, 1))  # (samples,)
    mag_db = 20.0 * np.log10(mag + 1e-6)
    lo, hi = np.percentile(mag_db, [5, 99])
    if hi <= lo:
        hi = lo + 1.0
    norm = np.clip((mag_db - lo) / (hi - lo), 0, 1)

    axis_h = 28
    heat_top = top_h + 20
    heat_bot = h - axis_h
    heat_h = max(8, heat_bot - heat_top)
    row = (norm * 255).astype(np.uint8)
    heat = np.tile(row, (heat_h, 1))
    heat = cv2.resize(heat, (plot_w, heat_h), interpolation=cv2.INTER_NEAREST)
    heat_color = cv2.applyColorMap(heat, cv2.COLORMAP_INFERNO)
    canvas[heat_top:heat_bot, plot_left:plot_right] = heat_color

    slope = float(adc_use["freq_slope"])
    cv2.putText(
        canvas,
        f"Range FFT  0–{r_max:.1f} m  (slope={slope:g} MHz/us)",
        (12, top_h + 14),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (180, 180, 180),
        1,
        cv2.LINE_AA,
    )

    # Distance tick marks (meters) along the range axis
    if r_max > 0:
        tick_candidates = [0.5, 1.0, 2.0, 3.0, 4.0, 5.0]
        ticks = [t for t in tick_candidates if t <= r_max + 1e-6]
        if not ticks or ticks[-1] < r_max * 0.9:
            # Ensure a mark near the far end when FOV differs
            step = 1.0 if r_max >= 3 else 0.5
            ticks = list(np.arange(step, r_max + 1e-6, step))
        for t_m in ticks:
            x = plot_left + int(round((t_m / r_max) * (plot_w - 1)))
            cv2.line(canvas, (x, heat_top), (x, heat_bot), (40, 40, 40), 1, cv2.LINE_AA)
            cv2.line(canvas, (x, heat_bot), (x, heat_bot + 6), (210, 210, 210), 1, cv2.LINE_AA)
            label = f"{t_m:g}m"
            tx = max(plot_left, min(x - 10, plot_right - 28))
            cv2.putText(
                canvas,
                label,
                (tx, h - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4,
                (210, 210, 210),
                1,
                cv2.LINE_AA,
            )
        # 0 m mark
        cv2.putText(
            canvas,
            "0",
            (plot_left, h - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            (160, 160, 160),
            1,
            cv2.LINE_AA,
        )
    return canvas


def thermal_message_bgr(title: str, detail: str, size: tuple[int, int] = (640, 360)) -> np.ndarray:
    import cv2

    w, h = size
    canvas = np.full((h, w, 3), 28, dtype=np.uint8)
    cv2.putText(canvas, title[:48], (24, h // 2 - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (120, 180, 255), 2, cv2.LINE_AA)
    # wrap detail roughly
    y = h // 2 + 24
    for i in range(0, min(len(detail), 180), 60):
        cv2.putText(
            canvas,
            detail[i : i + 60],
            (24, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (170, 170, 170),
            1,
            cv2.LINE_AA,
        )
        y += 22
    return canvas


def thermal_grid_to_bgr(grid: np.ndarray) -> np.ndarray:
    """24x32 (or HxW) temperature grid → INFERNO colormap BGR upscaled."""
    import cv2

    from thermal.collect import finalize_thermal_grid

    g = np.asarray(grid, dtype=np.float32)
    # Raw chess frames (e.g. old recordings): fill then flip. Live/disk already finalized.
    if np.any(np.abs(g) < 0.05):
        g = finalize_thermal_grid(g)
    valid = g[np.abs(g) >= 0.05]
    if valid.size == 0:
        valid = g.ravel()
    lo, hi = float(np.percentile(valid, 5)), float(np.percentile(valid, 95))
    if hi <= lo:
        hi = lo + 1.0
    norm = np.clip((g - lo) / (hi - lo), 0, 1)
    u8 = (norm * 255).astype(np.uint8)
    color = cv2.applyColorMap(u8, cv2.COLORMAP_INFERNO)
    # Nearest upscale — bilinear is only for chessboard hole fill, not display SR
    return cv2.resize(color, (640, 480), interpolation=cv2.INTER_NEAREST)


def _draw_polyline(img: np.ndarray, values: np.ndarray, color: tuple[int, int, int], margin: int = 10) -> None:
    import cv2

    h, w = img.shape[:2]
    n = len(values)
    if n < 2:
        return
    v = values.astype(np.float64)
    vmin, vmax = float(np.min(v)), float(np.max(v))
    if vmax <= vmin:
        vmax = vmin + 1.0
    xs = np.linspace(margin, w - margin - 1, n)
    ys = margin + (1.0 - (v - vmin) / (vmax - vmin)) * (h - 2 * margin)
    pts = np.column_stack([xs, ys]).astype(np.int32).reshape(-1, 1, 2)
    cv2.polylines(img, [pts], False, color, 1, cv2.LINE_AA)
