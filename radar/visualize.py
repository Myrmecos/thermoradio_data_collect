"""
Visualize captured radar I/Q from data/radar/capture_*/iq.npy.

Shows:
  - time-domain I and Q for one chirp/RX
  - range FFT magnitude (per RX, averaged over chirps)
  - range–Doppler map (TX0 virtual channels: first num_rx chirp slots)

Example:
  python radar/visualize.py
  python radar/visualize.py --session data/radar/capture_20261030T024023Z
  python radar/visualize.py --session data/radar/capture_20261030T024023Z --frame 0 --save-fig out.png
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Optional

import numpy as np

THERMO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DATA_DIR = THERMO_ROOT / "data" / "radar"


def latest_session(data_dir: Path = DEFAULT_DATA_DIR) -> Path:
    """Pick the newest capture_* or dryrun_* folder that contains iq.npy."""
    if not data_dir.is_dir():
        raise FileNotFoundError(f"No data directory: {data_dir}")
    sessions = sorted(
        [
            p
            for p in data_dir.iterdir()
            if p.is_dir() and (p / "iq.npy").is_file()
        ],
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    if not sessions:
        raise FileNotFoundError(f"No capture folders with iq.npy under {data_dir}")
    return sessions[0]


def load_capture(session: Path) -> tuple[np.ndarray, dict[str, Any]]:
    session = Path(session)
    iq_path = session / "iq.npy"
    if not iq_path.is_file():
        raise FileNotFoundError(f"Missing {iq_path}")
    iq = np.load(iq_path)
    meta: dict[str, Any] = {}
    meta_path = session / "metadata.json"
    if meta_path.is_file():
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
    return iq, meta


def _adc_params(meta: dict[str, Any], iq: np.ndarray) -> dict[str, Any]:
    adc = dict(meta.get("adc_params") or {})
    # Fallback from array shape (frames, chirps, rx, samples)
    if iq.ndim != 4:
        raise ValueError(f"Expected iq shape (F, C, RX, S), got {iq.shape}")
    _f, chirps, rx, samples = iq.shape
    adc.setdefault("samples", samples)
    adc.setdefault("rx", rx)
    adc.setdefault("tx", max(1, chirps // max(1, int(adc.get("chirps", chirps)))))
    adc.setdefault("chirps", chirps // max(1, int(adc["tx"])))
    adc.setdefault("sample_rate", 2000)  # ksps in TI cfg
    adc.setdefault("freq_slope", 60.0)  # MHz/us — iwr1843_lvds.cfg (~5 m max)
    adc.setdefault("startFreq", 77)
    return adc


def range_axis_m(num_samples: int, adc: dict[str, Any]) -> np.ndarray:
    """Approximate range bin centers from TI profileCfg-style params."""
    c = 3e8
    # digOutSampleRate in profileCfg is ksps
    fs = float(adc["sample_rate"]) * 1e3
    slope = float(adc["freq_slope"]) * 1e12  # MHz/us -> Hz/s
    n = int(num_samples)
    # range resolution ~ c * fs / (2 * slope * N); unambiguous max = N * dr
    dr = c * fs / (2.0 * slope * n)
    return np.arange(n, dtype=np.float64) * dr


def range_max_m(num_samples: int, adc: dict[str, Any]) -> float:
    """Unambiguous max range (m) = c * fs / (2 * slope)."""
    c = 3e8
    fs = float(adc["sample_rate"]) * 1e3
    slope = float(adc["freq_slope"]) * 1e12
    return float(c * fs / (2.0 * slope))


def compute_range_fft(frame: np.ndarray, window: bool = True) -> np.ndarray:
    """
    frame: (chirps, rx, samples) complex
    returns: (chirps, rx, samples) complex range spectrum
    """
    x = frame
    if window:
        w = np.hanning(x.shape[-1]).astype(np.float32)
        x = x * w
    return np.fft.fft(x, axis=-1)


def compute_range_doppler(frame: np.ndarray, num_tx: int, num_rx: int) -> np.ndarray:
    """
    Build RD map from one TX's chirp loop block (first num_rx rows after TDM reshape).

    frame chirps are ordered as loops * tx (OpenRadar organize layout).
    We take TX0: chirp indices 0, num_tx, 2*num_tx, ...
    returns magnitude (doppler, range) after 2D FFT with fftshift on Doppler.
    """
    chirps, rx, samples = frame.shape
    loops = chirps // max(1, num_tx)
    # (loops, tx, rx, samples) if layout is [loop0_tx0..txN, loop1_...]
    # organize returns (chirps_per_frame, rx, samples) with chirps = loops * tx
    # Interleaved by TX within each loop: indices t + loop*num_tx
    block = np.zeros((loops, num_rx, samples), dtype=np.complex64)
    for loop in range(loops):
        for r in range(min(num_rx, rx)):
            idx = loop * num_tx  # TX0
            if idx < chirps:
                block[loop, r, :] = frame[idx, r, :]

    # Average RX for a simple RD map
    cube = block.mean(axis=1)  # (loops, samples)
    w_r = np.hanning(samples).astype(np.float32)
    w_d = np.hanning(loops).astype(np.float32)
    cube = cube * w_r
    cube = (cube.T * w_d).T
    rd = np.fft.fft(cube, axis=-1)
    rd = np.fft.fft(rd, axis=0)
    rd = np.fft.fftshift(rd, axes=0)
    return np.abs(rd)


def plot_capture(
    iq: np.ndarray,
    meta: dict[str, Any],
    frame_idx: int = 0,
    rx_idx: int = 0,
    chirp_idx: int = 0,
    save_fig: Optional[Path] = None,
    show: bool = True,
) -> None:
    import matplotlib.pyplot as plt

    adc = _adc_params(meta, iq)
    n_frames, n_chirps, n_rx, n_samples = iq.shape
    frame_idx = int(np.clip(frame_idx, 0, n_frames - 1))
    rx_idx = int(np.clip(rx_idx, 0, n_rx - 1))
    chirp_idx = int(np.clip(chirp_idx, 0, n_chirps - 1))

    frame = iq[frame_idx]
    sig = frame[chirp_idx, rx_idx]
    rng = range_axis_m(n_samples, adc)
    r_max = range_max_m(n_samples, adc)
    rfft = compute_range_fft(frame)
    range_mag = np.mean(np.abs(rfft[:, :, :]), axis=0)  # (rx, samples)
    # Complex IQ: all N bins map to 0 … R_max (not N/2).
    num_tx = int(adc.get("tx", 3))
    rd = compute_range_doppler(frame, num_tx=num_tx, num_rx=n_rx)

    session = meta.get("iq_npy") or meta.get("timestamp_utc") or ""
    title = f"frame={frame_idx}  shape={iq.shape}  Rmax≈{r_max:.1f}m  {session}"

    fig, axes = plt.subplots(2, 2, figsize=(11, 8), constrained_layout=True)
    fig.suptitle(title, fontsize=11)

    ax = axes[0, 0]
    ax.plot(np.real(sig), label="I")
    ax.plot(np.imag(sig), label="Q", alpha=0.85)
    ax.set_title(f"Time domain  chirp={chirp_idx} RX={rx_idx}")
    ax.set_xlabel("ADC sample")
    ax.set_ylabel("Amplitude")
    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)

    ax = axes[0, 1]
    for r in range(n_rx):
        ax.plot(rng, 20 * np.log10(range_mag[r] + 1e-6), label=f"RX{r}")
    ax.set_title("Range FFT (avg over chirps)")
    ax.set_xlabel("Range (m)")
    ax.set_ylabel("Magnitude (dB)")
    ax.set_xlim(0, r_max)
    for t_m in (0.5, 1, 2, 3, 4, 5):
        if t_m <= r_max + 1e-6:
            ax.axvline(t_m, color="0.5", linestyle=":", linewidth=0.8)
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    ax = axes[1, 0]
    im = ax.imshow(
        20 * np.log10(rd + 1e-6),
        aspect="auto",
        origin="lower",
        extent=[0.0, r_max, -rd.shape[0] / 2, rd.shape[0] / 2],
    )
    ax.set_title("Range–Doppler (TX0, RX-avg)")
    ax.set_xlabel("Range (m)")
    ax.set_ylabel("Doppler bin")
    for t_m in (0.5, 1, 2, 3, 4, 5):
        if t_m <= r_max + 1e-6:
            ax.axvline(t_m, color="w", linestyle=":", linewidth=0.6, alpha=0.5)
    fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04, label="dB")

    ax = axes[1, 1]
    # Per-frame energy overview
    energies = np.mean(np.abs(iq), axis=(1, 2, 3))
    ax.bar(np.arange(n_frames), energies, color="#3b6ea5")
    ax.axvline(frame_idx, color="crimson", linestyle="--", label="shown frame")
    ax.set_title("|I/Q| mean per frame")
    ax.set_xlabel("Frame index")
    ax.set_ylabel("Mean magnitude")
    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)

    if save_fig is not None:
        save_fig = Path(save_fig)
        save_fig.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(save_fig, dpi=140)
        print(f"Saved figure: {save_fig}")

    if show:
        plt.show()
    else:
        plt.close(fig)


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Visualize ThermoRadio radar I/Q captures.")
    p.add_argument(
        "--session",
        type=Path,
        default=None,
        help="Capture folder containing iq.npy (default: latest under data/radar).",
    )
    p.add_argument("--data-dir", type=Path, default=DEFAULT_DATA_DIR)
    p.add_argument("--frame", type=int, default=0, help="Frame index to display.")
    p.add_argument("--rx", type=int, default=0, help="RX index for time-domain plot.")
    p.add_argument("--chirp", type=int, default=0, help="Chirp index for time-domain plot.")
    p.add_argument(
        "--save-fig",
        type=Path,
        default=None,
        help="Optional path to save the figure (PNG/PDF).",
    )
    p.add_argument(
        "--no-show",
        action="store_true",
        help="Do not open an interactive window (use with --save-fig).",
    )
    return p


def main(argv: Optional[list[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    session = args.session or latest_session(args.data_dir)
    print(f"Loading {session}")
    iq, meta = load_capture(session)
    print(f"I/Q shape={iq.shape} dtype={iq.dtype}")
    if meta:
        print(
            f"frames={meta.get('num_frames')}  "
            f"adc={meta.get('adc_params', {})}"
        )
    plot_capture(
        iq,
        meta,
        frame_idx=args.frame,
        rx_idx=args.rx,
        chirp_idx=args.chirp,
        save_fig=args.save_fig,
        show=not args.no_show,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
