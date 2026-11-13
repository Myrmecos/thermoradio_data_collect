"""
ThermoRadio radar — IWR1843BOOST + DCA1000EVM raw I/Q collector (Windows).

Wraps vendored pyRadar (mmwave + fpga_udp) with a small UI-ready API:
  connect → configure → start (capture) → stop → save

Example:
  python radar/collect.py --cli-port COM8 --data-port COM9 --frames 10
"""

from __future__ import annotations

import argparse
import json
import socket
import struct
import sys
import threading
import time
import traceback
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional

import numpy as np

# radar/ is this package; ThermoRadio repo root holds shared data/
RADAR_ROOT = Path(__file__).resolve().parent
THERMO_ROOT = RADAR_ROOT.parent
PYRADAR_ROOT = RADAR_ROOT / "vendor" / "pyRadar"
if str(PYRADAR_ROOT) not in sys.path:
    sys.path.insert(0, str(PYRADAR_ROOT))

from mmwave.dataloader.adc import DCA1000  # noqa: E402
from mmwave.dataloader.radars import TI  # noqa: E402


DEFAULT_RADAR_CFG = RADAR_ROOT / "configs" / "iwr1843_lvds.cfg"
DEFAULT_DCA_CFG = RADAR_ROOT / "configs" / "dca1000_cf.json"
DEFAULT_OUT_DIR = THERMO_ROOT / "data" / "radar"

# Matches configs/iwr1843_lvds.cfg (used by --dry-run without hardware)
DEFAULT_ADC_PARAMS = {
    "chirps": 32,
    "rx": 4,
    "tx": 3,
    "samples": 64,
    "IQ": 2,
    "bytes": 2,
    "sample_rate": 2000,  # ksps — matches iwr1843_lvds.cfg
    "freq_slope": 60.0,  # MHz/us — R_max ≈ 5 m
}


@dataclass
class CaptureMetadata:
    timestamp_utc: str
    cli_port: str
    data_port: str
    host_ip: str
    dca_ip: str
    radar_cfg: str
    dca_cfg: str
    num_frames: int
    adc_params: dict
    cfg_params: dict
    raw_bin: str
    iq_npy: str
    iq_shape: list
    iq_dtype: str
    expected_raw_int16: int
    actual_raw_int16: int
    dry_run: bool = False
    notes: str = (
        "I/Q complex array shape is (num_frames, num_chirps, num_rx, num_samples) "
        "where num_chirps = chirp_loops * num_tx. SDK LVDS is Q-first."
    )


def _fpga_udp_ready() -> bool:
    """True only if the compiled extension is importable (not the source folder)."""
    try:
        from mmwave.dataloader import adc as adc_mod

        mod = adc_mod.fpga_udp
        return mod is not None and hasattr(mod, "read_data_udp_block_thread")
    except Exception:
        return False


def _assemble_dca_packets(packets: list[bytes], bytes_needed: int) -> np.ndarray:
    """
    Rebuild a contiguous uint16 ADC buffer from DCA1000 UDP datagrams.

    Packet layout (little-endian): seq:u32, byte_count:u48, payload...
    Payloads are usually 1456 bytes; the last packet is often shorter.
    """
    parsed: list[tuple[int, int, bytes]] = []
    for pkt in packets:
        if len(pkt) < 10:
            continue
        seq = struct.unpack_from("<I", pkt, 0)[0]
        byte_count = int.from_bytes(pkt[4:10], "little")
        parsed.append((seq, byte_count, pkt[10:]))
    if not parsed:
        return np.zeros(0, dtype=np.uint16)

    parsed.sort(key=lambda x: x[0])
    base = parsed[0][1]
    n_out = max(bytes_needed // 2, 1)
    buf = np.zeros(n_out + 4096, dtype=np.uint16)
    for _seq, byte_count, payload in parsed:
        data = np.frombuffer(payload, dtype=np.uint16)
        start = (byte_count - base) // 2
        if start < 0 or start >= buf.size:
            continue
        end = min(start + data.size, buf.size)
        buf[start:end] = data[: end - start]
    return buf[:n_out]


class RadarIQCollector:
    """Thin control surface for raw ADC I/Q capture (future UI can call these)."""

    def __init__(
        self,
        cli_port: str,
        data_port: str,
        radar_cfg: Path = DEFAULT_RADAR_CFG,
        dca_cfg: Path = DEFAULT_DCA_CFG,
        host_ip: str = "192.168.33.30",
        dca_ip: str = "192.168.33.180",
        data_udp_port: int = 4098,
        config_udp_port: int = 4096,
        verbose: bool = True,
    ) -> None:
        self.cli_port = cli_port
        self.data_port = data_port
        self.radar_cfg = Path(radar_cfg)
        self.dca_cfg = Path(dca_cfg)
        self.host_ip = host_ip
        self.dca_ip = dca_ip
        self.data_udp_port = data_udp_port
        self.config_udp_port = config_udp_port
        self.verbose = verbose

        self.dca: Optional[DCA1000] = None
        self.radar: Optional[TI] = None
        self.adc_params: dict = {}
        self.cfg_params: dict = {}
        self.num_frames: int = 0
        self._raw: Optional[np.ndarray] = None
        self._iq: Optional[np.ndarray] = None
        self._capturing = False
        self._dry_run = False
        self._did_stop = False
        self._radar_cli_stopped = False
        self._dca_stream_stopped = False

    def connect(self) -> None:
        """Open DCA1000 UDP sockets and reset FPGA."""
        if self.dca is not None:
            raise RuntimeError("Already connected; call close() first.")

        self.dca = DCA1000(
            static_ip=self.host_ip,
            adc_ip=self.dca_ip,
            data_port=self.data_udp_port,
            config_port=self.config_udp_port,
        )
        # Enlarge UDP receive buffer so short Python loops don't drop LVDS bursts
        try:
            self.dca.data_socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 32 * 1024 * 1024)
        except OSError:
            pass
        # Avoid reset_radar() here — it can leave the XDS110 CLI unresponsive.
        self.dca.reset_fpga()
        if self.verbose:
            print("FPGA reset issued; waiting 1 s...")
        time.sleep(1.0)

    def configure(
        self,
        num_frames: int,
        frame_period_ms: Optional[float] = None,
    ) -> None:
        """
        Send radar .cfg over UART and configure DCA1000 FPGA/record.

        frame_period_ms overrides frameCfg periodicity (default from .cfg, often 200).
        Hardware active-frame time (~100 ms with current chirp loops) sets a practical
        lower bound; values below 50 ms are clamped.
        """
        if self.dca is None:
            raise RuntimeError("Call connect() before configure().")
        if not self.radar_cfg.is_file():
            raise FileNotFoundError(self.radar_cfg)
        if not self.dca_cfg.is_file():
            raise FileNotFoundError(self.dca_cfg)

        self.num_frames = int(num_frames)
        # A stuck sensorStop (CLI still inside the previous stop) raises here.
        # DCA AR_RESET reboots the 1843; xds110reset does not.
        for attempt in (1, 2):
            try:
                self.radar = TI(
                    cli_loc=self.cli_port,
                    data_loc=self.data_port,
                    data_baud=921600,
                    config_file=str(self.radar_cfg),
                    verbose=self.verbose,
                )
                break
            except RuntimeError as exc:
                if attempt == 2 or "did not answer sensorStop" not in str(exc):
                    raise
                self._reboot_radar_over_dca()
        if frame_period_ms is not None:
            period = max(50.0, float(frame_period_ms))
            self.radar.frame_periodicity = period
        self.radar.setFrameCfg(self.num_frames)

        self.adc_params, self.cfg_params = self.dca.configure(
            str(self.dca_cfg),
            str(self.radar_cfg),
        )
        # Keep runtime periodicity in adc_params (dca.configure re-reads the file).
        if frame_period_ms is not None:
            self.adc_params["frame_periodicity"] = float(self.radar.frame_periodicity)
        if self.verbose:
            print("ADC_PARAMS:", self.adc_params)
            print(
                "Configured for",
                self.num_frames,
                "frames, period_ms=",
                self.radar.frame_periodicity,
            )

    def start(self) -> np.ndarray:
        """
        Start DCA stream + radar, capture num_frames of raw ADC, return complex I/Q.

        Shape: (num_frames, chirps_per_frame, num_rx, num_samples)
        where chirps_per_frame = chirp_loops * num_tx.
        """
        if self.dca is None or self.radar is None:
            raise RuntimeError("Call connect() and configure() before start().")
        if self._capturing:
            raise RuntimeError("Capture already in progress.")

        self._capturing = True
        try:
            self._raw = self._capture_raw_frames(self.num_frames)
            self._iq = self._raw_to_iq(self._raw)
            return self._iq
        finally:
            self._capturing = False

    def _capture_raw_frames(self, num_frames: int) -> np.ndarray:
        """Arm UDP receive, then start DCA + sensor (avoids missing the LVDS burst)."""
        bytes_needed = self._expected_raw_int16(num_frames, self.adc_params) * 2
        period_ms = float(self.adc_params.get("frame_periodicity", 200.0))
        # Wall-clock budget for the finite frame burst + margin
        capture_s = (period_ms / 1000.0) * num_frames + 3.0

        if _fpga_udp_ready():
            if self.verbose:
                print("Using fpga_udp fast UDP reader")
            self.dca.stream_start()
            if self.verbose:
                print("DCA1000 stream started; starting sensor...")
            self.radar.startSensor()
            raw = self.dca.fastRead_in_Cpp(num_frames, sortInC=True)
            return np.asarray(raw, dtype=np.int16)

        if self.verbose:
            print(
                "WARNING: fpga_udp extension not built; using pure-Python UDP "
                "receiver thread (start listen BEFORE sensorStart)."
            )

        # Drop any stale datagrams from a previous attempt
        self._flush_udp()

        packets: list[bytes] = []
        stop_evt = threading.Event()
        err: list[BaseException] = []

        def _recv_loop() -> None:
            sock = self.dca.data_socket
            sock.settimeout(0.2)
            try:
                while not stop_evt.is_set():
                    try:
                        data, _addr = sock.recvfrom(4096)
                        if len(data) > 10:
                            packets.append(data)
                    except socket.timeout:
                        continue
                    except OSError as exc:
                        err.append(exc)
                        return
            finally:
                try:
                    sock.settimeout(None)
                except OSError:
                    pass

        thr = threading.Thread(target=_recv_loop, name="dca-udp-recv", daemon=True)
        thr.start()
        time.sleep(0.05)  # let thread block in recvfrom

        try:
            # Ensure DCA is ready to record, then start chirps
            try:
                self.dca.stream_stop()
            except Exception:
                pass
            time.sleep(0.05)
            status = self.dca.stream_start()
            if self.verbose:
                print("DCA1000 stream_start:", status)
                print("Starting sensor; listening for UDP...")
            start_reply = self.radar.startSensor()
            if self.verbose:
                print(f"sensorStart → {start_reply!r}")
            if b"done" not in (start_reply or b"").lower():
                raise RuntimeError(
                    f"sensorStart was not acknowledged ({start_reply!r}). "
                    "Radar will not emit LVDS."
                )
            time.sleep(capture_s)
        finally:
            stop_evt.set()
            thr.join(timeout=2.0)

        if err:
            raise RuntimeError(f"UDP receive failed: {err[0]}") from err[0]
        if not packets:
            raise RuntimeError(
                "No DCA1000 ADC UDP packets received. "
                "Confirm LVDS ribbon, DCA Ethernet, and that sensorStart returned Done."
            )

        raw_u16 = _assemble_dca_packets(packets, bytes_needed)
        if self.verbose:
            print(
                f"UDP packets={len(packets)}, raw_uint16={raw_u16.size}, "
                f"needed={bytes_needed // 2}"
            )
        if raw_u16.size < bytes_needed // 2:
            raise RuntimeError(
                f"Incomplete capture: got {raw_u16.size} int16, need {bytes_needed // 2}. "
                "Try fewer --frames or install fpga_udp for a faster receiver."
            )
        return raw_u16.view(np.int16)

    def _flush_udp(self) -> None:
        sock = self.dca.data_socket
        sock.settimeout(0.01)
        flushed = 0
        try:
            while True:
                sock.recvfrom(4096)
                flushed += 1
        except (socket.timeout, OSError):
            pass
        try:
            sock.settimeout(None)
        except OSError:
            pass
        if self.verbose and flushed:
            print(f"Flushed {flushed} stale UDP packets")

    def _reboot_radar_over_dca(self) -> bytes:
        """
        Reboot the IWR1843 from the DCA1000 AR_RESET pin and wait for mmwDemo:/>.

        sensorStop while HW LVDS is active never prints Done; the CLI task
        stays inside MmwDemo_stopSensor. XDS110 nRESET does not clear that.
        The UART handle must stay open so the boot banner is not dropped.
        """
        if self.dca is None:
            raise RuntimeError("DCA1000 is not connected; cannot AR_RESET the radar")
        print("Radar CLI: stuck — DCA AR_RESET", flush=True)
        status = self.dca.reset_radar()
        print(f"Radar: DCA reset_radar → {status}", flush=True)
        boot = TI.await_boot_prompt(self.cli_port, timeout_s=6.0)
        print(f"Radar CLI: after AR_RESET {boot[-160:]!r}", flush=True)
        if b"mmwdemo:/>" not in (boot or b"").lower():
            raise RuntimeError(
                f"DCA AR_RESET did not return the mmwDemo prompt ({boot[-80:]!r})"
            )
        if self.radar is not None:
            self.radar.initial_frame_sent = False
            self.radar._cli_down = False
        return boot

    def _stop_radar_cli(self) -> None:
        """One sensorStop. If it does not finish, reboot over DCA AR_RESET."""
        if self._radar_cli_stopped:
            return
        self._radar_cli_stopped = True
        if self.radar is None:
            return
        try:
            resp = self.radar.stopSensor()
        except Exception as exc:  # noqa: BLE001
            print("Warning: stopSensor failed:", exc)
            resp = b""
        if b"done" in (resp or b"").lower():
            return
        try:
            self._reboot_radar_over_dca()
            resp = self.radar._cli_cmd("sensorStop", settle_s=2.0)
            print(f"Radar CLI: sensorStop after AR_RESET → {resp!r}", flush=True)
        except Exception as exc:  # noqa: BLE001
            print("Warning: DCA AR_RESET recovery failed:", exc)

    def _stop_dca_stream(self) -> None:
        if self._dca_stream_stopped:
            return
        self._dca_stream_stopped = True
        if self.dca is None:
            return
        try:
            self.dca.stream_stop()
        except Exception:
            pass
        time.sleep(0.15)

    def stop(self) -> None:
        """Stop radar + DCA once. A second sensorStop while the first is in flight silences the CLI."""
        if self._did_stop:
            return
        self._did_stop = True
        self._stop_radar_cli()
        self._stop_dca_stream()

    def save(self, out_dir: Path | str = DEFAULT_OUT_DIR) -> CaptureMetadata:
        """Write raw .bin, complex .npy, and metadata.json under out_dir/<timestamp>/."""
        if self._raw is None or self._iq is None:
            raise RuntimeError("No capture in memory; call start() or dry_run() first.")

        out_dir = Path(out_dir)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        prefix = "dryrun" if self._dry_run else "capture"
        session = out_dir / f"{prefix}_{stamp}"
        session.mkdir(parents=True, exist_ok=True)

        raw_path = session / "adc_raw.bin"
        iq_path = session / "iq.npy"
        meta_path = session / "metadata.json"

        self._raw.astype(np.int16, copy=False).tofile(raw_path)
        np.save(iq_path, self._iq)

        expected = self._expected_raw_int16(self.num_frames, self.adc_params)
        meta = CaptureMetadata(
            timestamp_utc=stamp,
            cli_port=self.cli_port,
            data_port=self.data_port,
            host_ip=self.host_ip,
            dca_ip=self.dca_ip,
            radar_cfg=str(self.radar_cfg),
            dca_cfg=str(self.dca_cfg),
            num_frames=self.num_frames,
            adc_params=_jsonable(self.adc_params),
            cfg_params=_jsonable(self.cfg_params),
            raw_bin=str(raw_path),
            iq_npy=str(iq_path),
            iq_shape=list(self._iq.shape),
            iq_dtype=str(self._iq.dtype),
            expected_raw_int16=expected,
            actual_raw_int16=int(self._raw.size),
            dry_run=self._dry_run,
        )
        meta_path.write_text(json.dumps(asdict(meta), indent=2), encoding="utf-8")
        if self.verbose:
            print("Saved:", raw_path)
            print("Saved:", iq_path)
            print("Saved:", meta_path)
            print(
                f"Raw int16 count: actual={meta.actual_raw_int16} "
                f"expected={meta.expected_raw_int16}"
            )
        return meta

    def dry_run(self, num_frames: int = 3) -> np.ndarray:
        """
        Synthesize a few frames and write them under data/radar/.

        Use this to verify the save layout when the radar CLI is not running
        the mmWave SDK demo (no 'Done' replies / no LVDS UDP yet).
        """
        self._dry_run = True
        self.num_frames = int(num_frames)
        self.adc_params = dict(DEFAULT_ADC_PARAMS)
        self.cfg_params = {"note": "dry_run_synthetic"}

        chirps = self.adc_params["chirps"] * self.adc_params["tx"]
        rx = self.adc_params["rx"]
        samples = self.adc_params["samples"]
        t = np.arange(samples, dtype=np.float32)
        frames = []
        for f in range(self.num_frames):
            # Simple complex tone so the array is clearly non-zero
            tone = np.exp(1j * 2 * np.pi * (0.05 + 0.01 * f) * t)
            frame = np.zeros((chirps, rx, samples), dtype=np.complex64)
            for c in range(chirps):
                for r in range(rx):
                    frame[c, r, :] = (1000 + 10 * c + r) * tone
            frames.append(frame)
        self._iq = np.stack(frames, axis=0)

        # Pack a matching int16 LVDS-like buffer (Q,I interleaved per organize())
        uint16_per_frame = (
            self.adc_params["chirps"]
            * self.adc_params["rx"]
            * self.adc_params["tx"]
            * self.adc_params["IQ"]
            * self.adc_params["samples"]
        )
        raw = np.zeros(self.num_frames * uint16_per_frame, dtype=np.int16)
        # Store real/imag as crude interleaved samples for file size checks
        flat = self._iq.view(np.float32).reshape(-1)
        n = min(flat.size, raw.size)
        raw[:n] = np.clip(flat[:n], -32768, 32767).astype(np.int16)
        self._raw = raw
        if self.verbose:
            print(
                f"Dry-run synthetic I/Q shape={self._iq.shape} "
                f"(|mean|={float(np.mean(np.abs(self._iq))):.1f})"
            )
        return self._iq

    def close(self) -> None:
        """Release serial and UDP resources; pause so XDS110 can re-enumerate."""
        try:
            self.stop()
        except Exception:
            pass
        if self.radar is not None:
            try:
                self.radar.close()
            except Exception:
                pass
            self.radar = None
            # CLI port stays open on purpose (see radars._CLI_PORTS).
        if self.dca is not None:
            try:
                self.dca.close()
            except Exception:
                pass
            self.dca = None
            time.sleep(0.2)

    def _raw_to_iq(self, raw: np.ndarray) -> np.ndarray:
        """Convert packed int16 LVDS buffer to complex64 frames (Q-first / SDK)."""
        uint16_per_frame = self._uint16_per_frame(self.adc_params)
        n_frames = int(self.num_frames)
        if n_frames <= 0:
            n_frames = raw.size // uint16_per_frame
        if raw.size < n_frames * uint16_per_frame:
            raise ValueError(
                f"Raw buffer too short: got {raw.size} int16, "
                f"need {n_frames * uint16_per_frame}"
            )
        frames = [
            self._frame_raw_to_iq(raw[i * uint16_per_frame : (i + 1) * uint16_per_frame])
            for i in range(n_frames)
        ]
        return np.stack(frames, axis=0).astype(np.complex64, copy=False)

    def _frame_raw_to_iq(self, raw_frame: np.ndarray) -> np.ndarray:
        """One frame int16 LVDS → complex64 (chirps, rx, samples)."""
        chirp_loops = int(self.adc_params["chirps"])
        num_rx = int(self.adc_params["rx"])
        num_tx = int(self.adc_params["tx"])
        num_samples = int(self.adc_params["samples"])
        chirps_per_frame = chirp_loops * num_tx
        return DCA1000.organize(
            raw_frame,
            chirps_per_frame,
            num_rx,
            num_samples,
            Qfirst=True,
        ).astype(np.complex64, copy=False)

    @staticmethod
    def _uint16_per_frame(adc_params: dict) -> int:
        return int(
            adc_params["chirps"]
            * adc_params["rx"]
            * adc_params["tx"]
            * adc_params["IQ"]
            * adc_params["samples"]
        )

    @staticmethod
    def _expected_raw_int16(num_frames: int, adc_params: dict) -> int:
        return int(num_frames) * RadarIQCollector._uint16_per_frame(adc_params)

    def _read_one_frame_udp(self, timeout_s: float = 3.0) -> Optional[np.ndarray]:
        """Blocking read of one LVDS frame from DCA1000 UDP."""
        bytes_needed = self._expected_raw_int16(1, self.adc_params) * 2
        packets: list[bytes] = []
        sock = self.dca.data_socket
        sock.settimeout(0.2)
        t_end = time.time() + timeout_s
        payload = 0
        while time.time() < t_end and payload < bytes_needed:
            try:
                data, _addr = sock.recvfrom(4096)
                if len(data) > 10:
                    packets.append(data)
                    payload += len(data) - 10
            except socket.timeout:
                continue
            except OSError:
                break
        if not packets:
            return None
        raw_u16 = _assemble_dca_packets(packets, bytes_needed)
        if raw_u16.size < bytes_needed // 2:
            return None
        return raw_u16.view(np.int16)

    def stream_to_session(
        self,
        stop_event: Any,
        record_gate: Any,
        on_frame: Optional[Any] = None,
        on_preview: Optional[Any] = None,
    ) -> int:
        """
        Continuous I/Q capture until stop_event.
        Requires connect() + configure(0) already called.
        Previews every frame; saves under record_gate.session_dir/radar when armed.
        """
        import csv
        from datetime import datetime, timezone

        if self.dca is None or self.radar is None:
            raise RuntimeError("Call connect() and configure() before streaming.")

        bytes_needed = self._expected_raw_int16(1, self.adc_params) * 2
        period_ms = float(self.adc_params.get("frame_periodicity", 200.0))
        timeout_s = max(1.2, period_ms / 1000.0 * 4.0)

        try:
            self.dca.data_socket.setsockopt(
                socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024
            )
        except OSError:
            pass

        # Listen BEFORE sensorStart so the first LVDS burst is not dropped.
        packet_buf: list = []
        recv_stop = threading.Event()
        recv_err: list = []

        def _recv_loop() -> None:
            sock = self.dca.data_socket
            sock.settimeout(0.2)
            try:
                # Keep draining until after sensorStop. Leaving on stop_event
                # fills the LVDS path and MmwDemo_stopSensor never prints Done.
                while not recv_stop.is_set():
                    try:
                        data, _ = sock.recvfrom(4096)
                        if len(data) > 10:
                            packet_buf.append(data)
                    except socket.timeout:
                        continue
                    except OSError as exc:
                        if not recv_stop.is_set():
                            recv_err.append(exc)
                        return
            finally:
                try:
                    sock.settimeout(None)
                except OSError:
                    pass

        try:
            self.dca.stream_stop()
        except Exception:
            pass
        try:
            self.radar.stopSensor()
        except Exception:
            pass
        time.sleep(0.05)
        self._flush_udp()

        thr = threading.Thread(target=_recv_loop, name="dca-udp-recv", daemon=True)
        thr.start()
        time.sleep(0.05)
        status = self.dca.stream_start()
        print(f"Radar: DCA stream_start → {status}")
        time.sleep(0.05)
        try:
            self.radar.initial_frame_sent = False
        except Exception:
            pass
        start_reply = self.radar.startSensor()
        print(f"Radar: sensorStart → {start_reply!r}")
        if b"done" not in (start_reply or b"").lower():
            # Do not pulse DTR here. A reset while the part may still be
            # chirping is what forces a power cycle.
            print("Radar: sensorStart silent — resend cfg once, no DTR reset")
            self.radar._cli_down = False
            self.radar._configure_radar(self.radar.config)
            self.radar.setFrameCfg(self.num_frames)
            self.radar.initial_frame_sent = False
            start_reply = self.radar.startSensor()
            print(f"Radar: sensorStart retry → {start_reply!r}")
            if b"done" not in (start_reply or b"").lower():
                raise RuntimeError(
                    f"sensorStart was not acknowledged ({start_reply!r}). "
                    "CLI stayed silent, so no LVDS frames will arrive."
                )

        idx = 0
        preview_n = 0
        miss = 0
        writer = None
        f = None
        out_dir: Optional[Path] = None
        meta_written = False

        def _ensure_writer() -> bool:
            nonlocal writer, f, out_dir, meta_written
            if not record_gate.enabled():
                return False
            if writer is not None:
                return True
            out_dir = Path(record_gate.session_dir) / "radar"
            out_dir.mkdir(parents=True, exist_ok=True)
            if not meta_written:
                meta = {
                    "adc_params": _jsonable(self.adc_params),
                    "cfg_params": _jsonable(self.cfg_params),
                    "cli_port": self.cli_port,
                    "data_port": self.data_port,
                }
                (out_dir / "radar_meta.json").write_text(
                    json.dumps(meta, indent=2), encoding="utf-8"
                )
                meta_written = True
            f = (out_dir / "timestamps.csv").open("w", newline="", encoding="utf-8")
            writer = csv.writer(f)
            writer.writerow(["index", "wall_time_iso", "perf_counter_s", "session_rel_s"])
            return True

        def _pop_frame() -> Optional[np.ndarray]:
            have = sum(max(0, len(p) - 10) for p in packet_buf)
            if have < bytes_needed:
                return None
            snap = list(packet_buf)
            raw_u16 = _assemble_dca_packets(snap, bytes_needed)
            # Drop packets whose payload we consumed (by seq).
            used = 0
            remain: list = []
            for p in packet_buf:
                if used < bytes_needed and len(p) > 10:
                    used += len(p) - 10
                    continue
                remain.append(p)
            packet_buf.clear()
            packet_buf.extend(remain)
            if raw_u16.size < bytes_needed // 2:
                return None
            return raw_u16.view(np.int16)

        try:
            while not stop_event.is_set():
                if recv_err:
                    raise RuntimeError(f"UDP receive failed: {recv_err[0]}") from recv_err[0]
                t_end = time.time() + timeout_s
                raw = None
                while time.time() < t_end and not stop_event.is_set():
                    raw = _pop_frame()
                    if raw is not None:
                        break
                    time.sleep(0.01)
                if stop_event.is_set():
                    break
                if raw is None:
                    miss += 1
                    have = sum(max(0, len(p) - 10) for p in packet_buf)
                    if miss in (1, 2, 5) or miss % 10 == 0:
                        print(
                            f"Radar: waiting LVDS "
                            f"(miss={miss}, have={have}/{bytes_needed} B, pkts={len(packet_buf)})"
                        )
                    # Incomplete first/partial frame that never reaches bytes_needed
                    # (UDP gap) would otherwise stall forever at have>0.
                    if 0 < have < bytes_needed and miss >= 3:
                        print(
                            f"Radar: drop incomplete LVDS frame "
                            f"({have}/{bytes_needed} B), resync",
                            flush=True,
                        )
                        packet_buf.clear()
                        have = 0
                    # Sensor never acknowledged, or acknowledged but still no LVDS.
                    # Reconfigure at most twice; then stop instead of spinning forever.
                    if have == 0 and miss in (4, 8):
                        print("Radar: no UDP yet — reconfigure and sensorStart")
                        try:
                            resp = self.radar.stopSensor()
                        except Exception:
                            resp = b""
                        if b"done" not in (resp or b"").lower():
                            try:
                                self._reboot_radar_over_dca()
                            except Exception as exc:
                                print("Radar: AR_RESET during reconfigure failed:", exc)
                        self.radar._configure_radar(self.radar.config)
                        try:
                            self.radar.setFrameCfg(self.num_frames)
                        except Exception:
                            pass
                        try:
                            self.radar.initial_frame_sent = False
                        except Exception:
                            pass
                        packet_buf.clear()
                        retry = self.radar.startSensor()
                        print(f"Radar: sensorStart retry → {retry!r}")
                    if have == 0 and miss >= 12:
                        raise RuntimeError(
                            "No DCA1000 UDP packets after sensorStart. "
                            "CLI did not stay in the demo, or LVDS is not streaming."
                        )
                    continue
                miss = 0
                try:
                    iq = self._frame_raw_to_iq(raw)
                except Exception as exc:
                    print(f"Radar: organize failed: {exc}")
                    packet_buf.clear()
                    continue
                now_perf = time.perf_counter()
                if on_preview is not None:
                    try:
                        on_preview(
                            "radar",
                            {"iq": iq, "adc_params": dict(self.adc_params)},
                        )
                    except Exception as exc:
                        print(f"Radar preview error: {exc}")
                preview_n += 1
                if _ensure_writer() and out_dir is not None and writer is not None and f is not None:
                    np.save(out_dir / f"iq_{idx:06d}.npy", iq)
                    t0 = float(getattr(record_gate, "t0_perf", now_perf) or now_perf)
                    writer.writerow(
                        [
                            idx,
                            datetime.now(timezone.utc).isoformat(),
                            f"{now_perf:.9f}",
                            f"{now_perf - t0:.9f}",
                        ]
                    )
                    f.flush()
                    if on_frame is not None:
                        on_frame(idx)
                    idx += 1
                elif on_frame is not None:
                    on_frame(preview_n - 1)
        finally:
            # sensorStop while UDP is still being read, then drop the reader,
            # then tell the FPGA to stop recording.
            try:
                self._stop_radar_cli()
            finally:
                recv_stop.set()
                thr.join(timeout=2.0)
                if f is not None:
                    f.close()
                self.stop()
        return idx


def _jsonable(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {str(k): _jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_jsonable(v) for v in obj]
    if isinstance(obj, (np.integer, np.floating)):
        return obj.item()
    if isinstance(obj, Path):
        return str(obj)
    return obj


def list_com_ports() -> None:
    import serial.tools.list_ports as lp

    ports = list(lp.comports())
    if not ports:
        print("No COM ports found.")
        return
    print("Available COM ports:")
    for p in ports:
        print(f"  {p.device}: {p.description}")
    print()
    print("For IWR1843BOOST use the XDS110 pair:")
    print("  --cli-port  <Application/User UART>")
    print("  --data-port <Auxiliary Data Port>")


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Capture raw I/Q from IWR1843BOOST + DCA1000EVM (Windows)."
    )
    p.add_argument(
        "--list-ports",
        action="store_true",
        help="List COM ports and exit.",
    )
    p.add_argument(
        "--dry-run",
        action="store_true",
        help="Write synthetic frames under data/radar/ (no hardware stream).",
    )
    p.add_argument(
        "--cli-port",
        default="",
        help="Radar CLI/config COM port (e.g. COM8 = XDS110 Application/User UART).",
    )
    p.add_argument(
        "--data-port",
        default="",
        help="Radar data COM port (e.g. COM9 = XDS110 Auxiliary Data Port).",
    )
    p.add_argument(
        "--frames",
        type=int,
        default=10,
        help="Number of frames to capture (default: 10).",
    )
    p.add_argument(
        "--radar-cfg",
        type=Path,
        default=DEFAULT_RADAR_CFG,
        help="Path to LVDS-enabled radar .cfg",
    )
    p.add_argument(
        "--dca-cfg",
        type=Path,
        default=DEFAULT_DCA_CFG,
        help="Path to DCA1000 cf.json (lvdsMode must be 2 for IWR1843).",
    )
    p.add_argument(
        "--out-dir",
        type=Path,
        default=DEFAULT_OUT_DIR,
        help="Output directory for capture sessions",
    )
    p.add_argument(
        "--host-ip",
        default="192.168.33.30",
        help="Host NIC static IP (DCA1000 default peer).",
    )
    p.add_argument(
        "--dca-ip",
        default="192.168.33.180",
        help="DCA1000 FPGA IP.",
    )
    p.add_argument(
        "--quiet",
        action="store_true",
        help="Less console output.",
    )
    p.add_argument(
        "--preview-cycles",
        type=int,
        default=0,
        help="Repeat the web-UI preview/stop sequence this many times, then exit.",
    )
    p.add_argument(
        "--preview-seconds",
        type=float,
        default=2.5,
        help="How long each --preview-cycles iteration streams before stop.",
    )
    return p


def run_preview_cycles(
    *,
    cycles: int,
    hold_s: float,
    cli_port: str,
    data_port: str,
    radar_cfg: Path,
    dca_cfg: Path,
    host_ip: str,
    dca_ip: str,
    frame_period_ms: float = 200.0,
) -> int:
    """
    Same radar sequence as the web UI, repeated in one process:
    connect → configure → stream_to_session → stop → close, without unplugging.
    """

    class _Gate:
        session_dir = None
        t0_perf = 0.0

        def enabled(self) -> bool:
            return False

    failures = 0
    for i in range(cycles):
        print(f"==== preview cycle {i + 1}/{cycles} ====", flush=True)
        collector = RadarIQCollector(
            cli_port=cli_port,
            data_port=data_port,
            radar_cfg=radar_cfg,
            dca_cfg=dca_cfg,
            host_ip=host_ip,
            dca_ip=dca_ip,
            verbose=False,
        )
        stop = threading.Event()
        frames: list[int] = []
        try:
            collector.connect()
            collector.configure(0, frame_period_ms=frame_period_ms)
            worker = threading.Thread(
                target=collector.stream_to_session,
                kwargs={
                    "stop_event": stop,
                    "record_gate": _Gate(),
                    "on_frame": frames.append,
                },
                name=f"radar-cycle-{i + 1}",
                daemon=True,
            )
            worker.start()
            time.sleep(hold_s)
            stop.set()
            worker.join(timeout=30.0)
            alive = worker.is_alive()
            print(
                f"cycle {i + 1}: frames={len(frames)} stop_returned={not alive}",
                flush=True,
            )
            if alive or not frames:
                failures += 1
        except Exception as exc:
            failures += 1
            print(f"cycle {i + 1} failed: {exc}", flush=True)
            traceback.print_exc()
        finally:
            try:
                collector.close()
            except Exception as exc:
                print(f"cycle {i + 1} close: {exc}", flush=True)
    print(f"preview cycles done: {cycles - failures}/{cycles} ok", flush=True)
    return 0 if failures == 0 else 1


def main(argv: Optional[list[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)

    if args.list_ports:
        list_com_ports()
        return 0

    if args.dry_run:
        collector = RadarIQCollector(
            cli_port=args.cli_port or "DRYRUN",
            data_port=args.data_port or "DRYRUN",
            verbose=not args.quiet,
        )
        try:
            collector.dry_run(args.frames)
            collector.save(args.out_dir)
            return 0
        except Exception:
            traceback.print_exc()
            return 1

    if not args.cli_port or not args.data_port:
        print("Error: --cli-port and --data-port are required (or use --dry-run / --list-ports).")
        list_com_ports()
        return 2

    if args.preview_cycles > 0:
        return run_preview_cycles(
            cycles=args.preview_cycles,
            hold_s=args.preview_seconds,
            cli_port=args.cli_port,
            data_port=args.data_port,
            radar_cfg=args.radar_cfg,
            dca_cfg=args.dca_cfg,
            host_ip=args.host_ip,
            dca_ip=args.dca_ip,
        )

    collector = RadarIQCollector(
        cli_port=args.cli_port,
        data_port=args.data_port,
        radar_cfg=args.radar_cfg,
        dca_cfg=args.dca_cfg,
        host_ip=args.host_ip,
        dca_ip=args.dca_ip,
        verbose=not args.quiet,
    )

    try:
        collector.connect()
        collector.configure(args.frames)
        iq = collector.start()
        if not args.quiet:
            print("I/Q shape:", iq.shape, "dtype:", iq.dtype)
            print("I/Q |mean|:", float(np.mean(np.abs(iq))))
        collector.stop()
        collector.save(args.out_dir)
        return 0
    except Exception:
        traceback.print_exc()
        return 1
    finally:
        collector.close()


if __name__ == "__main__":
    raise SystemExit(main())
