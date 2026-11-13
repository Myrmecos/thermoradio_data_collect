"""
ThermoRadio multi-modal capture UI.

  python ui/main.py
"""

from __future__ import annotations

import queue
import sys
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, scrolledtext, ttk

# Ensure repo root is importable when launched as python ui/main.py
THERMO_ROOT = Path(__file__).resolve().parents[1]
if str(THERMO_ROOT) not in sys.path:
    sys.path.insert(0, str(THERMO_ROOT))

from ui.session import SessionConfig, SessionOrchestrator  # noqa: E402


class CaptureApp(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("ThermoRadio Capture")
        self.geometry("720x560")
        self.minsize(640, 480)

        self._msg_q: queue.Queue = queue.Queue()
        self._orch: SessionOrchestrator | None = None

        self.var_thermal = tk.BooleanVar(value=True)
        self.var_radar = tk.BooleanVar(value=True)
        self.var_rgb = tk.BooleanVar(value=True)
        self.var_depth = tk.BooleanVar(value=True)
        self.var_cli = tk.StringVar(value="COM8")
        self.var_data = tk.StringVar(value="COM9")
        self.var_thermal_port = tk.StringVar(value="COM6")
        self.var_rs_serial = tk.StringVar(value="")
        self.var_radar_cfg = tk.StringVar(value="human5m")
        self.var_rgb_fps = tk.StringVar(value="5")
        self.var_depth_fps = tk.StringVar(value="5")
        self.var_radar_fps = tk.StringVar(value="5")
        self.var_thermal_fps = tk.StringVar(value="4")
        self._hz_track: dict[str, dict] = {
            k: {"t0": None, "n0": 0, "hz": None} for k in ("thermal", "radar", "rgb", "depth")
        }
        self.var_session = tk.StringVar(value="(no session)")

        self.status_vars = {
            "thermal": tk.StringVar(value="idle"),
            "radar": tk.StringVar(value="idle"),
            "rgb": tk.StringVar(value="idle"),
            "depth": tk.StringVar(value="idle"),
        }

        self._build()
        self.after(100, self._poll_queue)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build(self) -> None:
        pad = {"padx": 8, "pady": 4}

        frm_mod = ttk.LabelFrame(self, text="Modalities (default: all)")
        frm_mod.pack(fill="x", **pad)
        ttk.Checkbutton(frm_mod, text="Thermal (MLX90640)", variable=self.var_thermal).grid(
            row=0, column=0, sticky="w", padx=8, pady=2
        )
        ttk.Checkbutton(frm_mod, text="Radar I/Q", variable=self.var_radar).grid(
            row=0, column=1, sticky="w", padx=8, pady=2
        )
        ttk.Checkbutton(frm_mod, text="RGB", variable=self.var_rgb).grid(
            row=0, column=2, sticky="w", padx=8, pady=2
        )
        ttk.Checkbutton(frm_mod, text="Depth", variable=self.var_depth).grid(
            row=0, column=3, sticky="w", padx=8, pady=2
        )

        frm_rates = ttk.LabelFrame(self, text="Frame rates Hz (default 5; thermal 4)")
        frm_rates.pack(fill="x", **pad)
        ttk.Label(frm_rates, text="RGB").grid(row=0, column=0, sticky="e", padx=4)
        ttk.Entry(frm_rates, textvariable=self.var_rgb_fps, width=8).grid(row=0, column=1, sticky="w")
        ttk.Label(frm_rates, text="Depth").grid(row=0, column=2, sticky="e", padx=4)
        ttk.Entry(frm_rates, textvariable=self.var_depth_fps, width=8).grid(row=0, column=3, sticky="w")
        ttk.Label(frm_rates, text="Radar").grid(row=1, column=0, sticky="e", padx=4)
        ttk.Entry(frm_rates, textvariable=self.var_radar_fps, width=8).grid(row=1, column=1, sticky="w")
        ttk.Label(frm_rates, text="Thermal").grid(row=1, column=2, sticky="e", padx=4)
        ttk.Entry(frm_rates, textvariable=self.var_thermal_fps, width=8).grid(
            row=1, column=3, sticky="w"
        )

        frm_ports = ttk.LabelFrame(self, text="Ports / device")
        frm_ports.pack(fill="x", **pad)
        ttk.Label(frm_ports, text="Radar CLI").grid(row=0, column=0, sticky="e", padx=4)
        ttk.Entry(frm_ports, textvariable=self.var_cli, width=10).grid(row=0, column=1, sticky="w")
        ttk.Label(frm_ports, text="Radar data").grid(row=0, column=2, sticky="e", padx=4)
        ttk.Entry(frm_ports, textvariable=self.var_data, width=10).grid(row=0, column=3, sticky="w")
        ttk.Label(frm_ports, text="Thermal COM").grid(row=1, column=0, sticky="e", padx=4)
        ttk.Entry(frm_ports, textvariable=self.var_thermal_port, width=10).grid(
            row=1, column=1, sticky="w"
        )
        ttk.Label(frm_ports, text="RealSense SN (optional)").grid(
            row=1, column=2, sticky="e", padx=4
        )
        ttk.Entry(frm_ports, textvariable=self.var_rs_serial, width=18).grid(
            row=1, column=3, sticky="w"
        )
        ttk.Label(frm_ports, text="Radar cfg").grid(row=2, column=0, sticky="e", padx=4)
        ttk.Combobox(
            frm_ports,
            textvariable=self.var_radar_cfg,
            values=("human5m", "baseline"),
            state="readonly",
            width=16,
        ).grid(row=2, column=1, sticky="w", padx=4, pady=2)

        frm_ctrl = ttk.Frame(self)
        frm_ctrl.pack(fill="x", **pad)
        self.btn_start = ttk.Button(frm_ctrl, text="Start", command=self._on_start)
        self.btn_start.pack(side="left", padx=4)
        self.btn_stop = ttk.Button(frm_ctrl, text="Stop", command=self._on_stop, state="disabled")
        self.btn_stop.pack(side="left", padx=4)
        ttk.Label(frm_ctrl, text="Session:").pack(side="left", padx=(16, 4))
        ttk.Label(frm_ctrl, textvariable=self.var_session).pack(side="left")

        frm_st = ttk.LabelFrame(self, text="Status")
        frm_st.pack(fill="x", **pad)
        for i, key in enumerate(("thermal", "radar", "rgb", "depth")):
            ttk.Label(frm_st, text=f"{key}:").grid(row=i // 2, column=(i % 2) * 2, sticky="e", padx=4)
            ttk.Label(frm_st, textvariable=self.status_vars[key], width=40).grid(
                row=i // 2, column=(i % 2) * 2 + 1, sticky="w", padx=4
            )

        frm_log = ttk.LabelFrame(self, text="Log")
        frm_log.pack(fill="both", expand=True, **pad)
        self.log = scrolledtext.ScrolledText(frm_log, height=14, state="disabled")
        self.log.pack(fill="both", expand=True, padx=4, pady=4)

    def _append_log(self, msg: str) -> None:
        self.log.configure(state="normal")
        self.log.insert("end", msg.rstrip() + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _poll_queue(self) -> None:
        try:
            while True:
                kind, payload = self._msg_q.get_nowait()
                if kind == "log":
                    self._append_log(str(payload))
                elif kind == "status":
                    modality, status, extra = payload
                    frames = extra.get("frames")
                    err = extra.get("error")
                    text = status
                    tr = self._hz_track.get(modality)
                    if tr is not None and frames is not None and status in ("live", "preview", "recording"):
                        now = time.perf_counter()
                        if tr["t0"] is None:
                            tr["t0"] = now
                            tr["n0"] = int(frames)
                        else:
                            dt = now - float(tr["t0"])
                            dn = int(frames) - int(tr["n0"])
                            if dt >= 1.0 and dn >= 0:
                                tr["hz"] = dn / dt
                                tr["t0"] = now
                                tr["n0"] = int(frames)
                    elif tr is not None and status in ("idle", "stopped", "starting", "error"):
                        tr["t0"] = None
                        tr["n0"] = 0
                        tr["hz"] = None
                    if err:
                        text = f"{status}: {err}"
                    else:
                        bits = []
                        if frames is not None:
                            bits.append(f"n={frames}")
                        if tr and tr.get("hz") is not None:
                            bits.append(f"{tr['hz']:.1f} Hz")
                        if bits:
                            text = f"{status}  {'  '.join(bits)}"
                    if modality in self.status_vars:
                        self.status_vars[modality].set(text)
                elif kind == "session":
                    self.var_session.set(str(payload))
                elif kind == "stopped":
                    self.btn_start.configure(state="normal")
                    self.btn_stop.configure(state="disabled")
        except queue.Empty:
            pass
        self.after(100, self._poll_queue)

    def _on_start(self) -> None:
        if self._orch and self._orch.running:
            return
        def _fps(var: tk.StringVar, default: float) -> float:
            try:
                return max(0.1, float(var.get().strip() or default))
            except ValueError:
                return default

        cfg = SessionConfig(
            thermal=bool(self.var_thermal.get()),
            radar=bool(self.var_radar.get()),
            rgb=bool(self.var_rgb.get()),
            depth=bool(self.var_depth.get()),
            radar_cli_port=self.var_cli.get().strip() or "COM8",
            radar_data_port=self.var_data.get().strip() or "COM9",
            radar_cfg=self.var_radar_cfg.get().strip() or "human5m",
            thermal_port=self.var_thermal_port.get().strip() or "COM6",
            realsense_serial=self.var_rs_serial.get().strip(),
            rgb_fps=_fps(self.var_rgb_fps, 5.0),
            depth_fps=_fps(self.var_depth_fps, 5.0),
            radar_fps=_fps(self.var_radar_fps, 5.0),
            thermal_fps=_fps(self.var_thermal_fps, 4.0),
            data_root=THERMO_ROOT / "data",
        )
        if not any((cfg.thermal, cfg.radar, cfg.rgb, cfg.depth)):
            messagebox.showwarning("ThermoRadio", "Select at least one modality.")
            return

        for key in self.status_vars:
            self.status_vars[key].set("idle")

        def on_status(modality: str, status: str, extra: dict) -> None:
            self._msg_q.put(("status", (modality, status, extra)))

        def on_log(msg: str) -> None:
            self._msg_q.put(("log", msg))

        self._orch = SessionOrchestrator(config=cfg, on_status=on_status, on_log=on_log)
        try:
            session = self._orch.start(record=True)
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("ThermoRadio", str(exc))
            self._orch = None
            return

        self._msg_q.put(("session", session))
        self._msg_q.put(("log", f"Recording to {session}"))
        self.btn_start.configure(state="disabled")
        self.btn_stop.configure(state="normal")

    def _on_stop(self) -> None:
        if not self._orch:
            return
        self.btn_stop.configure(state="disabled")
        self._msg_q.put(("log", "Stopping…"))

        def worker() -> None:
            assert self._orch is not None
            self._orch.stop()
            self._msg_q.put(("stopped", None))
            self._msg_q.put(("log", "Stopped."))

        import threading

        threading.Thread(target=worker, daemon=True).start()

    def _on_close(self) -> None:
        if self._orch and self._orch.running:
            if not messagebox.askyesno("ThermoRadio", "Session running. Stop and exit?"):
                return
            self._orch.stop(join_timeout=10.0)
        self.destroy()


def main() -> int:
    app = CaptureApp()
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
