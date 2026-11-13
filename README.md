# ThermoRadio

Multi-modal data collection for **mmWave radar (I/Q)**, Intel RealSense (RGB/depth), and MLX90640 (thermal).

A Tkinter control UI starts/stops selected modalities in parallel into a shared session folder under [`data/`](data/).

## Project layout

```
ThermoRadio/
  data/                    # captures (gitignored)
    YYYYMMDD_HHMMSS/       # multi-modal UI sessions
  ui/
    main.py                # Tkinter Start/Stop control panel
    session.py             # SessionOrchestrator + session folders
    preview.py             # Live JPEG preview hub / render helpers
  web/
    app.py                 # FastAPI + WebSocket live preview server
    static/                # Web UI (HTML/CSS/JS)
  radar/
    collect.py             # I/Q capture CLI + continuous stream API
    visualize.py
    configs/
    vendor/pyRadar/
  realsense/
    collect.py             # batch + continuous RGB/depth
  thermal/
    collect.py             # stub until ESP firmware streams MLX90640
  requirements.txt
  README.md
```

## Multi-modal UI

### Web UI (live previews)

```powershell
cd C:\Users\etmph\Desktop\ThermoRadio
.\.venv\Scripts\python.exe -m pip install fastapi "uvicorn[standard]"
.\.venv\Scripts\python.exe web\app.py
```

Open **http://127.0.0.1:8765** — same Start/Stop + modality controls as the desktop UI, plus live panes for RGB, depth (colormap), radar I/Q (time-domain + range FFT), and thermal (status placeholder until firmware).

**Live:** **Start preview** streams selected modalities to the panes without saving. **Start recording** writes `data/YYYYMMDD_HHMMSS/` from that moment (works from idle or while previewing). **Stop** ends both.

**Replay:** choose a prior session, then Play / Pause / scrub. Live and replay are mutually exclusive.

Per-modality **frame rates (Hz)** default to **5** for RGB/depth/radar (aligned with the radar `.cfg` 200 ms period). RGB/depth are software-throttled from the RealSense stream; radar overrides `frameCfg` periodicity (`1000/radar_fps` ms, clamped ≥ 50 ms).

**Radar profile** (web / Tk): default **`human5m`** (`radar/configs/iwr1843_lvds_human5m.cfg`, ~3.9 cm / \(v_\max\)~1.5 m/s). Switch to **`baseline`** for the original `iwr1843_lvds.cfg`. Written into `session.json` as `radar_cfg` / `radar_cfg_path`.

### Desktop Tkinter UI

```powershell
.\.venv\Scripts\python.exe ui\main.py
```

- Checkboxes: **Thermal**, **Radar I/Q**, **RGB**, **Depth** (all on by default).
- **Start** / **Stop** run selected modalities on separate threads.
- Radar COM defaults: CLI `COM8`, data `COM9`. Thermal port default: `COM3`.
- Status lines show idle / starting / recording / error / not_ready + frame counts.
- Thermal is selectable but reports **not ready** until ESP32 firmware streams framed MLX data; other modalities are not blocked.

### Session layout

Each Start creates `data/YYYYMMDD_HHMMSS/` with only the selected modality folders:

```text
data/20261030_131500/
  session.json          # selected modalities, t0_wall / t0_perf, per-modality status
  radar/
    iq_000000.npy
    timestamps.csv
    radar_meta.json
  rgb/
    000000.png
    timestamps.csv
  depth/
    000000.png
    timestamps.csv
  thermal/              # status.json when device/firmware not ready
```

`timestamps.csv` columns:

```text
index,wall_time_iso,perf_counter_s,session_rel_s
```

Align modalities offline using `session_rel_s` (relative to `t0_perf` in `session.json`) or wall time.

## Hardware overview

| Link | Role |
|------|------|
| IWR1843 USB → PC | UART: send radar `.cfg`, start/stop sensor |
| IWR1843 LVDS ribbon → DCA1000 | Raw ADC samples leave the radar |
| DCA1000 Ethernet → PC | UDP packets carrying I/Q to the host |
| RealSense USB3 → PC | RGB + depth |
| ESP32-S3 USB → PC | Thermal serial (firmware required) |

Default DCA1000 network: host **192.168.33.30**, DCA **192.168.33.180**, UDP **4096** / **4098**.

## Prerequisites (Windows)

1. **Radar firmware**: mmWave SDK out-of-box demo on IWR1843 (UniFlash).
2. **SOP functional mode**: SOP\[2:0\] = **001** (SOP0 ON only).
3. **Cabling**: radar USB, LVDS ribbon, DCA Ethernet; DCA power typically **RADAR_5V_IN**.
4. **Ethernet**: static IP **192.168.33.30**, firewall allows UDP from the DCA.
5. **COM ports**: XDS110 Application/User UART → CLI; Auxiliary Data Port → data (often COM8 / COM9).
6. **RealSense**: USB3 cable/port; `pyrealsense2` installed.
7. **Thermal**: flash [`thermal/TaTo_Onboard_L7`](thermal/TaTo_Onboard_L7) to the ESP32-S3 (UART **COM6**, **921600** baud). See [thermal/README.md](thermal/README.md).

```powershell
.\.venv\Scripts\python.exe radar\collect.py --list-ports
```

## Install

```powershell
cd C:\Users\etmph\Desktop\ThermoRadio
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip setuptools
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
# Optional faster UDP receiver:
.\.venv\Scripts\python.exe -m pip install .\radar\vendor\pyRadar\fpga_udp
```

If `Activate.ps1` is blocked by execution policy, keep using `.\.venv\Scripts\python.exe` directly.

Details: [radar/vendor/README.md](radar/vendor/README.md). Upstream: [gaoweifan/pyRadar](https://github.com/gaoweifan/pyRadar) (MIT).

## Per-modality CLI (still supported)

### Radar I/Q

```powershell
.\.venv\Scripts\python.exe radar\collect.py --cli-port COM8 --data-port COM9 --frames 5
.\.venv\Scripts\python.exe radar\collect.py --dry-run --frames 3
```

Outputs go to `data/radar/capture_<UTC>/` (`adc_raw.bin`, `iq.npy`, `metadata.json`).

Configs: [`radar/configs/iwr1843_lvds.cfg`](radar/configs/iwr1843_lvds.cfg), [`radar/configs/dca1000_cf.json`](radar/configs/dca1000_cf.json).

### Visualize radar captures

```powershell
.\.venv\Scripts\python.exe radar\visualize.py
.\.venv\Scripts\python.exe radar\visualize.py --session data\radar\capture_20261030T024023Z --frame 0 --save-fig data\radar\preview.png --no-show
```

### RealSense

```powershell
.\.venv\Scripts\python.exe realsense\collect.py --frames 30
```

Batch outputs go under `data/realsense/`. Continuous RGB/depth writing is used by the UI via `RealSenseCollector.stream_to_session`.

## API sketch

```python
from ui.session import SessionConfig, SessionOrchestrator

orch = SessionOrchestrator(
    SessionConfig(thermal=True, radar=True, rgb=True, depth=True)
)
session = orch.start()
# ... later ...
orch.stop()
```

## Common failures

| Symptom | Likely cause |
|---------|----------------|
| `bind` / socket error | Wrong host IP, or mmWave Studio still holding 4096/4098 |
| No FPGA response | Cable, IP, power, firewall |
| CLI only echoes (no `Done`) | Wrong SOP / not demo firmware |
| Empty / zero I/Q | LVDS off in `.cfg`, or `lvdsMode` ≠ 2 |
| UDP timeout | LVDS ribbon / DCA stream; check receiver start order |
| RealSense not found | Use USB3 cable/port |
| Thermal `not_ready` | Empty ESP flash or no framed MLX protocol yet |
