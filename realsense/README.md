# RealSense collector

Captures aligned **RGB + depth** from Intel RealSense (tested target: **D455**).

## Requirements

- USB **3.0+ data** cable into a USB3 port (often blue)
- `pyrealsense2` (see repo `requirements.txt`)
- Optional: [Intel RealSense Viewer](https://github.com/IntelRealSense/librealsense/releases) if Windows does not enumerate the camera

## Usage

```powershell
cd C:\Users\etmph\Desktop\ThermoRadio
.\.venv\Scripts\python.exe realsense\collect.py --list-devices
.\.venv\Scripts\python.exe realsense\collect.py --frames 30
```

Outputs go to `data/realsense/capture_<UTC>/`:

| Path | Contents |
|------|----------|
| `color/00000.png` … | BGR color frames |
| `depth/00000.png` … | uint16 depth (raw units) |
| `color.npy` / `depth.npy` | stacked arrays |
| `preview.png` | color \| colorized depth |
| `metadata.json` | device, scale, shapes |

Depth in meters: `depth_m = depth_raw.astype(float) * depth_scale_m` (from metadata).
