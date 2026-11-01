# Thermal / onboard ToF (TaTo)

Firmware source: [`TaTo_Onboard_L7/`](TaTo_Onboard_L7/) (also `TaTo_Onboard_L7.zip`).

ESP32-S3 reads **MLX90640** (24×32 °C) + **VL53L7CX** (8×8×3 ToF) and streams newline JSON over USB UART at **921600** baud.

## Flash (required)

If serial at 115200 shows `invalid header: 0xffffffff`, the flash is empty — upload the sketch.

ESP32-S3 note: upload uses the **CP210x UART** (COM6). Firmware must print on **UART0**, not native USB-CDC. This repo’s `platformio.ini` sets `ARDUINO_USB_CDC_ON_BOOT=0` and `main.cpp` writes JSON to that UART.

```powershell
cd C:\Users\etmph\Desktop\ThermoRadio\thermal\TaTo_Onboard_L7
# Full path if pio is not on PATH:
#   & "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"
pio run -t upload -e esp32-s3-devkitc-1 --upload-port COM6
pio device monitor -b 921600 --port COM6
```

You should see `TaTo_Onboard_L7 boot`, then `MLX9064x connected`, `VL53L7CX skipped (ENABLE_TOF=0)`, `TaTo streaming`, then JSON lines with `"temperature"`.

Note: VL53L7CX `init_sensor()` can hang on this hardware, so the ThermoRadio build sets **`ENABLE_TOF=0`** (thermal-only). Set `#define ENABLE_TOF 1` in `src/main.cpp` when ToF is working.

I2C in firmware: `Wire.begin(4, 5)` (SDA=4, SCL=5). Default USB UART on this PC: **COM6** (CP210x).

## Host capture

`thermal/collect.py` is used by the session UI. Each saved frame:

| File | Contents |
|------|----------|
| `frame_XXXXXX.npy` | `float32` temperature, shape `(24, 32)` |
| `tof_XXXXXX.npz` | `distance`, `reflectance`, `target_status` (when present) |
| `timestamps.csv` | wall / perf / session-relative times |
| `status.json` | probe result + rates |

## Protocol note

Firmware builds arrays as `[a,b,c,]` (trailing commas). The host strips those before `json.loads`.
