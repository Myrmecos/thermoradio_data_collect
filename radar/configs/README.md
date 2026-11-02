# Radar configs (IWR1843 + DCA1000)

| File | Role |
|------|------|
| [`iwr1843_lvds.cfg`](iwr1843_lvds.cfg) | Chirp / frame / demo CLI sent to the IWR1843 over UART |
| [`dca1000_cf.json`](dca1000_cf.json) | DCA1000 Ethernet capture settings (raw LVDS → PC) |

ThermoRadio records **raw ADC I/Q** via the DCA1000. On-device CFAR / AoA / FOV commands mainly affect the SDK **demo UART point cloud**, not the shape of the LVDS cube — except that `profileCfg` / `chirpCfg` / `frameCfg` / `channelCfg` / `adc*` / `lvdsStreamCfg` define what is sampled and streamed.

---

## Current sensing goal

Human sensing roughly **0.5–5 m**:

- Max range from chirp: \(R_\max = c \cdot f_s / (2 \cdot S)\)
- With `freqSlopeConst=60` MHz/µs, `digOutSampleRate=2000` ksps → **\(R_\max \approx 5.0\) m**
- Range resolution with 64 samples → **~7.8 cm**
- Soft gate near range in processing if you want a hard 0.5 m floor; `cfarFovCfg` also sets 0.5–5.0 m for the demo detector

---

## `iwr1843_lvds.cfg` — command reference

Lines starting with `%` are comments. Commands follow TI mmWave SDK CLI (xWR18xx, SDK 03.06 style).

### Session control

| Command | Fields | Meaning |
|---------|--------|---------|
| `sensorStop` | — | Stop RF / framing before reconfig |
| `flushCfg` | — | Clear previous config in the firmware |
| `sensorStart` | — | Apply config and start chirping |

### Data path / RF enable

| Command | Fields | Meaning |
|---------|--------|---------|
| `dfeDataOutputMode` | `1` | Frame-based chirps (normal demo mode) |
| `channelCfg` | `rxMask txMask cascading` | `15` = RX0–3 on; `7` = TX0–2 on (3 TX × 4 RX); `0` = non-cascaded |
| `adcCfg` | `numBits outputFormat` | `2` = 16-bit; `1` = complex output |
| `adcbufCfg` | `subFrameIdx adcOutputFmt sampleSwap iqSwap chanInterleave` | `-1` all subframes; `0` complex; `1` sample swap on; `1` I/Q swap; `1` channel interleaved — must match DCA / host unpack |
| `lowPower` | `adcMode …` | `0 0` = regular power (not low-power ADC mode) |

### Chirp profile (`profileCfg`) — **sets range**

```
profileCfg <id> <startFreq_GHz> <idleTime_us> <adcStartTime_us> <rampEndTime_us>
           <txOutPower> <txPhaseShifter> <freqSlope_MHz_per_us> <txStartTime_us>
           <numAdcSamples> <digOutSampleRate_ksps> <hpf1> <hpf2> <rxGain_dB>
```

| Field | This file | Notes |
|-------|-----------|--------|
| `id` | `0` | Profile index referenced by chirps |
| `startFreq_GHz` | `77` | Start of ramp (77 GHz band) |
| `idleTime_us` | `974` | Idle between ramps (affects max velocity / frame time) |
| `adcStartTime_us` | `7` | Delay from ramp start before ADC |
| `rampEndTime_us` | `40` | Must cover `adcStart + numSamples/fs` (+ margin). With 64 @ 2000 ksps, ADC window ≈ 32 µs → 7+32 &lt; 40 OK |
| `txOutPower` / `txPhaseShifter` | `0` `0` | Default power / phase |
| **`freqSlope_MHz_per_us`** | **`60`** | Chirp slope \(S\). Lower → larger \(R_\max\). Was `100` (~3 m max) |
| `txStartTime_us` | `1` | TX enable timing |
| **`numAdcSamples`** | **`64`** | Range FFT length \(N\). More samples → finer \(\Delta R\) (same \(R_\max\)) |
| **`digOutSampleRate_ksps`** | **`2000`** | ADC rate \(f_s\). Higher → larger \(R_\max\) for fixed \(S\) |
| `hpf1` / `hpf2` | `0` `0` | HPF corner indices (0 = lowest) |
| `rxGain_dB` | `30` | RX gain |

Useful formulas (complex IQ):

- Bandwidth \(B \approx S \cdot (N / f_s)\)
- \(\Delta R = c / (2B)\)
- \(R_\max = c \cdot f_s / (2S)\)

### Chirps & frame

| Command | Fields | Meaning |
|---------|--------|---------|
| `chirpCfg` | `startIdx endIdx profile idle forcePhase startFreq slope txEnable` | One chirp definition. Three lines: TX0 (`txEnable=1`), TX1 (`4`), TX2 (`2`) for TDM-MIMO |
| `frameCfg` | `chirpStart chirpEnd numLoops numFrames periodicity_ms trigger triggerDelay` | Chirps `0..2`, **32** loops → 32×3 = 96 chirps/frame; `0` = infinite frames; **200** ms period (5 Hz) unless UI overrides; hardware trigger off |

### On-device demo processing (UART / visualizer)

These do **not** change raw LVDS sample count; they shape the SDK’s detected-object output.

| Command | Meaning |
|---------|---------|
| `guiMonitor` | What the demo exports over UART (detected objects, range profile, …) |
| `cfarCfg` | CFAR in range (first line) and Doppler (second): noise window, guard, threshold, etc. |
| `multiObjBeamForming` | Extra peaks in angle spectrum (`0.5` = relative threshold) |
| `clutterRemoval` | `0` = off static clutter filter; `1` = on (helps reject fixed furniture) |
| `calibDcRangeSig` | DC / close-range antenna coupling calibration |
| `extendedMaxVelocity` | Velocity disambiguation assist |
| `compRangeBiasAndRxChanPhase` | Range bias (m) + RX channel phase/amp compensation (identity here) |
| `measureRangeBiasAndRxChanPhase` | `0` = don’t run bias measurement; next values are for a calib procedure |
| `CQRxSatMonitor` / `CQSigImgMonitor` / `analogMonitor` | Chirp quality / saturation monitors |
| `aoaFovCfg` | Azimuth / elevation angle FOV (deg): here ±90° |
| **`cfarFovCfg`** | **Range FOV** (`procDirection=0`): **0.5–5.0 m**; Doppler FOV (`1`): ±0.32 m/s |
| `calibData` | Save/restore calibration blob (`0 0 0` = none) |

### LVDS streaming

| Command | Fields | Meaning |
|---------|--------|---------|
| `lvdsStreamCfg` | `subFrameIdx header dataFmt swSession` | `0` = no header; **`1` = ADC data**; `0` = continuous. Required for DCA1000 raw capture |

---

## `dca1000_cf.json`

Passed to the DCA1000 CLI / pyRadar FPGA config:

| Key | This file | Meaning |
|-----|-----------|--------|
| `dataLoggingMode` | `raw` | Raw ADC samples (not processed objects) |
| `dataTransferMode` | `LVDSCapture` | Capture from radar LVDS |
| `dataCaptureMode` | `ethernetStream` | Stream to host over Ethernet |
| `lvdsMode` | `2` | DCA LVDS mode (must match EVM HW) |
| `dataFormatMode` | `3` | Bit / lane packing expected by the capture stack |
| `packetDelay_us` | `25` | Gap between UDP packets (raise if you drop packets) |

Host unpack assumes the radar `adcbufCfg` / IQ layout described above. Changing `numAdcSamples`, TX/RX counts, or chirp loops changes cube shape — keep `collect.py` / UI in sync (they re-read the `.cfg` on configure).

---

## How to retune range later

1. Pick target \(R_\max\) → choose pair \((S, f_s)\) with \(R_\max = c f_s / (2S)\).
2. Keep `rampEndTime_us` ≥ `adcStartTime_us + numAdcSamples / (digOutSampleRate_ksps × 1e-3)` (+ a few µs).
3. Optionally raise `numAdcSamples` for finer bins (same max range).
4. Set `cfarFovCfg -1 0 <min_m> <max_m>` if you use the demo detector.
5. For raw I/Q human sensing, also discard range bins outside 0.5–5 m in software.
