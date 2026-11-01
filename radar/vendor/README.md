# Vendored dependencies

## pyRadar

Source: [gaoweifan/pyRadar](https://github.com/gaoweifan/pyRadar) (MIT License)

Used for:
- `mmwave/` — UART radar config (`TI`) and DCA1000 Ethernet control / ADC organize (`DCA1000`)
- `fpga_udp/` — pybind11 C++ UDP receiver for high-rate DCA1000 packets on Windows

### Install `fpga_udp` (Windows, optional but recommended)

ThermoRadio’s collector works without this extension (pure-Python UDP). Build `fpga_udp` for lower packet loss on longer captures.

Prerequisites (from upstream README):
1. [Microsoft C++ Build Tools](https://visualstudio.microsoft.com/visual-cpp-build-tools/) with "Desktop development with C++"
2. [FTDI D2XX drivers](https://ftdichip.com/drivers/d2xx-drivers/) — install INF, copy `amd64\ftd2xx64.dll` to `C:\Windows\System32\` as `ftd2xx.dll`

Then from the ThermoRadio repo root (with venv active):

```powershell
python -m pip install --upgrade pip setuptools pybind11
python -m pip install .\radar\vendor\pyRadar\fpga_udp
```

Python packages `numpy`, `pyserial`, and `matplotlib` are listed in the repo root `requirements.txt`.

### Local patches vs upstream

- `mmwave/__init__.py` — does not import DSP modules by default (avoids hard scipy dependency for capture).
- `mmwave/dataloader/adc.py` / `radars.py` — `fpga_udp` import is optional.
