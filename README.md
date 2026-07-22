# Multi-Channel Modbus RTU Temperature Logger

A generalized, cross-platform desktop application for multi-channel temperature
data acquisition over Modbus RTU (RS-485). Supports real-time serial collection
and offline file-based sampling with encoding auto-detection.

## Features

- **Modbus RTU (RS-485)** — real-time temperature reading from supported instruments
- **Configurable Register Map** — set `REG_START`, `CHANNEL_COUNT`, `TEMP_SCALE`, `REG_COLD` in source to match your hardware
- **Dual-Tab Interface** — Live Collection and File Sampling side by side
- **Drag-and-Drop TXT Files** — drop a data file into the UI for interval-based sampling
- **Encoding Auto-Detection** — automatically handles UTF-8-SIG, GBK, GB18030, and Latin-1 encoded data files
- **Recording** — capture live readings at configurable intervals (1-1440 minutes)
- **Export** — save sampled or recorded data as structured TXT files
- **Dark Theme** — Fusion-style dark UI

## Quick Start

### Requirements

- Python 3.9+
- PySide6 (`pip install PySide6`)
- pymodbus (`pip install pymodbus`)
- pyserial (`pip install pyserial`)

### Install Dependencies

```bash
pip install PySide6 pymodbus pyserial
```

### Run

```bash
python modbus_temp_logger.py
```

### Standalone Executable

A pre-built Windows executable is available in the releases.

## Configuration

Edit the constants at the top of `modbus_temp_logger.py` to match your Modbus instrument:

```python
REG_START      = 0      # Starting holding register address (0-based)
CHANNEL_COUNT  = 8      # Number of temperature channels
TEMP_SCALE     = 10     # Divisor: raw_value / TEMP_SCALE = °C
REG_COLD       = 8      # Cold junction temperature register offset
```

## Data Format

Live records and exports follow this format:

```
YYYY-MM-DD HH:MM:SS,CH1_TEMP,CH2_TEMP,...,CHN_TEMP,COLD_JUNCTION_TEMP
```

## Project Structure

```
multi-channel-modbus-logger/
├── modbus_temp_logger.py   # Main application
├── data/                   # Default data output directory
├── README.md
├── LICENSE
└── .gitignore
```

## License

MIT License — see [LICENSE](LICENSE) for details.
