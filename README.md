# ESP32-S3 HLK-LD2450 Radar Display

Real-time mmWave radar visualization for the **ESP32-S3**, **HLK-LD2450** 24 GHz tracking radar, and a **3.5" 480×320 SPI LCD**.

## Features

- **Multi-target tracking (up to 3 targets):** Sends the LD2450 multi-target tracking configuration sequence on boot (`0x00FF` → `0x0090` → `0x00FE`), tolerates brief single-frame dropouts with a 5-frame hold, clamps transient speed spikes, and smooths active target coordinates.
- **Full-screen radar UI:** Removes both the top status bar and the bottom coordinate cards, expanding the 120° forward sector (`2M`, `4M`, `6M` range arcs) across the display with solid red enemy target dots.
- **Expanding pulse animation:** Replaces the back-and-forth sweep line with an expanding pulse arc radiating from the sensor origin to the 6 m boundary every 2.4 seconds.
- **Optimized refresh rate:** Runs SPI2 at `40 MHz` with `32 KB` transfer chunks, precomputed trig lookup tables for `±60°` arcs/spokes, and rate-limited serial logging (`250 ms`).
- **Zero third-party dependencies:** Self-contained SPI display driver, 5×7 ASCII font, framebuffer primitives, and LD2450 binary frame parser.

## Project Structure

```text
.
├── CMakeLists.txt          # Root ESP-IDF project file
├── sdkconfig.defaults      # Default ESP32-S3 target & 240 MHz CPU config
├── .gitignore              # Ignores build artifacts and local config
├── README.md
└── main/
    ├── CMakeLists.txt      # Component registration
    └── main.c              # Firmware source (LCD driver, LD2450 parser, UI)
```

## Hardware & Pinout

### HLK-LD2450 Radar (UART1 @ 256000 baud)

| Radar Pin | ESP32-S3 GPIO | Notes |
| --- | --- | --- |
| TX | GPIO 38 | Radar TX → ESP32-S3 RX |
| RX | GPIO 40 | ESP32-S3 TX → Radar RX |

### 3.5" 480×320 SPI LCD (SPI2 @ 40 MHz)

| LCD Pin | ESP32-S3 GPIO |
| --- | --- |
| SCLK (SCL) | GPIO 4 |
| MOSI (SDA) | GPIO 6 |
| CS | GPIO 10 |
| DC | GPIO 17 |
| RST | GPIO 15 |
| BL (Backlight) | GPIO 11 |

## Requirements

- **ESP-IDF v5.2+** (uses `esp_driver_gpio`, `esp_driver_spi`, `esp_driver_uart`, `heap`, and `m`)
- Target board: **ESP32-S3** (example serial port: `COM5`)

## Getting Started

### Initialize Git Repository

```powershell
git init
git add .
git commit -m "Initial ESP-IDF radar display project"
```

### Build, Flash, and Monitor

Open an **ESP-IDF PowerShell / Command Prompt** in this directory:

```powershell
idf.py set-target esp32s3
idf.py build
idf.py -p COM5 flash monitor
```

Press `Ctrl+]` to exit the serial monitor.

## Multi-Target Tracking Notes

- On startup, `radar_enable_multi_target()` sends the LD2450 enable-config, multi-target tracking (`0x0090`), and end-config commands over UART1 so the sensor never stays stuck in single-target mode.
- `parse_targets()` requires `TARGET_MIN_HITS` (`2`) consecutive valid frames before showing a new target, and holds active targets for up to `TARGET_HOLD_FRAMES` (`5`) missed frames to suppress flicker when tracking multiple people.
- **Near-field RF reflection filtering:**
  - Hard blind zone within `NEAR_FIELD_BLIND_MM` (`250 mm`) ignores antenna self-coupling and enclosure reflections right in front of the module.
  - Stationary ghost suppression within `NEAR_FIELD_STATIC_MM` (`600 mm`) ignores newly appearing targets with `|speed| <= NEAR_FIELD_STATIC_SPD_CM_S` (`10 cm/s`), while still letting a person who walks in and stops remain tracked.
  - *Physical tip:* Keep the LD2450 antenna face clear of the LCD's metal backing, ribbon cable, and nearby desk/wall surfaces; a thin plastic radome (not metal/carbon) spaced a few mm away helps reduce near-field ghosts.
- **2D constant-velocity Kalman filter (`kf1d_t` for X and Y):**
  - Smooths noisy mmWave positions using `KF_MEAS_VAR` (`6400`, ~80 mm std dev) and `KF_ACCEL_VAR` (`250000`, ~500 mm/s²).
  - Performs **predict-only coasting** with velocity damping (`KF_COAST_VEL_DAMP = 0.85`) during short dropouts so active tracks move smoothly through brief interruptions.
  - Re-initializes automatically if a target slot jumps by more than `KF_RESET_JUMP_MM` (`1200 mm`) (e.g., when the sensor reassigns a slot to another person).
- **Stationary jitter deadband:**
  - Keeps updating the Kalman filter internally, but only moves the displayed dot (`disp_x_mm` / `disp_y_mm`) when displacement exceeds `DISPLAY_DEADBAND_MM` (`60 mm`) or Doppler speed exceeds `DISPLAY_MOVE_SPD_CM_S` (`15 cm/s`).
  - Gently damps velocity (`0.7×`) when a target is stationary within the deadband so dots sitting still stay locked in place.
- Acceptance bounds are slightly relaxed (`y > 0`, `x² ≤ 4y²` ≈ ±63.4°, range ≤ 6.5 m) to reduce edge dropouts. Speed readings are clamped to `±1000 cm/s` instead of dropping the slot.
- Target dots outside 6.0 m are clamped to the 6 m boundary arc on the display, while the cards and serial logs still report the raw coordinates.
- If no valid radar frame is received for `500 ms`, all target slots are cleared.
