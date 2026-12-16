# DTX Controller — v2.2

Production-grade UAV Wi-Fi Radio Control & MAVLink Telemetry Transceiver system by **Dronacharya (Optronics Group)** for **Seeed Studio XIAO ESP32-S3** + **Radiolink MiniPix (`TELEM2`)**.

![DTX Controller Updated Architecture](docs/dtx_architecture.png)

---

## Key Features & v2.2 Upgrades

- **Guided Takeoff + 20 Hz Velocity Control + Live Loiter Toggling:**
  - Defaults to `GUIDED (4)` with 1-tap `TAKEOFF` (2.0 m climb guard) and 20 Hz `SET_POSITION_TARGET_LOCAL_NED` velocity stick control (`vx, vy, vz, yaw_rate`).
  - Tap **`LOITER`** anytime (`LOITER • ON` ↔ `LOITER`) for bumpless mid-air switching between `LOITER` (manual `50 Hz RC_CHANNELS_OVERRIDE`) and `GUIDED`.
- **All 2-Way Tactical Switches:**
  - `TAKEOFF` (Blue), `LAND` (Red), `RTL` (Red), `LOITER` (Navy/Orange), and `ARM / DISARM` (1st tap soft disarm; 2nd tap within 3 s or throttle-down sends Force Disarm `21196`).
- **Physical Safety RC Priority (No Lockout):**
  - ESP32 releases `RC_CHANNELS_OVERRIDE` (`0` on CH1–CH4) when idle, in `GUIDED`, after failsafe `RTL`, or if the safety pilot flips their physical RC mode switch (`SAFETY RC TAKEOVER`).
- **Zero Offline / Reconnect Command Replay:**
  - Buttons are blocked when Wi-Fi is not `LIVE`, pending queues clear on disconnect/connect, and a `1.5 s` heartbeat watchdog catches silent drops fast.
- **20+ m Wi-Fi Stability Upgrades:**
  - `HT20` (`20 MHz`) SoftAP (`DTX_CONTROLLER_LINK` / `dtx12345`, Ch `1`), `802.11 b/g/n` graceful fallback, `30 s` inactive keepalive, `18.5 dBm` brownout-safe TX power, Android `WIFI_MODE_FULL_LOW_LATENCY` `WifiLock`, and safe `NetworkCallback` binding.
- **Tuned Controls & Official App UI:**
  - Borderless adaptive `DRONACHARYA` launcher icon, `SPEED` labels (`SLOW 2.0 m/s`, `NORMAL 3.5 m/s`, `SPORT 5.0 m/s`), `-100..+100 µs` trims, `QGC / MP CALIBRATION (100% RAW)`, `SERVO OPEN/CLOSE`, `MSG` error log, and custom HUD layout editor.

---

## Repository Structure

| Folder / File | Purpose |
|---|---|
| [`firmware/`](firmware/) | Complete PlatformIO project (`platformio.ini`, `src/main.cpp`, `data/index.html`, `data/app.js`) |
| [`firmware/DTX_Controller_ArduinoIDE/`](firmware/DTX_Controller_ArduinoIDE/) | Ready-to-open Arduino IDE sketch (`.ino` + `data/`) |
| [`firmware_binaries/`](firmware_binaries/) | Pre-compiled ESP32-S3 binaries (`bootloader.bin`, `partitions.bin`, `boot_app0.bin`, `firmware.bin`, `littlefs.bin`) + [Flash Instructions](firmware_binaries/FLASH_INSTRUCTIONS.md) |
| [`mobile_app/`](mobile_app/) | Complete Flutter Android app source (`lib/main.dart`, `MainActivity.kt`, adaptive launcher icons) |
| [`docs/DTX_Controller_PreLaunch_Test_Checklist.xlsx`](docs/DTX_Controller_PreLaunch_Test_Checklist.xlsx) | Bench Test, Flight Test, and `v2.2 Upgrades` QA workbook |
| [`docs/dtx_architecture.png`](docs/dtx_architecture.png) | Updated v2.2 system architecture diagram |

---

## Android APK Download

Download **`DTX_Controller_v2.2.apk`** directly from the **[v2.2.0 GitHub Release](../../releases/tag/v2.2.0)**.

---

## Hardware Wiring (Seeed Studio XIAO ESP32-S3 ↔ MiniPix `TELEM2`)

| XIAO ESP32-S3 | Radiolink MiniPix `TELEM2` | Notes |
|---|---|---|
| `D6` (`GPIO 43` TX) | `RX` | UART1 115200 / 57600 auto-baud |
| `D7` (`GPIO 44` RX) | `TX` | MAVLink v2 |
| `5V` | Dedicated `5V` BEC (recommended) | Avoid weak FC 5V rail brownouts; share common `GND` |
| `GND` | `GND` | Common ground |
| U.FL RF Port | 2.4 GHz External Antenna | Attach antenna before powering on |
