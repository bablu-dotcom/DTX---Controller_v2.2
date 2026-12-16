# Flashing Pre-Compiled XIAO ESP32-S3 Binaries (`v2.2`)

You can flash without compiling using **`esptool`** (or any ESP Web Flasher / Espressif Flash Download Tool) at the exact flash offsets below:

| File | Flash Offset | Purpose |
|---|---|---|
| `bootloader.bin` | `0x0000` | ESP32-S3 bootloader |
| `partitions.bin` | `0x8000` | 8 MB partition table |
| `boot_app0.bin` | `0xE000` | OTA data boot partition |
| `firmware.bin` | `0x10000` | DTX Controller v2.2 firmware |
| `littlefs.bin` | `0x670000` | Web UI assets (`/index.html`, `/app.js`) |

### Command-Line (`esptool`) Example (Replace `COM28` with your port)

```bash
esptool --chip esp32s3 --port COM28 --baud 460800 write_flash -z \
  0x0000 bootloader.bin \
  0x8000 partitions.bin \
  0xE000 boot_app0.bin \
  0x10000 firmware.bin \
  0x670000 littlefs.bin
```

### Or Compile & Upload with PlatformIO

```bash
cd ../firmware
pio run -t upload
pio run -t uploadfs
```

### Or Compile with Arduino IDE

1. Open `firmware/DTX_Controller_ArduinoIDE/DTX_Controller_ArduinoIDE.ino`.
2. Select Board: **XIAO_ESP32S3** (`Tools -> USB CDC On Boot: Enabled`).
3. Install libraries: `ESPAsyncWebServer`, `AsyncTCP`, `MAVLink`.
4. Upload sketch + upload `data/` folder using the ESP32 LittleFS uploader plugin.
