# `zzdds-pico-camera-demo`

Native `zzdds` camera demo targeting **Raspberry Pi Pico 2 W** (RP2350 Cortex-M33 + CYW43439 Wi-Fi + MicroZig + `zzdds-microzig`) with an **ArduCam Mega 3MP SPI (`B0400`)** camera module streaming `zzdds_demo::CameraFrame` JPEGs to a Python MJPEG host viewer.

## Hardware Wiring (RP2350 `SPI0`, Mode 0 @ 4 MHz)

| ArduCam Mega (`B0400`) | Pico 2 W Pin | Function |
| --- | --- | --- |
| `VCC` | `3V3(OUT)` (Pin 36) | 3.3 V |
| `GND` | `GND` (Pin 38) | Ground |
| `CS` | `GP17` (Pin 22) | Manual GPIO CS (active low) |
| `SCK` | `GP18` (Pin 24) | `SPI0 SCK` |
| `MOSI` | `GP19` (Pin 25) | `SPI0 TX` |
| `MISO` | `GP16` (Pin 21) | `SPI0 RX` |

## Build & Run Commands (Zig 0.17.1)

### 1. Host unit tests (JPEG marker-aware validation & ArduCam Mega SPI driver)
```bash
zig build test
```

### 2. M2b Standalone ArduCam Mega SPI Probe (no Wi-Fi / no DDS)
```bash
zig build -Drelease -Dsensor-probe=true
```
Flash `zig-out/firmware/zzdds_pico2_sensor_probe.uf2` and open `/dev/serial/by-id/*zzdds-pico2-sensor*`.

### 3. M3 / M4 Pico 2 W Camera Publisher Firmware
- **Real ArduCam Mega sensor, zero-config SPDP multicast (M4 default — QVGA @ 2 FPS, 4 MHz SPI):**
  ```bash
  zig build -Drelease -Dwifi-config=/abs/path/to/secrets.zig
  ```
- **Fast VGA (`640x480`, uncapped FPS, `8 MHz` SPI0 with `1024 B` chunks):**
  ```bash
  zig build -Drelease -Dwifi-config=/abs/path/to/secrets.zig -Dresolution=vga -Dfps=0 -Dspi-mhz=8
  ```
- **Real ArduCam Mega sensor, unicast SPDP (M3):**
  ```bash
  zig build -Drelease -Dwifi-config=/abs/path/to/secrets.zig -Dmulticast=false -Dpeer-ip=<HOST_IP>
  ```
- **Synthetic 24 KiB QVGA JPEG mode (end-to-end Wi-Fi/soak test without sensor wired):**
  ```bash
  zig build -Drelease -Dwifi-config=/abs/path/to/secrets.zig -Dsynthetic-camera=true -Dsynthetic-min-bytes=24576
  ```
Flash `zig-out/firmware/zzdds_pico2_camera.uf2` and monitor `/dev/serial/by-id/*zzdds-pico2-camera*`.

### 4. Python MJPEG Host Viewer (`http://127.0.0.1:8080/`)
```bash
# Ensure zzdds Python binding is built first:
#   (cd ../zzdds && zig build -Dpython-binding=true)
python3 viewer/build_gen.py

# Multicast SPDP (default; pass --iface <IFACE> on multi-homed hosts):
PYTHONPATH=../zzdds/zig-out/python:viewer/gen_py \
LD_LIBRARY_PATH=../zzdds/zig-out/lib \
python3 viewer/camera_viewer.py --iface <IFACE> --no-shmem

# Or unicast SPDP:
PYTHONPATH=../zzdds/zig-out/python:viewer/gen_py \
LD_LIBRARY_PATH=../zzdds/zig-out/lib \
python3 viewer/camera_viewer.py --iface <IFACE> --no-shmem --peer <PICO_IP>:7410 --no-multicast
```
