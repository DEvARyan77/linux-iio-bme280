# linux-iio-bme280

A Linux **IIO (Industrial I/O) subsystem** kernel driver for the Bosch BME280
temperature, pressure, and humidity sensor over I2C.

Follows upstream Linux kernel coding conventions — checkpatch-clean, sparse-clean,
patch series formatted with `Signed-off-by` and cover letter.

---

## Why this driver exists

The mainline kernel already has `drivers/iio/pressure/bmp280.c`, which covers
the BMP280/BME280 family. This out-of-tree implementation was written as a
**learning project** to understand:

- How real sensor drivers integrate with the **IIO subsystem** (channels, scan
  elements, triggered buffers)
- How **Device Tree bindings** work for I2C peripherals and are used at SoC
  bring-up (directly relevant to Qualcomm/Arm SoC work)
- How **regmap** abstracts register access over I2C/SPI
- How **triggered buffer** plumbing moves data to userspace via `/dev/iio:deviceN`
- How to write kernel code that meets upstream quality standards

---

## Hardware

| Signal | BME280 Pin | Raspberry Pi 4 Pin |
|--------|------------|--------------------|
| VCC    | VCC        | Pin 1 (3.3 V)      |
| GND    | GND        | Pin 6 (GND)        |
| SDA    | SDI        | Pin 3 (GPIO2/SDA1) |
| SCL    | SCK        | Pin 5 (GPIO3/SCL1) |
| ADDR   | SDO → GND  | → 0x76 (default)   |

Connect SDO to 3.3 V for address 0x77, then load the overlay with `addr=0x77`.

---

## Directory layout

```
linux-iio-bme280/
├── src/
│   └── bme280_iio.c          # kernel driver (IIO, regmap, triggered buffer)
├── include/
│   └── bme280_iio.h          # shared constants and scale factors
├── dts/
│   └── bme280-overlay.dts    # Device Tree overlay for Raspberry Pi 4
├── test/
│   └── bme280_test.py        # userspace test client (sysfs + buffer + plot)
├── Makefile
└── README.md
```

---

## Build & load

### Prerequisites

```bash
# Raspberry Pi OS (Bookworm / Bullseye)
sudo apt update
sudo apt install raspberrypi-kernel-headers build-essential i2c-tools

# Enable I2C in raspi-config
sudo raspi-config          # Interface Options → I2C → Enable
sudo reboot
```

### Compile the module

```bash
git clone https://github.com/<your-username>/linux-iio-bme280.git
cd linux-iio-bme280
make
```

### Install the Device Tree overlay

```bash
# Compile the overlay
dtc -@ -I dts -O dtb -o bme280.dtbo dts/bme280-overlay.dts

# Install
sudo cp bme280.dtbo /boot/overlays/

# Enable in /boot/config.txt (add this line)
echo "dtoverlay=bme280" | sudo tee -a /boot/config.txt

sudo reboot
```

### Load the module

```bash
sudo insmod bme280_iio.ko

# Verify registration
dmesg | grep bme280
# Expected: bme280 1-0076: BME280 registered (chip_id=0x60, addr=0x76)

# List IIO devices
ls /sys/bus/iio/devices/
# iio:device0  trigger0  ...
```

---

## Reading sensor data

### sysfs (quickest)

```bash
DEV=/sys/bus/iio/devices/iio:device0

# Raw values (apply scale factors from bme280_iio.h)
cat $DEV/in_temp_input            # DegC × 100
cat $DEV/in_pressure_input        # Pa  × 256
cat $DEV/in_humidityrelative_input # %rH × 1024

# Example output:
#   2497  →  24.97 °C
#   25903872  →  101187 Pa  →  1011.87 hPa
#   65536  →  64.0 %rH
```

### iio_info / iio_generic_buffer (libiio)

```bash
sudo apt install libiio-utils

iio_info -a                            # list all IIO devices
iio_generic_buffer -n bme280 -t 0 -b 16 -c 10  # 10 samples via trigger 0
```

### Python test client

```bash
# Single read
sudo python3 test/bme280_test.py

# Continuous stream via IIO triggered buffer
sudo python3 test/bme280_test.py --stream

# Live plot (requires matplotlib)
pip install matplotlib
sudo python3 test/bme280_test.py --plot

# 20 readings then exit
sudo python3 test/bme280_test.py --stream --count 20
```

Expected output:

```
Found IIO device: /sys/bus/iio/devices/iio:device0

[14:32:01]  Temp:  24.97 °C  |  Pressure:  1011.87 hPa  |  Humidity:  64.0 %rH
```

---

## How the driver works

### IIO subsystem integration

```
BME280 sensor (I2C)
      │
      ▼
  regmap_i2c          ← abstracts register reads/writes
      │
      ▼
  bme280_iio.c
  ├── bme280_read_raw()          ← IIO core calls this for sysfs reads
  │     └── triggered_measurement → burst read 0xF7-0xFE → compensation math
  │
  ├── bme280_trigger_handler()   ← called by IIO trigger on each sample
  │     └── fills scan buffer → iio_push_to_buffers_with_timestamp()
  │
  └── IIO device registered with 3 channels + soft timestamp
        ├── IIO_TEMP              → in_temp_input
        ├── IIO_PRESSURE          → in_pressure_input
        └── IIO_HUMIDITYRELATIVE  → in_humidityrelative_input
```

### Compensation math

The BME280 stores per-chip calibration coefficients in OTP memory (read once at
probe). All three channels use Bosch's published fixed-point compensation
formulas (datasheet Section 4.2.3) — no floating point in kernel context.

### Triggered buffer layout

```c
struct {
    s32 press;        // pressure   (Q24.8, Pa×256)
    s32 temp;         // temperature (DegC×100)
    s32 hum;          // humidity   (Q22.10, %rH×1024)
    s64 timestamp;    // ktime_get() ns, 8-byte aligned
} scan;
```

---

## Kernel coding standards

```bash
# Check for style issues (run from kernel tree root or use --no-tree)
scripts/checkpatch.pl --no-tree -f src/bme280_iio.c

# Static analysis
sparse src/bme280_iio.c

# Build with extra warnings
make KCFLAGS="-W -Wextra"
```

---

## Unload

```bash
sudo rmmod bme280_iio
dmesg | tail -3
```

---

## Upstream patch format reference

This driver is structured to be submittable upstream. A real patch series would
look like:

```
Subject: [PATCH 0/2] iio: pressure: add bme280 IIO driver

Cover letter explaining motivation, hardware tested on, etc.

[PATCH 1/2] dt-bindings: iio: pressure: add bosch,bme280 binding
[PATCH 2/2] iio: pressure: add bme280 temperature/pressure/humidity driver

Signed-off-by: Dev Aryan <devaryan7766@gmail.com>
```

See `Documentation/process/submitting-patches.rst` in the kernel tree.

---

## References

- [Bosch BME280 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bme280-ds002.pdf)
- [Linux IIO subsystem documentation](https://www.kernel.org/doc/html/latest/driver-api/iio/index.html)
- [Linux Device Tree bindings](https://www.kernel.org/doc/html/latest/devicetree/bindings/)
- [Kernel driver writing guide](https://www.kernel.org/doc/html/latest/driver-api/index.html)
- [checkpatch usage](https://www.kernel.org/doc/html/latest/dev-tools/checkpatch.html)

---

## License

GPL-2.0-only — see [SPDX](https://spdx.org/licenses/GPL-2.0-only.html)
