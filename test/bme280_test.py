#!/usr/bin/env python3
"""
bme280_test.py — Userspace test client for the bme280_iio kernel driver

Reads temperature, pressure, and humidity from the IIO sysfs interface
and optionally streams data from the triggered buffer.

Usage:
    sudo python3 bme280_test.py             # single poll from sysfs
    sudo python3 bme280_test.py --stream    # continuous stream via trigger
    sudo python3 bme280_test.py --plot      # live matplotlib plot (requires matplotlib)

Requirements:
    - bme280_iio.ko loaded
    - BME280 wired to I2C1 (0x76) and DT overlay active
    - Python 3.7+

Author: Dev Aryan <devaryan7766@gmail.com>
SPDX-License-Identifier: GPL-2.0-only
"""

import argparse
import os
import struct
import sys
import time
import glob
from pathlib import Path

# ── Scale factors (must match bme280_iio.h) ──────────────────────────────────
TEMP_SCALE  = 100     # raw / 100  → DegC
PRESS_SCALE = 256     # raw / 256  → Pa  ;  raw / 256000 → hPa
HUM_SCALE   = 1024    # raw / 1024 → %rH


# ── IIO device discovery ──────────────────────────────────────────────────────
def find_iio_device(name="bme280") -> Path:
    """Return the sysfs path for the first IIO device matching `name`."""
    base = Path("/sys/bus/iio/devices")
    for dev in sorted(base.iterdir()):
        name_file = dev / "name"
        if name_file.exists() and name_file.read_text().strip() == name:
            return dev
    raise FileNotFoundError(
        f"No IIO device named '{name}' found under {base}.\n"
        "Make sure bme280_iio.ko is loaded and the DT overlay is active."
    )


def read_sysfs_int(path: Path) -> int:
    return int(path.read_text().strip())


# ── Single sysfs poll ─────────────────────────────────────────────────────────
def poll_once(dev: Path) -> dict:
    raw_t = read_sysfs_int(dev / "in_temp_input")
    raw_p = read_sysfs_int(dev / "in_pressure_input")
    raw_h = read_sysfs_int(dev / "in_humidityrelative_input")

    return {
        "temp_C":    raw_t  / TEMP_SCALE,
        "press_hPa": raw_p  / PRESS_SCALE / 1000,   # Pa → hPa
        "hum_pct":   raw_h  / HUM_SCALE,
        "timestamp": time.time(),
    }


def print_reading(r: dict):
    print(
        f"[{time.strftime('%H:%M:%S', time.localtime(r['timestamp']))}]  "
        f"Temp: {r['temp_C']:6.2f} °C  |  "
        f"Pressure: {r['press_hPa']:8.2f} hPa  |  "
        f"Humidity: {r['hum_pct']:5.1f} %rH"
    )


# ── Triggered buffer stream ───────────────────────────────────────────────────
SCAN_FMT = "IIIxxxxxxxxx"   # press(u32), temp(s32), hum(u32), 8-byte pad → ts(s64) read separately
# Buffer scan layout: [press s32][temp s32][hum s32][pad 4B][timestamp s64] = 20 bytes
SCAN_STRUCT = struct.Struct("<iii4xq")   # 3×int32 + 4B pad + int64 = 20 bytes


def enable_buffer(dev: Path, trigger_name: str = "sysfs-trigger0"):
    """Enable IIO buffer with sysfs trigger."""
    trig_dir = Path("/sys/bus/iio/devices")
    # Find or create sysfs trigger
    triggers = list(trig_dir.glob("trigger*"))
    trig_path = None
    for t in triggers:
        n = (t / "name")
        if n.exists() and n.read_text().strip() == trigger_name:
            trig_path = t
            break

    if trig_path is None:
        # Create sysfs trigger
        config_trig = Path("/sys/bus/iio/devices/iio_sysfs_trigger/add_trigger")
        if config_trig.exists():
            config_trig.write_text("0")
            time.sleep(0.2)
        else:
            print("Warning: iio_sysfs_trigger not available, falling back to direct sysfs poll.")
            return False

    # Assign trigger to device
    (dev / "trigger" / "current_trigger").write_text(trigger_name)

    # Enable all scan elements
    for en in (dev / "scan_elements").glob("in_*_en"):
        en.write_text("1")

    # Enable buffer
    (dev / "buffer" / "enable").write_text("1")
    return True


def disable_buffer(dev: Path):
    try:
        (dev / "buffer" / "enable").write_text("0")
    except Exception:
        pass


def stream_buffer(dev: Path, count: int = 0):
    """
    Stream data from /dev/iio:deviceN triggered buffer.
    count=0 → run until Ctrl-C.
    """
    dev_name = dev.name               # e.g. "iio:device0"
    dev_node = Path("/dev") / dev_name

    if not dev_node.exists():
        print(f"Device node {dev_node} not found. Falling back to sysfs polling.")
        stream_sysfs(dev, count)
        return

    if not enable_buffer(dev, "sysfs-trigger0"):
        stream_sysfs(dev, count)
        return

    print(f"Streaming from {dev_node} (Ctrl-C to stop)…\n")
    n = 0
    try:
        with open(dev_node, "rb") as f:
            while count == 0 or n < count:
                raw = f.read(SCAN_STRUCT.size)
                if len(raw) < SCAN_STRUCT.size:
                    continue
                press_raw, temp_raw, hum_raw, ts_ns = SCAN_STRUCT.unpack(raw)
                r = {
                    "temp_C":    temp_raw  / TEMP_SCALE,
                    "press_hPa": press_raw / PRESS_SCALE / 1000,
                    "hum_pct":   hum_raw   / HUM_SCALE,
                    "timestamp": ts_ns / 1e9,
                }
                print_reading(r)
                n += 1
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        disable_buffer(dev)


def stream_sysfs(dev: Path, count: int = 0, interval: float = 1.0):
    """Fallback: poll sysfs at `interval` seconds."""
    print(f"Polling sysfs (interval={interval}s, Ctrl-C to stop)…\n")
    n = 0
    try:
        while count == 0 or n < count:
            r = poll_once(dev)
            print_reading(r)
            n += 1
            time.sleep(interval)
    except KeyboardInterrupt:
        print("\nStopped.")


# ── Live plot ─────────────────────────────────────────────────────────────────
def live_plot(dev: Path, window: int = 60):
    try:
        import matplotlib.pyplot as plt
        import collections
    except ImportError:
        print("matplotlib not installed. Run: pip install matplotlib")
        sys.exit(1)

    maxlen = window
    times  = collections.deque(maxlen=maxlen)
    temps  = collections.deque(maxlen=maxlen)
    press  = collections.deque(maxlen=maxlen)
    hums   = collections.deque(maxlen=maxlen)

    plt.ion()
    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
    fig.suptitle("BME280 Live Readings", fontsize=13)

    for ax, label, color in zip(axes,
                                ["Temperature (°C)", "Pressure (hPa)", "Humidity (%rH)"],
                                ["tomato", "steelblue", "seagreen"]):
        ax.set_ylabel(label, fontsize=9)
        ax.grid(True, linestyle="--", alpha=0.5)

    lines = [ax.plot([], [], color=c, linewidth=1.5)[0]
             for ax, c in zip(axes, ["tomato", "steelblue", "seagreen"])]

    print("Live plot running (close window to stop)…")
    try:
        while plt.fignum_exists(fig.number):
            r = poll_once(dev)
            t = r["timestamp"]
            times.append(t - list(times)[0] if times else 0)
            if times and len(times) > 1:
                times[-1] = times[-2] + (t - r["timestamp"] + 1)
            temps.append(r["temp_C"])
            press.append(r["press_hPa"])
            hums.append(r["hum_pct"])

            xs = list(range(len(temps)))
            for line, ys in zip(lines, [temps, press, hums]):
                line.set_data(xs, list(ys))
                line.axes.relim()
                line.axes.autoscale_view()

            fig.canvas.draw()
            fig.canvas.flush_events()
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    plt.ioff()
    plt.show()


# ── Main ──────────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="BME280 IIO userspace test client")
    parser.add_argument("--stream", action="store_true",
                        help="Continuous stream via IIO triggered buffer")
    parser.add_argument("--plot",   action="store_true",
                        help="Live matplotlib plot")
    parser.add_argument("--count",  type=int, default=0,
                        help="Number of readings (0=unlimited, default: 0)")
    parser.add_argument("--device", default="bme280",
                        help="IIO device name (default: bme280)")
    args = parser.parse_args()

    if os.geteuid() != 0:
        print("Warning: may need root to access IIO device nodes.")

    try:
        dev = find_iio_device(args.device)
    except FileNotFoundError as e:
        print(f"Error: {e}")
        sys.exit(1)

    print(f"Found IIO device: {dev}\n")

    if args.plot:
        live_plot(dev)
    elif args.stream:
        stream_buffer(dev, args.count)
    else:
        r = poll_once(dev)
        print_reading(r)
        print(f"\nRaw scale info:")
        print(f"  Temperature  = raw / {TEMP_SCALE}   DegC")
        print(f"  Pressure     = raw / {PRESS_SCALE}   Pa")
        print(f"  Humidity     = raw / {HUM_SCALE} %rH")


if __name__ == "__main__":
    main()
