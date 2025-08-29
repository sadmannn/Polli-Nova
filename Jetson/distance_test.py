#!/usr/bin/env python3
"""
VL53L0X (GY-530) distance test for Jetson Nano on Python 3.6.9.

This script avoids Adafruit Blinka and instead attempts the following backends:
  1) Pimoroni/Pololu C-extension module: `VL53L0X`
  2) PyPI module: `vl53l0x`

If neither backend is available, you'll get clear install steps.

Recommended setup on Jetson Nano (one-time):
  - Enable I2C and connect sensor to 3.3V, GND, SDA (pin 3), SCL (pin 5)
  - sudo apt-get update
  - sudo apt-get install -y python3-smbus i2c-tools build-essential
  - sudo i2cdetect -y -r 1    # should show 0x29 if connected on bus 1
  - pip3 install vl53l0x      # try this pure-Python/C-ext package first
  - or build/install Pimoroni's VL53L0X library if preferred

Usage examples:
  - python3 distance_test.py                # continuous read, default mode
  - python3 distance_test.py --mode accurate
  - python3 distance_test.py --mode long_range --rate 20
  - python3 distance_test.py --once
  - python3 distance_test.py --bus 1 --address 0x29

Notes:
  - Modes map to backend constants when available; otherwise defaults are used.
  - If you see "No supported VL53L0X backend found", follow the printed steps.
"""

from __future__ import print_function

import argparse
import sys
import time
from typing import Any, Optional


class BackendError(RuntimeError):
    pass


def _parse_int_auto(value: str) -> int:
    """Parse int from decimal or 0x-prefixed hex strings."""
    try:
        return int(value, 0)
    except Exception:
        raise argparse.ArgumentTypeError("Expected integer (e.g. 41 or 0x29)")


def _select_mode_constant(module: Any, mode_name: str) -> Optional[int]:
    """Try to map a human mode name to a backend constant if present."""
    candidates = {
        "default": [
            "VL53L0X_GOOD_ACCURACY_MODE",
            "GOOD_ACCURACY_MODE",
            "ACCURACY_MODE",
        ],
        "accurate": [
            "VL53L0X_BETTER_ACCURACY_MODE",
            "BETTER_ACCURACY_MODE",
            "ACCURATE_MODE",
        ],
        "long_range": [
            "VL53L0X_LONG_RANGE_MODE",
            "LONG_RANGE_MODE",
        ],
        "high_speed": [
            "VL53L0X_HIGH_SPEED_MODE",
            "HIGH_SPEED_MODE",
            "SPEED_MODE",
        ],
    }
    for attr in candidates.get(mode_name, []):
        if hasattr(module, attr):
            return getattr(module, attr)
    return None


def run_backend_pimoroni(bus: int, address: int, mode: str, rate_hz: float, once: bool) -> None:
    """Backend using Pimoroni/Pololu C-extension module `VL53L0X`."""
    try:
        import VL53L0X as vlx
    except Exception as exc:  # noqa: BLE001 - we want to catch anything import-related
        raise BackendError("Pimoroni VL53L0X backend not available: {}".format(exc))

    # Build sensor instance using best-effort constructor signatures seen in the wild
    sensor = None
    errors = []
    for kwargs in (
        {"i2c_bus": bus, "i2c_address": address},
        {"bus": bus, "address": address},
        {"i2c_bus": bus},
        {},
    ):
        try:
            sensor = vlx.VL53L0X(**kwargs)
            break
        except Exception as e:  # noqa: BLE001
            errors.append(repr(e))
            sensor = None
    if sensor is None:
        raise BackendError("Failed to create VL53L0X sensor instance: {}".format("; ".join(errors)))

    # Some variants require explicit open()
    if hasattr(sensor, "open"):
        sensor.open()

    # Select ranging mode
    const = _select_mode_constant(vlx, mode)
    try:
        if const is not None and hasattr(sensor, "start_ranging"):
            sensor.start_ranging(const)
        elif hasattr(sensor, "start_ranging"):
            sensor.start_ranging(1)  # fall back to some valid enum value
        elif hasattr(sensor, "start"):
            sensor.start()  # alternate API
    except Exception as e:  # noqa: BLE001
        raise BackendError("Failed to start ranging: {}".format(e))

    period_s = 1.0 / max(1.0, float(rate_hz))
    try:
        if once:
            dist_mm = int(sensor.get_distance()) if hasattr(sensor, "get_distance") else int(sensor.read_range())  # type: ignore[attr-defined]
            print("{:.3f},{}".format(time.time(), dist_mm))
            return

        print("Press Ctrl+C to stop.")
        while True:
            if hasattr(sensor, "get_distance"):
                dist_mm = int(sensor.get_distance())
            else:
                dist_mm = int(sensor.read_range())  # type: ignore[attr-defined]
            print("{:.3f},{}".format(time.time(), dist_mm))
            time.sleep(period_s)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if hasattr(sensor, "stop_ranging"):
                sensor.stop_ranging()
            elif hasattr(sensor, "stop"):
                sensor.stop()
        finally:
            if hasattr(sensor, "close"):
                sensor.close()


def run_backend_pypi(bus: int, address: int, mode: str, rate_hz: float, once: bool) -> None:
    """Backend using PyPI `vl53l0x` module (various implementations exist)."""
    try:
        import vl53l0x as vlx
    except Exception as exc:  # noqa: BLE001
        raise BackendError("PyPI vl53l0x backend not available: {}".format(exc))

    # Try to find a class or factory named VL53L0X
    cls = getattr(vlx, "VL53L0X", None)
    if cls is None:
        raise BackendError("vl53l0x module found but no VL53L0X class is exposed")

    sensor = None
    errors = []
    for kwargs in (
        {"i2c_bus": bus, "i2c_address": address},
        {"bus": bus, "address": address},
        {"address": address},
        {},
    ):
        try:
            sensor = cls(**kwargs)
            break
        except Exception as e:  # noqa: BLE001
            errors.append(repr(e))
            sensor = None
    if sensor is None:
        raise BackendError("Failed to create vl53l0x sensor instance: {}".format("; ".join(errors)))

    # Start ranging
    const = _select_mode_constant(vlx, mode)
    try:
        if const is not None and hasattr(sensor, "start_ranging"):
            sensor.start_ranging(const)
        elif hasattr(sensor, "start_ranging"):
            sensor.start_ranging(1)
        elif hasattr(sensor, "start"):
            sensor.start()
    except Exception as e:  # noqa: BLE001
        raise BackendError("Failed to start ranging: {}".format(e))

    period_s = 1.0 / max(1.0, float(rate_hz))
    try:
        if once:
            if hasattr(sensor, "get_distance"):
                dist_mm = int(sensor.get_distance())
            elif hasattr(sensor, "get_range"):
                dist_mm = int(sensor.get_range())
            else:
                dist_mm = int(sensor.read())  # type: ignore[call-arg]
            print("{:.3f},{}".format(time.time(), dist_mm))
            return

        print("Press Ctrl+C to stop.")
        while True:
            if hasattr(sensor, "get_distance"):
                dist_mm = int(sensor.get_distance())
            elif hasattr(sensor, "get_range"):
                dist_mm = int(sensor.get_range())
            else:
                dist_mm = int(sensor.read())  # type: ignore[call-arg]
            print("{:.3f},{}".format(time.time(), dist_mm))
            time.sleep(period_s)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if hasattr(sensor, "stop_ranging"):
                sensor.stop_ranging()
            elif hasattr(sensor, "stop"):
                sensor.stop()
        except Exception:
            pass


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="VL53L0X distance read (no Blinka)")
    parser.add_argument("--bus", type=int, default=1, help="I2C bus number (default: 1)")
    parser.add_argument("--address", type=_parse_int_auto, default=0x29, help="I2C address (dec or 0xHEX), default 0x29")
    parser.add_argument(
        "--mode",
        choices=["default", "accurate", "long_range", "high_speed"],
        default="default",
        help="Ranging mode (mapped to backend constants when available)",
    )
    parser.add_argument("--rate", type=float, default=10.0, help="Sample rate in Hz for continuous mode (default: 10)")
    parser.add_argument("--once", action="store_true", help="Take a single reading and exit")
    args = parser.parse_args(argv)

    # Try backends in order
    backends = (
        ("Pimoroni VL53L0X", run_backend_pimoroni),
        ("PyPI vl53l0x", run_backend_pypi),
    )

    last_error = None
    for name, fn in backends:
        try:
            print("Using backend:", name)
            fn(args.bus, args.address, args.mode, args.rate, args.once)
            return 0
        except BackendError as be:
            last_error = be
        except Exception as e:  # noqa: BLE001
            last_error = e

    print("No supported VL53L0X backend found.")
    if last_error is not None:
        print("Last error:", last_error)

    print(
        "\nInstall suggestions on Jetson Nano (Python 3.6.9):\n"
        "  1) Ensure I2C bus enabled and sensor at 0x29 (i2cdetect -y -r 1).\n"
        "  2) sudo apt-get install -y python3-smbus i2c-tools build-essential\n"
        "  3) pip3 install vl53l0x\n"
        "     - If that fails, try building Pimoroni's VL53L0X Python module.\n"
        "\nThen re-run: python3 distance_test.py\n"
    )
    return 1


if __name__ == "__main__":
    sys.exit(main())


