#!/usr/bin/env python3
"""
WIN-PiHAT-2NT-2PT-2TH-2x1W Live Sensor Test
Reads the onboard sensor interfaces and displays their status in the terminal.

Sensor channels:
  PT1: MAX31865, 3-wire PT100
  PT2: MAX31865, 3-wire PT1000
  TH1: MAX31856 thermocouple
  TH2: MAX31856 thermocouple
  NTC1: ADS1015 AIN0 raw ADC count
  NTC2: ADS1015 AIN1 raw ADC count
  DATA1: DS18B20 1-Wire sensor (GPIO23)
  DATA2: DS18B20 1-Wire sensor (GPIO24)

1-Wire sensor compatibility:
  This example is configured for DS18B20 sensors. Other 1-Wire devices may
  use different ROM family codes, data formats, commands, or drivers. Users
  must adapt the 1-Wire detection and reading functions for their specific
  sensor when required. Confirm the device's datasheet before using it.

The display refreshes continuously. Missing or unpopulated channels are shown
as unavailable, while the remaining channels continue to update.
"""

import math
import os
import signal
import shutil
import subprocess
import threading
import time
from pathlib import Path
from datetime import datetime

import spidev
import RPi.GPIO as GPIO
from smbus2 import SMBus, i2c_msg


# ---------------------------- Configuration ----------------------------

SPI_BUS = 0
SPI_DEVICE = 0
SPI_MODE = 1
SPI_HZ = 1_000_000

CS_PINS = {
    "PT1": 8,
    "PT2": 7,
    "TH1": 5,
    "TH2": 6,
}

PT1_RREF_OHM = 430.0
PT1_RNOMINAL_OHM = 100.0
PT2_RREF_OHM = 4300.0
PT2_RNOMINAL_OHM = 1000.0

THERMOCOUPLE_TYPE = 3  # K: B=0, E=1, J=2, K=3, N=4, R=5, S=6, T=7

ADS1015_ADDRESS = 0x48
ADS1015_BUS = 1

W1_ROOT = Path("/sys/bus/w1/devices")
W1_CHANNELS = {
    "DATA1": {"gpio": 23, "master": "w1_bus_master2"},
    "DATA2": {"gpio": 24, "master": "w1_bus_master1"},
}

DISPLAY_INTERVAL = 1.0
W1_READ_TIMEOUT = 4
DASHBOARD_TITLE = "WIN-PiHAT SENSOR TEST"

# ------------------------------- Runtime -------------------------------

stop_event = threading.Event()
data_lock = threading.Lock()
sensor_data = {}
spi_lock = threading.Lock()


def set_result(name, value=None, unit="", status="OK", detail=""):
    with data_lock:
        sensor_data[name] = {
            "value": value,
            "unit": unit,
            "status": status,
            "detail": detail,
            "updated": time.monotonic(),
        }


def get_results():
    with data_lock:
        return {name: item.copy() for name, item in sensor_data.items()}


def initialise_result_rows():
    labels = [
        "PT1 | PT100",
        "PT2 | PT1000",
        "TH1 | Thermocouple",
        "TH2 | Thermocouple",
        "NTC1 | ADS1015 AIN0",
        "NTC2 | ADS1015 AIN1",
        "DATA1 | DS18B20",
        "DATA2 | DS18B20",
    ]
    for label in labels:
        set_result(label, status="Starting")


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def spi_read(spi, pin, address, length):
    GPIO.output(pin, GPIO.LOW)
    try:
        return bytes(spi.xfer2([address & 0x7F] + [0] * length)[1:])
    finally:
        GPIO.output(pin, GPIO.HIGH)


def spi_write(spi, pin, address, value):
    GPIO.output(pin, GPIO.LOW)
    try:
        spi.xfer2([address | 0x80, value & 0xFF])
    finally:
        GPIO.output(pin, GPIO.HIGH)


def rtd_temperature(resistance, r0):
    a = 3.9083e-3
    b = -5.775e-7
    c = -4.183e-12
    ratio = resistance / r0
    discriminant = a * a - 4 * b * (1 - ratio)

    if discriminant >= 0:
        return (-a + math.sqrt(discriminant)) / (2 * b)

    temperature = (ratio - 1) / a
    for _ in range(20):
        f = 1 + a * temperature + b * temperature**2
        f += c * (temperature - 100) * temperature**3 - ratio
        df = a + 2 * b * temperature
        df += c * (4 * temperature**3 - 300 * temperature**2)
        if abs(df) < 1e-12:
            break
        temperature -= f / df
    return temperature


def request_internal_pullups():
    pinctrl = shutil.which("pinctrl")
    if not pinctrl:
        for channel, config in W1_CHANNELS.items():
            set_result(
                f"{channel} | DS18B20",
                status="Pull-up utility unavailable",
                detail=f"GPIO{config['gpio']}",
            )
        return

    for channel, config in W1_CHANNELS.items():
        try:
            subprocess.run(
                [pinctrl, "set", str(config["gpio"]), "pu"],
                check=True,
                capture_output=True,
                text=True,
                timeout=3,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            print(f"Internal pull-up request failed on GPIO{config['gpio']}: {exc}")


# --------------------------- MAX31865 RTDs ----------------------------

class MAX31865:
    def __init__(self, spi, cs_pin, rref, rnominal):
        self.spi = spi
        self.cs_pin = cs_pin
        self.rref = rref
        self.rnominal = rnominal

        with spi_lock:
            spi_write(spi, cs_pin, 0x00, 0x92)  # bias, 3-wire, clear fault
            time.sleep(0.01)
            spi_write(spi, cs_pin, 0x00, 0x12)  # 3-wire, bias off

    def read_celsius(self):
        with spi_lock:
            spi_write(self.spi, self.cs_pin, 0x00, 0xB2)
            time.sleep(0.065)
            raw_bytes = spi_read(self.spi, self.cs_pin, 0x01, 2)
            fault = spi_read(self.spi, self.cs_pin, 0x07, 1)[0]
            spi_write(self.spi, self.cs_pin, 0x00, 0x12)

            if fault:
                spi_write(self.spi, self.cs_pin, 0x00, 0x92)
                spi_write(self.spi, self.cs_pin, 0x00, 0x12)
                raise RuntimeError(f"MAX31865 fault 0x{fault:02X}")

        code = ((raw_bytes[0] << 8) | raw_bytes[1]) >> 1
        resistance = code * self.rref / 32768.0
        return rtd_temperature(resistance, self.rnominal)


# ------------------------- MAX31856 Thermocouples ---------------------

class MAX31856:
    def __init__(self, spi, cs_pin, thermocouple_type):
        self.spi = spi
        self.cs_pin = cs_pin

        with spi_lock:
            spi_write(spi, cs_pin, 0x00, 0x80)  # continuous conversion
            spi_write(spi, cs_pin, 0x01, thermocouple_type)
        time.sleep(0.25)

    def read_celsius(self):
        with spi_lock:
            data = spi_read(self.spi, self.cs_pin, 0x0C, 3)
            fault = spi_read(self.spi, self.cs_pin, 0x0F, 1)[0]

        if fault:
            raise RuntimeError(f"MAX31856 fault status 0x{fault:02X}")

        raw = ((data[0] << 16) | (data[1] << 8) | data[2]) >> 5
        if raw & (1 << 18):
            raw -= 1 << 19
        return raw * 0.0078125


# ------------------------------- ADS1015 ------------------------------

class ADS1015:
    def __init__(self):
        self.bus = SMBus(ADS1015_BUS)
        self.lock = threading.Lock()

    def read_channel(self, mux):
        with self.lock:
            return self._read_channel_locked(mux)

    def _read_channel_locked(self, mux):
        config = (
            0x8000
            | (mux << 12)
            | 0x0200  # +/- 2.048 V
            | 0x0100  # single-shot
            | 0x0080  # 1600 samples/s
            | 0x0003  # disable comparator
        )

        self.bus.i2c_rdwr(
            i2c_msg.write(
                ADS1015_ADDRESS,
                [0x01, (config >> 8) & 0xFF, config & 0xFF],
            )
        )
        time.sleep(0.004)

        write_pointer = i2c_msg.write(ADS1015_ADDRESS, [0x00])
        read_data = i2c_msg.read(ADS1015_ADDRESS, 2)
        self.bus.i2c_rdwr(write_pointer, read_data)

        data = list(read_data)
        code = ((data[0] << 8) | data[1]) >> 4
        if code & 0x800:
            code -= 0x1000
        return code

    def close(self):
        self.bus.close()


# ------------------------------- 1-Wire ------------------------------
# This implementation supports DS18B20 devices (ROM family code 0x28).
# If using another 1-Wire sensor, configure its family-code detection and
# implement its datasheet-specific reading procedure in this section.

def list_ds18b20_ids(master_name):
    master_file = W1_ROOT / master_name / "w1_master_slaves"
    try:
        entries = master_file.read_text(errors="replace").split()
    except OSError as exc:
        raise RuntimeError(f"1-Wire interface unavailable: {exc}")

    return [entry for entry in entries if entry.startswith("28-")]


def read_ds18b20(master_name):
    device_ids = list_ds18b20_ids(master_name)
    if not device_ids:
        raise RuntimeError("No DS18B20 detected")

    rom_id = device_ids[0]
    slave_file = W1_ROOT / rom_id / "w1_slave"
    timeout_bin = shutil.which("timeout")
    cat_bin = shutil.which("cat")

    if not timeout_bin or not cat_bin:
        raise RuntimeError("Required system utility not found")

    try:
        result = subprocess.run(
            [
                timeout_bin,
                "--signal=TERM",
                "--kill-after=1s",
                f"{W1_READ_TIMEOUT}s",
                cat_bin,
                str(slave_file),
            ],
            capture_output=True,
            text=True,
            errors="replace",
            timeout=W1_READ_TIMEOUT + 2,
            check=False,
        )
    except subprocess.TimeoutExpired:
        raise RuntimeError("Sensor read timed out")

    if result.returncode in (124, 137):
        raise RuntimeError("No response from sensor")
    if result.returncode != 0:
        raise RuntimeError(result.stderr.strip() or "Sensor read failed")

    lines = result.stdout.splitlines()
    if len(lines) < 2 or "YES" not in lines[0]:
        raise RuntimeError("CRC check failed")

    marker = lines[1].rfind("t=")
    if marker < 0:
        raise RuntimeError("Temperature field unavailable")

    temperature = int(lines[1][marker + 2:].strip()) / 1000.0
    return rom_id, temperature


# ------------------------- Sensor Worker Threads ---------------------

def worker_rtd(name, sensor, label):
    while not stop_event.is_set():
        try:
            value = sensor.read_celsius()
            set_result(label, value, "°C")
        except Exception as exc:
            set_result(label, status="Unavailable", detail=str(exc))
        stop_event.wait(0.8)


def worker_thermocouple(name, sensor, label):
    while not stop_event.is_set():
        try:
            value = sensor.read_celsius()
            set_result(label, value, "°C")
        except Exception as exc:
            set_result(label, status="Unavailable", detail=str(exc))
        stop_event.wait(0.8)


def worker_ads(ads, channel, mux, label):
    while not stop_event.is_set():
        try:
            value = ads.read_channel(mux)
            set_result(label, value, "counts")
        except Exception as exc:
            set_result(label, status="Unavailable", detail=str(exc))
        stop_event.wait(0.8)


def worker_1wire(channel, config, label):
    while not stop_event.is_set():
        try:
            rom_id, temperature = read_ds18b20(config["master"])
            set_result(label, temperature, "°C", detail=f"ROM {rom_id}")
        except Exception as exc:
            set_result(label, status="No sensor / read error", detail=str(exc))
        stop_event.wait(1.0)


# ----------------------------- Dashboard -----------------------------

def format_value(item):
    if item["value"] is None:
        return "--"
    if item["unit"] == "°C":
        return f'{item["value"]:.2f} °C'
    if item["unit"] == "counts":
        return f'{int(item["value"]):d} counts'
    return str(item["value"])


def draw_dashboard():
    rows = [
        ("PT1 | PT100", "PT100, 3-wire"),
        ("PT2 | PT1000", "PT1000, 3-wire"),
        ("TH1 | Thermocouple", "MAX31856"),
        ("TH2 | Thermocouple", "MAX31856"),
        ("NTC1 | ADS1015 AIN0", "Raw ADC"),
        ("NTC2 | ADS1015 AIN1", "Raw ADC"),
        ("DATA1 | DS18B20", f"GPIO{W1_CHANNELS['DATA1']['gpio']}"),
        ("DATA2 | DS18B20", f"GPIO{W1_CHANNELS['DATA2']['gpio']}"),
    ]

    results = get_results()
    os.system("clear")
    print("=" * 78)
    print(f"{DASHBOARD_TITLE:^78}")
    print(f"{datetime.now().strftime('%Y-%m-%d  %H:%M:%S'):^78}")
    print("=" * 78)
    print(f"{'CHANNEL':<28} {'SENSOR / INPUT':<20} {'LIVE VALUE':<18} STATUS")
    print("-" * 78)

    for label, description in rows:
        item = results.get(label, {})
        value = format_value(item) if item else "--"
        status = item.get("status", "Starting")
        detail = item.get("detail", "")
        print(f"{label:<28} {description:<20} {value:<18} {status}")
        if detail and status != "OK":
            print(f"  Detail: {detail[:110]}")
        elif detail and "DS18B20" in label:
            print(f"  {detail}")

    print("-" * 78)
    print("* 1-Wire channels are configured for DS18B20 sensors.")
    print("  Other 1-Wire sensor types require user-specific configuration.")
    print("Press Ctrl+C to exit.")
    print("=" * 78)


def main():
    initialise_result_rows()
    request_internal_pullups()

    GPIO.setmode(GPIO.BCM)
    GPIO.setwarnings(False)
    for pin in CS_PINS.values():
        GPIO.setup(pin, GPIO.OUT, initial=GPIO.HIGH)

    spi = spidev.SpiDev()
    ads = None

    try:
        spi.open(SPI_BUS, SPI_DEVICE)
        spi.mode = SPI_MODE
        spi.max_speed_hz = SPI_HZ
        spi.no_cs = True

        pt1 = MAX31865(spi, CS_PINS["PT1"], PT1_RREF_OHM, PT1_RNOMINAL_OHM)
        pt2 = MAX31865(spi, CS_PINS["PT2"], PT2_RREF_OHM, PT2_RNOMINAL_OHM)
        th1 = MAX31856(spi, CS_PINS["TH1"], THERMOCOUPLE_TYPE)
        th2 = MAX31856(spi, CS_PINS["TH2"], THERMOCOUPLE_TYPE)
        ads = ADS1015()

        threads = [
            threading.Thread(target=worker_rtd, args=("PT1", pt1, "PT1 | PT100"), daemon=True),
            threading.Thread(target=worker_rtd, args=("PT2", pt2, "PT2 | PT1000"), daemon=True),
            threading.Thread(target=worker_thermocouple, args=("TH1", th1, "TH1 | Thermocouple"), daemon=True),
            threading.Thread(target=worker_thermocouple, args=("TH2", th2, "TH2 | Thermocouple"), daemon=True),
            threading.Thread(target=worker_ads, args=(ads, "AIN0", 4, "NTC1 | ADS1015 AIN0"), daemon=True),
            threading.Thread(target=worker_ads, args=(ads, "AIN1", 5, "NTC2 | ADS1015 AIN1"), daemon=True),
            threading.Thread(target=worker_1wire, args=("DATA1", W1_CHANNELS["DATA1"], "DATA1 | DS18B20"), daemon=True),
            threading.Thread(target=worker_1wire, args=("DATA2", W1_CHANNELS["DATA2"], "DATA2 | DS18B20"), daemon=True),
        ]

        for thread in threads:
            thread.start()

        while not stop_event.is_set():
            draw_dashboard()
            stop_event.wait(DISPLAY_INTERVAL)

    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        if ads is not None:
            try:
                ads.close()
            except Exception:
                pass
        try:
            spi.close()
        except Exception:
            pass
        GPIO.cleanup()
        print("\nWIN-PiHAT sensor test stopped.")


if __name__ == "__main__":
    main()
