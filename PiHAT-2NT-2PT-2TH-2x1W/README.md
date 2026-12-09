# WIN-PiHAT-2NT-2PT-2TH-2x1W

Python terminal-based sensor test utility for the **WIN-PiHAT-2NT-2PT-2TH-2x1W** Raspberry Pi HAT.

This repository provides a basic live test application for checking the board's sensor interfaces from a Raspberry Pi. It displays sensor readings and channel status directly in the terminal. It does not use Modbus.

## Supported channels

| Channel | Interface / sensor | Display |
|---|---|---|
| PT1 | MAX31865, 3-wire PT100 | Temperature (°C) |
| PT2 | MAX31865, 3-wire PT1000 | Temperature (°C) |
| TH1 | MAX31856 thermocouple interface | Temperature / fault status |
| TH2 | MAX31856 thermocouple interface | Temperature / fault status |
| NTC1 | ADS1015 AIN0 | Raw ADC counts |
| NTC2 | ADS1015 AIN1 | Raw ADC counts |
| DATA1 | 1-Wire, GPIO23 | DS18B20 temperature (°C) |
| DATA2 | 1-Wire, GPIO24 | DS18B20 temperature (°C) |

> **1-Wire sensor configuration:** The example is configured for DS18B20 sensors (ROM family code `0x28`). Other 1-Wire sensors may use different family codes, commands, data formats or drivers. Adapt the detection and reading functions to the specific sensor and consult its datasheet when required.

## Requirements

- Raspberry Pi with the WIN-PiHAT board installed
- Raspberry Pi OS with SPI and I²C enabled
- Python 3
- Python packages: `spidev`, `RPi.GPIO`, `smbus2`
- Linux 1-Wire support enabled for the configured GPIOs

Install the Python dependencies:

```bash
python3 -m pip install spidev RPi.GPIO smbus2
```

## Run

Download or clone this repository, then run the test script:

```bash
python3 WIN-PiHAT_Terminal_Sensor_Test.py
```

The terminal display refreshes continuously. A missing or unpopulated channel is reported as unavailable; other channels continue to be tested.

Press `Ctrl+C` to exit.

## Configuration

Review the configuration section in the Python script before use. Confirm that the SPI chip-select pins, I²C address, RTD reference resistors, thermocouple type and 1-Wire bus-to-GPIO mapping match your hardware revision.

The NTC channels are displayed as raw ADC counts. Convert these to temperature only after applying the correct thermistor and divider calibration for your board.

## Repository

Official product information: [WittelB](https://wittelb.com/)

## Disclaimer

This is a basic hardware test example. Verify wiring, channel configuration and sensor specifications before using readings in a control or safety-critical application.
