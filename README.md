# Dash

![Dash image](./dash.webp)

Environment monitor (Temperature, Relative humidity, CO2) with e-paper display.

Inspired by [pico-env-mon](https://github.com/shapoco/pico-env-mon).

## Matter

Dash joins Apple Home as a Matter over Wi-Fi accessory and reports temperature, relative humidity, CO2 and an air quality level based on CO2. It also works on its own without pairing.

1. Power on the device. It shows a QR code and a pairing code for 15 minutes, then the normal screen.
2. With the iPhone on a 2.4 GHz Wi-Fi network, scan the code in the Home app. The accessory is not certified, so Home shows a warning.

Button on the M5Stamp C3U:

- Short press: show the pairing code again, if the device is not paired.
- Double click: turn the display upside down. The setting is kept after a restart.
- Hold for 5 seconds until the LED turns on, then release: erase the pairing and the Wi-Fi settings, and restart.

## Build

The firmware needs ESP-IDF v5.5.5.

```bash
cd firmware
idf.py build flash
```

Tests for the hardware independent code run on the computer:

```bash
cmake -S firmware/test_host -B firmware/test_host/build
cmake --build firmware/test_host/build
ctest --test-dir firmware/test_host/build
```
