# ESP32 Blue Poison

## What this does
This simple firmware uses an ESP32 to record and then playback Bluetooth packets. This is designed for you to test and harden your own devices from attack.

## Build Instructions

1.  Initialize the environment.
2.  Set your target chip: esp32c3, c5, c6, or s3.
3.  Build the project.
4.  Flash and monitor.

``` bash
. ./esp-idf-v5.5.5/export.sh
idf.py set-target esp32c6
idf.py build
idf.py flash monitor
```
## OTA and Configuration Instructions
The device has rational defaults for any of the 4 listed chipsets. However, if you would like to edit them or flash an updated firmware via OTA, you can. 

1.  Press the BOOT button after the device is fully booted.
2.  Connect to Wi-Fi AP `BluePoison` (password: `BluePoison`).
3.  Open `http://192.168.4.1/`.

## Ethics and legality
This firmware is meant for testing on your own devices for your own research. Please be careful using this so as not to interfere with any device that is not your own.
