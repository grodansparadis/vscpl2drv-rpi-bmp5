# vscpl2drv-rpi-bmp5

![License](https://img.shields.io/badge/license-MIT-blue.svg)
[![Linux](https://github.com/grodansparadis/vscpl2drv-rpi-bmp5/actions/workflows/build-linux.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bmp5/actions/workflows/build-linux.yml?query=branch%3Amain+is%3Asuccess)
[![Raspberry Pi arm64](https://github.com/grodansparadis/vscpl2drv-rpi-bmp5/actions/workflows/build-raspberry-pi-arm64.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bmp5/actions/workflows/build-raspberry-pi-arm64.yml?query=branch%3Amain+is%3Asuccess)
[![Raspberry Pi armhf](https://github.com/grodansparadis/vscpl2drv-rpi-bmp5/actions/workflows/build-raspberry-pi-armhf.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bmp5/actions/workflows/build-raspberry-pi-armhf.yml?query=branch%3Amain+is%3Asuccess)
[![Project Status: Active](https://www.repostatus.org/badges/latest/active.svg)](https://www.repostatus.org/#active)

<img src="./logo.png" width="100">

**Documentation:** <https://grodansparadis.github.io/vscpl2drv-rpi-bmp5/>

  * **Available for**: Linux (Raspberry Pi 32-bit and 64-bit, and other Linux computers with I²C or SPI)
  * **Driver**: libvscpl2drv-rpi-bmp5.so

## Introduction

A VSCP Level II driver that reads Bosch BMP580, BMP581 and BMP585 barometric pressure sensors on the I²C or SPI bus and sends their readings as VSCP measurement events. It has the settings of [vscp-python-sensor-bme680](https://github.com/grodansparadis/vscp-python-sensor-bme680) that apply to a pressure sensor, as a standard driver of the VSCP daemon.

* **Four measurements**: temperature, pressure, sea level pressure and altitude, each with its own sensor index (0-3 by default) and, if you want, its own GUID. A temperature correction, the height of the sensor (for the sea level pressure) and the sea level pressure (for the altitude) can be set, as in the Python scripts.
* **I²C or SPI**: both BMP5 addresses (0x46 and 0x47) on every `/dev/i2c-*` bus are looked at; sensors on `/dev/spidevB.C`, or with their own settings, are listed in the configuration.
* **Chip settings**: oversampling up to x128 and IIR filter. The chip is read with [Bosch Sensortec's BMP5 Sensor API](https://github.com/boschsensortec/BMP5_SensorAPI), Bosch's own driver, in forced mode.
* **Any measurement class**: CLASS1.MEASUREMENT (float, string or normalized), CLASS1.MEASUREMENT32/64, CLASS1.MEASUREZONE, CLASS2.MEASUREMENT_FLOAT or CLASS2.MEASUREMENT_STR; temperature in °C, K or °F.
* **Errors**: a sensor that stops answering is reported with CLASS1.ERROR, and set up again when it answers.
* **No libraries**: the kernel's i2c-dev and spidev interfaces are used directly (no wiringPi or pigpio), and no root rights are needed, only the `i2c` or `spi` group.
* `"device" : "simulate:21.5,101325"` gives a sensor in memory with the chip's registers, to try the driver without hardware.

The driver has been tested with simulated sensors only, not yet with a real BMP580, BMP581 or BMP585.

## Documentation

The manual is at <https://grodansparadis.github.io/vscpl2drv-rpi-bmp5> and [as a PDF](https://github.com/grodansparadis/vscpl2drv-rpi-bmp5/releases/download/docs-latest/vscpl2drv-rpi-bmp5.pdf). The sources are in the [docs](./docs) folder.

## Install

Install with apt from the VSCP apt repository, <https://apt.vscp.org> (see [Install the driver](https://grodansparadis.github.io/vscpl2drv-rpi-bmp5/#/./install)), or download the Debian package for your computer (arm64 for 64-bit Raspberry Pi OS, armhf for 32-bit, amd64 for a PC) from the [releases](https://github.com/grodansparadis/vscpl2drv-rpi-bmp5/releases) and install it with `sudo apt install ./vscpl2drv-rpi-bmp5_x.y.z_arm64.deb`. Turn on I²C (or SPI) with `raspi-config`.

## Build

```bash
sudo apt install build-essential cmake libssl-dev libexpat1-dev pandoc
./build-unix.sh
```

Everything else (the VSCP code, spdlog, nlohmann/json and Bosch's BMP5 Sensor API) is fetched by CMake. `ctest --test-dir build` runs the tests. See [docs/build.md](./docs/build.md), which also shows how to cross-compile for the Raspberry Pi.

## Other sources of information

 * The VSCP site - https://www.vscp.org
 * The VSCP document site - https://docs.vscp.org/
 * VSCP discussions - https://github.com/grodansparadis/vscp/discussions

## License

The driver code is released under the [MIT license](./LICENSE). The documentation is licensed under Creative Commons BY 4.0.

The driver includes Bosch Sensortec's BMP5 Sensor API, which is licensed under BSD-3-Clause; its license is installed with the driver (*share/doc/vscpl2drv-rpi-bmp5/LICENSE.BMP5_SensorAPI*).
