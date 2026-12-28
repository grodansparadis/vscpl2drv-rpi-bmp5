# Changes in vscpl2drv-rpi-bmp5

Every change that goes into a release is listed here, newest release first.
Add each change under **Unreleased** when it is made. When a release is
tagged, rename **Unreleased** to the version and date, and start a new
**Unreleased** section above it.

## Unreleased

- Docs: link to the documentation at the top of the README
- vscp library b77097bc: VSCP event dates read from JSON and XML were one month late, and the legacy JSON key `vscpObId` is read
## v2026.12.4-alpha - 2026-12-22

First alpha: tested with simulated sensors only, not yet on a Raspberry Pi with a real sensor.

- Fixed: negative values (a temperature below 0 °C) with CLASS1.MEASUREMENT normalized coding and CLASS1.MEASUREZONE. The VSCP library's vscp_convertFloatToNormalizedEventData() handles positive values only (the event was not sent on x86, and gave 0 on ARM): the driver now codes them itself.
- First version of the driver, made from vscpl2drv-rpi-bme680: reads Bosch BMP580, BMP581 and BMP585 barometric pressure sensors on Linux I²C buses and SPI devices (Raspberry Pi 32-bit and 64-bit and other Linux computers) through the kernel's i2c-dev and spidev interfaces, and sends temperature, pressure, sea level pressure and altitude as VSCP measurement events (CLASS1.MEASUREMENT float, string or normalized, CLASS1.MEASUREMENT32/64, CLASS1.MEASUREZONE, CLASS2.MEASUREMENT_FLOAT or CLASS2.MEASUREMENT_STR).
- The settings of vscp-python-sensor-bme680 that apply to a pressure sensor: temperature correction, height for the sea level pressure, sea level pressure for the altitude, and a sensor index and GUID id for each measurement.
- The chip is read with Bosch Sensortec's BMP5 Sensor API v1.5.0 (fetched by CMake, BSD-3-Clause, its license installed with the driver): forced mode measurements, ended by the data ready flag; oversampling up to x128 and IIR filter; temperature in °C, K or °F.
- Autodetection: both BMP5 addresses (0x46 and 0x47) on every `/dev/i2c-*` bus are looked at; sensors found get indexes four apart. Sensors can also be listed (I²C or SPI) with their own settings.
- A sensor that stops answering is reported with CLASS1.ERROR hardware error, and set up again when it answers.
- JSON configuration, spdlog logging, simulated sensors (with the chip's registers) for tests without hardware.
- CMake build with the VSCP code, spdlog, nlohmann/json and the BMP5 Sensor API fetched by CMake, Debian packages for amd64, arm64 and armhf, and a test with simulated sensors that the CI runs on all three (arm64 and armhf under QEMU).
- docsify manual with a PDF, and a man page.
