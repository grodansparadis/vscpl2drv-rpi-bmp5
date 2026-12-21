# vscpl2drv-rpi-bmp5

<img src="images/logo_100.png" alt="VSCP logo" width="100">

**vscpl2drv-rpi-bmp5** is a VSCP Level II driver that reads Bosch BMP580, BMP581 and BMP585 barometric pressure sensors on the I²C or SPI bus and sends temperature, pressure, sea level pressure and altitude as VSCP measurement events. It has the settings of the [vscp-python-sensor-bme680](https://github.com/grodansparadis/vscp-python-sensor-bme680) scripts that apply to a pressure sensor, as a standard driver of the VSCP daemon.

* Raspberry Pi with 32-bit (armhf) or 64-bit (arm64) Raspberry Pi OS, and any other Linux computer with I²C or SPI.
* Uses the kernel's i2c-dev and spidev interfaces: no wiringPi, pigpio or other library, and no root rights.
* Finds the sensors by itself, at both of the BMP5's addresses (0x46 and 0x47) on every I²C bus. SPI sensors are listed in the configuration.
* Four measurements from each reading, each with its own sensor index, and its own GUID if you want: temperature (with a correction), pressure, pressure at sea level (from the height of the sensor) and altitude.
* Oversampling (up to x128) and IIR filter can be set.
* Reports at the interval you set. Forced mode: the chip is in standby between the readings.
* Any measurement class: CLASS1.MEASUREMENT (float, string or normalized integer), CLASS1.MEASUREMENT32/64, CLASS1.MEASUREZONE, CLASS2.MEASUREMENT_FLOAT or CLASS2.MEASUREMENT_STR.
* A sensor that stops answering is reported with CLASS1.ERROR.

The driver is loaded by the [VSCP daemon](https://github.com/grodansparadis/vscp), [VSCP Works](https://github.com/grodansparadis/vscp-works-qt) or any other program that uses the [VSCP Level II driver API](https://grodansparadis.github.io/vscp-doc-spec/#/./vscp_driver_interfaces).

* Driver version: ${/var/driver-name} ${/var/document-version}
* Document created: ${/var/creation-time}
* Source code: [GitHub](https://github.com/grodansparadis/vscpl2drv-rpi-bmp5)
* Manual as PDF: [vscpl2drv-rpi-bmp5.pdf](https://github.com/grodansparadis/vscpl2drv-rpi-bmp5/releases/download/docs-latest/vscpl2drv-rpi-bmp5.pdf)

## The BMP5 sensors

The Bosch BMP580, BMP581 and BMP585 measure pressure (300-1250 hPa) and temperature (−40 to 85 °C). They are read over I²C at address 0x46 or 0x47, chosen with the SDO pin, or over SPI. The chip compensates its readings itself. The BMP580 and BMP581 have chip id 0x50 and the BMP585 0x51; the driver handles them in the same way. The driver reads the chip with [Bosch Sensortec's BMP5 Sensor API](https://github.com/boschsensortec/BMP5_SensorAPI), Bosch's own driver. Boards with the sensor, a regulator and pull-up resistors are made by Adafruit, SparkFun and others.

[filename](./bottom-copyright.md ':include')
