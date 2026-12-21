% VSCPL2DRV-RPI-BMP5(1) VSCP Level II driver
% Åke Hedman, Grodans Paradis AB
% December 2026

# NAME

vscpl2drv-rpi-bmp5 - VSCP Level II driver for BMP580, BMP581 and BMP585 barometric pressure sensors on I2C or SPI

# SYNOPSIS

**libvscpl2drv-rpi-bmp5.so**

A VSCP Level II driver. It is loaded by the VSCP daemon (**vscpd**(8)), VSCP Works or any other program that uses the VSCP Level II driver API, and is configured with the JSON configuration file described below. The path of the configuration file is given to the driver when it is opened (**path-config** in the daemon's driver configuration).

# DESCRIPTION

The driver reads Bosch BMP580, BMP581 and BMP585 barometric pressure sensors connected to an I2C bus (*/dev/i2c-N*) or an SPI bus (*/dev/spidevB.C*) of a Raspberry Pi (32-bit or 64-bit) or any other Linux computer, with Bosch Sensortec's BMP5 Sensor API (included in the driver; BSD-3-Clause). Every **interval** seconds it makes a forced mode measurement in each sensor and sends four VSCP measurement events:

| Measurement | Type | Unit | Index |
| --- | --- | --- | --- |
| temperature | 6 temperature | °C (1), or K/°F | 0 |
| pressure | 12 pressure | Pa (0) | 1 |
| sea-level-pressure | 12 pressure | Pa (0) | 2 |
| altitude | 51 altitude | m (0) | 3 |

The sea level pressure is the measured pressure brought down from **height** with the international barometric formula. The altitude is the height that gives the measured pressure when the pressure at sea level is **sea-level-pressure**. **temperature-correction** is subtracted from the temperature.

With **autodetect** on, the driver looks at addresses 0x46 and 0x47 on all I2C buses (or the ones in **autodetect-devices**) when it starts and uses every chip with chip id 0x50 (BMP580, BMP581) or 0x51 (BMP585). SPI sensors are not looked for: list them in **sensors**. Sensors listed in **sensors** are always used, even if they do not answer at the start.

A sensor that stops answering is reported once with CLASS1.ERROR hardware error (class 1, type 13) with the sensor's index, zone and subzone in data bytes 0-2. It is set up again before each later reading until it answers.

The device **simulate:**_°C_,_Pa_[,**bmp585**] gives a BMP580/BMP581 (or BMP585) in memory at address 0x46 with those readings. **simulate:none** is a missing sensor.

# CONFIGURATION

```json
{
    "debug": false,
    "write": false,
    "rx-filter": "0,0,0,-,0,0,0,-",
    "max-queue-size": 32000,
    "interval": 60,
    "vscp-class": 10,
    "coding": "float",
    "temperature-unit": "C",
    "index": 0,
    "zone": 0,
    "subzone": 0,
    "temperature-correction": 0.0,
    "height": 0.0,
    "sea-level-pressure": 101325.0,
    "oversampling-temperature": 2,
    "oversampling-pressure": 16,
    "filter": 0,
    "spi-speed": 1000000,
    "autodetect": true,
    "autodetect-devices": [],
    "report-errors": true,
    "measurements": {
        "temperature": {
            "enable": true,
            "index": 0,
            "guid-id": -1
        },
        "pressure": {
            "enable": true,
            "index": 1,
            "guid-id": -1
        },
        "sea-level-pressure": {
            "enable": true,
            "index": 2,
            "guid-id": -1
        },
        "altitude": {
            "enable": true,
            "index": 3,
            "guid-id": -1
        }
    },
    "sensors": [],
    "logging": {
        "console-enable-log": false,
        "console-log-level": "info",
        "console-pattern": "[vscpl2drv-rpi-bmp5 %c] [%^%l%$] %v",
        "file-enable-log": true,
        "file-log-level": "info",
        "file-pattern": "[vscpl2drv-rpi-bmp5 %c] [%^%l%$] %v",
        "file-path": "/var/log/vscp/vscpl2drv-rpi-bmp5.log",
        "file-max-size": 5242880,
        "file-max-files": 7
    }
}
```

**interval**
:   Seconds between the readings (at least 1). Default 60.

**vscp-class**
:   Class of the measurement events: 10 CLASS1.MEASUREMENT (default), 60 CLASS1.MEASUREMENT64, 65 CLASS1.MEASUREZONE, 70 CLASS1.MEASUREMENT32, 1040 CLASS2.MEASUREMENT_STR or 1060 CLASS2.MEASUREMENT_FLOAT.

**coding**
:   Data coding of CLASS1.MEASUREMENT: **float** (default), **string** or **normalized**.

**temperature-unit**
:   Unit of the temperature: **C** (default), **K** or **F**.

**index**, **zone**, **subzone**
:   Zone and subzone of the events, and a sensor index added to the index of each measurement. Default 0. Each sensor that is found gets the first free index from **index** in steps of 4 (0, 4, 8, ...).

**temperature-correction**, **height**, **sea-level-pressure**
:   Subtracted from the temperature (°C); height above sea level (m) for the sea level pressure; pressure at sea level (Pa, default 101325) for the altitude.

**measurements**
:   For each of **temperature**, **pressure**, **sea-level-pressure** and **altitude**: **enable** (default true; *false* alone is short for { "enable" : false }), **index** (defaults in the table above) and **guid-id** (-1, the default: the driver's GUID; 0-65535: the two last bytes of the GUID).

**oversampling-temperature**, **oversampling-pressure**
:   1, 2, 4, 8, 16, 32, 64 or 128; for the pressure also 0 (not measured: only the temperature is sent). Defaults 2 and 16.

**filter**
:   IIR filter coefficient: 0, 1, 3, 7, 15, 31, 63 or 127. Default 0 (off): in forced mode the readings are far apart.

**spi-speed**
:   SPI clock in Hz. Default 1000000.

**autodetect**, **autodetect-devices**
:   Look for sensors when the driver starts (default true), on these I2C buses (empty: all */dev/i2c-\**).

**report-errors**
:   Send CLASS1.ERROR when a sensor stops answering. Default true.

**sensors**
:   Sensors that are always used. Each has **device**, and optionally **address** (0x46, the default, or 0x47), **name**, **enable**, **index**, **zone**, **subzone**, **temperature-correction**, **height**, **sea-level-pressure** and **measurements**.

**debug**, **rx-filter**, **max-queue-size**, **write**, **logging**
:   As for all VSCP Level II drivers. The driver does not act on events from the host.

# EXAMPLES

A sensor on I2C bus 1 at 0x47, 420 m above sea level, with the highest pressure oversampling, as CLASS2.MEASUREMENT_FLOAT:

    "vscp-class" : 1060, "autodetect" : false, "oversampling-pressure" : 128,
    "sensors" : [ { "device" : "/dev/i2c-1", "address" : "0x47", "height" : 420 } ]

# FILES

*/var/lib/vscp/drivers/level2/libvscpl2drv-rpi-bmp5.so*
:   The driver.

*/usr/local/share/vscpl2drv-rpi-bmp5/bmp5.json*
:   Sample configuration.

# SEE ALSO

**vscpd**(8), **vscpl2drv-rpi-bme680**(1)

The source code and the full documentation: <https://github.com/grodansparadis/vscpl2drv-rpi-bmp5> and <https://grodansparadis.github.io/vscpl2drv-rpi-bmp5>

# COPYRIGHT

Copyright 2000-2026 Åke Hedman, Grodans Paradis AB. See the LICENSE file of the driver.
