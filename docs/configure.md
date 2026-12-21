# Configure the driver

The driver is configured with a JSON file, or a JSON string given to the driver in place of the path to the file. Sample files are in the *resources/* folder of the repository, and */usr/local/share/vscpl2drv-rpi-bmp5/bmp5.json* is installed with the driver.

## Adding the driver to the VSCP daemon

Add the driver to the level II driver section of the VSCP daemon configuration file (default */etc/vscp/vscpd.json*):

```json
"drivers" : {
  "level2" : [
    {
      "enable" : true,
      "name" : "environment",
      "path-driver" : "/var/lib/vscp/drivers/level2/libvscpl2drv-rpi-bmp5.so",
      "path-config" : "/etc/vscp/bmp5.json",
      "guid" : "FF:FF:FF:FF:FF:FF:FF:FC:88:99:AA:BB:CC:DD:00:00"
    }
  ]
}
```

| Option | Description |
|--------|-------------|
| `enable` | The driver is loaded if `true`. |
| `name` | A name of your choice for the driver instance. |
| `path-driver` | Path to the driver. |
| `path-config` | Path to the driver configuration file (described below). |
| `guid` | GUID of the driver instance. The measurement events carry it (see `guid-id` below for giving each measurement its own). |

## The configuration file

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

### Readings

| Option | Default | Description |
|--------|---------|-------------|
| `interval` | 60 | Seconds between the readings. Decimals are allowed; the least is 1. |
| `vscp-class` | 10 | Class of the measurement events, see [Events](./using.md#measurement-events). |
| `coding` | `"float"` | Data coding of CLASS1.MEASUREMENT: `"float"`, `"string"` or `"normalized"`. |
| `temperature-unit` | `"C"` | Unit of the temperature: `"C"` (°C, unit 1), `"K"` (kelvin, unit 0) or `"F"` (°F, unit 2). |
| `report-errors` | true | Send [CLASS1.ERROR](./using.md#error-events) when a sensor stops answering. |

The other measurements are sent in their standard units: Pa and m.

### Location and corrections

These are the settings of the `[BME680]` section of the vscp-python-sensor-bme680 scripts (see [Moving from the Python scripts](./using.md#moving-from-the-python-scripts)). They can also be set for each sensor in `sensors`.

| Option | Default | Description |
|--------|---------|-------------|
| `temperature-correction` | 0 | Subtracted from the temperature, in °C. The board and the parts near it warm the chip, so it usually reads a little high; compare with a good thermometer next to it. |
| `height` | 0 | Height of the sensor above sea level, in m. Used for the sea level pressure. |
| `sea-level-pressure` | 101325 | Pressure at sea level, in Pa, now. Used for the altitude. The standard atmosphere's 101325 Pa gives an altitude that changes with the weather; set the current value (from a weather service) for a good altitude. Note: Pa, not hPa as in the Python scripts (1013.25 hPa is 101325 Pa). |

### Measurements

Each of the four measurements can be turned off, given its own sensor index, and given its own GUID:

```json
"measurements" : {
  "temperature" : { "enable" : true, "index" : 0, "guid-id" : -1 },
  "altitude" : false
}
```

| Measurement | Default index | |
|-------------|---------------|-|
| `temperature` | 0 | Temperature, minus `temperature-correction` |
| `pressure` | 1 | Pressure where the sensor is |
| `sea-level-pressure` | 2 | The pressure brought down to sea level from `height` |
| `altitude` | 3 | Altitude from the pressure and `sea-level-pressure` |

| Option | Default | Description |
|--------|---------|-------------|
| `enable` | true | Send the measurement. `"altitude" : false` is short for `"altitude" : { "enable" : false }`. |
| `index` | see above | Sensor index of the measurement. The sensor's `index` is added to it. |
| `guid-id` | -1 | -1: the event has the driver's GUID. 0-65535: the two last bytes of the GUID are set to this number (MSB first), so the measurement has a GUID of its own. This is the `id_*` setting of the Python scripts: with the driver's GUID ending in 00:00 and `guid-id` 1-4, each measurement gets GUID …:00:01 to …:00:04. |

Only the measurements given are changed; the others keep their settings. See [Events](./using.md#the-measurements) for how they are worked out.

### How the sensor measures

| Option | Default | Description |
|--------|---------|-------------|
| `oversampling-temperature` | 2 | Oversampling of the temperature: 1, 2, 4, 8, 16, 32, 64 or 128. More gives less noise and a longer measurement. |
| `oversampling-pressure` | 16 | Oversampling of the pressure: 1, 2, 4, 8, 16, 32, 64 or 128, or 0 to not measure the pressure (then only the temperature is sent). |
| `filter` | 0 | IIR filter coefficient of temperature and pressure: 0 (off), 1, 3, 7, 15, 31, 63 or 127. |
| `spi-speed` | 1000000 | SPI clock in Hz. |

With the defaults a measurement takes a few tens of ms; with x128 pressure oversampling about 0.2 s. The driver waits for the chip's data ready flag, so the time does not have to be known.

The IIR filter averages each reading with the ones before it. In forced mode the readings are `interval` seconds apart, so a filter makes a real change show up over many readings: it is off by default. Turn it on with a short `interval` if the readings are too noisy.

### Finding the sensors

| Option | Default | Description |
|--------|---------|-------------|
| `autodetect` | true | Look for sensors when the driver starts. |
| `autodetect-devices` | `[]` | The I²C buses to look at. Empty: all `/dev/i2c-*`. |
| `index` | 0 | Added to the measurements' indexes. Each sensor found gets the first free one of `index`, `index` + 4, `index` + 8, ... |
| `zone`, `subzone` | 0 | Zone and subzone of the events. |

Autodetection looks at addresses 0x46 and 0x47 on each bus and uses the chips with chip id 0x50 (BMP580 and BMP581) or 0x51 (BMP585). SPI sensors are not looked for, since an SPI device does not tell what is on it: list them in `sensors`. The sensors are found in bus number order, 0x46 before 0x47. The log tells which bus and address got which index.

With more than two sensors, CLASS1.MEASUREMENT runs out of sensor indexes: it has 0-7 only, and one sensor uses four. Use class 65, 1040 or 1060 (index 0-255, and zone and subzone), give the sensors different `zone` or `subzone` with those classes, or give the measurements their own GUIDs with `guid-id`.

### Sensors

Sensors listed in `sensors` are always used, also when autodetection is off:

```json
"sensors" : [
  { "device" : "/dev/i2c-1", "address" : "0x47", "name" : "living room", "zone" : 1,
    "height" : 420, "temperature-correction" : 1.5 },
  { "device" : "/dev/spidev0.0", "name" : "garage", "index" : 8, "zone" : 2,
    "measurements" : { "altitude" : false } }
]
```

| Option | Default | Description |
|--------|---------|-------------|
| `device` | (required) | The I²C bus, `/dev/i2c-N`, or the SPI device, `/dev/spidevB.C`. |
| `address` | 0x46 | The I²C address, as a number (70) or a string (`"0x46"`): 0x46 with SDO low, 0x47 with SDO high. Not used with SPI. |
| `name` | the device | Name in the log. |
| `index` | `index` | Added to the measurements' indexes. |
| `zone`, `subzone` | `zone`, `subzone` | Zone and subzone of the events. |
| `temperature-correction`, `height`, `sea-level-pressure` | the driver's | As above, for this sensor. |
| `measurements` | the driver's | As above: only the measurements and options given replace the driver's. |
| `enable` | true | Set to false to leave the sensor out. |

A listed sensor that does not answer is still used: the driver reports it with CLASS1.ERROR and starts sending its readings when it answers. Autodetection skips the bus and address pairs listed in `sensors`. The driver does not start if no sensor is listed and none is found.

### Simulated sensors

For tests without hardware, a device can be `simulate:<°C>,<Pa>[,bmp585]`, for example `simulate:21.5,101325`: a BMP580/BMP581 (or with `,bmp585` a BMP585) at address 0x46 with those readings. It has the registers Bosch's code uses, and makes its reading when a forced measurement is started. `simulate:none` is a missing sensor.

### General

| Option | Default | Description |
|--------|---------|-------------|
| `debug` | false | Log every reading. |
| `write` | false | Not used: the driver has no settings that can be changed remotely. |
| `rx-filter` | all | Filter for the events from the host. The driver does not act on them. |
| `max-queue-size` | 32000 | Maximum number of events in the queues. |

### Logging

| Option | Description |
|--------|-------------|
| `console-enable-log` | Log to the console. |
| `console-log-level` | off, critical, error, warn, info, debug or trace. |
| `console-pattern` | [spdlog pattern](https://github.com/gabime/spdlog/wiki/3.-Custom-formatting). |
| `file-enable-log` | Log to a file. |
| `file-log-level` | off, critical, error, warn, info, debug or trace. |
| `file-pattern` | spdlog pattern. |
| `file-path` | The log file. The user that runs the driver must be allowed to write it. |
| `file-max-size` | Size in bytes at which the file is rotated. |
| `file-max-files` | Number of rotated files kept. |

[filename](./bottom-copyright.md ':include')
