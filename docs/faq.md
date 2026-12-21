# FAQ

## The driver does not start: "No BMP580, BMP581 or BMP585 found"

* Check that I²C is on: `ls /dev/i2c-*` must list devices (see [Install the driver](./install.md#turn-on-i2c)).
* Check the wiring, and that the board has power. `i2cdetect -y 1` (package i2c-tools) must show `46` or `47`.
* A sensor on SPI is not found by itself: list it in `sensors` with its `/dev/spidevB.C`.
* Run the driver with `"debug" : true` and `"console-log-level" : "debug"`: the log tells which buses were looked at.
* List the sensor in `sensors`: a listed sensor is used even if it does not answer at start.

## "Failed to open /dev/i2c-1: Permission denied"

The user that runs the driver is not in the **i2c** group (**spi** for `/dev/spidev*`):

```bash
sudo usermod -aG i2c,spi vscp
```

Then restart the daemon (or log in again).

## "Failed to select address 0x47 on /dev/i2c-1: Device or resource busy"

A kernel driver has the sensor, see [Install the driver](./install.md#turn-on-i2c). Remove the overlay (or the device) and reboot.

## "is not a BMP580, BMP581 or BMP585 (chip id 0x..)"

Another chip answers at the address, and register 0x01 of it does not hold the chip id of a BMP5 (0x50 or 0x51). Check with `i2cdetect` what is on the bus, and the `address` in `sensors`.

## "has its NVM not ready"

The chip did not load its trimming data. Power it off and on. If it stays, the chip is damaged.

## The temperature is too high

The temperature is that of the chip, warmed by the board and anything near it. Set `temperature-correction` to the difference from a good thermometer next to it, and keep the sensor away from the Raspberry Pi's processor.

## The altitude changes with the weather

The altitude is worked out from the pressure, which changes with the weather. Set `sea-level-pressure` to the current pressure at sea level (from a weather service) for a good value, or turn the altitude off: `"measurements" : { "altitude" : false }`.

## Which oversampling should I use?

More oversampling gives less noise and a longer measurement. The default, x16 for the pressure and x2 for the temperature, is plenty for weather. Use x64 or x128 to see changes of a few centimetres in height, such as a floor in a building.

## Why is the filter off by default?

The IIR filter averages each reading with the ones before it. In forced mode, readings are `interval` seconds apart, so the filter smooths over minutes and makes a real change show up slowly. Turn it on for short intervals if the readings are too noisy.

## Can I use two sensors on one bus?

Yes, with SDO of one low (0x46) and of the other high (0x47). More sensors need more I²C buses, or SPI (one sensor per chip select). Each sensor found gets its own sensor indexes (0-3, 4-7, ...), so two sensors fit in CLASS1.MEASUREMENT. With more, use a class with room for more sensor indexes, see [Finding the sensors](./configure.md#finding-the-sensors).

## Does it read the BMP280, BMP388 or BMP390?

No. They are older chips with other registers, at addresses 0x76 and 0x77.

## Does it work on other computers than the Raspberry Pi?

Yes, on any Linux computer with I²C (i2c-dev) or SPI (spidev), such as BeagleBone, Orange Pi or Rock Pi boards.

## Where do I find the VSCP level II driver API specification?

[Here](https://grodansparadis.github.io/vscp-doc-spec/#/./vscp_driver_interfaces).

## Which license is used?

The driver code is released under the MIT license. The documentation is licensed under Creative Commons BY 4.0.

[filename](./bottom-copyright.md ':include')
