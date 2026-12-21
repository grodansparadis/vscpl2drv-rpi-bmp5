// bmp5sensor.h:
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman and contributors, the VSCP Project
// <info@vscp.org>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
// ----------------------------------------------------------------------------
//  A Bosch BMP580, BMP581 or BMP585 barometric pressure sensor on an I2C bus
//  or an SPI device, read with Bosch Sensortec's BMP5 Sensor API, or a
//  simulated one for tests.
// ----------------------------------------------------------------------------

#if !defined(VSCP_BMP5SENSOR_H__INCLUDED_)
#define VSCP_BMP5SENSOR_H__INCLUDED_

#include <stdint.h>
#include <string>

#include "bmp5.h"

#include "i2c.h"
#include "spi.h"

// A device that starts with this is a simulated sensor
#define BMP5_SIMULATE "simulate:"

// A device that starts with this is on SPI
#define BMP5_SPIDEV "/dev/spidev"

// The I2C addresses (SDO low / high)
#define BMP5_ADDRESS_LOW  BMP5_I2C_ADDR_PRIM // 0x46
#define BMP5_ADDRESS_HIGH BMP5_I2C_ADDR_SEC  // 0x47

///////////////////////////////////////////////////////////////////////////////
// bmp5_settings_t
//
// How the chip measures
//

struct bmp5_settings_t {
  uint8_t osTemperature; // Oversampling code (BMP5_OVERSAMPLING_*): 0 x1, 1 x2, ... 7 x128
  uint8_t osPressure;    // Oversampling code
  bool bPressure;        // Measure the pressure (the temperature is always measured)
  uint8_t filter;        // IIR filter code (0 bypass, 1-7: coefficient 1, 3, 7, 15, 31, 63, 127)
};

///////////////////////////////////////////////////////////////////////////////
// bmp5_data_t
//
// A reading
//

struct bmp5_data_t {
  double temperature; // °C
  bool bPressure;     // A pressure was measured
  double pressure;    // Pa
};

///////////////////////////////////////////////////////////////////////////////
// CBmp5
//

class CBmp5 {
public:
  CBmp5(void);
  ~CBmp5(void);

  /*!
    @brief Open the sensor (the bus only: init() talks to the chip)
    @param device The I2C bus (/dev/i2c-N), the SPI device (/dev/spidevB.C)
      or a simulated sensor (it answers at address 0x46)
    @param address The I2C address (0x46 or 0x47), not used with SPI
    @param spiSpeed SPI clock in Hz
    @param errmsg Set to a description of the problem if the open fails
    @return true on success
  */
  bool open(const std::string &device, uint8_t address, uint32_t spiSpeed, std::string &errmsg);

  /*!
    @brief Close the sensor
  */
  void close(void);

  /*!
    @brief Check if the sensor is open
  */
  bool isOpen(void) const { return m_bOpen; }

  /*!
    @brief Check that a BMP580, BMP581 or BMP585 answers (chip id 0x50 or
      0x51). Only reads the chip id: nothing is written to the device.
    @return true if it does
  */
  bool probe(void);

  /*!
    @brief Reset the chip, check its id and that its NVM is ready
      (bmp5_soft_reset, bmp5_init) and set it up for forced measurements
    @param settings How to measure
    @param errmsg Set to a description of the problem if it fails
    @return true on success
  */
  bool init(const bmp5_settings_t &settings, std::string &errmsg);

  /*!
    @brief Check that init() has been done
  */
  bool isInitialized(void) const { return m_bInitialized; }

  /*!
    @brief Forget the init (the chip must be set up again)
  */
  void setUninitialized(void) { m_bInitialized = false; }

  /*!
    @brief The chip name: BMP585 (chip id 0x51), or BMP580/BMP581 (chip id
      0x50, which both have)
  */
  const char *chipName(void) const;

  /*!
    @brief Start a forced mode measurement
    @return true if the chip answered
  */
  bool startMeasurement(void);

  /*!
    @brief Read the measurement
    @param data The reading
    @param bReady Set to true if the measurement was done (data ready)
    @return true if the chip answered
  */
  bool readData(bmp5_data_t &data, bool &bReady);

  /*!
    @brief About the time a measurement takes, in ms. readData() tells when
      it is done.
  */
  static int measurementTime(const bmp5_settings_t &settings);

  /*!
    @brief Oversampling register code from a factor (1, 2, 4, ... 128)
    @return The code, or -1 if the factor is not one of them
  */
  static int oversamplingCode(int factor);

  /*!
    @brief IIR filter register code from a coefficient (0, 1, 3, 7, 15, 31,
      63, 127)
    @return The code, or -1 if the coefficient is not one of them
  */
  static int filterCode(int coefficient);

  /*!
    @brief The device name (bus or simulated sensor)
  */
  const std::string &getDevice(void) const { return m_device; }

  /*!
    @brief The I2C address
  */
  uint8_t getAddress(void) const { return m_address; }

  /*!
    @brief True if the sensor is on an SPI bus
  */
  bool isSpi(void) const { return BUS_SPI == m_bus; }

private:
  // The bus functions of the Bosch API (intf_ptr is the CBmp5)
  static BMP5_INTF_RET_TYPE busRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf_ptr);
  static BMP5_INTF_RET_TYPE busWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf_ptr);
  static void busDelay(uint32_t period, void *intf_ptr);

  /*!
    @brief Simulated sensor: a register was written
  */
  void simWrite(uint8_t reg, uint8_t value);

  /*!
    @brief Simulated sensor: the registers after power on or a soft reset
  */
  void simReset(void);

  enum busType { BUS_I2C, BUS_SPI, BUS_SIM };

  std::string m_device;    // Device name
  uint8_t m_address;       // I2C address
  busType m_bus;           // The kind of bus
  CI2c m_i2c;              // The I2C bus
  CSpi m_spi;              // The SPI bus
  bool m_bOpen;            // True when open
  bool m_bInitialized;     // True when set up for measurements
  struct bmp5_dev m_dev;   // The Bosch API's device
  struct bmp5_osr_odr_press_config m_osrOdr; // Oversampling and pressure enable, as set

  // Simulated sensor
  bool m_bSimPresent;      // It answers
  uint8_t m_simChipId;     // 0x50 (BMP580/BMP581) or 0x51 (BMP585)
  double m_simTemperature; // °C
  double m_simPressure;    // Pa
  uint8_t m_simRegs[256];  // The registers
};

#endif
