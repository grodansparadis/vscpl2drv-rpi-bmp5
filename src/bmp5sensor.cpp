// bmp5sensor.cpp:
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
//  The chip is read with Bosch Sensortec's BMP5 Sensor API
//  (https://github.com/boschsensortec/BMP5_SensorAPI), Copyright (c) 2022
//  Bosch Sensortec GmbH, BSD-3-Clause, with its floating point output. This
//  file gives it the I2C and SPI buses.
//
//  The BMP5 compensates its readings itself: the temperature registers hold
//  °C × 65536 and the pressure registers Pa × 64. The simulated sensor has
//  the registers Bosch's code uses, and makes a reading when a forced
//  measurement is started.
// ----------------------------------------------------------------------------

#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

#include <stdlib.h>
#include <string.h>

#include "bmp5sensor.h"

// Registers of the simulated sensor that the Bosch API has no name for
#define SIM_REG_REV_ID 0x02

// The simulated sensor's register values after a reset
#define SIM_REV_ID         0x32
#define SIM_STATUS_NVM_RDY 0x02 // STATUS: NVM ready, no NVM error
#define SIM_ODR_CONFIG     0x70 // ODR_CONFIG: 1 Hz, deep standby allowed, standby

// The power mode bits of ODR_CONFIG
#define SIM_POWERMODE_MASK 0x03

// The pressure enable bit of OSR_CONFIG
#define SIM_PRESS_EN 0x40

// The data ready bit of INT_SOURCE and INT_STATUS
#define SIM_DRDY 0x01

///////////////////////////////////////////////////////////////////////////////
// Constructor
//

CBmp5::CBmp5(void)
{
  m_address        = BMP5_ADDRESS_LOW;
  m_bus            = BUS_I2C;
  m_bOpen          = false;
  m_bInitialized   = false;
  m_bSimPresent    = false;
  m_simChipId      = BMP5_CHIP_ID_PRIM;
  m_simTemperature = 0;
  m_simPressure    = 0;
  memset(&m_dev, 0, sizeof(m_dev));
  memset(&m_osrOdr, 0, sizeof(m_osrOdr));
  memset(m_simRegs, 0, sizeof(m_simRegs));
}

///////////////////////////////////////////////////////////////////////////////
// Destructor
//

CBmp5::~CBmp5(void)
{
  close();
}

///////////////////////////////////////////////////////////////////////////////
// open
//

bool
CBmp5::open(const std::string &device, uint8_t address, uint32_t spiSpeed, std::string &errmsg)
{
  close();
  m_device       = device;
  m_address      = address;
  m_bInitialized = false;

  // Simulated sensor: "simulate:<°C>,<Pa>[,bmp585]" (it answers at 0x46) or
  // "simulate:none" (no sensor: it does not answer)
  if (0 == device.rfind(BMP5_SIMULATE, 0)) {
    std::string what = device.substr(strlen(BMP5_SIMULATE));
    m_simChipId      = BMP5_CHIP_ID_PRIM;
    if ("none" == what) {
      m_bSimPresent = false;
    }
    else {
      std::vector<std::string> parts;
      size_t start = 0;
      while (true) {
        size_t pos = what.find(',', start);
        parts.push_back(what.substr(start, (std::string::npos == pos) ? std::string::npos : pos - start));
        if (std::string::npos == pos) {
          break;
        }
        start = pos + 1;
      }
      if (!parts.empty() && ("bmp585" == parts.back())) {
        m_simChipId = BMP5_CHIP_ID_SEC;
        parts.pop_back();
      }
      double v[2] = { 0, 0 };
      bool ok     = (2 == parts.size());
      for (size_t i = 0; ok && (i < parts.size()); i++) {
        char *pend = NULL;
        v[i]       = strtod(parts[i].c_str(), &pend);
        ok         = !parts[i].empty() && (NULL != pend) && (0 == *pend);
      }
      ok = ok && (v[0] >= -40) && (v[0] <= 85) && (v[1] >= 30000) && (v[1] <= 125000);
      if (!ok) {
        errmsg = "'" + device +
                 "' is not a simulated sensor (simulate:<-40-85 °C>,<30000-125000 Pa>[,bmp585] or simulate:none)";
        return false;
      }
      m_simTemperature = v[0];
      m_simPressure    = v[1];
      m_bSimPresent    = (BMP5_ADDRESS_LOW == address);
    }
    simReset();
    m_bus   = BUS_SIM;
    m_bOpen = true;
    return true;
  }

  if (0 == device.rfind(BMP5_SPIDEV, 0)) {
    m_bus = BUS_SPI;
    // SPI mode 0 (the BMP5 also takes mode 3)
    if (!m_spi.open(device, spiSpeed, 0, errmsg)) {
      return false;
    }
    m_bOpen = true;
    return true;
  }

  m_bus = BUS_I2C;
  if (!m_i2c.open(device, address, errmsg)) {
    return false;
  }
  m_bOpen = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// close
//

void
CBmp5::close(void)
{
  if (m_bOpen && m_bInitialized) {
    // Standby (it goes back to standby after a forced measurement anyway)
    bmp5_set_power_mode(BMP5_POWERMODE_STANDBY, &m_dev);
  }
  m_i2c.close();
  m_spi.close();
  m_bOpen        = false;
  m_bInitialized = false;
}

///////////////////////////////////////////////////////////////////////////////
// probe
//

bool
CBmp5::probe(void)
{
  uint8_t id = 0;
  return (0 == busRead(BMP5_REG_CHIP_ID | (isSpi() ? BMP5_SPI_RD_MASK : 0), &id, 1, this)) &&
         ((BMP5_CHIP_ID_PRIM == id) || (BMP5_CHIP_ID_SEC == id));
}

///////////////////////////////////////////////////////////////////////////////
// chipName
//

const char *
CBmp5::chipName(void) const
{
  return (BMP5_CHIP_ID_SEC == m_dev.chip_id) ? "BMP585" : "BMP580/BMP581";
}

///////////////////////////////////////////////////////////////////////////////
// init
//

bool
CBmp5::init(const bmp5_settings_t &settings, std::string &errmsg)
{
  m_bInitialized = false;
  if (!m_bOpen) {
    errmsg = "is not open";
    return false;
  }

  memset(&m_dev, 0, sizeof(m_dev));
  m_dev.intf     = isSpi() ? BMP5_SPI_INTF : BMP5_I2C_INTF;
  m_dev.read     = busRead;
  m_dev.write    = busWrite;
  m_dev.delay_us = busDelay;
  m_dev.intf_ptr = this;

  // On SPI, a first read switches the chip from I2C to SPI
  if (isSpi()) {
    uint8_t id = 0;
    busRead(BMP5_REG_CHIP_ID | BMP5_SPI_RD_MASK, &id, 1, this);
  }

  auto failed = [&](const char *what, int8_t rslt) {
    switch (rslt) {
      case BMP5_E_COM_FAIL:
        errmsg = "does not answer";
        break;
      case BMP5_E_DEV_NOT_FOUND: {
        uint8_t id = 0;
        busRead(BMP5_REG_CHIP_ID | (isSpi() ? BMP5_SPI_RD_MASK : 0), &id, 1, this);
        char buf[80];
        snprintf(buf, sizeof(buf), "is not a BMP580, BMP581 or BMP585 (chip id 0x%02X)", id);
        errmsg = buf;
        break;
      }
      case BMP5_E_INVALID_CHIP_ID:
        errmsg = "answers with chip id 0: is it a BMP580, BMP581 or BMP585?";
        break;
      case BMP5_E_NVM_NOT_READY:
        errmsg = "has its NVM not ready (or an NVM error)";
        break;
      case BMP5_E_POR_SOFTRESET:
        errmsg = "did not report that its soft reset was done";
        break;
      default:
        errmsg = std::string("failed in ") + what + " (BMP5 API error " + std::to_string(rslt) + ")";
        break;
    }
    return false;
  };

  // Reset, then check the chip id and that the NVM is ready
  int8_t rslt = bmp5_soft_reset(&m_dev);
  if (BMP5_OK != rslt) {
    // A chip that does not answer, or another chip, says more in bmp5_init
    int8_t r = bmp5_init(&m_dev);
    return failed("bmp5_soft_reset", (BMP5_OK != r) ? r : rslt);
  }
  rslt = bmp5_init(&m_dev);
  if (BMP5_OK != rslt) {
    return failed("bmp5_init", rslt);
  }

  // Standby, then the settings, as in Bosch's forced mode example
  rslt = bmp5_set_power_mode(BMP5_POWERMODE_STANDBY, &m_dev);
  if (BMP5_OK != rslt) {
    return failed("bmp5_set_power_mode", rslt);
  }

  memset(&m_osrOdr, 0, sizeof(m_osrOdr));
  m_osrOdr.osr_t    = settings.osTemperature;
  m_osrOdr.osr_p    = settings.osPressure;
  m_osrOdr.press_en = settings.bPressure ? BMP5_ENABLE : BMP5_DISABLE;
  m_osrOdr.odr      = BMP5_ODR_01_HZ; // Not used in forced mode
  rslt              = bmp5_set_osr_odr_press_config(&m_osrOdr, &m_dev);
  if (BMP5_OK != rslt) {
    return failed("bmp5_set_osr_odr_press_config", rslt);
  }

  // The IIR filter keeps its state from one forced measurement to the next
  struct bmp5_iir_config iir;
  memset(&iir, 0, sizeof(iir));
  iir.set_iir_t = settings.filter;
  iir.set_iir_p = settings.filter;
  rslt          = bmp5_set_iir_config(&iir, &m_dev);
  if (BMP5_OK != rslt) {
    return failed("bmp5_set_iir_config", rslt);
  }

  // The data ready flag in INT_STATUS tells when a measurement is done
  rslt = bmp5_configure_interrupt(BMP5_PULSED, BMP5_ACTIVE_HIGH, BMP5_INTR_PUSH_PULL, BMP5_INTR_ENABLE, &m_dev);
  if (BMP5_OK != rslt) {
    return failed("bmp5_configure_interrupt", rslt);
  }
  struct bmp5_int_source_select src;
  memset(&src, 0, sizeof(src));
  src.drdy_en = BMP5_ENABLE;
  rslt        = bmp5_int_source_select(&src, &m_dev);
  if (BMP5_OK != rslt) {
    return failed("bmp5_int_source_select", rslt);
  }

  m_bInitialized = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// startMeasurement
//

bool
CBmp5::startMeasurement(void)
{
  if (!m_bInitialized) {
    return false;
  }
  // Clear an old data ready flag first
  uint8_t status = 0;
  if (BMP5_OK != bmp5_get_interrupt_status(&status, &m_dev)) {
    return false;
  }
  return BMP5_OK == bmp5_set_power_mode(BMP5_POWERMODE_FORCED, &m_dev);
}

///////////////////////////////////////////////////////////////////////////////
// readData
//

bool
CBmp5::readData(bmp5_data_t &data, bool &bReady)
{
  memset(&data, 0, sizeof(data));
  bReady = false;
  if (!m_bInitialized) {
    return false;
  }

  uint8_t status = 0;
  if (BMP5_OK != bmp5_get_interrupt_status(&status, &m_dev)) {
    return false;
  }
  if (!(status & BMP5_INT_ASSERTED_DRDY)) {
    return true; // Not done yet
  }

  struct bmp5_sensor_data d;
  if (BMP5_OK != bmp5_get_sensor_data(&d, &m_osrOdr, &m_dev)) {
    return false;
  }
  data.temperature = d.temperature;
  data.bPressure   = (BMP5_ENABLE == m_osrOdr.press_en);
  data.pressure    = d.pressure;
  bReady           = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// measurementTime
//
// An estimate from the highest output data rates of the oversampling
// settings in the datasheet; readData() tells when the reading is done.
//

int
CBmp5::measurementTime(const bmp5_settings_t &settings)
{
  int osrT = 1 << settings.osTemperature;
  int osrP = settings.bPressure ? (1 << settings.osPressure) : 0;
  return 2 + static_cast<int>(ceil(0.5 * osrT + 1.5 * osrP));
}

///////////////////////////////////////////////////////////////////////////////
// oversamplingCode
//

int
CBmp5::oversamplingCode(int factor)
{
  for (int code = BMP5_OVERSAMPLING_1X; code <= BMP5_OVERSAMPLING_128X; code++) {
    if ((1 << code) == factor) {
      return code;
    }
  }
  return -1;
}

///////////////////////////////////////////////////////////////////////////////
// filterCode
//

int
CBmp5::filterCode(int coefficient)
{
  static const int coefficients[] = { 0, 1, 3, 7, 15, 31, 63, 127 };
  for (int code = 0; code < 8; code++) {
    if (coefficients[code] == coefficient) {
      return code;
    }
  }
  return -1;
}

///////////////////////////////////////////////////////////////////////////////
// busRead
//

BMP5_INTF_RET_TYPE
CBmp5::busRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf_ptr)
{
  CBmp5 *p = static_cast<CBmp5 *>(intf_ptr);
  if ((NULL == p) || !p->m_bOpen) {
    return -1;
  }

  switch (p->m_bus) {

    case BUS_SIM:
      if (!p->m_bSimPresent) {
        return -1;
      }
      for (uint32_t i = 0; i < len; i++) {
        uint8_t r = static_cast<uint8_t>(reg + i);
        pdata[i]  = p->m_simRegs[r];
        if (BMP5_REG_INT_STATUS == r) {
          p->m_simRegs[r] = 0; // Cleared when read
        }
      }
      return 0;

    case BUS_SPI: {
      // The Bosch API has set the read bit of the register address
      std::vector<uint8_t> tx(len + 1, 0);
      std::vector<uint8_t> rx(len + 1, 0);
      tx[0] = reg;
      if (!p->m_spi.transfer(tx.data(), rx.data(), len + 1)) {
        return -1;
      }
      memcpy(pdata, rx.data() + 1, len);
      return 0;
    }

    default:
      return p->m_i2c.writeRead(&reg, 1, pdata, len) ? 0 : -1;
  }
}

///////////////////////////////////////////////////////////////////////////////
// busWrite
//

BMP5_INTF_RET_TYPE
CBmp5::busWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf_ptr)
{
  CBmp5 *p = static_cast<CBmp5 *>(intf_ptr);
  if ((NULL == p) || !p->m_bOpen || (0 == len)) {
    return -1;
  }

  if (BUS_SIM == p->m_bus) {
    if (!p->m_bSimPresent) {
      return -1;
    }
    for (uint32_t i = 0; i < len; i++) {
      p->simWrite(static_cast<uint8_t>(reg + i), pdata[i]);
    }
    return 0;
  }

  // Consecutive registers from reg (on SPI the Bosch API writes one at a
  // time, with the read bit clear)
  std::vector<uint8_t> buf(len + 1);
  buf[0] = reg;
  memcpy(buf.data() + 1, pdata, len);

  if (BUS_SPI == p->m_bus) {
    std::vector<uint8_t> rx(len + 1, 0);
    return p->m_spi.transfer(buf.data(), rx.data(), len + 1) ? 0 : -1;
  }
  return p->m_i2c.write(buf.data(), len + 1) ? 0 : -1;
}

///////////////////////////////////////////////////////////////////////////////
// busDelay
//

void
CBmp5::busDelay(uint32_t period, void *intf_ptr)
{
  CBmp5 *p = static_cast<CBmp5 *>(intf_ptr);
  if ((NULL != p) && (BUS_SIM == p->m_bus)) {
    return; // The simulated sensor is never busy
  }
  std::this_thread::sleep_for(std::chrono::microseconds(period));
}

///////////////////////////////////////////////////////////////////////////////
// simReset
//

void
CBmp5::simReset(void)
{
  memset(m_simRegs, 0, sizeof(m_simRegs));
  m_simRegs[BMP5_REG_CHIP_ID]    = m_simChipId;
  m_simRegs[SIM_REG_REV_ID]      = SIM_REV_ID;
  m_simRegs[BMP5_REG_STATUS]     = SIM_STATUS_NVM_RDY;
  m_simRegs[BMP5_REG_INT_STATUS] = BMP5_INT_ASSERTED_POR_SOFTRESET_COMPLETE;
  m_simRegs[BMP5_REG_ODR_CONFIG] = SIM_ODR_CONFIG;
}

///////////////////////////////////////////////////////////////////////////////
// simWrite
//

void
CBmp5::simWrite(uint8_t reg, uint8_t value)
{
  if (BMP5_REG_CMD == reg) {
    if (BMP5_SOFT_RESET_CMD == value) {
      simReset();
    }
    return;
  }
  if ((BMP5_REG_CHIP_ID == reg) || (SIM_REG_REV_ID == reg) || (BMP5_REG_STATUS == reg) ||
      (BMP5_REG_INT_STATUS == reg)) {
    return; // Read only
  }
  m_simRegs[reg] = value;

  // A forced measurement is done at once: the readings, back to standby,
  // and data ready
  if ((BMP5_REG_ODR_CONFIG == reg) && (BMP5_POWERMODE_FORCED == (value & SIM_POWERMODE_MASK))) {
    int32_t t  = static_cast<int32_t>(lround(m_simTemperature * 65536.0));
    uint32_t p = (m_simRegs[BMP5_REG_OSR_CONFIG] & SIM_PRESS_EN) ? static_cast<uint32_t>(lround(m_simPressure * 64.0))
                                                                 : 0;
    uint32_t tu = static_cast<uint32_t>(t) & 0xFFFFFF;
    m_simRegs[BMP5_REG_TEMP_DATA_XLSB]     = tu & 0xFF;
    m_simRegs[BMP5_REG_TEMP_DATA_XLSB + 1] = (tu >> 8) & 0xFF;
    m_simRegs[BMP5_REG_TEMP_DATA_XLSB + 2] = (tu >> 16) & 0xFF;
    m_simRegs[BMP5_REG_PRESS_DATA_XLSB]     = p & 0xFF;
    m_simRegs[BMP5_REG_PRESS_DATA_XLSB + 1] = (p >> 8) & 0xFF;
    m_simRegs[BMP5_REG_PRESS_DATA_XLSB + 2] = (p >> 16) & 0xFF;
    m_simRegs[BMP5_REG_ODR_CONFIG] &= static_cast<uint8_t>(~SIM_POWERMODE_MASK);
    if (m_simRegs[BMP5_REG_INT_SOURCE] & SIM_DRDY) {
      m_simRegs[BMP5_REG_INT_STATUS] |= BMP5_INT_ASSERTED_DRDY;
    }
  }
}
