// rpi-bmp5.h:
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
//  The main driver class of the BMP5 driver. It finds BMP580, BMP581 and
//  BMP585 barometric pressure sensors on the I2C buses (or uses the
//  configured ones, on I2C or SPI), makes a forced mode measurement in each
//  at the configured interval and sends temperature, pressure, sea level
//  pressure and altitude as VSCP measurement events.
// ----------------------------------------------------------------------------

#if !defined(VSCP_RPI_BMP5_DRV_H__INCLUDED_)
#define VSCP_RPI_BMP5_DRV_H__INCLUDED_

#include <chrono>
#include <list>
#include <vector>
#include <string>

#include <pthread.h>
#include <stdio.h>
#include <string.h>

#include <semaphore.h>
#include <syslog.h>
#include <unistd.h>

#include <time.h>

#include <guid.h>
#include <vscp.h>

#include <nlohmann/json.hpp> // Needs C++11  -std=c++11

#include "spdlog/sinks/rotating_file_sink.h"
#include "spdlog/spdlog.h"

#include "bmp5sensor.h"

// https://github.com/nlohmann/json
using json = nlohmann::json;

// Maximum number of events in the send queue
const uint16_t MAX_ITEMS_IN_QUEUE = 32000;

#define DRIVER_COPYRIGHT "Copyright © 2000-2026 Ake Hedman, the VSCP Project, https://www.vscp.org"

// Data coding of CLASS1.MEASUREMENT events
enum class measurementCoding { FLOAT, STRING, NORMALIZED };

// Least interval between readings (seconds)
#define BMP5DRV_MIN_INTERVAL 1.0

// Default SPI clock (Hz)
#define BMP5DRV_SPI_SPEED 1000000

// Times a finished measurement is looked for after the time it should take
#define BMP5DRV_READ_TRIES 30

// Time between those tries (ms)
#define BMP5DRV_READ_RETRY_MS 10

// Standard atmosphere at sea level (Pa)
#define BMP5DRV_STD_SEA_LEVEL_PRESSURE 101325.0

///////////////////////////////////////////////////////////////////////////////
// The measurements
//

enum measurementId {
  MEAS_TEMPERATURE = 0,    // °C (or K, °F)
  MEAS_PRESSURE,           // Pa
  MEAS_SEA_LEVEL_PRESSURE, // Pa, the pressure at sea level from the height
  MEAS_ALTITUDE,           // m, from the pressure and the sea level pressure
  MEAS_COUNT
};

// Temperature unit of the temperature events
enum temperatureUnit { UNIT_KELVIN = 0, UNIT_CELSIUS = 1, UNIT_FAHRENHEIT = 2 };

///////////////////////////////////////////////////////////////////////////////
// measurement_t
//
// How one measurement is sent
//

struct measurement_t {
  bool bEnable;   // Send it
  uint8_t index;  // Sensor index (added to the sensor's index)
  int32_t guidId; // -1: the driver GUID, else the two last GUID bytes (MSB, LSB)
};

///////////////////////////////////////////////////////////////////////////////
// sensor_t
//
// One BMP5: where it is, where its events go and its state
//

struct sensor_t {
  std::string device;                            // I2C bus, SPI device or simulated sensor
  uint8_t address;                               // I2C address
  std::string name;                              // Name in the log
  uint8_t index;                                 // Added to the measurements' sensor indexes
  uint8_t zone;                                  // Zone of its events
  uint8_t subzone;                               // Subzone of its events
  double temperatureCorrection;                  // Subtracted from the temperature (°C)
  double height;                                 // Height above sea level (m)
  double seaLevelPressure;                       // Sea level pressure for the altitude (Pa)
  measurement_t meas[MEAS_COUNT];                // The measurements
  bool bAutodetected;                            // Found by autodetection
  bool bLostReported;                            // Sensor not answering reported
  bool bDue;                                     // A reading is due
  bool bMeasuring;                               // A measurement has been started
  int tries;                                     // Times the result has been looked for
  std::chrono::steady_clock::time_point readyAt; // When the measurement is done
  CBmp5 *psensor;                              // The sensor
};

///////////////////////////////////////////////////////////////////////////////
// CBmp5Drv
//
// The main driver class. The VSCP driver API (see vscpl2drv-rpi-bmp5.cpp)
// forwards all calls to an instance of this class.
//

class CBmp5Drv {

public:
  CBmp5Drv(void);
  ~CBmp5Drv(void);

  /*!
    @brief Init and start the driver
    @param path Path to configuration file (or JSON configuration string)
    @param pguid Pointer to GUID for the driver
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int open(std::string &path, const uint8_t *pguid);

  /*!
    @brief Close the driver
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int close(void);

  /*!
    @brief Load configuration from file or JSON string
    @param path Path to configuration file or a JSON configuration string
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
            VSCP_ERROR_PARSING if there is a parsing error.
  */
  int doLoadConfig(std::string &path);

  /*!
    @brief Save configuration to file
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int doSaveConfig(void);

  /*!
    @brief Start the driver worker thread
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int start(void);

  /*!
    @brief Stop the driver worker thread
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int stop(void);

  /*!
    @brief Restart the driver worker thread
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int restart(void);

  /*!
    @brief Add an event to the send queue (host --> driver --> device)
    @param pEvent Pointer to the VSCP event. The driver takes over ownership
      of the event and will free it when it has been handled.
    @return VSCP_ERROR_SUCCESS on success, otherwise VSCP error code.
  */
  int addEvent2SendQueue(const vscpEvent *pEvent);

  /*!
    @brief Add an event to the receive queue (device --> driver --> host)
    @param pEvent Pointer to the VSCP event. The driver takes over ownership
      of the event and will free it when it has been handled.
    @return VSCP_ERROR_SUCCESS on success, otherwise VSCP error code.
  */
  int addEvent2ReceiveQueue(const vscpEvent *pEvent);

  /*!
    @brief Add an event ex to the receive queue (device --> driver --> host)
    @param ex Reference to the VSCP event ex
    @return VSCP_ERROR_SUCCESS on success, otherwise VSCP error code.
  */
  int addEvent2ReceiveQueue(vscpEventEx &ex);

  /*!
    @brief Open the configured sensors and find the others
    @return Number of sensors that are used
  */
  size_t openSensors(void);

  /*!
    @brief Close all sensors
  */
  void closeSensors(void);

  /*!
    @brief Work on a sensor: start a measurement, or read the one that is
      done and send its measurement events
    @param sensor The sensor
  */
  void readSensor(sensor_t &sensor);

  /*!
    @brief Send the measurement events of a reading
    @param sensor The sensor
    @param data The reading
  */
  void sendReading(sensor_t &sensor, const bmp5_data_t &data);

  /*!
    @brief Pressure at sea level
    @param pressure Pressure (Pa) at the height
    @param height Height above sea level (m)
    @return The pressure at sea level (Pa)
  */
  static double seaLevelPressure(double pressure, double height);

  /*!
    @brief Altitude from the pressure (international barometric formula)
    @param pressure Pressure (Pa)
    @param seaLevel Pressure at sea level (Pa)
    @return Altitude (m)
  */
  static double altitude(double pressure, double seaLevel);


  /*!
    @brief Make the measurement event of a value
    @param ex Event to fill in (GUID, class, type, data)
    @param sensor The sensor
    @param id Which measurement
    @param value The value
    @return true on success
  */
  bool makeMeasurementEvent(vscpEventEx &ex, const sensor_t &sensor, measurementId id, double value);

  /*!
    @brief Send CLASS1.ERROR for a sensor (sensor lost)
    @param sensor The sensor
    @param type Error type
  */
  void sendSensorError(const sensor_t &sensor, uint16_t type);

  /*!
    @brief Called by the worker thread when it starts
  */
  void workerStarted(void);

  /*!
    @brief Act on an event from the host (it has passed the rx-filter)
    @param pEvent The event
  */
  void handleHostEvent(const vscpEvent *pEvent);

  /*!
    @brief Periodic work, called by the worker thread between events
  */
  void poll(void);

public:
  /// Parsed Config file
  json m_j_config;

  // ------------------------------------------------------------------------

  // * * * Configuration

  /// Path to configuration file
  std::string m_path;

  /// True if config is remote writable
  bool m_bWriteEnable;

  /// Filters events we are not interested in
  vscpEventFilter m_rxfilter;

  /////////////////////////////////////////////////////////
  //                 Environmental sensors
  /////////////////////////////////////////////////////////

  double m_interval;                                // Seconds between readings
  uint16_t m_vscpClass;                             // Class of the measurement events
  measurementCoding m_coding;                       // Data coding (CLASS1.MEASUREMENT)
  temperatureUnit m_temperatureUnit;                // Unit of the temperature
  uint8_t m_index;                                  // Index of the sensors (added to the measurements' indexes)
  uint8_t m_zone;                                   // Zone of the sensors
  uint8_t m_subzone;                                // Subzone of the sensors
  double m_temperatureCorrection;                   // Subtracted from the temperature (°C)
  double m_height;                                  // Height above sea level (m)
  double m_seaLevelPressure;                        // Sea level pressure for the altitude (Pa)
  measurement_t m_meas[MEAS_COUNT];                 // The measurements
  bmp5_settings_t m_settings;                     // How the sensors measure
  uint32_t m_spiSpeed;                              // SPI clock (Hz)
  bool m_bAutodetect;                               // Look for sensors on the I2C buses
  std::vector<std::string> m_autodetectDevices;     // Buses to look at (empty: /dev/i2c-*)
  bool m_bReportErrors;                             // Send CLASS1.ERROR for lost sensors
  json m_j_sensors;                                 // Configured sensors
  std::vector<sensor_t> m_sensors;                  // The sensors in use
  std::chrono::steady_clock::time_point m_nextRead; // Time of the next reading

  /////////////////////////////////////////////////////////
  //                      Logging
  /////////////////////////////////////////////////////////

  bool m_bEnableFileLog;                       // True to enable logging
  spdlog::level::level_enum m_fileLogLevel;    // log level
  std::string m_fileLogPattern;                // log file pattern
  std::string m_path_to_log_file;              // Path to logfile
  uint32_t m_max_log_size;                     // Max size for logfile before rotating occurs
  uint16_t m_max_log_files;                    // Max log files to keep
  bool m_bConsoleLogEnable;                    // True to enable logging to console
  spdlog::level::level_enum m_consoleLogLevel; // log level
  std::string m_consoleLogPattern;             // Console log pattern

  // ------------------------------------------------------------------------

  bool m_bQuit;  // Flag to indicate that the worker thread should quit
  bool m_bDebug; // Debug flag (gives extra debug output)
  cguid m_guid;  // Driver GUID

  sem_t m_semReceiveQueue;               // Semaphore for receive queue
  pthread_mutex_t m_mutexReceiveQueue;   // Mutex for receive queue
  std::list<vscpEvent *> m_receiveQueue; // Receive queue

  sem_t m_semSendQueue;               // Semaphore for send queue
  pthread_mutex_t m_mutexSendQueue;   // Mutex for send queue
  std::list<vscpEvent *> m_sendQueue; // Send queue

  pthread_t m_workerThread; // Worker thread for the driver

private:
  uint16_t m_maxQueueSize; // Max size of send/receive queues
};

#endif // !defined(VSCP_RPI_BMP5_DRV_H__INCLUDED_)
