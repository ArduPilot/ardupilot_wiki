.. _code-overview-sensor-drivers:

==============
Sensor Drivers
==============

ArduPilot supports a wide variety of sensors from many different manufacturers.  One clear example of this can be seen in the :ref:`list of range finders <copter:common-rangefinder-landingpage>` (aka sonars, lidars).
This page attempts to explain how sensor drivers are written and integrated into the vehicle code.

Supported Protocols
===================

ArduPilot supports a wide variety of communication protocols including:

-  Analog / ADC
-  PWM / Pulse Width
-  I2C
-  SPI
-  Serial / UART
-  :ref:`DroneCAN <copter:common-uavcan-setup-advanced>`

Common Driver Architecture
==========================

Sensors that are common across vehicles (such as the range finder) are implemented as libraries which follow a "front-end / back-end" architecture.

-  The **front-end** is the main interface to the rest of the code and typically handles parameter storage, scheduling updates, smoothing and/or averaging values and logging.  The front-end is named after the library (i.e. `AP_RangeFinder <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RangeFinder/AP_RangeFinder.cpp>`__).
-  The **back-end** handles the low-level communication with the sensor.  There is normally a single back-end class for each type of sensor (i.e. `AP_RangeFinder_MaxsonarI2CXL.cpp <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RangeFinder/AP_RangeFinder_MaxsonarI2CXL.cpp>`__).

The front-end selects a rangefinder back-end using the ``RNGFNDx_TYPE`` parameter. A serial back-end also requires a UART configured with ``SERIALx_PROTOCOL=Rangefinder``.

How sensors are integrated into the vehicles
============================================

The vehicles read from the sensor libraries' front-end by calling their ``read()`` or ``update()`` methods from the :ref:`main loop's scheduler <code-overview-scheduling-your-new-code-to-run-intermittently>`.
For example in Copter, the `read_rangefinder() <https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/sensors.cpp>`__ method is scheduled to run at 20Hz.

.. note::

   Some very important sensors (like the `AP_InertialSensor <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_InertialSensor/AP_InertialSensor.cpp>`__ aka IMU/accelerometers/gyros) are read by backend callbacks scheduled by the HAL. The vehicle's main loop waits for a new IMU sample before running its next set of scheduled tasks, rather than just consuming the latest value. Sampling rates vary by sensor: for example, the L3G4200D is polled at 800Hz.

Example: RangeFinder
====================

Most range finders (i.e. sonars, lidars) are read from the vehicle's main loop at 20Hz in Copter's ``read_rangefinder`` function.

.. code-block:: cpp

    void Copter::read_rangefinder(void)
    {
        rangefinder.update();

        rangefinder_state.update();
        rangefinder_up_state.update();

    #if HAL_PROXIMITY_ENABLED
        if (rangefinder_state.enabled_and_healthy() || rangefinder_state.data_stale()) {
            g2.proximity.set_rangefinder_alt(rangefinder_state.enabled, rangefinder_state.alt_healthy, rangefinder_state.alt_m_filt.get() * 100.0);
        }
    #endif
    }

Below is the range finder driver's front-end `update method <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RangeFinder/AP_RangeFinder.cpp#L253>`__.

.. code-block:: cpp

    void RangeFinder::update(void)
    {
        for (uint8_t i=0; i<num_instances; i++) {
            if (drivers[i] != nullptr) {
                if ((Type)params[i].type.get() == Type::NONE) {
                    // allow user to disable a rangefinder at runtime by setting to none
                    state[i].status = Status::NotConnected;
                    state[i].range_valid_count = 0;
                    continue;
                }
                drivers[i]->update();
            }
        }
    #if HAL_LOGGING_ENABLED
        Log_RFND();
    #endif
    }

The front-end iterates through each of the connected back-end drivers and calls their ``update()`` method.

Reading from the Sensor
=======================

How the back-end actually reads from the sensor depends upon the protocol used to communicate with the sensor.

I2C and SPI drivers typically read sensor data from periodic callbacks, often in a background thread, so high-rate communication does not delay the vehicle's main loop. Serial drivers can be updated in the main loop because the UART driver reads incoming bytes asynchronously and buffers them. Avoid waiting or sleeping in a driver's runtime path, since that blocks the main loop or callback that runs it. See :ref:`Understanding ArduPilot threading <learning-ardupilot-threading>` for more information.

Serial / UART Drivers
---------------------

Serial drivers use :ref:`AP_HAL::UARTDriver <learning-ardupilot-uarts-and-the-console>` to read and write bytes to and from the sensor.
Normally the serial driver's parent class (`AP_RangeFinder_Backend_Serial <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RangeFinder/AP_RangeFinder_Backend_Serial.cpp>`__) handles finding the appropriate UART and initializing the baudrate.

.. code-block:: cpp

    void AP_RangeFinder_Backend_Serial::init_serial(uint8_t serial_instance)
    {
        uart = AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_Rangefinder, serial_instance);
        if (uart != nullptr) {
            uart->begin(initial_baudrate(serial_instance), rx_bufsize(), tx_bufsize());
        }
    }

    void AP_RangeFinder_Backend_Serial::update(void)
    {
        if (get_reading(state.distance_m)) {
            state.signal_quality_pct = get_signal_quality_pct();
            // update range_valid state based on distance measured
            state.last_reading_ms = AP_HAL::millis();
            update_status();
        } else if (AP_HAL::millis() - state.last_reading_ms > read_timeout_ms()) {
            set_status(RangeFinder::Status::NoData);
        }
    }

Each specific serial driver then implements its own ``get_reading()`` method to read bytes from the UART and convert them into a distance reading. Below is the implementation of this method in the `AP_RangeFinder_LightWareSerial <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RangeFinder/AP_RangeFinder_LightWareSerial.cpp>`__ driver.

.. code-block:: cpp

    // read - return last value measured by sensor
    bool AP_RangeFinder_LightWareSerial::get_reading(float &reading_m)
    {
        if (uart == nullptr) {
            return false;
        }

        float sum = 0;              // sum of all readings taken
        uint16_t valid_count = 0;   // number of valid readings
        uint16_t invalid_count = 0; // number of invalid readings

        // max distance the sensor can reliably measure - read from parameters
        const auto distance_cm_max = max_distance()*100;

        // Read buffered bytes and parse legacy text or binary distance samples.
        for (auto i=0; i<8192; i++) {
            uint8_t c;
            if (!uart->read(c)) {
                break;
            }
            // Parse the byte and accumulate valid distances in sum.
        }

        // ... request the next reading from the sensor
        if (valid_count > 0) {
            reading_m = sum / valid_count;
            return true;
        }

        // ... if all readings were invalid, return an out-of-range distance
        return false;
    }

I2C Back-End Example
====================

This example shows the back-end for the Lightware I2C driver.
In this case, the front-end gets the I2C bus and passes it to the back-end during initialisation.

.. code-block:: cpp

    // read - return last value measured by sensor
    bool AP_RangeFinder_LightWareI2C::legacy_get_reading(float &reading_m)
    {
        be16_t val;

        const uint8_t read_reg = LIGHTWARE_DISTANCE_READ_REG;

        // read the high and low byte distance registers
        if (dev.transfer(&read_reg, 1, (uint8_t *)&val, sizeof(val))) {
            int16_t signed_val = int16_t(be16toh(val));
            if (signed_val < 0) {
                // some lidar firmwares will return 65436 for out of range
                reading_m = max_distance() + LIGHTWARE_OUT_OF_RANGE_ADD;
            } else {
                reading_m = uint16_t(signed_val) * 0.01f;
            }
            return true;
        }
        return false;
    }

    void AP_RangeFinder_LightWareI2C::legacy_timer(void)
    {
        if (legacy_get_reading(state.distance_m)) {
            // update range_valid state based on distance measured
            update_status();
            state.last_reading_ms = AP_HAL::millis();
        } else {
            set_status(RangeFinder::Status::NoData);
        }
    }

If the native SF20 protocol is not detected, ``legacy_init()`` registers ``legacy_timer()`` to run at 20Hz. The timer calls ``legacy_get_reading()``, which reads the distance from the sensor.
When a periodic callback shares a sample with the main loop, protect the shared data with a semaphore, as the `Maxsonar I2C driver <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RangeFinder/AP_RangeFinder_MaxsonarI2CXL.cpp>`__ does.

SPI Back-End Example
====================

This example shows the back-end for the Invensense SPI IMU driver (`AP_InertialSensor_Invensense <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_InertialSensor/AP_InertialSensor_Invensense.cpp>`__).
The front-end gets the SPI bus and passes it to the back-end during initialisation.

.. code-block:: cpp

    AP_InertialSensor_Backend *AP_InertialSensor_Invensense::probe(AP_InertialSensor &imu,
                                                                   AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev,
                                                                   enum Rotation rotation)
    {
        if (!dev) {
            return nullptr;
        }
        AP_InertialSensor_Invensense *sensor;

        dev->set_read_flag(0x80);

        sensor = NEW_NOTHROW AP_InertialSensor_Invensense(imu, std::move(dev), rotation);
        if (!sensor || !sensor->_init()) {
            delete sensor;
            return nullptr;
        }
        if (sensor->_mpu_type == Invensense_MPU9250) {
            sensor->_id = HAL_INS_MPU9250_SPI;
        } else if (sensor->_mpu_type == Invensense_MPU6500) {
            sensor->_id = HAL_INS_MPU6500;
        } else {
            sensor->_id = HAL_INS_MPU60XX_SPI;
        }

        return sensor;
    }

The ``start()`` method is called during initialisation and configures the sensor.
It uses semaphores to ensure no interference with other SPI devices on the same bus.

.. code-block:: cpp

    void AP_InertialSensor_Invensense::start()
    {
        // pre-fetch instance numbers for checking fast sampling settings
        if (!_imu.get_gyro_instance(gyro_instance) || !_imu.get_accel_instance(accel_instance)) {
            return;
        }

        WITH_SEMAPHORE(_dev->get_semaphore());

        // initially run the bus at low speed
        _dev->set_speed(AP_HAL::Device::SPEED_LOW);

        // ...

        periodic_handle = _dev->register_periodic_callback(1000000UL / _gyro_backend_rate_hz,
                                                            FUNCTOR_BIND_MEMBER(&AP_InertialSensor_Invensense::_poll_data, void));
    }

The ``start()`` method registers ``_poll_data()`` at the configured backend rate. This is 1000Hz by default, or faster on IMUs with fast sampling, depending on the board and ``INS_GYRO_RATE``. The callback runs on the bus thread with the device semaphore held, so it does not need to take that semaphore itself.
