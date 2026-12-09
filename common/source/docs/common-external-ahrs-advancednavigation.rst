.. _common-external-ahrs-advancednavigation:

=================================
Advanced Navigation External AHRS
=================================

`Advanced Navigation <https://www.advancednavigation.com/>`__ designs and manufactures field-proven inertial navigation systems (INS) and GNSS/INS solutions built for denied, degraded and disrupted environments, where navigation must continue regardless of sensor drop out or degradation.

Advanced Navigation products provide a range of benefits to ArduPilot users and can be integrated for:

- High accuracy heading, pitch, and roll estimates
- Dual-antenna RTK GNSS positioning and heading, without reliance on the magnetometer
- Reliable navigation in GNSS-denied, degraded or disrupted environments
- North-seeking FOG gyrocompassing, providing heading without GNSS or a magnetometer (Boreas)
- Performance under challenging dynamic conditions (e.g. catapult launches, VTOL operations, high-g or high angular rate operations)
- Small, low SWaP options for weight-constrained platforms (Certus Mini)

ArduPilot can use these sensors as an :ref:`external AHRS <common-external-ahrs>`, bypassing/replacing the EKF3 estimator, or as a source of raw sensor data provided to the estimator.

For product information and international orders, contact sales@advancednavigation.com. For help integrating Advanced Navigation products with ArduPilot, contact support@advancednavigation.com.

Hardware Setup
==============

Wiring
------
Connect any unused flight controller serial interface, such as a spare **GPS** or **TELEM** port, to the Advanced Navigation **GPIO 1 & 2** pins (GPIO 1 and GPIO 2 are used as the serial data lines). GPIO 1 & 2 support baud rates up to 250000, which is sufficient for the default configuration. To use the Advanced Navigation unit's IMU at higher rates, a different serial port is needed; see `Using the Advanced Navigation IMU`_.

For connector pinouts and any model-specific hardware requirements, see the relevant model's reference manual.

Mounting
--------
Mounting, alignment, GNSS antenna placement and offsets, and the vehicle profile are configured on the Advanced Navigation unit. Follow the installation and configuration instructions in the relevant model's reference manual.

Sensor Configuration
====================

The following settings must be applied to the Advanced Navigation unit before connecting it to ArduPilot. See the relevant model's reference manual for how to change them.

- **GPIO 1 & 2 UART mode**: TTL
- **GPIO 1 & 2 input and output functions**: ANPP (Advanced Navigation Packet Protocol)
- **GPIO 1 & 2 baud rate**: 230400 is recommended. This must match the ArduPilot ``SERIALx_BAUD`` parameter.
- **GPIO voltage**: 3.3V

.. warning::
  The GPIO voltage must be set to 3.3V. Most flight controller serial ports are 3.3V only, and setting the GPIO voltage to 5V can damage the flight controller.

Upon initialization, ArduPilot configures the packet periods it needs on the Advanced Navigation unit. These are not saved permanently on the unit, so any packet periods already saved on the unit do not need to be changed. See `Published Data`_ for the packets requested.

ArduPilot Configuration
=======================
There are two possible ways for Advanced Navigation data to be used by ArduPilot: as an external AHRS or as an external sensor set to ArduPilot's EKFs. Both ways utilize ArduPilot's External AHRS driver. Use as an external AHRS is recommended.

To establish communication with the Advanced Navigation unit, set the following for the relevant serial port:

  - ``SERIALx_PROTOCOL`` = 36 (AHRS)
  - ``SERIALx_BAUD`` = 230 (230400 baud, matching the Advanced Navigation unit baud rate)

Then enable the External AHRS driver by setting :ref:`EAHRS_TYPE<EAHRS_TYPE>` = 3 (Advanced Navigation).

.. tip::
  The other External AHRS-specific parameters (``EAHRS_*``) are not visible until :ref:`EAHRS_TYPE<EAHRS_TYPE>` is set to a non-zero value. After setting it, either a Refresh Params or a reset of ArduPilot may be necessary to see them.

ArduPilot requests the System State packet at :ref:`EAHRS_RATE<EAHRS_RATE>`, up to 100Hz, and the Raw Sensors packet at :ref:`EAHRS_RATE<EAHRS_RATE>`. The default of 50Hz is recommended when connected to GPIO 1 & 2, and uses about 40% of the serial link at 230400 baud. It may be raised to 100Hz (about 75% of the link). Raising it further does not increase the System State rate and is only useful when using the Advanced Navigation unit's IMU. If the requested packets need more than 90% of the serial link, the pre-arm check fails with "AdNav: baud too low". An ArduPilot reset is required after changing :ref:`EAHRS_RATE<EAHRS_RATE>`.

Use as an External AHRS
-----------------------
Configuring ArduPilot to use the Advanced Navigation sensor as an External AHRS will use the Advanced Navigation solution as canonical rather than one of the possible internal ArduPilot filters.
This will allow ArduPilot to use the Advanced Navigation sensor's INS data that combines IMU and GNSS data in an advanced Kalman filtering estimation to provide position, velocity, and attitude estimates of higher accuracies and with better dynamic performance.

After the serial parameters have been configured, configure:
  - :ref:`AHRS_EKF_TYPE<AHRS_EKF_TYPE>` = 11 (External AHRS)
  - :ref:`GPS1_TYPE<GPS1_TYPE>` = 21 (External AHRS) (If using a GNSS-enabled unit)

.. note::
  :ref:`EAHRS_SENSORS<EAHRS_SENSORS>` defaults to 13, which includes GPS. For GNSS-enabled units, :ref:`GPS1_TYPE<GPS1_TYPE>` must be set to 21 or the pre-arm check fails with "ExternalAHRS: Incorrect number of GPS sensors configured for EAHRS". See `Use as an External Sensor Set`_ for the other sensor selection settings, such as units without a barometer or magnetometer.

.. tip::
  ArduPilot's internal navigation filters run even when configured to use an Advanced Navigation unit as the canonical navigation source (unless internal filters are disabled). As such, it is recommended to additionally configure the Advanced Navigation unit as an external sensor set. This allows ease of switching canonical PVTA between Advanced Navigation's and ArduPilot's navigation filters, if necessary.
  To do this, configure the necessary parameters in Use as an External Sensor Set, but leave :ref:`AHRS_EKF_TYPE<AHRS_EKF_TYPE>` as External AHRS.

Use as an External Sensor Set
-----------------------------
If set up as an external sensor set, the Advanced Navigation unit's raw sensor data (GNSS, Barometer and Compass, if available on the unit) can be used by ArduPilot's internal EKFs, as configured. After the serial parameters have been configured, configure:

- :ref:`AHRS_EKF_TYPE<AHRS_EKF_TYPE>` = 3 (ArduPilot's EKF3)
- :ref:`GPS1_TYPE<GPS1_TYPE>` = 21 (External AHRS) (If using a GNSS-enabled unit)

By default, :ref:`EAHRS_SENSORS<EAHRS_SENSORS>` is set to 13 (GPS, Barometer and Compass), and ArduPilot continues to use the flight controller's own IMUs. :ref:`EAHRS_SENSORS<EAHRS_SENSORS>` may be used to change which sensor data is used by ArduPilot's filters.

.. note::
  Boreas 70/90 units do not have a magnetometer, as heading comes from the FOG gyrocompass. When using one of these units, set :ref:`EAHRS_SENSORS<EAHRS_SENSORS>` = 5 (GPS and Barometer) so that ArduPilot does not expect compass data from the unit. Boreas A50 and D50 units do have a magnetometer and can use the default.

.. note::
  Units without a barometer, such as the Certus Mini A20 and Motus units before hardware revision 2.3, will fail pre-arm if the Barometer bit is set. When using one of these units, clear the Barometer bit (for example, set :ref:`EAHRS_SENSORS<EAHRS_SENSORS>` = 9 for GPS and Compass).

Using the Advanced Navigation IMU
=================================
ArduPilot can also use the Advanced Navigation unit's IMU in place of the flight controller's own IMUs, in either mode. This is disabled by default, because ArduPilot's EKF and attitude control run at the IMU rate, and the rates available over GPIO 1 & 2 are too slow for this.

To use the unit's IMU, connect the flight controller to one of the unit's high-speed serial ports, which support baud rates up to 4000000:

- **OEM units**: the **Primary** and **Secondary** serial ports use 3.3V TTL levels and can be connected directly to a flight controller serial port.
- **Rugged units**: the **Primary** and **Secondary** serial ports use RS232 and RS422 levels. A level shifter is required between the unit and the flight controller, and it must support the baud rate used.

Set the unit's port to ANPP at 921600 baud or higher, set ``SERIALx_BAUD`` to match (for example 921 for 921600 baud), then configure:

- :ref:`EAHRS_SENSORS<EAHRS_SENSORS>` with the IMU bit (2) set, for example 15 (GPS, IMU, Barometer and Compass)
- :ref:`EAHRS_RATE<EAHRS_RATE>` = 1000

When the unit's IMU is used, :ref:`EAHRS_RATE<EAHRS_RATE>` must divide evenly into 1000Hz (for example 1000, 500, 250 or 200). Certus Mini units must divide evenly into 500Hz, so use 500 instead of 1000. Other rates, such as 800Hz, fail the pre-arm check.

Published Data
==============

The driver communicates with the unit using the Advanced Navigation Packet Protocol (ANPP). Upon initialization, ArduPilot requests the following `ANPP <https://docs.advancednavigation.com/certus/ANPP/Advanced%20Navigation%20Packet.htm>`__ packets from the Advanced Navigation unit:

- `System State <https://docs.advancednavigation.com/certus/ANPP/SystemStatePacket.htm>`__ (:ref:`EAHRS_RATE<EAHRS_RATE>`, up to 100Hz): INS position, velocity, attitude and status.
- `Raw Sensors <https://docs.advancednavigation.com/certus/ANPP/RawSensorsPacket.htm>`__ (:ref:`EAHRS_RATE<EAHRS_RATE>`): accelerations, rotation rates, magnetic field, pressure and temperature.
- `Raw GNSS <https://docs.advancednavigation.com/certus/ANPP/RawGNSSPacket.htm>`__ (10Hz): position, velocity and heading from the GNSS receiver.
- `Satellites <https://docs.advancednavigation.com/certus/ANPP/SatellitesPacket.htm>`__ (10Hz): satellite count and dilution of precision.
- `Velocity Standard Deviation <https://docs.advancednavigation.com/certus/ANPP/VelocityStdDevPacket.htm>`__ (10Hz): INS velocity accuracy.
- `Geoid Height <https://docs.advancednavigation.com/certus/ANPP/GeoidHeightPacket.htm>`__ (1Hz): geoid height, used to convert ellipsoidal height to altitude above sea level.
- `Device Information <https://docs.advancednavigation.com/certus/ANPP/SystemPackets.htm#Device_Information_Packet>`__ (on request): device model and hardware revision, used to determine which sensors the unit has.

The packet periods are set using the `Packet Timer Period <https://docs.advancednavigation.com/certus/ANPP/PacketTimerPeriodPackets.htm>`__ and `Packets Period <https://docs.advancednavigation.com/certus/ANPP/PacketsPeriodPacket.htm#Packets_Period_Packet>`__ packets.

Logging
=======

The data received from the Advanced Navigation unit is saved to the onboard DataFlash log in three messages: ADS, ADI and ADG. Each is logged at up to the rate set by :ref:`EAHRS_LOG_RATE<EAHRS_LOG_RATE>` (default 10Hz). ADG is logged from the 10Hz Raw GNSS packet, so it is logged at 10Hz at most.

The ADS (Advanced Navigation System State) message contains INS status outputs:

- Time (microseconds)
- System status bitmask
- Filter status bitmask
- Horizontal position accuracy (m)
- Vertical position accuracy (m)

The ADI (Advanced Navigation IMU) message contains IMU data outputs:

- Time (microseconds)
- Temperature (deg C)
- Pressure (Pa)
- Magnetometer (mGauss)
- Accelerometer (m/s^2)
- Gyroscope (rad/s)

The ADG (Advanced Navigation GNSS) message contains GNSS data outputs:

- Time (microseconds)
- Velocity NED (m/s)
- Yaw (deg)
- Latitude, longitude (deg)
- Altitude above sea level (m)
- HDOP, VDOP
- Horizontal and vertical position accuracy (m)
- Geoid height (m)
