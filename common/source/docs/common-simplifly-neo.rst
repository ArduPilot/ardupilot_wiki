.. _common-simplifly-neo:

=============
Simplifly Neo
=============

The Simplifly Neo is an STM32H753-based autopilot built to the `FMUv6X and
Pixhawk Autopilot Bus open source specifications
<https://github.com/pixhawk/Pixhawk-Standards>`__, with an STM32F103 IO
co-processor, a temperature-controlled IMU and FRAM-backed parameter storage.

.. note:: This board has a **single IMU**. There is no IMU redundancy and the
   EKF runs a single lane. Vehicles that require redundant inertial sensing
   should use a board with multiple IMUs.

Where To Buy
============

Manufactured by MACFOS LTD and available from
`robu.in <https://robu.in/product/simplifly-neo/>`__.

Specifications
==============

-  **Processor**

   -  STM32H753IIK6 (Cortex-M7, 480 MHz, 2 MB flash, 1 MB RAM)
   -  STM32F103 IO co-processor

-  **Sensors**

   -  Bosch BMI088 IMU (accel, gyro)
   -  Bosch BMP390 barometer (BMP581 on later boards)
   -  Bosch BMM150 magnetometer
   -  Ramtron FRAM for parameter storage

   The IMU carries a regulated heater, defaulting to 45 degrees C. Magnetic
   compensation is applied for the field the heater generates at the BMM150.

-  **Power**

   -  One POWER connector with brick-valid sensing
   -  Valid sensing on the servo rail
   -  INA2xx-based power monitor on I2C bus 1
   -  Independent peripheral and high-power 5 V rails, each with software
      enable and over-current sensing

-  **Interfaces**

   -  7 serial ports (2 USB CDC, 5 on external connectors)
   -  14 PWM outputs
   -  Dedicated SBUS input, PPM input and SBUS output connectors
   -  1x CAN
   -  SPI port with two chip selects, with no ``SPIDEV`` declared in the
      hwdef. Standard firmware cannot use a device on this connector;
      attaching one requires a custom build that adds an appropriate
      ``SPIDEV`` entry.
   -  2 I2C buses brought out to external connectors
   -  microSD card slot
   -  Safety switch with LED, buzzer, RGB status LED
   -  Spektrum / DSM power control

Board
=====

.. image:: ../../../images/simplifly-neo-board.png
    :target: ../_images/simplifly-neo-board.png

Pinout
======

.. image:: ../../../images/simplifly-neo-connectors.png
    :target: ../_images/simplifly-neo-connectors.png

UART Mapping
============

 - SERIAL0 -> USB (OTG1), MAVLink2
 - SERIAL1 -> UART7 (Telem1) with flow control, MAVLink2
 - SERIAL2 -> UART5 (Telem2) with flow control, MAVLink2
 - SERIAL3 -> USART1 (GPS1), GPS
 - SERIAL4 -> USART2 (SERIAL4/5 connector), GPS
 - SERIAL5 -> USART3 (SERIAL4/5 connector, also on the FMU debug header), none
 - SERIAL6 -> USB (OTG2), MAVLink2

All UARTs have DMA in both directions.

USART6 is reserved for the link to the IO co-processor and is not available as
a serial port.

TELEM1 and TELEM2 carry RTS/CTS. The SERIAL4/5 connector carries TX and RX for
both ports only, with no flow control lines.

RC Input
========

RC input is handled by the IO co-processor, and is brought out in three
places:

 - the RC_IN pin on the output header
 - the PPM_IN connector
 - the SBUS_IN / DSM / SPKT connector, for serial receivers

RC_IN and PPM_IN are the same signal broken out twice for convenience, so
connect a receiver to one or the other, never to both at once.

These inputs handle unidirectional protocols only, such as SBUS, PPM and DSM.
FPort connected to SBUS_IN will provide RC without telemetry, but only while
SBUS output is disabled (:ref:`BRD_SBUS_OUT<BRD_SBUS_OUT>` = 0, the default),
because SBUS_IN and SBUS_OUT share one IO co-processor UART.

Pin 4 of the SBUS_IN connector carries a switched 3.3V supply for a Spektrum
DSM satellite receiver, enabled at boot. Binding a satellite is supported and is
started from the ground station.

Bi-directional protocols, including CRSF/ELRS, SRXL2 and FPort with telemetry,
require a full UART with ``SERIALx_PROTOCOL`` set to "23". For example, using
SERIAL4 on the SERIAL4/5 connector:

 - :ref:`SERIAL4_PROTOCOL<SERIAL4_PROTOCOL>` = 23
 - FPort requires :ref:`SERIAL4_OPTIONS<SERIAL4_OPTIONS>` = 15, and connects
   only the RX pin
 - CRSF/ELRS requires :ref:`SERIAL4_OPTIONS<SERIAL4_OPTIONS>` = 0
 - SRXL2 requires :ref:`SERIAL4_OPTIONS<SERIAL4_OPTIONS>` = 4, and connects
   only the TX pin

Any UART can be used for RC in ArduPilot, and is compatible with all protocols
except PPM. See :ref:`common-rc-systems` for details.

PWM Output
==========

The Simplifly Neo has 14 PWM outputs. The output header carries 16 pins.
Viewed from above with the forward arrow pointing away from you, they read
left to right: RC_IN, SBUS_OUT, M8 down to M1, then A6 down to A1.

 - M1 to M8 are driven by the IO co-processor and are ArduPilot outputs
   SERVO1 to SERVO8
 - A1 to A6 are driven by the FMU and are ArduPilot outputs SERVO9 to SERVO14

Because the main outputs M1 to M8 are the first eight ArduPilot outputs, a
standard multicopter motor layout maps to M1 to M8 directly.

All 14 outputs support DShot. Bi-directional DShot is available on M1 to M4
and on A1 to A6.

DShot on the main outputs M1 to M8 requires the IO co-processor to be running
its DShot firmware. Set :ref:`BRD_IO_DSHOT<BRD_IO_DSHOT>` = 1 and reboot; the
IO co-processor is reflashed during startup. Without it the main outputs stay on
normal PWM even when a DShot protocol is selected. The auxiliary outputs A1 to
A6 are driven by the FMU and are not affected.

With the DShot firmware loaded, the IO co-processor can no longer detect PPM on
RC_IN / PPM_IN. See [site wiki="plane,copter,rover,sub"]:ref:`iomcu-dshot`\ [/site][site wiki="blimp"]:ref:`copter:iomcu-dshot`\ [/site]
for details.

The 8 IO co-processor outputs are in 3 groups:

 - Outputs 1 and 2 (M1, M2) in group1
 - Outputs 3 and 4 (M3, M4) in group2
 - Outputs 5, 6, 7 and 8 (M5 to M8) in group3

The 6 FMU outputs are in 2 groups:

 - Outputs 9, 10, 11 and 12 (A1 to A4) in group4
 - Outputs 13 and 14 (A5 and A6) in group5

Outputs within the same group need to use the same output rate and protocol.
If any output in a group uses DShot then all channels in that group need to
use DShot.

CAN
===

DroneCAN is enabled by default on the CAN connector:

- :ref:`CAN_P1_DRIVER<CAN_P1_DRIVER>` = 1

Battery Monitoring
==================

The board has an INA2xx power monitor on the POWER connector, set up by
default:

- :ref:`BATT_MONITOR<BATT_MONITOR>` = 21

.. note:: do not use the Mission Planner SETUP->Optional Hardware->Battery
   Monitor tab to set up the I2C power monitor. The parameters needed for its
   operation are already set by default.

Compass
=======

The Simplifly Neo has a built-in BMM150 compass. Due to potential interference,
and because the board's IMU heater sits close to it, the autopilot is normally
used with an external compass as part of a GPS/Compass combination.

GPIOs
=====

The 6 FMU outputs can be used as GPIOs (relays, buttons, RPM etc). To use them
set the output's ``SERVOx_FUNCTION`` to -1. See the [site wiki="plane,copter,rover,sub"]:ref:`common-gpios`\ [/site][site wiki="blimp"]:ref:`copter:common-gpios`\ [/site] page
for more information.

The numbering of the GPIOs for PIN variables in ArduPilot is:

 - A1 (SERVO9)  50
 - A2 (SERVO10) 51
 - A3 (SERVO11) 52
 - A4 (SERVO12) 53
 - A5 (SERVO13) 54
 - A6 (SERVO14) 55

The 8 IO co-processor outputs can also be used as GPIOs, but only as outputs,
for example for relays. They cannot be read as inputs, so buttons and RPM
sensors need one of A1 to A6:

 - M1 (SERVO1) 101
 - M2 (SERVO2) 102
 - M3 (SERVO3) 103
 - M4 (SERVO4) 104
 - M5 (SERVO5) 105
 - M6 (SERVO6) 106
 - M7 (SERVO7) 107
 - M8 (SERVO8) 108

Additional GPIOs:

 - NFC_GPIO 60, a spare input on the FMU debug header
 - ALARM 77, the buzzer output
 - HEATER_EN 80, the IMU heater enable

Analog inputs
=============

The ADC connector has two analog inputs, one 6.6 V tolerant and one 3.3 V
tolerant:

 - ADC Pin12 -> ADC 6.6V Sense
 - ADC Pin13 -> ADC 3.3V Sense

Use these numbers for
:ref:`BATT_VOLT_PIN<BATT_VOLT_PIN__AP_BattMonitor_Analog>`,
:ref:`BATT_CURR_PIN<BATT_CURR_PIN__AP_BattMonitor_Analog>`,
:ref:`ARSPD_PIN<ARSPD_PIN>` and :ref:`RSSI_ANA_PIN<RSSI_ANA_PIN>`.

The RSSI_IN pin on the SBUS_IN connector is sampled by the IOMCU. To use it set
:ref:`RSSI_TYPE<RSSI_TYPE>` = 1 and :ref:`RSSI_ANA_PIN<RSSI_ANA_PIN>` = 103, and
leave :ref:`BRD_SBUS_OUT<BRD_SBUS_OUT>` = 0: with SBUS output enabled this pin
always reads 0 V. The pin accepts up to 3.3 V, so
:ref:`RSSI_PIN_HIGH<RSSI_PIN_HIGH>` must be 3.3 or lower (the default is 5 V).
See [site wiki="plane,copter,rover,sub"]:ref:`common-rssi-received-signal-strength-indication`\ [/site][site wiki="blimp"]:ref:`copter:common-rssi-received-signal-strength-indication`\ [/site]
for setting :ref:`RSSI_PIN_LOW<RSSI_PIN_LOW>` and
:ref:`RSSI_PIN_HIGH<RSSI_PIN_HIGH>`.

Connectors
==========

Unless noted otherwise all connectors are JST GH.

Two external I2C buses are brought out:

============  ==============
Connector     I2C bus
============  ==============
GPS, POWER    1
I2C           2
============  ==============

Bus 0 is the internal sensor bus and is not brought out.

The safety switch, its LED and the buzzer are all on the GPS connector rather
than on a connector of their own.

The safety switch is disabled by default. To require it before the outputs
are enabled, set :ref:`BRD_SAFETY_DEFLT<BRD_SAFETY_DEFLT>` = 1.

Loading Firmware
================

The board comes pre-installed with an ArduPilot compatible bootloader,
allowing the loading of \*.apj firmware files with any ArduPilot compatible
ground station.

Firmware for this board can be found `here <https://firmware.ardupilot.org>`_
in sub-folders labeled "SimpliflyNeo".

More information
================

`MACFOS / robu.in <https://www.robu.in>`__.

[copywiki destination="plane,copter,rover,blimp,sub"]
