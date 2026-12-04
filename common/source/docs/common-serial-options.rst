.. _common-serial-options:

=================================
Serial Port Configuration Options
=================================

This page describes the configuration options for the serial ports. Currently, some of these options are supported only on specific autopilots.

Logical Serial Port to Physical UART Assignment
===============================================

ArduPilot Serialx Port numbering is logical, rather than physical. Which UART or USART port is assigned to a Serial Port is determined by the autopilot's hardware definition file. 
Serial Port 0 is always assigned to the USB port, but others can vary. Check its  :ref:`description page <common-autopilots>`

.. note:: more serial ports may be shown in the parameters than exist on a given controller. Check its  :ref:`description page<common-autopilots>` 

By default (for most autopilots) the protocols/expected peripheral for each port is shown below:

.. note:: any supported protocol/peripheral can be used by any port by changing its ``SERIALx_PROTOCOL`` parameter

+-----------------+------------------------------------+
|Serial 0         | USB port, MAVLink2 protocol        |
+-----------------+------------------------------------+
|Serial 1         | Telemetry port 1, MAVLink2 protocol|
+-----------------+------------------------------------+
|Serial 2         | Telemetry port 2, MAVLink2 protocol|
+-----------------+------------------------------------+
|Serial 3         | GPS1 port                          |
+-----------------+------------------------------------+
|Serial 4         | GPS2 port                          |
+-----------------+------------------------------------+
|Serial 5         | USER port, disabled                |
+-----------------+------------------------------------+
|Serial 6         | USER port, disabled                |
+-----------------+------------------------------------+
|Serial 7         | USER port, disabled                |
+-----------------+------------------------------------+


Often cased autopilots will have the designation "TELEM1", "GPS", etc. marked on the case, otherwise, the autopilot :ref:`description page<common-autopilots>`  should provide the mapping to SERIALx Port

SERIALx_PROTOCOL
================

The serial ports support many different kinds of interfaces and peripheral. The ``SERIALx_PROTOCOL`` parameter determines what type of device/interface is expected.

.. list-table::
   :header-rows: 1

   * - Value
     - Protocol
   * - -1
     - Disabled
   * - 1
     - MAVLink1, see :ref:`Telemetry Setup<common-telemetry-port-setup>`
   * - 2
     - MAVLink2, see :ref:`Telemetry Setup<common-telemetry-port-setup>`
   * - 3
     - FrSky D, see :ref:`FrSky Telemetry <common-frsky-telemetry>`
   * - 4
     - FrSky SPort, see :ref:`FrSky Telemetry <common-frsky-telemetry>`
   * - 5
     - GPS, see :ref:`GPS <common-gps-how-it-works>` and :ref:`Devices<common-positioning-landing-page>`
   * - 7
     - Alexmos Gimbal Serial, see :ref:`Alexmos Gimbal <common-simplebgc-gimbal>`
   * - 8
     - SToRM32 Gimbal Serial, see :ref:`SToRM32 Gimbal <common-storm32-gimbal>`
   * - 9
     - Rangefinder, see :ref:`Rangefinders <common-rangefinder-landingpage>`
   * - 10
     - FrSky SPort Passthrough (OpenTX), see :ref:`FrSky Passthrough Telemetry <common-frsky-passthrough>`
   * - 11
     - Lidar360, see :ref:`360 Lidars here <common-rangefinder-landingpage>`
   * - 13
     - Beacon, see :ref:`Non-GPS Navigation <common-non-gps-navigation-landing-page>`
   * - 14
     - Volz Servo, see :ref:`common-servo-volz`
   * - 15
     - SBus Servo, see :ref:`common-sbus-output`
   * - 16
     - ESC Telemetry, see :ref:`blheli32-esc-telemetry`
   * - 17
     - Devo Telemetry
   * - 18
     - OpticalFlow[site wiki="copter,plane,rover"], see :ref:`Optical Flow Sensors <common-optical-flow-sensors-landingpage>` [/site]
   * - 19
     - RobotisServo, see :ref:`common-servo-robotis`
   * - 20
     - NMEA Output, NMEA Output stream from GPS
   * - 21
     - WindVane[site wiki="rover"], see :ref:`wind-vane` [/site]
   * - 22
     - SLCAN
   * - 23
     - RC Input, see :ref:`common-flight-controller-wiring`
   * - 24
     - MegaSquirt EFI, see `MegaSquirt EFI <http://megasquirt.info/>`__
   * - 25
     - LTM Telemetry, see :ref:`LTM Telemetry <common-ltm-telemetry>`
   * - 26
     - Runcam see :ref:`common-camera-runcam`
   * - 27
     - HOTT Telem see :ref:`common-hott-telemetry`
   * - 28
     - Scripting see :ref:`common-lua-scripts`
   * - 29
     - Crossfire Receiver :ref:`common-tbs-rc`
   * - 30
     - Generator see :ref:`common-richenpower-generator`
   * - 31
     - Winch
   * - 32
     - MSP Telemetry see :ref:`common-msp-overview-4.2`
   * - 33
     - DJI FPV telemetry see :ref:`common-msp-osd-overview-4.2`
   * - 34
     - Serial Airspeed sensor
   * - 35
     - Serial ADSB receiver
   * - 36
     - External AHRS, see :ref:`common-external-ahrs`
   * - 37
     - Smart Audio, see :ref:`common-vtx`
   * - 38
     - FETtecOneWire, see :ref:`common-fettec-onewire`
   * - 39
     - Torqeedo[site wiki="rover"], see :ref:`common-torqeedo` [/site]
   * - 40
     - AIS, see :ref:`common-ais`
   * - 41
     - CoDevESC
   * - 42
     - DisplayPort, see :ref:`common-displayport`
   * - 43
     - MAVLink High Latency, see :ref:`common-MAVLink-high-latency`
   * - 44
     - IRC Tramp, see :ref:`common-vtx`
   * - 45
     - DDS XRCE
   * - 46
     - IMU Data
   * - 48
     - PPP
   * - 49
     - i-BUS Telemetry
   * - 50
     - IOMCU


SERIALx_OPTIONS Parameter
=========================

Every serial port has in addition, to its baud rate (``SERIALx_BAUD``) and protocol format (``SERIALx_PROTOCOL``), the ability to invert its RX input and/or TX data, operate in half-duplex mode, and/or swap its RX and TX inputs.

For example, for direct connection to FRSky SPort telemetry, normally inverters and diode OR externally would be required. With SERIALx_OPTIONS bitmask set to 7, direct connection to the SPort can be accomplished from a serial port.

Bitmask Options
---------------

- if bit 0 is set, then RX data received is inverted internally.
- if bit 1 is set, the TX data is inverted before outputting.
- if bit 2 is set, then HalfDuplex operation using the TX pin is implemented.
- if bit 3 is set, then the TX and RX pins are effectively swapped internally.
- if bit 4 is set, then the RX pin has a weak pull down resistor activated.
- if bit 5 is set, then the RX pin has a weak pull up resistor activated.
- if bit 6 is set, then the TX pin has a weak pull down resistor activated.
- if bit 7 is set, then the TX pin has a weak pull up resistor activated.
- if bit 8 is set, then the RX has no DMA activated (assuming DMA is available on this UART)
- if bit 9 is set, then the TX has no DMA activated (assuming DMA is available on this UART)
- if bit 10 is set, then MAVLink forwarding will not be active on this UART port. (moved to MAVx_OPTIONS in 4.7 and later)
- if bit 11 is set, then the hardware FIFO in H7 autopilots is disabled
- if bit 12 is set, the GCS are prevented from changing the MAVLink message stream rates set by the ``SRx_*`` parameters (``MAVx_*`` in 4.7 and later, where this option moved to MAVx_OPTIONS bit 2).

.. note:: HalfDuplex is supported on all ChiBiOS based autopilots, but inversion and swap are only supported on boards with F7 or H7 microprocessors.

MAVLINK PROTOCOL OPTIONS
========================

If MAVLINK protocol is being used in any serial port, there are several options that can be selected to modify default behavior using parameters:

:ref:`MAV_OPTIONS <MAV_OPTIONS>`
--------------------------------

Setting bit 0 of this parameter, will make the autopilot only accept MAVLink from system IDs given by :ref:`MAV_GCS_SYSID <MAV_GCS_SYSID>` and :ref:`MAV_GCS_SYSID_HI <MAV_GCS_SYSID_HI>`.


Individual MAVLink Channel Options
----------------------------------
Each MAVLink channel can have its behavior modified by setting its channel option parameter bitmask. Channel 1 options are shown below:

:ref:`MAV1_OPTIONS <MAV1_OPTIONS>`:

=======    ======================
Bit set    Description
=======    ======================
0          Accept unsigned MAVLink2 messages
1          Don’t forward mavlink to/from this channel, from/to other channels
2          Ignore Streamrate set by GCS
3          forward mavlink packets that don’t pass CRC (bit 1 overrides this)
=======    ======================
