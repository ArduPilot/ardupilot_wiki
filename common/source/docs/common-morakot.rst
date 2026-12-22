.. _common-morakot:

=======
Morakot
=======

The Morakot is a flight controller designed and produced by `Taiphoon <https://taiphoon.com.tw/>`_


.. image:: ../../../images/Morakot_top.jpg
   :target: ../_images/Morakot_top.jpg


.. image:: ../../../images/Morakot_bottom.jpg
   :target: ../_images/Morakot_bottom.jpg


Morakot Flight Controller — **NDAA-Compliant. Made in Taiwan.** Built for Performance.
Engineered, tested, and manufactured in Taiwan, the Morakot Flight Controller meets full NDAA compliance, ensuring trusted quality and security for professional applications. With an integrated Ethernet interface, it delivers high-speed, reliable connectivity for next-generation FPV and unmanned aerial systems.

Pinout
======


.. image:: ../../../images/Morakot_top_Wired.jpg
   :target: ../_images/Morakot_top_Wired.jpg


.. image:: ../../../images/Morakot_bottom_Wired.jpg
   :target: ../_images/Morakot_bottom_Wired.jpg


Features
========

Sensors
-------
* `ICM-45686 High-Performance IMU <https://invensense.tdk.com/products/motion-tracking/6-axis/icm-45686/>`_
* `Bosch BMP390 Barometer <https://www.bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp390/>`_ or `Bosch BMP581 Barometer <https://www.bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp581/>`_, depending on board version
* `ST IIS2MDC Magnetometer <https://www.st.com/en/mems-and-sensors/iis2mdc.html>`_

Microprocessor
--------------
* `STM32H743VIT MCU <https://www.st.com/en/microcontrollers-microprocessors/stm32h743vi.html>`_
  * 480Mhz / 1MB RAM / 2MB Flash

Power
-----
* 3S–8S DC Input power
* 5V 2A BEC peripherals power 
* 12V 2A BEC video power

Other
-----
* LED Indicators
* Battery voltage indicator LED
* MicroSD Slot
* 9x motor outputs
* 1x serial LED output
* 8x serial ports (USB + 7 UARTs)
* 1x I2C
* 1x CAN
* 1x Ethernet

UART Mapping
============
The UARTs are marked Rn and Tn in the above pinouts. The Rn pin is the receive pin for UARTn. The Tn pin is the transmit pin for UARTn.

=====    =======   ================  ======  ======
Port      UART      Protocol         TX DMA  RX DMA
=====    =======   ================  ======  ======
0         USB       MAVLink2         ✘       ✘
1         USART1    MSP_DisplayPort  ✔       ✔
2         USART2    MAVLink2         ✔       ✔
3         USART3    None             ✔       ✔
4         UART5     GPS              ✔       ✔
5         USART6    ESCTelemetry     ✔       ✔
6         UART7     MAVLink2         ✔       ✔
7         UART8     RCIN             ✔       ✔
=====    =======   ================  ======  ======

USART2 (SERIAL2) is only available on the RX2/TX2 solder pads.

RTS/CTS flow control is available on UART7.

VTX Support
===========
The JST-GH 7p connector supports a DJI Air Unit / HD VTX connection. Protocol defaults to DisplayPort. Pin 1 of the connector is analog video and pin 2 is 12V, so be careful not to connect pin 2 to a peripheral that can not tolerate this voltage.

Physical Information
====================
* Dimensions: 38.5 x 30.5 mm
* Height: up to 8.5 mm
* Mounting: 30.5 x 30.5 mm (M3/M4 with dampers)
* Weight: 7 g

More Information
================
* `Morakot Flight Controller <https://taiphoon.com.tw/morakot-flight-controllor>`_
* `Morakot documentation <https://taiphoon-com.gitbook.io/taiphoon.com-docs/flight-stack/morakot-flight-controller>`_

Connectors
==========
ESC1 - 8 Pin JST-GH
-------------------

.. list-table::
   :header-rows: 1

   * - Pin
     - Signal Name
     - Voltage
   * - 1
     - VBAT IN
     - 12V-33.6V
   * - 2
     - UART6_RX
     - 3.3V
   * - 3
     - GND
     - GND
   * - 4
     - CURRENT
     - 3.3V
   * - 5
     - MOTOR/SERVO 1
     - 3.3V
   * - 6
     - MOTOR/SERVO 2
     - 3.3V
   * - 7
     - MOTOR/SERVO 3
     - 3.3V
   * - 8
     - MOTOR/SERVO 4
     - 3.3V


ESC2 - 8 Pin JST-GH
-------------------

.. list-table::
   :header-rows: 1

   * - Pin
     - Signal Name
     - Voltage
   * - 1
     - VBAT IN
     - 12V-33.6V
   * - 2
     - MOTOR/SERVO 9
     - 3.3V
   * - 3
     - GND
     - GND
   * - 4
     - CURRENT
     - 3.3V
   * - 5
     - MOTOR/SERVO 5
     - 3.3V
   * - 6
     - MOTOR/SERVO 6
     - 3.3V
   * - 7
     - MOTOR/SERVO 7
     - 3.3V
   * - 8
     - MOTOR/SERVO 8
     - 3.3V


CAN - 4 Pin JST-GH
------------------

.. list-table::
   :header-rows: 1

   * - Pin
     - Signal Name
     - Voltage
   * - 1
     - 5.0V
     - 5.0V
   * - 2
     - CAN1_H
     - 5.0V
   * - 3
     - CAN1_L
     - 5.0V
   * - 4
     - GND
     - GND


GPS - 6 Pin JST-GH
------------------

.. list-table::
   :header-rows: 1

   * - Pin
     - Signal Name
     - Voltage
   * - 1
     - 5.0V
     - 5.0V
   * - 2
     - UART5_TX
     - 3.3V
   * - 3
     - UART5_RX
     - 3.3V
   * - 4
     - I2C1_SCL
     - 3.3V
   * - 5
     - I2C1_SDA
     - 3.3V
   * - 6
     - GND
     - GND


UART(TELEM) - 6 Pin JST-GH
--------------------------

.. list-table::
   :header-rows: 1

   * - Pin
     - Signal Name
     - Voltage
   * - 1
     - 5.0V
     - 5.0V
   * - 2
     - UART7_TX
     - 3.3V
   * - 3
     - UART7_RX
     - 3.3V
   * - 4
     - UART7_CTS
     - 3.3V
   * - 5
     - UART7_RTS
     - 3.3V
   * - 6
     - GND
     - GND


VTX - 7 Pin JST-GH
------------------
Note: connector pinout not in same order as standard HD VTX cabling

=====   =====================   ==========
  Pin   Signal Name             Voltage  
=====   =====================   ==========
  1     VIDEO                   na        
  2     12.0V                   12.0V    
  3     GND                     GND      
  4     USART1_RX               3.3V     
  5     USART1_TX               3.3V     
  6     GND                     GND      
  7     USART3_RX               3.3V     
=====   =====================   ==========

SPI (external OSD or IMU) - 6 Pin JST-SH
----------------------------------------

.. list-table::
   :header-rows: 1

   * - Pin
     - Signal Name
     - Voltage
   * - 1
     - 5.0V
     - 5.0V
   * - 2
     - SPI4_MOSI
     - 3.3V
   * - 3
     - SPI4_MISO
     - 3.3V
   * - 4
     - SPI4_SCK
     - 3.3V
   * - 5
     - SPI4_CS
     - 3.3V
   * - 6
     - GND
     - GND


RC - 4 Pin JST-GH
-----------------

.. list-table::
   :header-rows: 1

   * - Pin
     - Signal Name
     - Voltage
   * - 1
     - 5.0V
     - 5.0V
   * - 2
     - UART8_RX
     - 3.3V
   * - 3
     - UART8_TX
     - 3.3V
   * - 4
     - GND
     - GND


ETH - 4 Pin JST-GH
------------------

.. list-table::
   :header-rows: 1

   * - Pin
     - Signal Name
     - Voltage
   * - 1
     - RXN
     - 3.3V
   * - 2
     - RXP
     - 3.3V
   * - 3
     - TXN
     - 3.3V
   * - 4
     - TXP
     - 3.3V


Solder Pads
-----------
The following solder pads are on the top side of the board.

.. list-table::
   :header-rows: 1

   * - Pad
     - Function
   * - RX2 / TX2
     - USART2 (SERIAL2)
   * - RX3 / TX3
     - USART3 (SERIAL3), RX3 is also on the VTX connector
   * - RX5 / TX5
     - UART5 (SERIAL4), also on the GPS connector
   * - RX6 / TX6
     - USART6 (SERIAL5), RX6 is also on the ESC1 connector
   * - R7 / T7
     - UART7 (SERIAL6), also on the TELEM connector
   * - RX8 / TX8
     - UART8 (SERIAL7), also on the RC connector
   * - SDA / SCL
     - I2C1, also on the GPS connector
   * - VID
     - Analog video, connected to VTX connector pin 1
   * - 12V
     - 12V BEC output
   * - VCC
     - Battery voltage
   * - 5V / D5V
     - 5V output
   * - LED
     - Serial LED output (PWM10)
   * - BE-
     - Buzzer negative, use with a 5V pad
   * - GND
     - Ground


RC Input
========
RC input is via SERIAL7(UART8) on the RC connector. Unidirectional protocols can be connected to R8. Bi-Directional Protocols will use the T8 pin also.

* PPM is not supported.  
* SBUS/DSM/SRXL connects to the RX8 pin.  
* FPort requires connection to TX8. Set :ref:`SERIAL7_OPTIONS<SERIAL7_OPTIONS>` = 7  
* CRSF/ELRS also requires both TX8 and RX8 connections and provides telemetry automatically.
  In order to use the SBUS pin on the HD VTX connector, you must change SERIAL7_PROTOCOL to something other than "23" and set :ref:`SERIAL3_PROTOCOL<SERIAL3_PROTOCOL>` to "23".

PWM Outputs
===========
The Morakot supports up to 9 PWM outputs, all DShot and Bi-Directional DShot capable, plus a serial LED output on the LED pad.

The PWM is in 4 groups:

* PWM 1-4 in group1
* PWM 5-8 in group2
* PWM 9 in group3
* PWM 10 (LED pad) in group4

Channels within the same group need to use the same output rate. If any channel in a group uses DShot then all channels in that group need to use DShot.

Serial LED
==========
The LED pad is PWM output 10. To drive serial LEDs (e.g. WS2812), set :ref:`SERVO10_FUNCTION<SERVO10_FUNCTION>` to 120 (NeoPixel1) and enable NeoPixel in :ref:`NTF_LED_TYPES<NTF_LED_TYPES>`. Set :ref:`NTF_LED_LEN<NTF_LED_LEN>` to the number of LEDs in the strip.

GPIOs
=====
All PWM outputs can be used as GPIOs (relays, buttons, RPM etc.). To use them, set the output's ``SERVOx_FUNCTION`` to -1.

* PWM1 = GPIO 50
* PWM2 = GPIO 51
* PWM3 = GPIO 52
* PWM4 = GPIO 53
* PWM5 = GPIO 54
* PWM6 = GPIO 55
* PWM7 = GPIO 56
* PWM8 = GPIO 57
* PWM9 = GPIO 58
* PWM10 (LED) = GPIO 59

CAN
===
DroneCAN is enabled by default on the CAN connector (:ref:`CAN_P1_DRIVER<CAN_P1_DRIVER>` = 1).

Compass
=======
The Morakot has a built-in IIS2MDC compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/Compass combination and the internal compass disabled. Supported external compasses on the GPS connector are detected automatically, except those at I2C address 0x1E (such as the HMC5883L), which is the address of the built-in compass on the same bus.

OSD
===
[site wiki="copter,plane,rover,sub"]
The Morakot has no onboard OSD chip. DisplayPort OSD is enabled by default on the HD VTX connector (:ref:`OSD_TYPE<OSD_TYPE>` = 5).

An external AT7456E analog OSD module can be connected to the SPI connector. To use it together with DisplayPort OSD, set :ref:`OSD_TYPE2<OSD_TYPE2>` = 1. To use it without an HD VTX, set :ref:`OSD_TYPE<OSD_TYPE>` = 1 and :ref:`OSD_TYPE2<OSD_TYPE2>` = 0.

DisplayPort OSD works on any serial port whose protocol is set to 42 (MSP DisplayPort), so :ref:`OSD_TYPE<OSD_TYPE>` can stay at 5 if the HD VTX is moved to another port. Only the lowest numbered port set to 42 is used for the OSD, so also change :ref:`SERIAL1_PROTOCOL<SERIAL1_PROTOCOL>` from its default of 42 (e.g. to -1). If no port uses MSP DisplayPort, set :ref:`OSD_TYPE2<OSD_TYPE2>` = 0 and set :ref:`OSD_TYPE<OSD_TYPE>` = 0, or to 1 if the external OSD module is used.
[/site]
[site wiki="blimp"]
The Morakot has no onboard OSD chip, and Blimp firmware does not provide OSD parameters.
[/site]

Battery Monitoring
==================
The board has a built-in voltage sensor and a current sensor input on the CURRENT pin of the ESC connectors. The voltage sensor can handle 3S to 8S LiPo batteries.

The battery monitor is enabled by default with these settings:

* :ref:`BATT_MONITOR<BATT_MONITOR>` = 4
* :ref:`BATT_VOLT_PIN<BATT_VOLT_PIN__AP_BattMonitor_Analog>` = 10
* :ref:`BATT_CURR_PIN<BATT_CURR_PIN__AP_BattMonitor_Analog>` = 12
* :ref:`BATT_VOLT_MULT<BATT_VOLT_MULT__AP_BattMonitor_Analog>` = 11.07
* :ref:`BATT_AMP_PERVLT<BATT_AMP_PERVLT__AP_BattMonitor_Analog>` = 40

:ref:`BATT_AMP_PERVLT<BATT_AMP_PERVLT__AP_BattMonitor_Analog>` and :ref:`BATT_AMP_OFFSET<BATT_AMP_OFFSET__AP_BattMonitor_Analog>` will need to be adjusted for the current sensor of the attached ESC.

Upgrading from Firmware 4.7 and Earlier
=======================================
The bootloader supplied with 4.7 firmware cannot accept firmware uploads over USB, so a board that still has it cannot be updated to 4.8 over USB with an "\*.apj" file. Load the 4.8 "with_bl.hex" file using DFU instead, as described in `Loading Firmware`_ below. This also updates the bootloader, so later updates can be done over USB.

Some defaults also changed in firmware 4.8. After upgrading:

* Recalibrate every compass in use and check that the heading is correct, since the internal and external compass orientations have changed.
* Check :ref:`BATT_VOLT_MULT<BATT_VOLT_MULT__AP_BattMonitor_Analog>`, :ref:`BATT_AMP_PERVLT<BATT_AMP_PERVLT__AP_BattMonitor_Analog>`, :ref:`BATT_VLT_OFFSET<BATT_VLT_OFFSET__AP_BattMonitor_Analog>` and :ref:`BATT_AMP_OFFSET<BATT_AMP_OFFSET__AP_BattMonitor_Analog>`, since the ADC scaling has changed.
[site wiki="copter,plane,rover,sub"]
* Check :ref:`OSD_TYPE<OSD_TYPE>` and :ref:`OSD_TYPE2<OSD_TYPE2>`, which previously defaulted to 1 and 5.
[/site]

Firmware
========
Firmware for this board can be found `here <https://firmware.ardupilot.org>`__ in sub-folders labeled "Morakot".

Loading Firmware
================
Initial firmware load can be done with DFU by plugging in USB with the boot button pressed. The boot button is the white button on the top side, below the USB-C connector. Then load the "with_bl.hex" firmware, using your favorite DFU loading tool. See :ref:`common-loading-firmware-onto-chibios-only-boards`.

Once the initial firmware is loaded you can update the firmware using any ArduPilot ground station software. Updates should be done with the "\*.apj" firmware files.

[copywiki destination="plane,copter,rover,blimp,sub"]