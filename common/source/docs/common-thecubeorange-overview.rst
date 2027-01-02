.. _common-thecubeorange-overview:

=======================================
The Cube Orange/+ With ADSB-In Overview
=======================================

.. image:: ../../../images/Cube_orange_adsb.jpg
    :target: ../_images/Cube_orange_adsb.jpg
    :width: 360px

System Features
===============

The Cube Orange autopilot is the latest and most powerful model in the CubePilot ecosystem. Designed for hobby users, commercial system integrators and UAS manufacturers the Cube Orange autopilot is part of a wide ecosystem of autopilot modules and carrier boards. All Cube models are compatible with all carriers which allows users to choose an off the shelf carrier board that best suits their needs. System designers are able to integrate the Cube directly into their designs via published carrier board specifications. 

The Cube Orange is available as a standalone module or as a package with a new updated version of the original carrier board that now includes an integrated ADS-B In module from uAvionics. 

ADS-B Carrier Board
===================

The new ADS-B carrier boards overall footprint is identical to the standard versions and the main changes compared to the original carrier are as follows:

-  Integration of uAvonix ADS-B IN Receiver on Serial 5
-  Built-In ADS-B Antenna 
-  Removal of Intel Edison Bay and Debug USB Ports

All other specification and external connections remain identical to the original board as listed on the Cube Black page.

Cube Orange/+ Features
======================

-  Faster H7 SOC with 1MB ram
-  Upgraded triple redundant IMU sensors for extra redundancy
-  2 sets of IMU are vibration-isolated mechanically, reducing the effect of frame vibration to state estimation
-  IMUs are temperature-controlled by onboard heating resistors, allowing optimum working temperature of IMUs
-  The entire flight management unit(FMU) and inertial management unit(IMU) are housed in a reatively small form factor (a cube). 
-  Fully CubePilot carrierboard compatible, all inputs and outputs go through a 80-pin DF17 connector, allowing a plug-in solution for manufacturers of commercial systems. Manufacturers can design their own carrier boards to suit their specific needs now and in the future. 

Specifications
==============

-  **Processor**

   -  32bit ARM® STM32H753 Cortex®-M7（with DP-FPU; Cube Orange+ uses ARM® STM32H757
   -  400 Mhz/1 MB RAM/2 MB Flash
   -  32 bit STM32F103 failsafe co-processor

-  **Sensors**

   -  Three redundant IMUs (Accelerometers/Gyroscopes), Two Barometers, One Magnetometer
   -  All sensors connected via SPI.
   -  ICM 20649 integrated accelerometer / gyro, MS5611 barometer on base board

   CubeOrange:

   -  InvenSense ICM20602 IMU,ICM20948 IMU/MAG, MS5611 barometer on temperature controlled, vibration isolated board

   CubeOrange+:

   -  Invensense ICM42688 IMU, ICM20948 IMU/MAG, MS5611 barometer on temperature controlled, vibration isolated board
   -  Firmware 4.8 and later also supports an STMicroelectronics LSM6DSK320X in place of any of the three IMUs
   -  AK099916 MAG


-  **Power**

   -  Redundant power supply with automatic failover
   -  Servo rail high-power (7 V) and high-current ready
   -  All peripheral outputs over-current protected, all inputs ESD
      protected

-  **Interfaces**

   -  14x PWM servo outputs (8 from IO, 6 from FMU)
   -  S.Bus servo output
   -  R/C inputs for CPPM, Spektrum / DSM and S.Bus
   -  Analogue / PWM RSSI input
   -  5x general purpose serial ports, 2 with full flow control
   -  2x I2C ports
   -  SPI port (un-buffered, for short cables only not recommended for use)
   -  2x CAN Bus interface
   -  3x Analogue inputs (3.3V and 6.6V)
   -  High-powered piezo buzzer driver (on expansion board)
   -  High-power RGB LED (I2C driver compatible connected externally only)
   -  Safety switch / LED
   -  Optional carrier board for Intel Edison (now obsolete)

.. note:: DShot on the 8 IO (MAIN) outputs requires :ref:`BRD_IO_DSHOT<BRD_IO_DSHOT>` to be set to 1, followed by a reboot, which loads the DShot firmware onto the IO controller. Doing so disables PPM, iBus, SUMD, SRXL and ST24 input on the IO controller's RC input pin. SBUS and FPort on that pin, and DSM receivers on the DSM port, continue to work.



Disabling IMUs on the Cube Orange+
==================================

All IMUs are enabled by default (:ref:`INS_ENABLE_MASK<INS_ENABLE_MASK>` = 127). On the Cube Orange+, bits 0 to 2 are the three IMU slots, whichever part is fitted. Bits 3 and 4 are for extra IMUs, which are looked for after the slots:

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Bit
     - IMU
     - Value to disable
   * - 0
     - Slot 0 (vibration isolated)
     - 126
   * - 1
     - Slot 1 (vibration isolated)
     - 125, but see the warning below if an ICM20948 is fitted
   * - 2
     - Slot 2 (base board)
     - 123, or 99 if the slot 2 IMU is an ICM45686
   * - 3 and 4
     - Extra ICM20948 and ICM45686, if fitted
     - 103 (disables both)

An ICM45686 in slot 2 is also looked for as an extra IMU, so clearing only bit 2 does not disable it. The value 99 clears bits 2, 3 and 4, which also disables any extra IMUs. The extra ICM45686 uses bit 3 or bit 4, depending on which IMUs are fitted and the IMU IDs already saved, so clear bits 3 and 4 together.

.. note:: These bits assume no external AHRS is used as an IMU, which standard firmware for this board does not support. On a custom build that uses one, it takes bit 3, the extra IMUs move to bits 4 and 5, and the slot 0 IMU is not used.

When a slot is disabled, the IMUs in later slots each take a lower IMU number (for example, disabling slot 0 makes IMU 2 become IMU 1). After changing the mask, reboot. If the number or order of the IMUs changes, arming is stopped with "3D Accel calibration needed" until you do a full accelerometer calibration and reboot again. Do this after any such change even if the message does not appear, since the check may be turned off. ArduSub skips it by default. Also review the ``INS_TCALn``, ``INS_POSn`` and ``INS_USE``/``INS_USEn`` parameters and :ref:`EK3_IMU_MASK<EK3_IMU_MASK>`, since these are set by IMU number, and check that :ref:`EK3_PRIMARY<EK3_PRIMARY>` still selects the IMU you want from those enabled in :ref:`EK3_IMU_MASK<EK3_IMU_MASK>`. After recalibrating and rebooting, check the ``INS_ACC_ID`` and ``INS_ACCn_ID`` parameters to confirm which IMUs are running. The fourth and fifth IMUs use ``INS4_`` and ``INS5_`` parameters instead, such as ``INS4_ACC_ID``, ``INS4_USE``, ``INS4_POS_X`` and ``INS4_TCAL_ENABLE``.

.. warning:: Do not clear bit 1 on a Cube Orange+ with an ICM20948 in slot 1. The ICM20948 may not start, or may come back as a later IMU after recalibration, and its compass may not be found.

.. note:: In firmware 4.7 and earlier the meaning of each bit depended on which parts were fitted. If you saved a value other than 127, work it out again from the bits above after upgrading instead of re-entering the old number.

The Cube connector pin assignments
==================================


**TELEM1, TELEM2 ports**

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Pin
     - Signal
     - Volt
   * - 1 (red)
     - VCC
     - +5V
   * - 2 (blk)
     - TX (OUT)
     - +3.3V
   * - 3 (blk)
     - RX (IN)
     - +3.3V
   * - 4 (blk)
     - CTS
     - +3.3V
   * - 5 (blk)
     - RTS
     - +3.3V
   * - 6 (blk)
     - GND
     - GND


**GPS1 port**

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Pin
     - Signal
     - Volt
   * - 1 (red)
     - VCC
     - +5V
   * - 2 (blk)
     - TX (OUT)
     - +3.3V
   * - 3 (blk)
     - RX (IN)
     - +3.3V
   * - 4 (blk)
     - SCL I2C2
     - +3.3V
   * - 5 (blk)
     - SDA I2C2
     - +3.3V
   * - 6 (blk)
     - Button
     - GND
   * - 7 (blk)
     - button LED
     - GND
   * - 8 (blk)
     - GND
     - GND



**GPS2 port**

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Pin
     - Signal
     - Volt
   * - 1 (red)
     - VCC
     - +5V
   * - 2 (blk)
     - TX (OUT)
     - +3.3V
   * - 3 (blk)
     - RX (IN)
     - +3.3V
   * - 4 (blk)
     - SCL I2C1
     - +3.3V
   * - 5 (blk)
     - SDA I2C1
     - +3.3V
   * - 6 (blk)
     - GND
     - GND


**ADC**


.. list-table::
   :header-rows: 1
   :widths: auto

   * - Pin
     - Signal
     - Volt
   * - 1 (red)
     - VCC
     - +5V
   * - 2 (blk)
     - ADC IN
     - 6.6Vmax,pin 8
   * - 3 (blk)
     - GND
     - GND


**I2C2**



.. list-table::
   :header-rows: 1
   :widths: auto

   * - Pin
     - Signal
     - Volt
   * - 1 (red)
     - VCC
     - +5V
   * - 2 (blk)
     - SCL
     - +3.3 (pullups)
   * - 3 (blk)
     - SDA
     - +3.3 (pullups)
   * - 4 (blk)
     - GND
     - GND


**CAN1&2**



.. list-table::
   :header-rows: 1
   :widths: auto

   * - Pin
     - Signal
     - Volt
   * - 1 (red)
     - VCC
     - +5V
   * - 2 (blk)
     - CAN_H
     - +12V
   * - 3 (blk)
     - CAN_L
     - +12V
   * - 4 (blk)
     - GND
     - GND


**POWER1**

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Pin
     - Signal
     - Volt
   * - 1 (red)
     - VCC
     - +5V
   * - 2 (red)
     - VCC
     - +5V
   * - 3 (blk)
     - CURRENT
     - up to +3.3V,pin 15
   * - 4 (blk)
     - VOLTAGE
     - up to +3.3V,pin 14
   * - 5 (blk)
     - GND
     - GND
   * - 6 (blk)
     - GND
     - GND

**POWER2**

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Pin
     - Signal
     - Volt
   * - 1 (red)
     - VCC
     - +5V
   * - 2 (red)
     - VCC
     - +5V
   * - 3 (blk)
     - CURRENT
     - up to +3.3V,pin 4
   * - 4 (blk)
     - VOLTAGE
     - up to +3.3V,pin 13
   * - 5 (blk)
     - GND
     - GND
   * - 6 (blk)
     - GND
     - GND


**USB**


.. list-table::
   :header-rows: 1
   :widths: auto

   * - Pin
     - Signal
     - Volt
   * - 1 (red)
     - VCC
     - +5V
   * - 2 (blk)
     - D_plus
     - +3.3V
   * - 3 (blk)
     - D_minus
     - +3.3V
   * - 4 (blk)
     - GND
     - GND
   * - 5 (blk)
     - BUZZER
     - battery voltage
   * - 6 (blk)
     - Boot/Error LED
     -

**RSSI Input**

Analog/PWM RSSI Input is pin 103


CubePilot Ecosystem
===================

.. image:: ../../../images/Cubepilot_ecosystem.jpg
    :target: ../_images/Cubepilot_ecosystem.jpg


More Information
================

For more information and instructions on setting up and using the CubePilot system see  `CubePilot Docs  <https://docs.cubepilot.org/user-guides/>`__

For technical help and support on the CubePilot system see  `CubePilot Forum  <https://discuss.cubepilot.org/>`__

Company information on CubePilot can be found at  `www.cubepilot.com  <https://www.cubepilot.com>`__


Carrier Board Design
====================

The reference design files of the standard carrier board are available in `github  <https://github.com/proficnc/The-Cube>`__, or `here <https://github.com/ArduPilot/Schematics/tree/master/ProfiCNC>`__ ,this serves as a starting point for designers to design their own system based on The Cube autopilot.

Where to Buy
============

Official retailers are listed `here  <https://www.cubepilot.org/#/reseller/list>`__.

More Images
===========

.. image:: ../../../images/Cube_orange_module.jpg
    :target: ../_images/Cube_orange_module.jpg
    :width: 360px

[copywiki destination="plane,copter,rover,blimp,sub"]
