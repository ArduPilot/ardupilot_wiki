.. _common-vl53l0x-lidar:

==========================
ST VL53L0X / VL53L1X Lidar
==========================

The `VL53L0X <https://www.st.com/en/imaging-and-photonics-solutions/vl53l0x.html>`__ & `VL53L1X <https://www.st.com/en/imaging-and-photonics-solutions/vl53l1x.html>`__ lidar are very small, affordable but relatively short range (2m for VL53L0X & 4m for VL53L1X) time-of-flight lidars

.. image:: ../../../images/vl53l0x.jpg

*images courtesy of Pololu.com*


.. note::
   
   This sensor type is suitable for indoor use, however its range and precision is significantly reduced in bright sunlight conditions and is not recommended for outdoor use.

Where to Buy
------------

- `Pololu <https://www.pololu.com/product/2490>`__ (VL53L0X, 2m)
- `Adafruit <https://www.adafruit.com/product/3317>`__ (VL53L0X, 2m)
- `Holybro <http://www.holybro.com/product/vl53l1x/>`__ (VL53L1X, 4m)

Connecting to the Autopilot
-----------------------------------

Connect the VCC, GND, SDA and SCL lines of the lidar to the I2C port on the autopilot as shown below for the first rangefinder.

.. image:: ../../../images/vl53l0x-pixhawk.jpg

Please set the rangefinder parameters as shown below (this can be done using the *Mission Planner* **Config/Tuning \| Full Parameter List** page):

-  :ref:`RNGFND1_TYPE <RNGFND1_TYPE>` = 16 (VL53L0X)
-  :ref:`RNGFND1_ADDR <RNGFND1_ADDR>` = 41 (I2C Address of lidar in decimal).  *The sensor's default I2C address is 0x29 hexadecimal which is 41 in decimal.*
-  :ref:`RNGFND1_SCALING <RNGFND1_SCALING>` = 1
-  :ref:`RNGFND1_MIN <RNGFND1_MIN>` = 0.05
-  :ref:`RNGFND1_MAX <RNGFND1_MAX>` = **1.2** for the VL53L0X, **3.6** for the VL53L1X.  *This is the distance in meters that the rangefinder can reliably read.*
-  :ref:`RNGFND1_GNDCLR <RNGFND1_GNDCLR>` = 0.1 *or more accurately the distance in meters from the range finder to the ground when the vehicle is landed.  This value depends on how you have mounted the rangefinder.*

Multiple Sensors with Automatic Addressing (4.8 and later)
==========================================================

VL53L0X and VL53L1X sensors power up at the same I2C address (0x29). To share a bus, connect each sensor's XSHUT (shutdown) line to a separate output on a PCA9554 IO expander at 0x20. One sensor may remain permanently enabled without an XSHUT connection. You can mix the two models.

.. warning::

   Reserve the entire PCA9554 for XSHUT. At startup ArduPilot drives all eight outputs low, including unused pins. Check every I2C bus that ArduPilot probes: the driver can write to another device at 0x20, such as an RM3100 compass. Move any such device to a different address before enabling this feature. If the device is on the array's bus and its new address is one you plan to give a sensor, choose other free addresses for those sensors. For example, the RM3100's alternative addresses 0x21 to 0x23 (33 to 35) are used in the table below.

At boot ArduPilot holds the switchable sensors in reset, then enables them one at a time and assigns their addresses in rangefinder instance order. If you have an always-on sensor, configure it as instance 1 so it is handled first. Keep address 41 (0x29) for that sensor.

Set these parameters for **each** sensor (``x`` is the rangefinder instance):

-  :ref:`RNGFNDx_TYPE <RNGFND1_TYPE>` = 49 (VL53L0X/VL53L1X array with PCA9554 address setup).
-  :ref:`RNGFNDx_ADDR <RNGFND1_ADDR>` = a unique, unused 7-bit I2C address in decimal. Do not use 0 (the parameter default), 32 (0x20, the expander) or 42 (0x2A, used temporarily during setup).
-  :ref:`RNGFNDx_PIN <RNGFND1_PIN>` = the expander pin (0 to 7) wired to XSHUT. A value of -1 selects the always-on sensor only when ``RNGFNDx_ORIENT`` is 24 (up) or 25 (down).
-  :ref:`RNGFNDx_ORIENT <RNGFND1_ORIENT>` = the direction the sensor faces on the vehicle.
-  :ref:`RNGFNDx_MIN <RNGFND1_MIN>` = 0.05 m as a starting point.
-  :ref:`RNGFNDx_MAX <RNGFND1_MAX>` = 1.2 m for the VL53L0X or 3.6 m for the VL53L1X as a starting point. Verify both limits with a target under the expected lighting conditions and use only the range that gives reliable readings.

On the `9xVL53LXX board <https://github.com/ipmgroup/RangeFinder_9xVL53LXX_hardware>`__, the eight horizontal sensors can use ``RNGFNDx_PIN`` = -1 with ``RNGFNDx_ORIENT`` = 0 to 7 **only** when the always-on sensor faces down and pin 7 faces forward. In this layout ArduPilot derives the pin from the orientation. If the board faces up or is rotated, set each horizontal sensor's pin explicitly and check its direction with a target. Otherwise left and right can be reversed.

Parameters for the 9xVL53LXX board, mounted with the always-on sensor facing down and the arrow on the board pointing forward:

+----------+---------------+--------------+-----------------+
| Instance | RNGFNDx_ADDR  | RNGFNDx_PIN  | RNGFNDx_ORIENT  |
+==========+===============+==============+=================+
| 1        | 41            | -1           | 25 (Down)       |
+----------+---------------+--------------+-----------------+
| 2        | 33            | 7            | 0 (Forward)     |
+----------+---------------+--------------+-----------------+
| 3        | 34            | 0            | 1               |
+----------+---------------+--------------+-----------------+
| 4        | 35            | 1            | 2 (Right)       |
+----------+---------------+--------------+-----------------+
| 5        | 36            | 2            | 3               |
+----------+---------------+--------------+-----------------+
| 6        | 37            | 3            | 4 (Back)        |
+----------+---------------+--------------+-----------------+
| 7        | 38            | 4            | 5               |
+----------+---------------+--------------+-----------------+
| 8        | 39            | 5            | 6 (Left)        |
+----------+---------------+--------------+-----------------+
| 9        | 40            | 6            | 7               |
+----------+---------------+--------------+-----------------+

All nine instances use ``RNGFNDx_TYPE`` = 49. Reboot the autopilot after changing the parameters. If the always-on sensor previously used an address other than 41 and you change that address, power-cycle the array and autopilot together. A software reboot alone can leave the sensor at its old address.

.. note::

   This rangefinder type is only included on autopilots with more than 1 MB of flash. On other boards the sensor addresses must be set up in another way and ``RNGFNDx_TYPE`` = 16 used for each sensor, if the firmware includes the VL53L0X/VL53L1X driver. Many 1 MB builds leave out these drivers; see the :ref:`features list <common-limited_firmware>`.

Testing the sensor
==================

Distances read by the sensor can be seen in the Mission Planner's Flight
Data screen's Status tab. Look closely for "rangefinder1".(The value of this image is not a real value.)

.. image:: ../../../images/mp_rangefinder_lidarlite_testing.jpg
    :target: ../_images/mp_rangefinder_lidarlite_testing.jpg
