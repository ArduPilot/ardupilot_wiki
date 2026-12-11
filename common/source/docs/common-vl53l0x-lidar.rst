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

All VL53L0X and VL53L1X sensors start up at the same I2C address (0x29). Several of them can share one I2C bus if each sensor's XSHUT (shutdown) pin is connected to an output of a PCA9554 IO expander at address 0x20. ArduPilot then gives every sensor its own address at boot:

- all sensors driven by the expander are held in reset
- they are then released one at a time, and each one is moved from 0x29 to the address in its ``RNGFNDx_ADDR`` parameter
- one sensor may have no XSHUT line (always on); it is moved to its address first

The `9xVL53LXX board <https://github.com/ipmgroup/RangeFinder_9xVL53LXX_hardware>`__ is an example: it has one always-on sensor facing down and eight sensors around it on expander pins 0 to 7.

Set these parameters for each sensor (``x`` is the rangefinder instance):

-  :ref:`RNGFNDx_TYPE <RNGFND1_TYPE>` = 49 (VL53L0X/VL53L1X array with PCA9554 address setup)
-  :ref:`RNGFNDx_ADDR <RNGFND1_ADDR>` = a unique I2C address for this sensor, in decimal. Do not use 32 (0x20, the IO expander) or 42 (0x2A, used temporarily during the setup)
-  :ref:`RNGFNDx_PIN <RNGFND1_PIN>` = the IO expander pin (0 to 7) connected to this sensor's XSHUT, or -1 for the always-on sensor
-  :ref:`RNGFNDx_ORIENT <RNGFND1_ORIENT>` = the direction the sensor faces

If ``RNGFNDx_PIN`` is -1 and ``RNGFNDx_ORIENT`` is 0 to 7, the pin is taken from the orientation, assuming the 9xVL53LXX layout (always-on sensor down or up, the sensor on pin 7 facing forward). Sensors of both types can be mixed; the type is detected for each sensor.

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

All nine instances use ``RNGFNDx_TYPE`` = 49. Reboot the autopilot after changing these parameters. The address setup is repeated at every boot, also without a power cycle.

.. note::

   This rangefinder type is only included on autopilots with more than 1 MB of flash. On other boards the sensor addresses must be set up in another way and ``RNGFNDx_TYPE`` = 16 used for each sensor.

Testing the sensor
==================

Distances read by the sensor can be seen in the Mission Planner's Flight
Data screen's Status tab. Look closely for "rangefinder1".(The value of this image is not a real value.)

.. image:: ../../../images/mp_rangefinder_lidarlite_testing.jpg
    :target: ../_images/mp_rangefinder_lidarlite_testing.jpg
