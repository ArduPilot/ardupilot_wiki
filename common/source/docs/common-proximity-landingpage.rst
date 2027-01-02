.. _common-proximity-landingpage:

================================
Proximity Sensors (landing page)
================================

Copter/Rover have support for avoidance obstacles that may appear in front of the vehicle. The first step to enable these features is to have a working Proximity Sensor. ArduPilot supports up to 4 sensors.

360 degree Lidars are typically used in object avoidance as proximity sensors, but multiple rangefinders sensors or stereo depth cameras can also be used for proximity detection.

.. note::

    Users often confuse RangeFinders with proximity sensors. Rangefinders are typically single dimensional sensors, that provide distances from a very narrow ray. Proximity Sensors is generally a name used for 360 Lidar and other sensors with a wider FOV. The settings and parameters used for both classes of sensors are different.

Configuration
=============

You will need to set up the parameter ``PRXx_TYPE`` correctly for the sensor(s) you are using.
Exclusion zones are provided for 360 degree Lidars, since these may have obstructions in their field of view. Exclusion zones are set via the ``PRXx_IGN_ANGx`` and ``PRXx_IGN_WIDx`` parameters, specifying a direction and width the frame obstruction presents and will be ignored. Up to 6 exclusion sectors can be specified.

A list of supported units is shown on the :ref:`common-rangefinder-landingpage` under "Omnidirectional Proximity Rangefinders"

.. _common-proximity-vl53l7cx:

ST VL53L7CX 8x8 I2C sensor
---------------------------

The VL53L7CX measures distance in 64 zones at 10 Hz. It covers only the area in front of the sensor, not the full circle around the vehicle. Configure it as a proximity sensor, not as 64 rangefinders.

.. warning::

    This driver has been tested on a Linux bench, not in flight or on a microcontroller-based autopilot. The zone angles are approximate. Check the mounting direction with a known target before using the readings for avoidance.

Connect SDA, SCL, ground and power according to the module's voltage requirements. The module or an external pull-up to its logic supply must hold LPn high. The INT pin is not required. Stop any other software accessing the sensor.

Use an ArduPilot source tree that includes the `VL53L7CX driver <https://github.com/ArduPilot/ardupilot/pull/35772>`__. The driver is disabled by default. Select the I2C bus at build time (default 0).

**Linux bench test**

Use ``i2cdetect -l`` to identify the adapter and replace ``17`` below with its bus number. From the ArduPilot source directory, build the standalone example:

.. code-block:: bash

    ./waf configure --board linux --define=AP_PROXIMITY_VL53L7CX_ENABLED=1 --define=AP_PROXIMITY_VL53L7CX_BUS=17
    ./waf build --targets examples/VL53L7CX

Install ``pymavlink`` in your Python environment. Stop any running copy of the example and place a target in the centre of the field of view. The account running the script needs read and write access to the bus device, for example ``/dev/i2c-17``. Without it the driver cannot open the bus and stops without an error message. The example keeps running but sends no distances, and the script only reports "no initial distance stream before disable". Run:

.. code-block:: bash

    python3 libraries/AP_Proximity/examples/VL53L7CX/check.py

The script starts the example and checks horizontal ``DISTANCE_SENSOR`` messages over MAVLink. This test needs neither an IMU nor a barometer.

**Copter and Rover**

After the configure step above, use ``./waf build --targets bin/arducopter`` for Copter or ``./waf build --targets bin/ardurover`` for Rover. These are compile examples only. The generic Linux build with just the VL53L7CX is not a working vehicle setup. For the Mission Planner check, use a functioning autopilot with the driver enabled and all required sensors installed.

Set :ref:`PRX1_TYPE <PRX1_TYPE>` = 19 (VL53L7CX) first. Refresh the parameter list to reveal the remaining settings:

-  :ref:`PRX1_ADDR <PRX1_ADDR>` = 0 for the factory 7-bit address 0x29 (41 decimal). A nonzero value selects an existing address; it does not change the sensor's address.
-  :ref:`PRX1_ORIENT <PRX1_ORIENT>` = 0 for an upright sensor or 1 for an upside-down sensor.
-  :ref:`PRX1_YAW_CORR <PRX1_YAW_CORR>` = 0 for a forward-facing sensor. For other mounting directions, enter the yaw offset in degrees.

Reboot the autopilot. With the vehicle disarmed, move a target from left to right at sensor height. At each position, hold it still until the previous arcs clear, which can take about 5 seconds. Test with only the VL53L7CX covering those sectors: a nearer return from another proximity sensor hides the VL53L7CX readings. Check the direction and distance in the Mission Planner proximity viewer described below.

The viewer shows sectors, not the raw 8x8 grid. ArduPilot keeps the nearest valid return per 3D sector and accepts only measurements with status 5 between 20 and 3500 mm. It does not fill gaps between readings.

Testing
=======

Real-time view
--------------

Real-time distances can be seen in the Mission Planner's proximity viewer

.. image:: ../../../images/copter-object-avoidance-radar-view.png
    :width: 50%

.. image:: ../../../images/copter-object-avoidance-radar-view2.png
    :width: 50%

Press the plus and minus key while the proximity window is open to change the range of the display.



This window can be opened by moving to the MP's Flight Data screen, press Ctrl-F and push the Proximity button.

.. image:: ../../../images/copter-object-avoidance-show-radar-view.png
   :target: ../_images/copter-object-avoidance-show-radar-view.png
   :width: 300px

DataFlash logging
-----------------

Upward and downward facing range finder distances can be seen in the DataFlash Log's RFND message.

The distance to the nearest object in 8 quadrants around the vehicle is recorded in the DataFlash log's PRX messages.
Since Copter and Rover have the ability to store 3D obstacles, various instances of PRX message log is used. 0th instance stands for obstacles detected between -75 to -45 degrees pitch. Similarly, PRX[1] stores from -45 to -15 degrees, and PRX[2] stores from -15 to + 15 degrees and so on.

Additional Features
===================

Filter
------

Various sensors can be attached to the autopilot. However, depending on the quality and use case of the sensor, it might give noisy data.
This noise will be stored onboard the autopilot as "obstacles" and the vehicle might suddenly start avoiding false objects. To counter this problem, Copter and Rover have an inbuilt low pass filter on the raw sensor data.
The filter can be adjusted by :ref:`PRX_FILT <PRX_FILT>` (setting it to 0 will disable the feature).
By default, only the filtered values get logged. However, by setting :ref:`PRX_LOG_RAW <PRX_LOG_RAW>` = 1, raw values from the sensors will also be logged. This can be used for debugging purposes.

Ground detection
----------------

.. note::

    This feature requires a valid downward facing rangefinder configured first and only works with Copter.

For low altitude obstacle avoidance, and while just taking off and landing, sometimes the sensor will pick up the ground below as obstacle. This can be dangerous because the vehicle will try and "avoid" these obstacles (if avoidance features are turned on).
By setting [site wiki="copter"]:ref:`PRX_IGN_GND <PRX_IGN_GND>`\ [/site][site wiki="rover"]:ref:`PRX_IGN_GND <copter:PRX_IGN_GND>`\ [/site] = 1, we attempt to detect and ignore any obstacles that are near the ground.

.. warning::

    This feature only works when the vehicle is armed
    It might also ignore valid obstacles when the vehicle is flying very close to the ground.
    Detected obstacles will not be visible on the Mission Planner Proximity Viewer, or data flash logs.



[copywiki destination="copter,rover"]
