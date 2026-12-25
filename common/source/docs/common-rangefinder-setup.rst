.. _common-rangefinder-setup:

===========================
RangeFinders Setup Overview
===========================

There are many different kinds of rangefinders: Lidar (using laser or infra-red light to measure distance), Sonar (using ultrasonic sound), and Radar (using microwave RF). Some are analog, producing  pulses whose timing represent the distance to an object, others are digital sending data streams over serial to UARTs, or I2C, or even via DroneCAN.

:ref:`RangeFinders (Sonar or Lidar) <common-rangefinder-landingpage>` can be used for [site wiki="copter,plane,rover"]:ref:`Object Avoidance <common-object-avoidance-landing-page>`\ [/site][site wiki="sub"]Object Avoidance[/site] as well as altitude sensors for precision landing in Plane and Copter.

..  youtube:: y2Kk6nIily0
    :width: 100%

[site wiki="copter,plane,rover"]
.. warning::
   :ref:`common-object-avoidance-landing-page` features are new and should be used with caution.
[/site]
   

Up to 10 Rangefinders can be used in the system (1 thru A). [site wiki="copter,plane,rover"]:ref:`Object Avoidance <common-object-avoidance-landing-page>`\ [/site][site wiki="sub"]Object Avoidance[/site] can use a single 360 degree Lidar, or up to 9 unidirectional rangefinders: 8 arranged in a circle covering 45 degree wide segments, plus an upward facing rangefinder. And a downward facing rangefinder used for low altitude height above ground measurements.

Connecting and Configuring the Rangefinder
==========================================

- Follow the instructions for each type of rangefinder described in its linked page on :ref:`common-rangefinder-landingpage`.
- Set the RNGFNDx_ORIENT parameters (i.e. :ref:`RNGFND1_ORIENT <RNGFND1_ORIENT>`, :ref:`RNGFND2_ORIENT <RNGFND2_ORIENT>`, etc.) to specify the direction each range finder is pointing in. 

.. note:: Note that if the type of rangefinder is set or changed, a reboot will be required.


[site wiki="copter,rover"]
  - Set the parameter ``PRXx_TYPE`` = 4 for each horizontal rangefinder(s) to use them as Proximity Sensors (For obstacle avoidance).
  - For Copter and Rover, up to 8 rangefinders may placed around the vehicle to provide 360 degree coverage, or a single 360 degree Lidar. But only one forward facing rangefinder is required for :ref:`Object Avoidance <common-object-avoidance-landing-page>`.
  - If a rangefinder is oriented facing up, then it will be used in the :ref:`common-simple-object-avoidance` operation as an upwards sensing proximity sensor in Copter LOITER, ALTHOLD, and POSHOLD modes.
[/site]
[site wiki="plane,copter"]
  - If a rangefinder is oriented facing down, it will  be used to for height above ground measurements when within its range for increased landing precision in Copter, and in Plane autotakeoffs/autolandings, and QuadPlane VTOL operations depending on which bits in the [/site][site wiki="plane"]:ref:`RNGFND_LANDING<RNGFND_LANDING>`\ [/site][site wiki="copter"]:ref:`RNGFND_LANDING<plane:RNGFND_LANDING>`\ [/site][site wiki="plane,copter"] parameter are set. In Copter, when landing and within 10m of the ground according to the range finder, the vehicle will slow its descent to the [/site][site wiki="copter"]:ref:`LAND_SPD_MS<LAND_SPD_MS>`\ [/site][site wiki="plane"]:ref:`LAND_SPD_MS<copter:LAND_SPD_MS>`\ [/site][site wiki="plane,copter"] (which defaults to 50cm/s).[/site][site wiki="plane"] In Plane, see the "using a rangefinder" section of :ref:`automatic-landing`.[/site][site wiki="plane,copter"]

  - If using a rangefinder for altitude measurements, be sure to read this page:

.. toctree::
    :maxdepth: 1

    Understanding Altitude in ArduPilot <common-understanding-altitude>


.. note:: Only downward facing rangefinders are supported in Plane currently.
[/site]

MAVLink Rangefinders
====================

Rangefinders that report through the MAVLink ``DISTANCE_SENSOR`` message
(``RNGFNDx_TYPE`` = 10, MAVLink) are subject to that message's field
limits, and ``RNGFNDx_MAX`` (7 m by default) also limits the usable
range. The message's ``min_distance``, ``max_distance`` and ``current_distance``
fields are unsigned 16-bit integers in centimetres, so the largest value
that can be encoded is 65,535 cm (655.35 m). A longer-range sensor cannot
report its full range through this message: for example, a 2,000 m
reading is 200,000 cm, which does not fit in the field.

A bridge or companion computer converting readings into
``DISTANCE_SENSOR`` messages must handle out-of-range values explicitly
rather than letting them wrap around to a small, apparently valid
distance. If both ``current_distance`` and ``max_distance`` are clamped
to 65535 and ``RNGFNDx_MAX`` is 655.35 m or more, ArduPilot accepts a
false 655.35 m distance as a good reading. Instead, send ``max_distance``
as 65534 and ``current_distance`` as 65535 when the target is beyond that
range, so that ArduPilot reports OutOfRangeHigh.

ArduPilot's MAVLink rangefinder driver reports NoData after 500 ms
without a message, so a steady 1 Hz bridge would drop out between
samples: keep the gap between fresh samples below 500 ms, with some
margin for delays. The driver also ignores
the message timestamp, so a repeated old reading still looks healthy; the
bridge must stop sending when its sensor data stops. Test sensor loss
separately from link loss on the bench before flight, so that a stopped
or stale data stream is detected as expected.

See the `DISTANCE_SENSOR message definition
<https://mavlink.io/en/messages/common.html#DISTANCE_SENSOR>`__ for the
field types and units.

[site wiki="copter,plane,rover"]
References
==========

- Object Avoidance wiki page is :ref:`here <common-object-avoidance-landing-page>`
[/site]
[site wiki="copter,rover"]
- More details of the algorithms used in :ref:`common-simple-object-avoidance` are on the :ref:`developer wiki's object avoidance page <dev:code-overview-object-avoidance>`
[/site]

