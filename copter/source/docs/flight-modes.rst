.. _flight-modes:

============
Flight Modes
============

This article provides an overview and links to the available flight modes
for Copter.

Overview
========

Copter has 25 flight built-in flight modes, 10 of which are regularly
used. There are modes to support different levels/types of flight
stabilization, a sophisticated autopilot, a follow-me system etc.

Flight modes are controlled through the radio (via a :ref:`transmitter switch <common-rc-transmitter-flight-mode-configuration>`),
via mission commands, or using commands from a ground station (GCS) or
companion computer.

The table below shows for each flight mode whether it provides altitude or position control, and whether it requires valid position information from a sensor (typically a GPS) in order to arm or switch into this mode. Position Control also requires a compass for good performance. In addition ALT_HOLD requires an altitude sensor.

.. csv-table::
   :header: "Mode", "Alt Ctrl", "Pos Ctrl", "Pos Sensor", "Summary"
   :widths: auto

   Acro,                \-, \-,  ,    "Holds attitude, no self-level"
   Airmode,             \-, -/+, ,    "Actually not a mode, but a feature,see below"
   Alt Hold,            s,  \+,  ,    Holds altitude and self-levels the roll & pitch
   Auto,                A,  A,   Y,   Executes pre-defined mission
   AutoTune,            s,  A,   Y,   Automated pitch and bank procedure to improve control loops
   Brake,               A,  A,   Y,   Brings copter to an immediate stop
   Circle,              s,  A,   Y,   Automatically circles a point in front of the vehicle
   Drift,               \-, \+,  Y,   "Like stabilize, but coordinates yaw with roll like a plane"
   Flip,                A,  A,   ,    Rises and completes an automated flip
   FlowHold,            s,  A,   ,    Position control using Optical Flow
   Follow,              s,  A,   Y,   Follows another vehicle
   Guided,              A,  A,   Y,   Navigates to single points commanded by GCS
   Heli_Autorotate,     A,  A,   Y,   Used for emergencies in traditional helicopters. Helicopter only. Currently SITL only.
   Land,                A,  s,   \(Y), "Reduces altitude to ground level, attempts to go straight down"
   Loiter,              s,  s,   Y,   "Holds altitude and position, uses GPS for movements"
   PosHold,             s,  \+,  Y,   "Like loiter, but manual roll and pitch when sticks not centered"
   RTL,                 A,  A,   Y,   "Returns above takeoff location, may also include landing"
   Simple/Super Simple, ,   ,    Y,   An add-on to flight modes to use pilot's view instead of yaw orientation
   SmartRTL,            A,  A,   Y,   "RTL, but traces path to get home"
   Sport,               s,  s,   ,    "Alt-hold, but holds pitch & roll when sticks centered"
   Stabilize,           \-, \+,  ,    Self-levels the roll and pitch axis
   SysID,               \-, \+,  ,    Special diagnostic/modeling mode
   Throw,               A,  A,   Y,   Holds position after a throwing takeoff. Multirotors only.
   Turtle,              \-, \-,  ,    "Allows reversing and spinning up adjacent pairs of motors in order to flip a crashed, inverted vehicle back upright. Multirotors only."
   ZigZag,              A,  A,   Y,   Useful for crop spraying


.. list-table::
   :header-rows: 1
   :widths: auto

   * - Symbol
     - Definition
   * - \-
     - Manual control
   * - \+
     - Manual control with limits & self-level
   * - s
     - Pilot controls rate of changes
   * - A
     - Automatic control


Recommended Flight Modes
========================

In general when first starting to use Copter you should progress through
the flight modes in the order listed below, being sure that you are
comfortable with each before progressing to the next (click the links
for more details):

-  :ref:`Stabilize <stabilize-mode>`
-  :ref:`Alt Hold <altholdmode>`
-  :ref:`Loiter <loiter-mode>`
-  :ref:`RTL (Return-to-Launch) <rtl-mode>`
-  :ref:`Auto <auto-mode>`

Additional flight modes:

-  :ref:`Acro <acro-mode>`
-  :ref:`AirMode <airmode>`
-  :ref:`Heli_Autorotate <traditional-helicopter-autorotation-mode>` for traditional helicopters only.
-  :ref:`AutoTune <autotune>`
-  :ref:`Brake <brake-mode>`
-  :ref:`Circle <circle-mode>`
-  :ref:`Drift <drift-mode>`
-  :ref:`Flip <flip-mode>`
-  :ref:`FlowHold <flowhold-mode>`
-  :ref:`Follow <follow-mode>`
-  :ref:`Guided <ac2_guidedmode>` (and :ref:`Guided_NoGPS <guided_nogps>`)
-  :ref:`Land <land-mode>`
-  :ref:`PosHold <poshold-mode>`
-  :ref:`Sport <sport-mode>`
-  :ref:`Throw <throw-mode>` for multirotors only.
-  :ref:`Follow Me <ac2_followme>`
-  :ref:`Simple and Super Simple <simpleandsuper-simple-modes>`
-  :ref:`Smart RTL (Return-to-Launch) <smartrtl-mode>`
-  :ref:`SysID (System Identification) <common-systemid-mode>`
-  :ref:`Turtle <turtle-mode>` for multirotors only.
-  :ref:`ZigZag <zigzag-mode>`
-  :ref:`Avoid_ADSB <common-ads-b-receiver>` for ADS-B based avoidance of manned aircraft.  Should not be set-up as a pilot selectable flight mode.

Most transmitters provide a 3 position switch but you can find
instructions :ref:`here for setting up a 6-position flight mode switch <common-rc-transmitter-flight-mode-configuration>`.

GPS Dependency
==============

Flight modes that use positioning data require valid position identification prior to takeoff. When using GPS, to verify if your autopilot has acquired GPS lock,
connect to a ground station or consult your autopilot's hardware
overview page to see the LED indication for GPS lock.

Below is a summary of position identification dependency for Copter flight modes. Most often this position information is obtained via a GPS, but other
position sensors, such as 3D cameras or beacons, may be used and would need to provide a valid location, for those modes requiring it, prior to arming.

Requires valid position prior to takeoff:

-  :ref:`Auto <auto-mode>`
-  :ref:`Heli_Autorotate <traditional-helicopter-autorotation-mode>`
-  :ref:`Circle <circle-mode>`
-  :ref:`Drift <drift-mode>`
-  :ref:`Follow <follow-mode>`
-  :ref:`Follow Me <ac2_followme>`
-  :ref:`Guided <ac2_guidedmode>`
-  :ref:`Loiter <loiter-mode>`
-  :ref:`PosHold <poshold-mode>`
-  :ref:`RTL (Return-to-Launch) <rtl-mode>`
-  :ref:`Smart RTL (Return-to-Launch) <smartrtl-mode>`
-  :ref:`Throw <throw-mode>`
-  :ref:`ZigZag <zigzag-mode>`

Do not require position information:

-  :ref:`Acro <acro-mode>`
-  :ref:`AirMode<airmode>`
-  :ref:`Alt Hold <altholdmode>`
-  :ref:`Stabilize <stabilize-mode>`
-  :ref:`Sport <sport-mode>`
-  :ref:`SysID <common-systemid-mode>`
-  :ref:`Turtle <turtle-mode>`
-  :ref:`Land <land-mode>`

Full list of flight modes
=========================

.. toctree::
    :maxdepth: 1

    Acro <acro-mode>
    Altitude Hold <altholdmode>
    AirMode<airmode>
    Auto <auto-mode>
    Brake <brake-mode>
    Circle <circle-mode>
    Drift <drift-mode>
    Flip <flip-mode>
    FlowHold <flowhold-mode>
    Follow <follow-mode>
    Follow Me (GCS Enabled) <ac2_followme>
    Guided <ac2_guidedmode>
    Heli_Autorotate <traditional-helicopter-autorotation-mode>
    Land <land-mode>
    Loiter <loiter-mode>
    PosHold <poshold-mode>
    RTL <rtl-mode>
    Simple and Super Simple <simpleandsuper-simple-modes>
    Smart RTL (Return-to-Launch) <smartrtl-mode>
    Sport <sport-mode>
    Stabilize <stabilize-mode>
    System Identification <common-systemid-mode>
    Throw <throw-mode>
    Turtle <turtle-mode>
    ZigZag <zigzag-mode>
