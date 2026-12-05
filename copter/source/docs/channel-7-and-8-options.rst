.. _channel-7-and-8-options:

=============================================
Auxiliary Function Switches (3.6 and earlier)
=============================================

.. note:: this article is deprecated and ARCHIVED

This article shows how to set up which features are invoked from the transmitter's auxiliary function switches prior to Copter-4.0.

Configuration
=============

By default the auxiliary switches are disabled but you can assign
features using the *Mission Planner*'s **Config/Tuning \| Extended
Tuning** screen or by setting the CH7_OPT,  CH8_OPT, CH9_OPT,
CH10_OPT , CH11_OPT, or CH12_OPT parameters directly.

.. image:: ../images/MPchan7options.jpg
    :target: ../_images/MPchan7options.jpg

Here are the options:

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Option
     - Description
   * - **Flip**
     - Vehicle will flip on its roll or pitch axis depending upon the pilot's roll and pitch stick position. Vehicle will rise for 1 second and then rapidly flip. The vehicle will not flip again until the switch is brought low and back to high. Give yourself at least 10m of altitude before trying flip for the first time!
   * - **Simple Mode**
     - The copter moves left, right, forward and back as if it were facing in
       the same direction as when it took off regardless of the copter's
       heading. :ref:`See here for more details <simpleandsuper-simple-modes>`.
   * - **RTL**
     - Invokes the :ref:`Return-to-Launch <rtl-mode>` flight mode when switch is pulled high.
       Bringing switch back to low will return the vehicle to the mode indicated by the ch5 flight mode switch.
   * - **Save Trim**
     - Adjust the vehicle level position using the current roll and pitch stick
       inputs. See details :ref:`here <autotrim>`.
   * - **Save WP**
     - Save the current location (including altitude) as a waypoint in the mission. If in AUTO mode no waypoint will be saved, instead the vehicle will RTL
   * - **Camera Trigger**
     - Camera shutter will be activated. See more details
       :ref:`here <common-camera-shutter-with-servo>`.
   * - **Range Finder**
     - :ref:`RangeFinder <common-rangefinder-landingpage>` is disabled when switch is in low position, enabled when in high position.
   * - **Fence**
     - Fence is disabled when switch is in low position, enabled when it high position.
   * - **Super Simple Mode**
     - Similar to simple mode except controls are relative to the home
       position. Move the pitch stick forward and the copter will fly away from
       home, pull pitch back and it will return. Move roll stick left or right
       and the copter to orbit home regardless of the copter's actual
       heading. :ref:`See here for more details <simpleandsuper-simple-modes>`.

       If mapped to a three-position switch then the function will allow
       Super-Simple **and Simple** modes to be enabled using the high and
       middle switch positions, respectively (a two-position switch will
       enable/disable Super Simple mode only).
   * - **Acro Trainer**
     - Turn on automatic leveling in the :ref:`ACRO <acro-mode>` flight mode.
   * - **Sprayer**
     - Turn on the :ref:`crop sprayer <sprayer>` when switch is pulled high.
   * - **Auto**
     - Invokes the :ref:`Auto <auto-mode>` flight mode when switch is pulled high.
       Bringing switch back to low will return the vehicle to the mode indicated by the ch5 flight mode switch.
   * - **AutoTune**
     - Invokes the :ref:`AutoTune <autotune>` flight mode when switch is pulled high.
       Bringing switch back to low will return the vehicle to the mode indicated by the ch5 flight mode switch.
   * - **Land**
     - Invokes the :ref:`Land <land-mode>` flight mode when switch is pulled high.
       Bringing switch back to low will return the vehicle to the mode indicated by the ch5 flight mode switch.
   * - **Gripper**
     - Operates the :ref:`gripper <common-gripper-landingpage>`.  Switch pulled low releases the gripper, high closes or grabs.
   * - **Parachute Enable**
     - Enables the automatic release of the :ref:`parachute <common-parachute>` (this does not immediately trigger the release).
   * - **Parachute Release**
     - Immediately triggers the release of the :ref:`parachute <common-parachute>` as long as the vehicle is not landed or too low.
   * - **Parachute 3Pos**
     - Switch pulled low disables the :ref:`parachute <common-parachute>`.  Switch in middle enables the parachute for automatic release.  Switch pulled high triggers release of the parachute as long as vehicle is not landed or too low.
   * - **Mission Reset**
     - Reset :ref:`Auto <auto-mode>` to run the first mission command in the command list.
   * - **AttCon Feed Forward**
     - Turns on/off attitude controllers feed forward. For developers only.
   * - **AttCon Accel Limits**
     - Turns on/off attitude controller acceleration limits. For developers only.
   * - **Retract Mount**
     - Move the :ref:`camera mount <common-cameras-and-gimbals>` to its retracted position.
   * - **Relay On/Off**
     - Switch pulled low turns off the first :ref:`relay <common-relay>`, pulled high turns on the first relay.
   * - **Relay2 On/Off**
     - Switch pulled low turns off the second :ref:`relay <common-relay>`, pulled high turns on the second relay.
   * - **Relay3 On/Off**
     - Switch pulled low turns off the third :ref:`relay <common-relay>`, pulled high turns on the third relay.
   * - **Relay4 On/Off**
     - Switch pulled low turns off the fourth :ref:`relay <common-relay>`, pulled high turns on the fourth relay.
   * - :ref:`Landing Gear <landing-gear>`
     - Retracts/Deploys landing gear.
   * - **Lost Copter Alarm**
     - Plays the `lost copter alarm <https://download.ardupilot.org/downloads/wiki/pixhawk_sound_files/LostCopter.wav>`__
       though the buzzer
   * - **Emergency Stop Motors**
     - Stops motors immediately
       (`video <https://www.youtube.com/watch?v=-Db4u8LJE5w>`__).
   * - **Motor Interlock**
     - Opposite of Emergency stop (above) in that switch must be ON for motors
       to spin (`video <https://youtu.be/-Db4u8LJE5w&t=51s>`__).
   * - **Brake**
     - Invokes the :ref:`Brake flight mode <brake-mode>` when switch goes high.
       Bringing switch back to low will return the vehicle to the mode
       indicated by the ch5 flight mode switch.
   * - **Throw**
     - Invokes the :ref:`Throw flight mode <throw-mode>` when switch goes high.
       Bringing switch back to low will return the vehicle to the mode
       indicated by the ch5 flight mode switch.
   * - **ADSB-Avoidance**
     - When switch is high, :ref:`ADSB avoidance <common-ads-b-receiver>` (avoidance of manned aircraft) is enabled, when switch is low, disabled.
   * - **Precision Loiter**
     - Turns on/off :ref:`Precision Loiter <precision-landing-and-loiter>`.  I.e. holding position above a target in Loiter mode.
   * - **Object Avoidance**
     - When switch is high, avoid objects using :ref:`Lightware SF40c <common-lightware-sf40c-objectavoidance>` or :ref:`TeraRanger Tower<common-teraranger-tower-objectavoidance>`.
   * - **Arm/Disarm**
     - Arms the vehicle if the switch goes high (subject to arming checks).
       Disarms the vehicle if brought low.

Check Ch7 & Ch8 PWM values reach 1800
=====================================

Your channel 7 and/or channel 8 pwm value must reach at least 1800 PWM
or the auxiliary function will not be activated. You can check that it
surpasses this threshold using the Mission Planner's radio config page.

.. image:: ../images/MPCH7checkPWMrange.jpg
    :target: ../_images/MPCH7checkPWMrange.jpg
