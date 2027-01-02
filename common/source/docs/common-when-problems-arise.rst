.. _common-when-problems-arise:

===================
When Problems Arise
===================

ArduPilot, is extremely capable and flexible. But with high performance and flexibility comes a lot of configurations, parameters, and complexity.

This WIKI documentation attempts to reduce the effort of configuring and operating your ArduPilot based vehicle by providing as much accurate information on configuration, parameters, and operating modes as possible, and is continuously being updated as new releases occur or areas needing further explanation arise. Your assistance in that effort is welcomed and solicited. See :ref:`common_wiki_editing_guide`

.. note:: Enabling and using the logging capability of ArduPilot is usually a key requirement when seeking assistance from other in diagnosing issues that you cannot resolve yourself by following the suggestions below.

.. toctree::
   :maxdepth: 1

   Logs <common-logs>


What to do if you have an issue
===============================

1. Make sure you have followed the vehicle's "First Time Setup" and "First Flight/Drive" Sections and carefully read the provided documentation. If dealing with advanced configuration or hardware options, thoroughly read the appropriate documentation.

2. If this does not help you resolve the issue, then seek help on the `Discuss Forum <https://discuss.ardupilot.org/>`__ section appropriate to your vehicle or ground station. Do not enter issues on the GitHub software repositories unless it has been confirmed as an actual issue in the code or documentation. Support will be given in the appropriate Discuss Forum.

3. Having a :Ref:`dataflash log <common-diagnosing-problems-using-logs>` will help you, or someone helping you, to diagnose the issue.

.. note:: WatchDog resets ("WDG:") should be reported as a `new issue <https://github.com/ArduPilot/ardupilot/issues/new/choose>`__ on the ArduPilot GitHub repository. Unless the warning below rules them out, include the crash dump file and a log if one is available. Also include the firmware version and the autopilot board (see :ref:`Reporting a Watchdog / Crash Dump <crash_dump>`). Internal Errors ("Internal Errors 0x...") should be reported as a `new issue <https://github.com/ArduPilot/ardupilot/issues/new/choose>`__ on the ArduPilot GitHub repository. Include the full error message, the firmware version, the autopilot board, and, unless the warning below rules it out, a log if one is available.

.. warning:: If :ref:`MAVLink signing <common-MAVLink2-signing>` is, or ever was, set up on the autopilot, or on another one that used the same SD card, crash dumps and logs can contain the signing key. Do not attach them to a public issue or forum post, or post a public link to them. The only exception is a dataflash log from ArduPilot 4.8 or later that passes every check in :ref:`Logging the Signing Key <common-MAVLink2-signing-key-logs>`. Otherwise, say in the issue or post that signing was set up.


Vehicle Will Not Arm
====================

See :ref:`common-prearm-safety-checks`. Do not disable arming checks except for bench setup testing. Doing so puts your vehicle at risk for a crash. Always track down the reason why a pre-arm check failure is occurring and correct it before operating the vehicle!

Interference issues on Electric Vehicles
========================================

Routing high current carrying wiring for motors in close proximity to ESCs or Servo Control wiring can result in interference with those peripherals controls due to electromagnetic coupling. Below is a video of aileron servos having their operation disrupted due to induced noise from adjacent motor high current wiring:

.. youtube:: kY8VCUVSCf4

.. image:: ../../../images/EMI.png

This can be resolved by separating the power conducting and the signaling wiring by several inches or by using a more noise tolerant servo such as DroneCAN servos.

See also :ref:`common-esc-issues` for similar issues with ESCs.


[site wiki="copter"]


Copter Common Problems
======================

-  new copter flips immediately upon take-off.  This is usually caused
   by the motor order being incorrect or spinning in the wrong direction
   or using an incorrect propeller (clockwise vs counter-clockwise). 
   Check the rc connections for your autopilot.
-  copter wobbles on roll or pitch axis.  This usually means the Rate P
   values are incorrect.  See :ref:`common-tuning` section for some hints as to
   how to adjust these gains.
-  copter wobbles when descending quickly.  This is caused by the copter
   falling through its own prop wash and is nearly impossible to  tune
   out although raising the Rate Roll/Pitch P values may help.
-  copter yaws right or left 15degrees on take-off.  Some motors may not
   be straight or the :ref:`ESCs have not been calibrated <esc-calibration>`.
-  copter always tends to fly in one direction even in a windless
   environment.  Try :ref:`SaveTrim or AutoTrim <autotrim>` to level the
   copter.
-  copter climbs rapidly even if the pilot pulls the throttle down. This is likely caused by high vibrations. See https://ardupilot.org/copter/docs/common-vibration-damping.html for methods to improve vibration isolation.
-  occasional twitches in roll or pitch.  Normally caused by some kind
   of interference on the receiver (for example FPV equipment placed too
   close to the receiver) or by ESC problems that may be resolved by
   :ref:`calibrating them <esc-calibration>`.
-  sudden flips during flight.  This is nearly always caused by
   :ref:`mechanical failures <common-diagnosing-problems-using-logs_mechanical_failures>`
   of the motor or ESCs.

[/site]

Free RAM issues
===============

During initialization, it is possible for some features/subsystems to fail to get enough RAM allocated. Sometimes this will be announced such as in the case of insufficient memory to start a LUA script: "Scripting requires a larger minimum stack size", or for terrain: "Terrain: Allocation failed", etc. Also, insufficient free memory can result in compass calibration failing or MAVftp not initializing. See  :ref:`RAM Limitations <ram_limitations>` for more information.

H7 AutoPilot Will Not Initialize
================================

AutoPilots utilizing the H7 series of processors can, on rare occasions, get into a state where they will no longer complete initialization. Symptoms are: never exiting the bootloader (rapidly flashing led right after power application never stops) or the autopilot freezes during initialization, and connection to it is impossible. 

It is believed that this may be a memory corruption problem which can be caused by interrupting a flash memory write (as when changing parameters). Unfortunately, due to the processor's architecture, there is no way in the firmware to correct this automatically. If the autopilot  seems "bricked", try this to completely reset the autopilot to a fully un-programmed state. This should allow the firmware to be installed and the corruption issue resolved.

- First, program the entire 2MB flash space with zeros by loading `this file <https://firmware.ardupilot.org/Tools/STM32-tools/2MByte_allzero.bin>`_ which contains all zero data. Use the instructions :ref:`here <common-loading-firmware-onto-chibios-only-boards>` but use the above file.

- Next, download the ArduPilot bootloader for your AutoPilot from `here <https://firmware.ardupilot.org/Tools/Bootloaders/>`__. Then repeat the above step using that bootloader file. This will place the bootloader on the autopilot. Cycle the power on the autopilot. At this point it will power up and remain in the bootloader until operational firmware is installed.

- Finally, use Mission Planner's SETUP/Install Firmware tab or the `Uploader <https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/scripts/uploader.py>`__ python script, to load the desired ArduPilot firmware revision. 

This should resolve issues caused by memory corruption and normal operation will resume.
