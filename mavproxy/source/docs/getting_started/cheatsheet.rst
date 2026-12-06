.. _mavproxy-cheetsheet:

===================
MAVProxy Cheatsheet
===================

This page is a printable quick reference to commonly used MAVProxy commands.
Use your browser's print function to print it.

- ``UPPERCASE`` words are values you supply.
- ``<a|b>`` means choose one of the options.
- ``[x]`` means optional.
- Typing a command group on its own (for example ``wp`` or ``param``) prints its usage and subcommands.
- Action commands such as ``reboot``, ``disarm``, ``land``, ``log erase`` and ``formatsdcard`` act as soon as they are typed. They do not ask for confirmation.
- ``help`` lists every command that is currently loaded.

See :ref:`mavproxy-starting` for the full list of startup options and
:ref:`mavproxy-mavinit` for running commands automatically at startup.

Starting MAVProxy
=================

.. csv-table::
   :header: "Command line", "Description"
   :widths: 50 50

   "``mavproxy.py --master=/dev/ttyACM0``", "Connect to an autopilot on a USB/serial port (``--master=COM14`` on Windows)"
   "``mavproxy.py --master=/dev/ttyUSB0,57600``", "Connect to a serial port at a given baud rate"
   "``mavproxy.py --master=udp:127.0.0.1:14550``", "Listen for a UDP connection (for example from SITL)"
   "``mavproxy.py --master=tcp:127.0.0.1:5760``", "Connect over TCP"
   "``mavproxy.py --master=udpout:10.10.1.1:14550``", "Send to a remote UDP address"
   "``--out=udp:192.168.1.10:14550``", "Forward the MAVLink stream to another GCS (can be repeated)"
   "``--console --map``", "Open the GUI console and the moving map"
   "``--aircraft=NAME``", "Keep logs and settings in a per-aircraft directory"
   "``--cmd=""module load graph; arm list""``", "Run commands at startup (separate them with ``;``)"
   "``--non-interactive`` / ``--daemon``", "Run without the interactive prompt"

Links and outputs
=================

.. csv-table::
   :header: "Command", "Description"
   :widths: 40 60

   "``link list``", "List the connections to the vehicle and their status"
   "``link add CONNECTION``", "Add a connection, e.g. ``link add udp:127.0.0.1:14551``"
   "``link remove N``", "Remove connection N"
   "``output list``", "List the forwarding outputs"
   "``output add CONNECTION``", "Forward the MAVLink stream to another address"
   "``output remove N``", "Remove output N"
   "``vehicle SYSID``", "Select which vehicle to control when several are connected"
   "``reset``", "Reopen the connection to the autopilot"

Arming and flying
=================

.. csv-table::
   :header: "Command", "Description"
   :widths: 40 60

   "``arm throttle``", "Arm the vehicle"
   "``arm throttle force``", "Arm, skipping the pre-arm checks"
   "``disarm`` / ``disarm force``", "Disarm / force disarm (even in flight)"
   "``arm prearms``", "Request the current pre-arm failure messages"
   "``arm list``", "List the arming checks. Firmware 4.7 and later marks skipped checks with ``!``; 4.6 and earlier lists only the enabled checks"
   "``arm skip X`` / ``arm unskip X``", "Skip / stop skipping arming check X (firmware 4.6 and earlier: ``arm uncheck X`` / ``arm check X``)"
   "``mode``", "List the flight modes available on this vehicle"
   "``mode MODE`` or just ``MODE``", "Change flight mode, e.g. ``mode loiter`` or ``rtl``. Use ``mode guided``, ``mode land`` and ``mode takeoff`` (and ``mode velocity`` on Blimp): ``guided``, ``land``, ``takeoff`` and ``velocity`` on their own are separate commands"
   "``takeoff ALT``", "Take off to ALT metres (arm first)"
   "``guided LAT LON ALT``", "Fly to a location in GUIDED mode"
   "``guided ALT``", "Fly to the location last clicked on the map"
   "``changealt ALT``", "Change target altitude (metres, relative to home)"
   "``setspeed SPEED``", "Change target speed (m/s)"
   "``land`` / ``land abort``", "Jump to the mission's DO_LAND_START landing sequence (fails if there is none) / Plane only: abort a landing (go around). On Copter, use ``mode land`` to land immediately"
   "``pause`` / ``resume``", "Copter only: pause / resume an AUTO or GUIDED mission"
   "``rc N PWM``", "Override RC channel N with a PWM value. 0 releases channels 1-8; use 65534 to release channels 9 and above"
   "``rc all PWM`` / ``rc clear``", "Override all channels / release all overrides on channels 1-8 (channels 9 and above need ``rc N 65534``)"
   "``reboot``", "Reboot the autopilot"

Parameters
==========

.. csv-table::
   :header: "Command", "Description"
   :widths: 40 60

   "``param fetch``", "Download all parameters from the vehicle"
   "``param show NAME``", "Show a parameter. Wildcards work, e.g. ``param show BATT*``"
   "``param set NAME VALUE``", "Set a parameter"
   "``param help NAME``", "Show a parameter's description, units and range"
   "``param download``", "Download the parameter descriptions used by ``param help``"
   "``param save FILE``", "Save all parameters to a file"
   "``param load FILE``", "Load parameters from a file and send them to the vehicle"
   "``param diff``", "Show parameters that differ from the defaults"
   "``param check``", "Check parameters against the values listed in their documentation (run ``param download`` first)"
   "``param revert PATTERN``", "Revert matching parameters to their defaults"

Missions, fences and rally points
=================================

The ``wp``, ``fence`` and ``rally`` commands share the ``list``, ``load``,
``save`` and ``clear`` subcommands. ``wp`` and ``rally`` also have ``move`` and
``changealt``. ``fence`` has ``movecircle`` and ``movepolypoint`` instead.

.. csv-table::
   :header: "Command", "Description"
   :widths: 40 60

   "``wp list``", "Download and show the mission"
   "``wp load FILE`` / ``wp save FILE``", "Upload a mission from a file / save it to a file"
   "``wp set N``", "Set the next mission item to N"
   "``wp clear``", "Clear the mission on the vehicle"
   "``wp loop``", "Loop the mission back to its start"
   "``wp editor``", "Open the graphical mission editor"
   "``wp changealt N ALT``", "Change the altitude of mission item N"
   "``fence list``", "Download and show the geofence"
   "``fence load FILE`` / ``fence save FILE``", "Upload / save the geofence"
   "``fence enable`` / ``fence disable``", "Enable / disable the geofence"
   "``fence addhomecircle RADIUS``", "Add an inclusion circle around home"
   "``fence clear``", "Clear the geofence on the vehicle"
   "``rally list``", "Download and show the rally points"
   "``rally add [ALT]``", "Add a rally point at the location last clicked on the map"
   "``rally load FILE`` / ``rally save FILE``", "Upload / save the rally points"
   "``rally clear``", "Clear the rally points on the vehicle"

Calibration
===========

.. csv-table::
   :header: "Command", "Description"
   :widths: 40 60

   "``accelcal``", "Six-position accelerometer calibration"
   "``accelcalsimple``", "Simple (level only) accelerometer calibration"
   "``gyrocal``", "Gyro calibration"
   "``ahrstrim``", "AHRS level trim"
   "``magcal start``", "Start the onboard compass calibration"
   "``magcal accept`` / ``magcal cancel``", "Accept / cancel the compass calibration"
   "``magcal yaw HEADING``", "Fast compass calibration with the vehicle at a known heading"
   "``compassmot``", "Compass/motor interference calibration"
   "``calpress``", "Calibrate the pressure sensors (barometer, airspeed)"

Logs and files
==============

.. csv-table::
   :header: "Command", "Description"
   :widths: 40 60

   "``log list``", "List the logs on the vehicle"
   "``log download N [FILE]``", "Download log N"
   "``log download latest``", "Download the most recent log (run ``log list`` first)"
   "``log status`` / ``log cancel``", "Show progress of / cancel a log download"
   "``log erase``", "Erase all logs on the vehicle"
   "``ftp list [DIR]``", "List files on the autopilot's SD card"
   "``ftp get FILE [LOCAL]``", "Download a file from the autopilot"
   "``ftp put LOCAL [REMOTE]``", "Upload a file to the autopilot"
   "``scripting restart``", "Restart Lua scripting (after uploading a new script)"
   "``formatsdcard``", "Format the autopilot's SD card. This erases it immediately, with no confirmation"

Outputs and status
==================

.. csv-table::
   :header: "Command", "Description"
   :widths: 40 60

   "``servo set N PWM``", "Set servo output N to a PWM value"
   "``relay set N <0|1>``", "Set relay N off / on"
   "``motortest N 0 PERCENT SECONDS``", "Spin motor N (in test order) at a throttle percentage for a time. Use type ``1`` instead of ``0`` to give a PWM value"
   "``status``", "Show the latest value of every MAVLink message received"
   "``status MSG``", "Show the latest value of one message, e.g. ``status GPS_RAW_INT``"
   "``watch MSG``", "Print a message every time it arrives (``watch`` on its own stops it)"
   "``bat``", "Show battery information"
   "``alt``", "Show altitude information"
   "``version``", "Show the autopilot firmware version"

MAVProxy itself
===============

.. csv-table::
   :header: "Command", "Description"
   :widths: 40 60

   "``help``", "List all loaded commands"
   "``module list``", "List loaded modules"
   "``module load NAME``", "Load a module, e.g. ``module load graph``"
   "``module unload NAME``", "Unload a module"
   "``graph FIELD [FIELD...]``", "Graph live values, e.g. ``graph VFR_HUD.alt``"
   "``set``", "Show MAVProxy settings"
   "``set NAME VALUE``", "Change a MAVProxy setting"
   "``alias add NAME COMMAND``", "Create a shortcut for a command"
   "``repeat add SECONDS COMMAND``", "Run a command repeatedly"
   "``script FILE``", "Run a file of MAVProxy commands"
   "``shell COMMAND``", "Run an operating system command"

SITL quick reference
====================

Commands commonly used when running MAVProxy with the ArduPilot simulator.
``sim_vehicle.py`` is in ``Tools/autotest`` in the ArduPilot source. See
:ref:`Using SITL <dev:using-sitl-for-ardupilot-testing>` for more detail.

Options given on the command line when starting ``sim_vehicle.py``:

.. csv-table::
   :header: "Command line", "Description"
   :widths: 40 60

   "``sim_vehicle.py -v ArduCopter --console --map``", "Build and start SITL with MAVProxy (also ``ArduPlane``, ``Rover``, ``ArduSub``)"
   "``-f FRAME``", "Choose a frame, e.g. ``-f quadplane`` or ``-f heli``"
   "``-L SITE``", "Start at a named location from ``Tools/autotest/locations.txt``, e.g. ``-L KSFO``"
   "``-l LAT,LON,ALT,HDG``", "Start at a custom location"
   "``-w``", "Wipe the parameters back to their defaults"
   "``-N``", "Start without rebuilding the firmware"
   "``-S N``", "Run the simulation N times faster than real time"
   "``--out=udp:IP:14550``", "Also send the stream to another GCS"

Commands typed at the MAVProxy prompt once SITL is running:

.. csv-table::
   :header: "MAVProxy prompt", "Description"
   :widths: 40 60

   "``mode``", "List the flight modes available"
   "``mode guided``", "Change flight mode. Typing a mode name on its own (``auto``, ``loiter``, ``rtl``...) also works, except for ``guided``, ``land``, ``takeoff`` and (Blimp) ``velocity``, which are separate commands"
   "``arm throttle``", "Arm the vehicle"
   "``arm throttle force``", "Arm, skipping the pre-arm checks"
   "``disarm`` / ``disarm force``", "Disarm / force disarm (even in flight)"
   "``takeoff 10``", "Take off to 10 m in GUIDED mode (arm first)"
   "``rc N PWM``", "Override RC input N with a PWM value, e.g. ``rc 3 1500`` centres the throttle so Copter holds altitude in LOITER or ALT_HOLD. In SITL ``rc N 0`` does not release the override (SITL keeps the last value), so set the channel back explicitly, e.g. ``rc 3 1000``"
   "``param set SIM_SPEEDUP N``", "Change the simulation speed while running"
   "``param set SIM_WIND_SPD N``", "Wind speed in m/s (``SIM_WIND_DIR`` sets the direction it blows from)"
   "``param set SIM_RC_FAIL 1``", "Simulate loss of RC (``0`` restores it)"
   "``param set SIM_GPS1_ENABLE 0``", "Simulate loss of GPS (``1`` restores it)"
   "``param set SIM_BATT_VOLTAGE V``", "Set the simulated battery voltage, e.g. to trigger a battery failsafe"
   "``param set SIM_MAG1_FAIL 1``", "Simulate failure of compass 1"
