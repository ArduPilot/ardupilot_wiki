.. _common-future-wiki-changes:

==========================================
Future Wiki Changes (in Master branch now)
==========================================
Will be in future 4.8 release and is currently in master ("latest")

[copywiki destination="plane,copter,rover,blimp,sub"]

New Board Support
=================
- JPilot-C, see https://github.com/ArduPilot/ardupilot_wiki/pull/7567
- SparkNavi Blue , see https://github.com/ArduPilot/ardupilot_wiki/pull/7643
- PrinciploT H7 Pi , see https://github.com/ArduPilot/ardupilot_wiki/pull/7694
- GPILOT P1, see https://github.com/ArduPilot/ardupilot_wiki/pull/7877
- SIYI UniFC 6 PICO, see https://github.com/ArduPilot/ardupilot_wiki/pull/7877
- SimpliFly H7, see https://github.com/ArduPilot/ardupilot_wiki/pull/7915
- AET-H743-Air, see https://github.com/ArduPilot/ardupilot_wiki/pull/7918
- CUAV-X25-MEGA, see https://github.com/ArduPilot/ardupilot_wiki/pull/7944
- Agam MegH7, see https://github.com/ArduPilot/ardupilot_wiki/pull/7974
- FlyFishRC F405, see https://github.com/ArduPilot/ardupilot_wiki/pull/7985
- Lectron Pi5 Pro, see https://github.com/ArduPilot/ardupilot_wiki/pull/7976
- HGLRC H743 EVO, see https://github.com/ArduPilot/ardupilot_wiki/pull/8016
- NWBlue Pro H757, see https://github.com/ArduPilot/ardupilot_wiki/pull/8017
- Tustin MACH, see https://github.com/ArduPilot/ardupilot_wiki/pull/8029
- SVehicle E2-mini, see https://github.com/ArduPilot/ardupilot_wiki/pull/8091
- ZenFC743, see https://github.com/ArduPilot/ardupilot_wiki/pull/8106
- CyberX-Cube, see https://github.com/ArduPilot/ardupilot_wiki/pull/8206
- DroneerX6, see https://github.com/ArduPilot/ardupilot_wiki/pull/8207
- HGLRC H743 PRO, see https://github.com/ArduPilot/ardupilot_wiki/pull/8224
- AcctonGodwit GFH7, see https://github.com/ArduPilot/ardupilot_wiki/pull/8225
- AcctonGodwit GFF4, see https://github.com/ArduPilot/ardupilot_wiki/pull/8226
- BlueBerry H743, see https://github.com/ArduPilot/ardupilot_wiki/pull/8273
- CSKY AVEGA6X, see https://github.com/ArduPilot/ardupilot_wiki/pull/8274
- Simplifly Neo, see https://github.com/ArduPilot/ardupilot_wiki/pull/8199
- DCD FC, see https://github.com/ArduPilot/ardupilot_wiki/pull/8344
- Nyxtronics NYX405V1, see https://github.com/ArduPilot/ardupilot_wiki/pull/8365
- AET U7, see https://github.com/ArduPilot/ardupilot_wiki/pull/8366
- GEPRC Taker H743 MINI, see https://github.com/ArduPilot/ardupilot_wiki/pull/8393
- AeroStem AeroH7, see https://github.com/ArduPilot/ardupilot_wiki/pull/8300
- Lectron H7-Core, see https://github.com/ArduPilot/ardupilot_wiki/pull/8397
- Lectron H7-FPV, see https://github.com/ArduPilot/ardupilot_wiki/pull/8416
- Lectron H7-FPV-Pro, see https://github.com/ArduPilot/ardupilot_wiki/pull/8417
- Lectron H7-Matrix, see https://github.com/ArduPilot/ardupilot_wiki/pull/8418
- Lectron Pi5, see https://github.com/ArduPilot/ardupilot_wiki/pull/8419
- AET H743-Basic V2, see https://github.com/ArduPilot/ardupilot_wiki/pull/8421
- Lumenier LUX H743-NDAA, see https://github.com/ArduPilot/ardupilot_wiki/pull/8422
- ZeroOneX9, see https://github.com/ArduPilot/ardupilot_wiki/pull/8448
- BBL-Ei-1, see https://github.com/ArduPilot/ardupilot_wiki/pull/8449
- ZP-MH743, see https://github.com/ArduPilot/ardupilot_wiki/pull/8450
- YARIV6S, see https://github.com/ArduPilot/ardupilot_wiki/pull/8503

New Peripheral Support
======================
- Trimble PX-1 GSOF AHRS, see https://github.com/ArduPilot/ardupilot_wiki/pull/7566
- Kebni SensAItion IMU and INS sensors, see https://github.com/ArduPilot/ardupilot_wiki/pull/7337
- YARI DroneCAN GNSSs, see https://github.com/ArduPilot/ardupilot_wiki/pull/7785
- RPLidarS2, see https://github.com/ArduPilot/ardupilot_wiki/pull/7787
- LightwareGRF-250 I2C, see https://github.com/ArduPilot/ardupilot_wiki/pull/7795
- Aeron Systems PLX3 INS, see https://github.com/ArduPilot/ardupilot_wiki/pull/7750
- HC Robotics HCR-523 DroneCAN GPS/Compass, see https://github.com/ArduPilot/ardupilot_wiki/pull/7947
- u-blox ZED-X20D single module dual-antenna GPS for yaw, see https://github.com/ArduPilot/ardupilot_wiki/pull/8284

New Features
============

- Option to clear GCS RC overrides on RC stick input, see https://github.com/ArduPilot/ardupilot_wiki/pull/7880
- Accel and gyro consistency pre-arm checks now run concurrently, see https://github.com/ArduPilot/ardupilot_wiki/pull/7921
- EK3_OPTIONS bits for optical flow (terrain alt above rangefinder range, AGL Kalman filter for flow scaling), see https://github.com/ArduPilot/ardupilot_wiki/pull/7962
- MAV_CMD_DO_SET_MISSION_CURRENT can now reset DO_JUMP repeat counters without changing the current mission item, see https://github.com/ArduPilot/ardupilot_wiki/pull/7982
- Read-only MAVn_DEVID parameter identifying which port each MAVLink channel's parameter group belongs to, see https://github.com/ArduPilot/ardupilot_wiki/pull/8051
- I2C TFmini Plus lidar can now be powered down above the RNGFNDx_PWRRNG height above terrain, see https://github.com/ArduPilot/ardupilot_wiki/pull/8055
- ARSPD_TYPE = 20 allows a LUA script to provide the airspeed or differential pressure, see https://github.com/ArduPilot/ardupilot_wiki/pull/8057
- Multiple MAVLink rangefinders facing the same direction can be told apart by setting RNGFNDx_ADDR to the DISTANCE_SENSOR id each should accept, see https://github.com/ArduPilot/ardupilot_wiki/pull/8072
- PPP gateway ethernet adapters (BotBlox DroneNet, CubeNode ETH) have a new tabbed web interface whose parameter editor allows the adapter to be configured from a browser, without a CAN connection to it, see https://github.com/ArduPilot/ardupilot_wiki/pull/8081
- Crash dumps are now saved as a full memory dump to APM/CrashDump.DAT on the microSD card on most autopilots with one, instead of a partial dump in internal flash; delete the file to clear the CrashDump pre-arm failure, see https://github.com/ArduPilot/ardupilot_wiki/pull/8097
- MAVLink cameras keep their own identity when relayed to ground stations, new CAMx_COMPID, MNTx_ATT_RATE and MNTx_TARG_RATE parameters, MAVx_OPTIONS "Unicast" option for camera/gimbal links, and camera/gimbal IDs 7-255 select MAVLink devices by component ID, see https://github.com/ArduPilot/ardupilot_wiki/pull/8099
- SITL can be built as WebAssembly (``--board wasm``) to run a simulated vehicle in a web browser or Node.js, with serial ports bridged to JavaScript, see https://github.com/ArduPilot/ardupilot_wiki/pull/8103
- Terrain cache blocks are now allocated individually, so a large TERRAIN_CACHE_SZ no longer needs one contiguous region of free RAM, see https://github.com/ArduPilot/ardupilot_wiki/pull/8128
- INS_HNTCH_ESCMSK and INS_HNTC2_ESCMSK select which ESCs drive an ESC telemetry harmonic notch, e.g. to give QuadPlane VTOL and forward motors separate notches, see https://github.com/ArduPilot/ardupilot_wiki/pull/8130
- Home-centered circular inclusion fence (MAV_CMD_NAV_FENCE_HOME_CIRCLE_INCLUSION) that moves with home, see https://github.com/ArduPilot/ardupilot_wiki/pull/8131
- Servo camera zoom and focus speed for continuous (rate) commands is now set by CAMx_ZOM_RAT_MAX and CAMx_FOC_RAT_MAX, see https://github.com/ArduPilot/ardupilot_wiki/pull/8133
- MAVLink 2.1 32-bit system IDs: MAV_SYSID, MAV_GCS_SYSID(_HI), FOLL_SYSID and MNTx_SYSID_DFLT accept values up to 4294967295, and SD-card Lua MAVLink modules must be updated, see https://github.com/ArduPilot/ardupilot_wiki/pull/8149
- CRSF/ELRS on an F4/F7 UART without RX DMA now gives a repeating GCS warning while disarmed, see https://github.com/ArduPilot/ardupilot_wiki/pull/8151
- Duplicate RCx_OPTION and mode channel/RCx_OPTION conflicts are now reported as pre-arm failures while disarmed, even with no RC input, and are only skipped by the ARMING_SKIPCHK RC bit, see https://github.com/ArduPilot/ardupilot_wiki/pull/8154
- Autopilots with a power control pin defined in their hwdef.dat can be powered off by MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN (param1 = 2), see https://github.com/ArduPilot/ardupilot_wiki/pull/8260
- EK3_MAG_CAL = 7 learns the compass field on the ground and after the first in-flight yaw reset, but not during the initial climb, for compasses close to the motors, see https://github.com/ArduPilot/ardupilot_wiki/pull/8210
- STM32H7 firmware built with --enable-USB-debug can be debugged with GDB over USB without a debug probe, see https://github.com/ArduPilot/ardupilot_wiki/pull/8156
- SERIAL_PASS1 and SERIAL_PASS2 can now pass through to networking, DroneCAN serial and scripting serial ports, see https://github.com/ArduPilot/ardupilot_wiki/pull/8258
- Serial passthrough to an RC input port (e.g. to flash an ELRS receiver) no longer has its port settings changed by RC input while active, see https://github.com/ArduPilot/ardupilot_wiki/pull/8276
- VTX control over MSP for HDZero and ELRS backpack, new VTX_TYPES to choose which protocol controls the VTX, and MSP_OPTIONS ForceVTXHighPower bit, see https://github.com/ArduPilot/ardupilot_wiki/pull/8292
- Lua scripts can write their own text and symbols to the OSD using the new osd scripting binding, see https://github.com/ArduPilot/ardupilot_wiki/pull/8294
- MAV_CMD_NAV_ARC_WAYPOINT mission command for Copter and Rover, see https://github.com/ArduPilot/ardupilot_wiki/pull/8299
- FLOW_ALT_MIN stops EKF3 from using optical flow data below the sensor's minimum focus altitude, see https://github.com/ArduPilot/ardupilot_wiki/pull/8313
- Boards with an active-low safety switch input can set ``define HAL_SAFETY_IN_ACTIVE_LOW 1`` in their hwdef.dat, see https://github.com/ArduPilot/ardupilot_wiki/pull/8312
- SITL DDS topics are timestamped from the ROS 2 simulation ``/clock`` topic when SITL is started with ``--use_sim_time true`` (the default in the ardupilot_sitl ROS 2 launch files), see https://github.com/ArduPilot/ardupilot_wiki/pull/8319
- u-blox modules configured with key-value messages (e.g. X20P) now report GLONASS, warn when a GPSn_GNSS_MODE constellation selection is rejected instead of retrying forever, and apply GPSn_GNSS_MODE changes without a reboot, see https://github.com/ArduPilot/ardupilot_wiki/pull/8347
- A return via DO_RETURN_PATH_START now flies to the closest point on the return path and follows the leg from there, instead of flying to the waypoint at the end of the closest leg, see https://github.com/ArduPilot/ardupilot_wiki/pull/8375
- ARKV6X-bdshot firmware now has Bi-Directional DShot on outputs 1-6 instead of 1-4, see https://github.com/ArduPilot/ardupilot_wiki/pull/8408
- Read-only TEMPn_DEV_ID parameter identifies each temperature sensor by bus type, bus, address and sensor type, and is zero if the sensor was not detected (analog sensors use the pin number as the address, so are nonzero whenever a valid TEMPn_PIN is set), see https://github.com/ArduPilot/ardupilot_wiki/pull/8426
- An FFT_MINHZ that is not below FFT_MAXHZ, or is too high for the FFT sample rate, is now reported as a pre-arm failure instead of risking a crash on every boot, see https://github.com/ArduPilot/ardupilot_wiki/pull/8452
- Morakot firmware has new OSD and battery monitor defaults to recheck and new compass orientations that need every compass in use recalibrated after upgrading, DroneCAN enabled by default, a serial LED output, GPIO numbers for all outputs, and BMP581 barometer support, see https://github.com/ArduPilot/ardupilot_wiki/pull/8453
- Selecting an EKF source set is now refused when EK3_SRC_OPTIONS bit 3 (a source set per core) is set, instead of being accepted with no effect, see https://github.com/ArduPilot/ardupilot_wiki/pull/8454
- INS_ENABLE_MASK bits now match fixed IMU slots on CubeOrangePlus and fixed IMU parts on AcctonGodwit GA1, so work out any saved value other than 127 again from the new bits instead of re-entering the old number; CubeOrangePlus also supports the LSM6DSK320X in each IMU slot, see https://github.com/ArduPilot/ardupilot_wiki/pull/8456
- SmartAudio, Tramp and CRSF VTX changes are now resent until the VTX reports them, except that a frequency or power rejected by a SmartAudio or Tramp VTX gives a warning and is not retried until another value is selected or the VTX is unlocked or restarted. Channel or power changes made with the VTX's own button are changed back to match the ``VTX_`` parameters, but SmartAudio may not do this until the next change ArduPilot sends, see https://github.com/ArduPilot/ardupilot_wiki/pull/8460

[site wiki="plane"]
- Rangefinder engagement distance, see https://github.com/ArduPilot/ardupilot_wiki/pull/7559
- QRTL approach now descends gradually to RTL_ALTITUDE instead of stepping down to it, see https://github.com/ArduPilot/ardupilot_wiki/pull/8031
- Weathervaning is now active while navigating between VTOL waypoints in AUTO, see https://github.com/ArduPilot/ardupilot_wiki/pull/8058
- Q_RTL_PAUSE_TIME pauses above the landing point before the final VTOL descent, defaulting to 5s on tailsitters, see https://github.com/ArduPilot/ardupilot_wiki/pull/8059
- With Q_RTL_MODE = 1, the VTOL stopping distance only triggers the switch from RTL to QRTL while the aircraft is moving toward the return point, see https://github.com/ArduPilot/ardupilot_wiki/pull/8413
- Automatic flap speed schedule reworked: target airspeed is used without needing an airspeed sensor, with AIRSPEED_CRUISE as the fallback, see https://github.com/ArduPilot/ardupilot_wiki/pull/8060
- ALT_OFFSET now always resets to zero at boot, and new FLIGHT_OPTIONS bit 17 also resets it on flight mode and AUTO navigation command changes, see https://github.com/ArduPilot/ardupilot_wiki/pull/8094
- AUTOLAND now limits bank angle to LEVEL_ROLL_LIMIT during the flare, as AUTO mode landings do, see https://github.com/ArduPilot/ardupilot_wiki/pull/8262
- The Glide failsafe action and emergency landing switch (RCx_OPTION 157) now switch to a dedicated GLIDE mode (27) instead of FBWA at zero throttle, see https://github.com/ArduPilot/ardupilot_wiki/pull/8318
- planedaa.lua script applet adds Detect-Alert-Avoid steering around geofences and ADS-B/MAVLink traffic, see https://github.com/ArduPilot/ardupilot_wiki/pull/8346
- LOITER to QLAND now descends to Q_RTL_ALT before switching to QLAND when FLIGHT_OPTIONS bit 12 (loiter altitude control) is set, instead of switching at the entry altitude, see https://github.com/ArduPilot/ardupilot_wiki/pull/8459
- The FBWA taildragger takeoff switch (RCx_OPTION 95) must now be raised while in FBWA, and a warning is sent if the tail hold cannot be enabled, see https://github.com/ArduPilot/ardupilot_wiki/pull/8507
[/site]
[site wiki="copter"]
- Ability to abort flip using aux switch low, see https://github.com/ArduPilot/ardupilot_wiki/pull/7759
- Pilot yaw input now also gates during landing (LAND_REPOSITION), see https://github.com/ArduPilot/ardupilot_wiki/pull/7879
- MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET mission command (point gimbal at next waypoint with an offset), see https://github.com/ArduPilot/ardupilot_wiki/pull/7920
- Simple/Super Simple mode fix: rotation now correctly applied in more flight modes, including Drift mode and during Precision Landing reposition, see https://github.com/ArduPilot/ardupilot_wiki/pull/7967
- Arc and spline waypoints are flown as planned whenever the mission reaches them from the previous navigation command (including after a takeoff, delay or NAV_DELAY), and flown straight when the mission is started, resumed or set to them, see https://github.com/ArduPilot/ardupilot_wiki/pull/8412
- Tradheli: DDFP tail rotor moved to the RSC controller with independent H_TAIL_RAMP_TIME, see https://github.com/ArduPilot/ardupilot_wiki/pull/7979
- Throttle used for barometer thrust compensation is now low-pass filtered, cutoff set by BARO_THST_FILT, see https://github.com/ArduPilot/ardupilot_wiki/pull/8295
- With fast rate enabled, the rate target is now smoothly interpolated between main loop updates, allowing higher ATC_RAT_xxx_FLTT, see https://github.com/ArduPilot/ardupilot_wiki/pull/8296
- Flip mode rotation rate is now set by FLIP_RATE, with the flip timeout derived from it, see https://github.com/ArduPilot/ardupilot_wiki/pull/8049
- SkyViper V2450 and Journey control the Sonix video board as a MAVLink camera (CAM1_TYPE = 6) and record video while armed by default, see https://github.com/ArduPilot/ardupilot_wiki/pull/8411
- Follow: changing FOLL_SYSID now discards the previous lead vehicle's state, and FOLL_SYSID = 0 no longer adopts the first vehicle seen, see https://github.com/ArduPilot/ardupilot_wiki/pull/8061
- Battery failsafe no longer disarms a landed vehicle when the failsafe action is 0 (Warn Only), so a vehicle that was force-armed with a low battery stays armed, see https://github.com/ArduPilot/ardupilot_wiki/pull/8118
- Tradheli: SWSH log blade pitch angles are now calculated from the actual swashplate servo outputs, and SWSH logging requires the new H_CYC_ANG_MAX to be set (default 0 disables it), see https://github.com/ArduPilot/ardupilot_wiki/pull/8155
- Loiter coordinated turns are now limited to the Loiter lean angle, fixing a speed surge after releasing full pitch and full yaw, see https://github.com/ArduPilot/ardupilot_wiki/pull/8348
- Dijkstra's path planning now plans fence entry and exit points when the vehicle or its destination is outside the fence, see https://github.com/ArduPilot/ardupilot_wiki/pull/8349
- FENCE_ACTION = 9 switches to Auto RTL (DO_RETURN_PATH_START or DO_LAND_START), falling back to RTL and then LAND, see https://github.com/ArduPilot/ardupilot_wiki/pull/8377
- FENCE_OPTIONS bit 0 (disable mode change until the fence breach is cleared) is no longer used by Copter, so failsafe and pilot mode changes are no longer blocked during fence recovery, see https://github.com/ArduPilot/ardupilot_wiki/pull/8380
- EK3_MAG_CAL = 8 lets EKF3 do its final in-flight yaw reset after a descent as well as a climb, for vehicles dropped in Throw mode, see https://github.com/ArduPilot/ardupilot_wiki/pull/8455
[/site]
[site wiki="rover"]
- Follow: changing FOLL_SYSID now discards the previous lead vehicle's state, and FOLL_SYSID = 0 no longer adopts the first vehicle seen, see https://github.com/ArduPilot/ardupilot_wiki/pull/8061
- GUID_TIMEOUT sets how long Guided mode waits for a new velocity, heading, turn rate or steering/throttle command before stopping (previously fixed at 3s), see https://github.com/ArduPilot/ardupilot_wiki/pull/8126
- Dijkstra's path planning now plans fence entry and exit points when the vehicle or its destination is outside the fence, see https://github.com/ArduPilot/ardupilot_wiki/pull/8349
[/site]
[site wiki="sub"]
- Remote (MAVLink) leak detection, see https://github.com/ArduPilot/ardupilot_wiki/pull/7593
- GUIDED mode accepts an acceleration target alongside position and velocity, see https://github.com/ArduPilot/ardupilot_wiki/pull/8053
- SURFACE_MAX_THR now limits upwards thrust near the surface on all frame types, not only Vectored 6DOF, see https://github.com/ArduPilot/ardupilot_wiki/pull/8373
- Maximum lean angle no longer depends on vertical (depth) input, so full roll and pitch authority is available while ascending or descending, and ATC_ANG_LIM_TC has no effect, see https://github.com/ArduPilot/ardupilot_wiki/pull/8410
[/site]
[site wiki="blimp"]
- Four motor (propeller) blimp frame, AUTO (waypoint) and HOLD modes, LAND now descends while holding position, and Loiter/Velocity parameters moved and renamed under ``LOIT_``, see https://github.com/ArduPilot/ardupilot_wiki/pull/8135
[/site]
