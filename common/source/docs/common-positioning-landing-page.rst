.. _common-positioning-landing-page:

==========================
GPS/Compass (landing page)
==========================

Copter/Plane/Rover support integration with GPS, Compass and other
non-GPS positioning technologies. Sub supports only Compass, so some device below can only utilize the Compass portion of the hardware:

.. figure:: ../../../images/gps-landing-page.jpg
   :target: ../_images/gps-landing-page.jpg


GPS/Compass
===========
.. toctree::
    :maxdepth: 1
    
    AeroAtoms Orbit EVO (UART / DroneCAN) <common-gps-aeroatoms-orbit-evo>
    AeroAtoms Orbit Nano X9 / X10 <common-gps-aeroatoms-orbit-nano-x>
    AeroAtoms Orbit SAM <common-gps-aeroatoms-orbit-sam>
    ARK GPS <common-ark-gps>
    ARK DAN GPS <common-ark-dan-gps>
    ARK SAM GPS <common-ark-sam-gps>
    ARK SAM GPS MINI <common-ark-sam-gps-mini>
    ARK TESEO GPS <common-ark-teseo-gps>
    Avionics Anonymous GNSS + Compass<common-avanon-gnss-mag>
    Avionics Anonymous Compass<common-avanon-mag>
    Beitain BN-220 GPS / BN-880 GPS + Compass Module <common-beitian-gps>
    CUAV Neo v2 Pro DroneCAN GPS <common-cuav-neo-v2-pro>
    CUAV Neo 3 Pro DroneCAN GPS <common-cuav-neo-3-pro>
    CUAV Neo 3（M9N) GPS <common-cuav-neo-3>
    CUAV Neo 3X(Water proof) GPS <common-cuav-neo-3x>
    CubePilot Here 2 DroneCAN GPS/Gyro/IMU/Baro <https://docs.cubepilot.org/user-guides/here-2/updating-here-2-firmware>
    Holybro DroneCAN M8/M9 GPS <https://shop.holybro.com/dronecan-m8n-m9n-gps_p1335.html>    
    Holybro Micro M9N GPS Module <https://holybro.com/collections/gps/products/micro-m9n-gps> 
    Holybro Micro M10 GPS Module <https://holybro.com/products/micro-m10-gps/> 
    Holybro Nano Ublox M8 5883 GPS Module <https://shop.holybro.com/nano-ublox-m8-5883-gps-module_p1236.html> 
    Holybro M8N (Pixhawk 4) GPS Module <https://holybro.com/collections/gps-rtk-systems/products/m8n-gps>
    Holybro M9N GPS Module (UART) <https://holybro.com/collections/gps-rtk-systems/products/m9n-gps>
    Holybro M9N GPS Module (DroneCAN) <https://holybro.com/collections/gps/products/dronecan-m9n-gps>
    Holybro M10 GPS Module <https://holybro.com/collections/gps/products/m10-gps>
    Holybro DroneCAN RM3100 Professional Grade Compass <https://holybro.com/products/dronecan-rm3100-compass>
    MakeFlyEasy POS3 DroneCAN GPS/Compass <common-mfe-pos3>
    Matek DroneCAN GNSS M10-L4-3100 <http://www.mateksys.com/?portfolio=m10-l4-3100>
    Matek DroneCAN GNSS M9N-G4-3100 <https://www.mateksys.com/?portfolio=m9n-g4-3100>
    Matek DroneCAN AP_Periph GNSS M10-L4-3100 <http://www.mateksys.com/?portfolio=m10-l4-3100>
    Matek SAM-M8Q <http://www.mateksys.com/?portfolio=sam-m8q>
    Matek M8Q-CAN/DroneCAN GPS+Compass+Baro+Airspeed I2C port <common-matek-m8q>
    mRo GPS, GPS+Compass,RTK, and DroneCAN modules <https://store.mrobotics.io/category-s/109.htm>
    mRo Locaton One DroneCAN GPS/Compass <common-mrobotics-location-one-gps>
    Navisys GM-M04B L1/L5 GNSS + Compass <common-gps-navisys-gm-m04b>
    Qiotek DroneCAN GNSS M10 QMC5883  <https://www.qio-tek.com/index.php/product/qiotek-m10s-gnss-module/>
    Qiotek GNSS M10 QMC5883 <https://www.qio-tek.com/index.php/product/qiotek-m10s-gnss-module/>
    Qiotek DroneCAN RM3100 Compass <https://www.qio-tek.com/index.php/product/qiotek-rm3100-dronecan-module/>
    Teravolt AeroNav-1 GPS <common-AeroNav-1>
    Zubax GNSS 2: GNSS + Compass + Barometer <common-zubax-gnss-positioning-module-gps-compass-and-barometer>

RTK GPS
=======

These GPS can incorporate real time kinematic data, either internally generated or externally provided, to improve the precision of the position estimate from the normal GPS meter range down to the centimeter range (see :ref:`common-rtk-correction`). This increased precision also allows for "Moving Baseline" yaw estimates using two devices on a vehicle with certain RTK GPSes (F9P based) or dedicated Moving Baseline GPSes. See :ref:`common-gps-for-yaw`.

.. toctree::
    :maxdepth: 1

    AeroAtoms Orbit Base <common-gps-aeroatoms-orbit-base>
    AeroAtoms Orbit Nano RTK (UART / DroneCAN) <common-gps-aeroatoms-orbit-nano>
    ArduSimple RTK GPS simpleRTK2B Budget (u-blox ZED-F9P) <common-ardusimple-rtk-gps-simplertk2b-budget>
    ArduSimple RTK GPS simpleRTK3B Pro (Septentrio Mosaic-X5) <common-ardusimple-rtk-gps-simplertk3b-pro>
    ArduSimple RTK GPS simpleRTK3B Compass (Unicore UM982, Dual antenna heading) <common-ardusimple-rtk-gps-simplertk3b-compass>
    ArduSimple RTK GPS simpleRTK 4 Optimum (u-blox ZED-X20P) <common-ardusimple-rtk-gps-simplertk-4-optimum>
    ARK MOSAIC-X5 RTK GPS <common-ark-mosaic-rtk-gps>
    ARK RTK Base <common-ark-rtk-base>
    ARK RTK F9P <common-ark-rtk-f9p-gps>
    ARK RTK GPS L1 L5 <common-ark-rtk-l1l5-gps>
    ARK X20 RTK GPS <common-ark-x20-rtk-gps>
    Blicube RTK GPS (Single Unit Moving Baseline NMEA) <https://wiki.blicube.com/grtk/>
    CUAV C-RTK 9P RTK Receiver <common-cuav-c-rtk-9p-gps>
    CUAV C-RTK 9Ps RTK Receiver <https://store.cuav.net/shop/c-rtk-9ps/>
    CUAV C-RTK2 PPK and RTK receiver<common-cuav-c-rtk2>
    CUAV C-RTK2 HP  Heading and RTK receiver<common-cuav-c-rtk2-hp>
    DATAGNSS H10P RTK/Compass Receiver<common-datagnss-nano-h10p>
    DATAGNSS GEM1305 RTK Receiver<common-datagnss-gem1305-rtk>
    DATAGNSS NANO RTK Receiver<common-datagnss-nano-rcv-rtk>
    Emlid Reach RTK Receiver <common-reach-rtk-receiver>
    Eview HB6 RTK GNSS Receiver (Septentrio mosaic-X5) <https://gnss-solutions.com/product/hb6-gnss-receiver/>
    CubePilot HERE 3/3+ DroneCAN RTK GPS/IMU/Compass <https://docs.cubepilot.org/user-guides/here-3/here-3-manual>
    CubePilot HERE 4 DroneCAN RTK GPS/IMU/Compass (see note below) <https://docs.cubepilot.org/user-guides/here-4/here-4-manual>
    CubePilot Here+ RTK Base/Rover Receiver <common-here-plus-gps>
    CubePilot HEREPRO DroneCAN F9P RTK GPS/Compass <https://docs.cubepilot.org/user-guides/herepro/herepro-manual>
    Freefly RTK GPS Ground Station <https://store.freeflysystems.com/products/rtk-gps-ground-station>
    Foxteck AEROFOX F9P-RTK <https://www.foxtechfpv.com/aerofox-f9p-rtk-unit.html>
    GNSS.Store UM980 ultraLight RTK GNSS Smart Antenna <https://gnss.store/products/elt0237>
    GNSS.Store ZED-X20P ultraLight RTK GNSS Smart Antenna <https://gnss.store/products/elt0437>
    GNSS.Store mosaic-X5 ultraLight RTK GNSS Smart Antenna <https://gnss.store/products/elt0737>
    GNSS.Store mosaic-g5 ultraLight RTK GNSS Smart Antenna <https://gnss.store/products/elt0757>
    Hitec PositionPro GNSS <https://www.hiteccs.com/drones/peripheral-details/positionpro-gnss-receiver/>
    Holybro DroneCAN H-RTK F9P Rover <https://holybro.com/collections/gps-rtk-systems/products/dronecan-h-rtk-f9p-rover>
    Holybro DroneCAN H-RTK F9P Helical <https://holybro.com/collections/gps-rtk-systems/products/dronecan-h-rtk-f9p-helical>
    Holybro RTK F9P Family <common-holybro-rtk-f9p>
    Holybro RTK M8P <common-holybro-rtk-m8p>
    Holybro RTK F9P Ultralight <https://holybro.com/products/h-rtk-f9p-ultralight>
    Holybro RTK ZED-F9P Rover (RM3100 Compass, Barometer, IP66 Waterproof) <https://holybro.com/collections/h-rtk-gps/products/h-rtk-zed-f9p-rover>
    Holybro RTK NEO-F9P Family <https://holybro.com/collections/h-rtk-neo-f9p-series>
    Holybro RTK Unicore UM982 GPS (Dual Antenna Heading) <https://holybro.com/products/h-rtk-unicore-um982>
    Holybro RTK mosaic-H GPS (Dual Antenna Heading) <https://holybro.com/collections/h-rtk-gps/products/h-rtk-mosaic>
    LOCOSYS HAWK R1 RTK GNSS / R2 RTK GNSS + Compass<common-gps-locosys>
    Navisys GR-901U ZED-F9P RTK base for Ground Station <common-gps-navisys-gr901u>
    Navisys GE-920 Dual-Antenna RTK <common-gps-navisys-ge920>
    Navisys GM-905 RTK / CLAS GNSS Module <common-gps-navisys-gm-905>
    Navisys GR-906 RTK Helical Smart Antenna (DroneCAN) <common-gps-navisys-gr-906>
    Qiotek DroneCAN RTK-F9P GPS <https://www.qio-tek.com/index.php/product/qiotek-zed-f9p-rtk-and-compass-dronecan-module>
    Swift Navigation's Piksi Multi RTK GPS Receiver <common-piksi-multi-rtk-receiver>
    Septentrio AsteRx-m UAS RTK GPS <common-gps-septentrio>
    Synerx MDU-2000 RTK + LTE GPS <common-synerex-mdu-2000>
    Trimble BD930 RTK GNSS <common-gps-trimble-bd930>
    Trimble PX-1 RTX GNSS+INS <common-gps-trimble-px1>

.. note:: a version of firmware for the CubePilot HERE 4 DroneCAN RTK GPS is available `here <https://firmware.ardupilot.org/AP_Periph/latest/Here4AP/>`__ that includes evolving ArduPilot improvements.

.. warning:: It is important that a GPS be connected to the first SERIALx port that has its ``SERIALx_PROTOCOL`` parameter set to "5" (GPS) since it will stop searching for GPS during boot-up if not found on the first port configured for GPS protocol.


Moving Baseline (GPS for Yaw) Capable
=====================================

.. toctree::
    :maxdepth: 1

    AeroAtoms Orbit Neo / Neo Plus RTK <common-gps-aeroatoms-orbit-neo>
    Ark RTK GPS <https://arkelectron.com/product/ark-rtk-gps/>    Blicube RTK GPS (Single Unit Moving Baseline) <https://wiki.blicube.com/grtk/>
    CUAV C-RTK 9P RTK Receiver <common-cuav-c-rtk-9p-gps>
    CUAV C-RTK 9Ps RTK Receiver <https://store.cuav.net/shop/c-rtk-9ps/>
    CUAV C-RTK2 PPK and RTK receiver<common-cuav-c-rtk2>
    CUAV C-RTK2 HP  Heading and RTK receiver<common-cuav-c-rtk2-hp>
    CubePilot HERE 4 DroneCAN RTK GPS/IMU/Compass <https://docs.cubepilot.org/user-guides/here-4/here-4-manual>
    CubePilot HEREPRO DroneCAN RTK GPS/Compass <https://docs.cubepilot.org/user-guides/herepro/herepro-manual>
    Eview HB6 Pro Dual-Antenna Heading Receiver (Septentrio mosaic-H) <https://gnss-solutions.com/product/hb6-pro-gnss-receiver/>
    Foxteck AEROFOX F9P-RTK <https://www.foxtechfpv.com/aerofox-f9p-rtk-unit.html>
    Freefly RTK GPS Ground Station <https://store.freeflysystems.com/products/rtk-gps-ground-station>
    Holybro DroneCAN H-RTK F9P Rover <https://holybro.com/collections/gps-rtk-systems/products/dronecan-h-rtk-f9p-rover>
    Holybro DroneCAN H-RTK F9P Helical <https://holybro.com/collections/gps-rtk-systems/products/dronecan-h-rtk-f9p-helical>
    Holybro RTK F9P Family <common-holybro-rtk-f9p>
    Holybro RTK F9P Ultralight <https://holybro.com/products/h-rtk-f9p-ultralight>
    Holybro RTK ZED-F9P Rover (RM3100 Compass, Barometer, IP66 Waterproof) <https://holybro.com/collections/h-rtk-gps/products/h-rtk-zed-f9p-rover>
    Holybro RTK NEO-F9P Family <https://holybro.com/collections/h-rtk-neo-f9p-series>
    Holybro RTK Unicore UM982 GPS (Dual Antenna Heading) <https://holybro.com/products/h-rtk-unicore-um982>
    Holybro RTK mosaic-H GPS (Dual Antenna Heading) <https://holybro.com/collections/h-rtk-gps/products/h-rtk-mosaic>
    Navisys GM-905 RTK / CLAS GNSS Module <common-gps-navisys-gm-905>
    Navisys GR-906 RTK Helical Smart Antenna (UART versions) <common-gps-navisys-gr-906>
    Qiotek DroneCAN RTK-F9P GPS <https://www.qio-tek.com/index.php/product/qiotek-zed-f9p-rtk-and-compass-dronecan-module>
    Synerx MDU-2000 RTK + LTE GPS <common-synerex-mdu-2000>
    
GPS Type Detection
==================

The :ref:`GPS1_TYPE<GPS1_TYPE>` (and :ref:`GPS2_TYPE<GPS2_TYPE>` for a second GPS) parameter selects which protocol/driver ArduPilot uses to talk to the GPS connected to that instance's serial port. The default, "AUTO" (1), automatically probes most common protocols (u-Blox, SBP/SBP2, SiRF, ERB) and uses whichever one responds.

.. warning:: "AUTO" does **not** probe for the NMEA protocol (or the closely related HemisphereNMEA, UnicoreNMEA and AllyStar protocols). If a GPS only outputs standard NMEA sentences, :ref:`GPS1_TYPE<GPS1_TYPE>` (and/or :ref:`GPS2_TYPE<GPS2_TYPE>`) must be set specifically to "5" (NMEA); with it left at "AUTO" the GPS will never be detected.

GPS Auto Configuration
======================

The :ref:`GPS_AUTO_CONFIG<GPS_AUTO_CONFIG>` parameter provides several automatic configuration options.

- 0: Disable automatic configuration
    Not recommended when using supported hardware.
    
- 1: Enable automatic configuration for Serial GPSes only
    Default value; supports many common modules.
    
- 2: Enable automatic configuration for DroneCAN as well
    Intended for use when configuring DroneCAN GPS modules for :ref:`common-gps-for-yaw` operation. 
    
.. note:: After selecting option 2 for :ref:`common-gps-for-yaw` configuration, reverting to default (non-moving-baseline) operation requires connecting to the DroneCAN peripheral(s) and manually restoring the internal GPSx_TYPE parameters to their default values.

- 3: Clear all configurations not set by ArduPilot (u-Blox only)
    At each boot, checks u-Blox GPS modules for unexpected saved settings and, if any are found, resets the module to default before applying ArduPilot configuration values (u-Blox Generation 9 and newer, see below).

u-Blox Key-Value Configuration (Generation 9 and newer)
-------------------------------------------------------

Newer u-Blox modules are configured with "key-value" messages (CFG-VALGET/VALSET/VALDEL) instead of the older configuration messages:

- M9, M10, F10, NEO-F9 and ZED-F9 modules support both methods. ArduPilot keeps using the older method for these unless bit 8 of :ref:`GPS_DRV_OPTIONS<GPS_DRV_OPTIONS>` is set.
- X20 and F20 modules (u-Blox protocol version 40 and newer) **only** support key-value configuration. ArduPilot must have the key-value configuration code built in to use them.

The key-value configuration code is included in:

- Firmware 4.7: only CubeOrange and CubeOrangePlus (and their variants), CubeYellow, CubePurple, CubeRed, Here4FC and Here4AP firmware
- Firmware 4.8 and later: by default, all autopilots with 2MB of flash (SkyViper-v2450 is an exception)

:ref:`GPS_AUTO_CONFIG<GPS_AUTO_CONFIG>` = 3 and bit 8 of :ref:`GPS_DRV_OPTIONS<GPS_DRV_OPTIONS>` only work on firmware that includes the key-value configuration code. On other firmware, bit 8 is ignored and, for serial u-blox GPSes, option 3 behaves the same as option 1.

ArduPilot configures the same settings with either method, including the enabled constellations (:ref:`GPS1_GNSS_MODE<GPS1_GNSS_MODE>`), update rate (:ref:`GPS1_RATE_MS<GPS1_RATE_MS>`), navigation filter (:ref:`GPS_NAVFILTER<GPS_NAVFILTER>`), minimum satellite elevation (:ref:`GPS_MIN_ELEV<GPS_MIN_ELEV>`), raw data logging (:ref:`GPS_RAW_DATA<GPS_RAW_DATA>`) and :ref:`moving baseline <common-gps-for-yaw>` operation. While configuring, it sends messages to the ground station such as "GPS 1: u-blox protocol: <version>" and "GPS 1: Legacy config unsupported" (for X20/F20 modules).

In firmware 4.8 and later, when configuring with key-value messages, ArduPilot sends all of the constellation selections in :ref:`GPS1_GNSS_MODE<GPS1_GNSS_MODE>` together, and the module either applies all of them or none. Some combinations are rejected by the module. For example, the X20 needs at least one of GPS, Galileo, BeiDou or GLONASS, allows QZSS only with GPS, and allows SBAS only with GPS, Galileo or BeiDou. If the selection is rejected, or is not applied after three attempts, ArduPilot sends "GPS 1: u-blox rejected GNSS mode <N>" (or "did not apply"). It leaves the module's constellations as they were, does not save the rejected constellation selection to the module, and continues configuring (and saving) the rest of the module's settings. A change to :ref:`GPS1_GNSS_MODE<GPS1_GNSS_MODE>` is applied without a reboot ("GPS 1: updating GNSS mode"). Changing constellations restarts the module's satellite tracking, so the fix is briefly lost. Avoid changing it in flight.

With :ref:`GPS_AUTO_CONFIG<GPS_AUTO_CONFIG>` = 3, ArduPilot checks the module's saved configuration (BBR and flash) at each boot, and sends "GPS 1: u-blox resetting to default config" when it starts this check. Only if it finds unexpected saved settings (for example, ones saved with u-center) does it delete them and reset the module to its defaults. It then applies its own configuration to serial u-blox GPSes, the same as option 1. This avoids conflicting settings left over from earlier use.

GPS Driver Options
==================

Several GPS operating options are provided by the :ref:`GPS_DRV_OPTIONS<GPS_DRV_OPTIONS>` parameter. This parameter is a bit mask and allows multiple option selections at the same time:

- bit 0: if set, will send RTK correction data from the first GPS directly to the second via the second's UART port for :ref:`common-gps-for-yaw`, instead via the autopilot.
- bit 1: if set, enable SBF moving baseline yaw using custom base and GPS_MB1 offsets.
- bit 2: if set, use 115.2Kbaud for max serial data rate for those GPSes not capable of higher rates.
- bit 3: if set, routes RTK data between two CAN GPSes via CAN instead of via the autopilot.
- bit 4: if set, GPS reports altitude in ellipsoid height instead of height AMSL.
- bit 5: if set, GPS satellite health is reported solely from L1 band (overriding L5 band health).
- bit 6: if set, always enable RTCM decoding (even for single channel RTCM).
- bit 7: if set, always disable RTCM decoding (even when RTCM is seen on more than one channel).
- bit 8: if set, force u-Blox Config Get/Set (serial connected u-Blox Generation 9 and newer).

GPS Auto Switch
===============

When using two GPS units there are a number of switching options that can be selected with :ref:`GPS_AUTO_SWITCH <GPS_AUTO_SWITCH>`.

- 0: Use Primary
    Always use the primary GPS, this can be either the first or second as set with :ref:`GPS_PRIMARY <GPS_PRIMARY>`

- 1: Use best
    Automatically select the best GPS, this is done based on GPS fix status (2D / 3D / rtk) if both GPSs have the same fix status the one with the larger number of satellites is used.

- 2: Blend
    Blend is best suited for use with two identical GPS units, see :ref:`GPS blending<common-gps-blending>`

- 4: Use primary if 3D fix or better
    Use primary GPS as set with :ref:`GPS_PRIMARY <GPS_PRIMARY>` if it has a 3D fix or better. This should be used when two dissimilar GPS units are used, one high quality primary unit, and a secondary less accurate unit. In this case the 
    high quality GPS will often have a better quality fix even if it has fewer satellites. Using 'Use best' in this case would result in using the poorer quality GPS and result in more switching between GPS units. Unlike 'Use Primary' this option 
    still allows falling back to the secondary GPS if 3D fix is lost on the primary.

An additional variation with GPS switching is :ref:`EKF3 affinity and lane switching <common-ek3-affinity-lane-switching>`. An EKF lane can be setup to use either GPS and the whole EKF lane is then switched based on its health. If the :ref:`GPS_PRIMARY <GPS_PRIMARY>` is used for a lane, and :ref:`GPS_AUTO_SWITCH <GPS_AUTO_SWITCH>` is enabled, then the lane will use GPS info as determined by the :ref:`GPS_AUTO_SWITCH <GPS_AUTO_SWITCH>` setting.

GPS Jamming Mediation
=====================

Setting the "JammingExpected", :ref:`EK3_OPTIONS<EK3_OPTIONS>` bit 0, will change the EKF3 behaviour such that if dead reckoning navigation is possible it will require the preflight alignment GPS quality checks controlled by :ref:`EK3_GPS_CHECK<EK3_GPS_CHECK>` and :ref:`EK3_CHECK_SCALE<EK3_CHECK_SCALE>` to pass again before resuming GPS use if GPS lock is lost for more than 2 seconds (presumably due to jamming). This is to prevent bad GPS data from being used, since the GPS data will be immediately used upon re-lock otherwise and could be corrupt.

Advanced Uses
=============

.. toctree::
    :maxdepth: 1

    Fixed Baseline RTK GPS Correction <common-rtk-correction>
    GPS Blending (aka Dual GPS) <common-gps-blending>
    GPS for Yaw (aka Moving Baseline) <common-gps-for-yaw>
    GPS – How it Works <common-gps-how-it-works>
    U-Blox F9P Firmware Update Procedure <common-gps-ublox-firmware-update>
