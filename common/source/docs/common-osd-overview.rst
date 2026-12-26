.. _common-osd-overview:

===
OSD
===

.. image:: ../../../images/osd.jpg
    :target: ../_images/osd.jpg

OSD functionality is provided for on-board OSDs using MAX7456-type chips and external MSP based OSDs, including DJI Goggles, and goggles using DisplayPort.
This enables overlay of FC data on the video. Once enabled, it uses various panel items that can individually be set active and positioned on the screen using respective parameters. It allows to setup multiple screen layouts and switch between those using a spare RC channel. It also allows the display and change of sets of parameters using stick gestures or RC transmitters, in certain cases.

.. note::

  Being an integral library of ArduPilot firmware, the OSD code provides the prerequisites to be redirected to various backends other than MAX-type chipsets, including testing on SITL setups without actual autopilot- or video-hardware needed.

Parameters
==========

To enable the OSD overlay on MAX7456-type chips, set parameter: :ref:`OSD_TYPE<OSD_TYPE>` to 1, reboot and reload parameters. 
This exposes the whole OSD parameter group. 

To set a RC channel for screen switching, use parameter :ref:`OSD_CHAN<OSD_CHAN>`.

To set the units used to display, use parameter :ref:`OSD_UNITS<OSD_UNITS>`:

- ``0`` = Metric (meters,kilometers,meters/sec,kilometers/hour,degs in C)
- ``1`` = Imperial (feet, miles, feet/sec, miles/hour, degs in F)
- ``2`` = ArduPilot Native (meters,kilometers,meters/sec,degs in C)
- ``3`` = Aviation (feet, nautical mile, feet/min, knots, degs in C)

To set vertical and horizontal display offset (space at top and left side of screen), use parameters :ref:`OSD_H_OFFSET<OSD_H_OFFSET>`, :ref:`OSD_V_OFFSET<OSD_V_OFFSET>`.

Several options can be set using :ref:`OSD_OPTIONS<OSD_OPTIONS>` (bitmask selection):

- bit0 = Enable use of compact number+decimal point fonts
- bit1 = Invert wind direction indicator (to point to the direction its blowing from instead of toward)
- bit2 = Invert horizon roll direction
- bit3 = Convert feet to miles at 5280ft instead of 10000ft
- bit4 = Do not display crosshair
- bit5 = Translate arrow directions when using BF font set
- bit6 = Aviation style horizon when inverted (pitch moves horizon in opposite direction)
     
Several font sets are included and can be changed during runtime (and those who can build the software can customize or add additional font sets....see libraries/AP_OSD/fonts/README.md)

- :ref:`OSD_FONT<OSD_FONT>`:

- ``0`` = Clarity (default). A clearly visible large font
- ``1`` = Clarity Medium. Good visibility, less dominant than clarity default
- ``2`` = Betaflight.  bf- / inav-osd default style
- ``3`` = Bold. A bolder version of Betaflight
- ``4`` = Digital. 80's LED clock radio style

.. note:: Onboard font options might be limited on 1 MB boards to save memory for other features. However, font upload from SD card is supported. This allows the user to choose from up to 10 font files (named "font0.bin" - "font9.bin") placed in the root directory of your SD card. Additionally, this allows the user to easily add individualized and/or customized language charsets for the onboard OSD without the need to compile  individual firmware. Runtime font changing using the parameter :ref:`OSD_FONT<OSD_FONT>` is unaffected. 

MAVftp might be a convenient option to upload files to your SD card without having to physically remove it from your autopilot. Font files, font editor, and utilities to convert to a .bin file from .mcm are `here <https://github.com/ArduPilot/ardupilot/tree/master/libraries/AP_OSD/fonts>`__. If downloading the editor or a font's .bin file from this site, be sure to use the ``Download`` button, rather than selecting ``Raw``, and then right click saving, as you would the .mcm or .py files.

To enable the use of external MSP OSDs or DisplayPort systems see:

- :ref:`common-minim-osd-quick-installation-guide`
- :ref:`common-displayport`
- :ref:`common-msp-osd-overview-4.2`
- :ref:`common-paramosd`

Second OSD
==========

ArduPilot now supports having two OSD backends simultaneously. For example, this would be used on long range planes where a shorter range HD system like DJI or Walksnail would be used up until it reached the limit of its range, and then the pilot would switch to using an analog, lower definition, longer range system while operating at distance. In fact, it is possible to have three OSD systems running simultaneously since pure MSP OSD telemetry is active if any ONE OSD backend is running and an MSP base OSD could be attached to a serial port using MSP protocol.

A typical configuration would be to use the onboard analog video OSD system, together with a DisplayPort system. The setup would be:

- :ref:`OSD_TYPE<OSD_TYPE>` = 1 to enable the analog system, with a long range video transmitter connected to the Video output pin of the autopilot
- :ref:`OSD_TYPE2<OSD_TYPE2>` = 5 to enable the second DisplayPort backend
- ``SERIALx_PROTOCOL`` = 42 for the serial port which the DJI or Walksnail VTX is connected for telemetry input to the goggles.

.. note:: there are several combinations of first and second OSD type that are not allowed and will result in a pre-arm warning to change configuration. The most obvious is using two osd types of the same kind.

.. note:: although both OSD systems work simultaneously, if the two OSD systems are different resolutions, you will need to setup multiple OSD screens (see above) and switch the screen layout when switching to using the different system (ie when  swapping the video display being actively used). It is possible to create a single screen layout that works for both, but the advantage of the HD system would be obviously reduced.

.. note:: screen item setup for HD displays may give warnings in Mission Planner about screen location parameters being out of range. Just ignore those.

.. _screen-switching:

Screens and screen switching 
============================

For multiple screen layouts, each parameter's "OSD" part is trailed by a number, starting with "1" for the screen number for which the parameter applies.

* ``OSDn_<ITEM>_<PARAMETER>`` - n represents the screen number, ITEM the displayed data item, and PARAMETER, the enable and positions parameters for this display item. OSD settings default to allowing up to 4 screens available, each optionally enabled. Displayed data items can be shown on one screen and not on others by setting its ENABLE parameter for that screen.

* Set parameters ``OSDn_CHAN_MIN`` and ``OSDn_CHAN_MAX`` are used to adjust RC channel pwm limits to use for switching to a respective screen. Be careful not to have overlapping PWM ranges for two screens.

There are different switch-method options to meet individual RC systems switch layout requirements. 
These can be set by parameter: :ref:`OSD_SW_METHOD<OSD_SW_METHOD>`.
The options are:

- 0 = switches to next screen if the set RC channel's (:ref:`OSD_CHAN<OSD_CHAN>`) value is changed
- 1 = directly selects a screen based on the set pwm limits for each respective screen. RC channel value must change for new pwm value to be recognized.
- 2 = toggles screens on a low to high transition of set RC channel. keeps toggling to next screen every 1s while channel value is kept high



Panel items
===========

Each OSD panel item uses a set of three variables to be set: 

- ``OSDn_<ITEM>EN`` - activates the respective item when set to 1.
- ``OSDn_<ITEM>_X`` and ``OSDn_<ITEM>_Y`` set the horizontal and vertical position of the item, starting with ``X = 0`` and ``Y = 0`` in the upper left corner of your screen. 

.. note::
   
    The typical MAXChip based OSD screen has a visible matrix of 30 horizontal x 13 vertical chars in NTSC standard, while PAL standard has 16 vertical chars. The OSD code enables auto-detection of NTSC vs. PAL to match input signal properties.

.. note::    ArduPilot calculates an sensor-less airspeed estimate that is used if no sensor is present or fails. :ref:`ARSPD_TYPE<ARSPD_TYPE>` must be set to zero in order to display this value as the airspeed item, if no sensor is present.

Displaying statistics on a dedicated screen
===========================================
Displaying statistics on a dedicated screen requires enabling at least one extra screen by setting the respective ``OSDn_ENABLE`` to 1.
By default, ArduPilot has only one screen active so in a typical setup one would set (:ref:`OSD2_ENABLE<OSD2_ENABLE>`) = 1 and then enabling the OSD stats panel on screen 2 by setting (:ref:`OSD2_STATS_EN<OSD2_STATS_EN>`) = 1.

When the OSD switches to this screen it will check the value of the :ref:`OSD2_STATS_EN<OSD2_STATS_EN>` parameter and if enabled it will override the default behavior of the following OSD items:

 - OSDn_MESSAGE will display STATS followed by flight time
 - OSDn_ALTITUDE will display max altitude
 - OSDn_BAT_VOLT will display min voltage
 - OSDn_CURRENT will display max current
 - OSDn_GSPEED will display max ground speed (or airspeed if ``OSDn_ASPEED_EN`` is set to 1)
 - OSDn_HOMEDIST will alternates max distance from home and total traveled distance every 2 seconds
 - OSDn_RSSI will display min rssi


Callsign panel
==============

This panel allows to display your amateur radio callsign (or any other individual character string) on your onboard OSD screen. It will read the character string from a file named "callsign.txt" placed in the root of your SD card. Mind that the default ardupilot charsets require to use capital letters for correct display. Using MAVftp is a convenient option to upload the file to your SD card without having to physically remove it from your flightcontroller.

User Programmable Warnings
============================
Several user defined warnings can be set which will flash the respective osd panel item when warning level is reached or exceeded

- :ref:`OSD_W_BATVOLT<OSD_W_BATVOLT>` - Blinks battery voltage panel if less than this value. 0-100V with up tenth volt precision
- :ref:`OSD_W_RSSI<OSD_W_RSSI>` - Blinks rssi panel if less than this integer percentage value. 0-99%
- :ref:`OSD_W_NSAT<OSD_W_NSAT>` - Blinks #Sat panel if less than this number. 0-30

Lua Script Control of the OSD
=============================

In firmware 4.8 and later, a :ref:`Lua script <common-lua-scripts>` can write its own text and symbols to the OSD using the ``osd`` scripting binding. This works with MAX7456 type OSDs, MSP DisplayPort OSDs and the SITL OSD.

While a script is using the OSD, the normal OSD screen is not drawn. The script can draw the normal screen itself with ``osd:draw_screen()`` and then write its own items over it. The script must call ``osd:flush()`` to show what it has drawn, including the normal screen. The normal OSD display returns once no script has used the ``osd`` binding for about 2 seconds.

Script output only goes to the first OSD, normally the one set by :ref:`OSD_TYPE<OSD_TYPE>`. While a script is using the OSD, a second OSD (:ref:`OSD_TYPE2<OSD_TYPE2>`) is only updated when the script calls ``osd:draw_screen()``. This does not apply to an MSP telemetry OSD (:ref:`OSD_TYPE2<OSD_TYPE2>` = 3), which draws its own panels and keeps updating.

The available functions are listed in the scripting `docs.lua <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Scripting/docs/docs.lua>`__ file. An example script, `osd.lua <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Scripting/examples/osd.lua>`__, demonstrates drawing text and symbols, such as the distance to the next waypoint or home, for both MAX7456 and DisplayPort symbol tables. The script always uses its DisplayPort table when :ref:`OSD_TYPE<OSD_TYPE>` = 5, but that table is only for Betaflight fonts (:ref:`MSP_OPTIONS<MSP_OPTIONS>` bit 2 set). If the goggles use ArduPilot or INAV fonts, change the script to use the MAX7456 table instead. In AUTO on Copter and Plane it shows the distance and direction to the next waypoint, and otherwise to home. On Rover and Sub it always shows home, because scripts cannot get the waypoint location on those vehicles. Use ``vehicle:get_wp_distance_m()`` and ``vehicle:get_wp_bearing_deg()`` there instead.

List of OSD Panels
==================

==========    ===========
Panel Name    Description
==========    ===========
 ALTITUDE     Altitude above Home
 BAT_VOLT     Primary Battery Voltage
 RSSI         RC Received Signal Strength
 CURRENT      Primary Battery Current
 BATUSED      Primary Battery mAh Consumed
 SATS         Number of GPS Satellites
 FLTMODE      Flight Mode
 MESSAGE      GCS (MAVLink) Text Messages
 GSPEED       GPS Ground Speed
 HORIZON      Artificial Horizon
 HOME         Distance and Direction to Home
 HEADING      Heading
 THROTTLE     Throttle Percentage being sent to motor(s)
 COMPASS      Compass Rose
 WIND         Wind Speed and Direction (on Rover, apparent wind from the windvane, if fitted)
 ASPEED       Airspeed from sensor if present and healthy, otherwise the synthetic airspeed estimate (only used for Plane control if [site wiki="plane"]:ref:`TECS_SYNAIRSPEED<TECS_SYNAIRSPEED>`\ [/site][site wiki="copter,rover,sub"]:ref:`TECS_SYNAIRSPEED<plane:TECS_SYNAIRSPEED>`\ [/site] is set)
 VSPEED       Climb Rate
 ESCTEMP      Highest ESC Temperature, or that of the ESC selected by ``OSDn_ESC_IDX`` (requires ESC telemetry)
 ESCRPM       Highest ESC RPM, or that of the ESC selected by ``OSDn_ESC_IDX`` (requires ESC telemetry)
 ESCAMPS      Current of the highest RPM ESC, or of the ESC selected by ``OSDn_ESC_IDX`` (requires ESC telemetry)
 GPSLAT       GPS Latitude
 GPSLONG      GPS Longitude
 ROLL         Roll degrees from level
 PITCH        Pitch degrees from level
 TEMP         Primary Baro Temperature
 HDOP         GPS HDOP
 WAYPOINT     Next Waypoint Distance and Direction
 XTRACK       Cross Track Error
 DIST         Total Distance Traveled
 STATS        Statistics Summary (see above)
 FLTIME       Elapsed Time in Flight
 CLIMBEFF     Climb Efficiency (climb rate/current)
 EFF          Flight Efficiency (mAh/km or mAh/mi)
 BTEMP        Secondary Baro Temperature (first healthy baro that is not the primary, if present)
 ATEMP        Primary Airspeed Sensor Temperature
 BAT2_VLT     Second Battery Voltage
 BAT2USED     Second Battery mAh Consumed
 ASPD2        Airspeed directly from second airspeed sensor
 ASPD1        Airspeed directly from primary airspeed sensor
 CLK          Local Time of Day
 SIDEBARS     Speed/Alt Sidebars (if "Enable Scrolling sidebars" feature is enabled in firmware)
 CRSSHAIR     Artificial Horizon Crosshair (MSPOSD only)
 HOMEDIST     Distance to HOME (MSPOSD only)
 HOMEDIR      Direction to HOME (MSPOSD only)
 POWER        Power (MSPOSD only)
 CELLVOLT     Calculated Cell Voltage for Primary Battery (MSPOSD only)
 BATTBAR      Battery Usage Bar (MSPOSD only)
 ARMING       Arming Status (MSPOSD only)
 PLUSCODE     Open Location Code (if "Enable PlusCode" feature is enabled in firmware)
 CALLSIGN     Callsign from SD card callsign.txt (see above)
 CURRENT2     Second Battery Current
 VTX_PWR      Video TX power (actual power, if reported by the VTX)
 TER_HGT      Altitude above Terrain (if terrain is enabled in firmware)
 AVGCELLV     Calculated Cell Voltage for Primary Battery
 RESTVOLT     Calculated Resting Voltage for Primary Battery
 FENCE        Fence(s) enabled/disabled and breach status
 RNGF         Rangefinder Distance
 ACRVOLT      Calculated Cell Resting Voltage for Primary Battery
 LINK_Q       RC Link Quality
 RPM          RPM reported from RPM sensor
 RC_PWR       CRSF RX link transmit power (if "OSD panels with extended link stats data" feature enabled in a custom build)
 RSSIDBM      CRSF RSSI in dBm (if "OSD panels with extended link stats data" feature enabled in a custom build)
 RC_SNR       CRSF RC SNR in dB (if "OSD panels with extended link stats data" feature enabled in a custom build)
 RC_ANT       CRSF active antenna (if "OSD panels with extended link stats data" feature enabled in a custom build)
 RC_LQ        CRSF Link Quality, and RF mode if bit 7 of :ref:`OSD_OPTIONS<OSD_OPTIONS>` is set (if "OSD panels with extended link stats data" feature enabled in a custom build)
==========    ===========
