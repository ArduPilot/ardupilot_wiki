.. _mission-planner-ground-control-station:

===========================
Flight Data Screen Overview
===========================

Overview
========

The screenshot below shows the main "Heads-up Display (HUD)" view of the
Mission Planner Ground Station. Once you have connected to a vehicle
this screen will display the telemetry sent by ArduPilot.

.. image:: ../images/mp_hud_full.jpg
    :target: ../_images/mp_hud_full.jpg

A more detailed view of the HUD (with legend) is given below.

.. image:: ../images/mp_hud_detail.jpg
    :target: ../_images/mp_hud_detail.jpg

#. Airspeed (Groundspeed if no airspeed sensor is fitted)
#. Crosstrack error and turn rate (T)
#. Heading direction
#. Bank angle
#. Telemetry connection link quality (averaged percentage of good packets)
#. GPS time
#. Altitude (Blue bar is the rate of climb)
#. Airspeed
#. Groundspeed
#. Battery status
#. Artificial Horizon
#. Aircraft Attitude
#. GPS Status
#. Distance to Waypoint > Current Waypoint Number
#. Current Flight Mode

Tips for using the Flight Data screen
-------------------------------------

- The map will only show the current position when you have GPS lock or are using a flight simulator
- Remember how artificial horizons work: when the aircraft tilts to the right, the horizon tilts to the left. Just tilt your head and you will understand.
- You can issues mode changes and other action commands in the air with the Mission Planner and other GCSs, but note that you must be under autopilot control for them to take effect. When your RC toggle switch is in the Manual position, you are no longer under autopilot control and no commands will take effect. You must be in one of the other positions (Stabilize, Fly-by-Wire, Auto, or any other autopilot-controlled mode) for MAVLink commands to take effect.
- You can change the voice used in the speech synthesis in the Ease of Access center in Windows Control Panel. Go to the "Text to Speech" options.
- If you double-click the HUD it will popout, allowing you to run the HUD full screen on a second screen.
- Below the HUD are several buttons for actions, status, etc.
- If you enable the Tuning checkbox at the bottom of the map, and then double-click the tuning window that appears, you can graph any data that is available in the Status tab under the HUD. This means you can have alt, attitude, or many other options shown in real-time.
- You can use custom imagery instead of Google Maps. Press control-F. This allows you to upload your own orthophotos. This will require Globalmapper, as this is currently one of the key steps in exporting in the required format for use in the planner.

Flight Data Screen Details
==========================
For more details about the Flight Data Screen, see:

.. toctree::
   :maxdepth: 1

   Flight Data Screen Details <mission-planner-flight-data>

Guided Mode
===========

.. image:: ../images/mp_menu_fly_to_here.jpg
    :target: ../_images/mp_menu_fly_to_here.jpg

One of the most commonly-used features in pro UAVs is point-and-click mission control in real-time. Rather than just pre-planned missions or manually flying the UAV, operators can just click on a map and say "go here now" which is a feature available in Mission Planner.

On the Mission Planner Flight Data map, you can right-click on the map and just select "Fly To Here". The UAV will fly there and loiter until you give it another command. ArduPilot calls this "Guided Mode".

.. note:: Guided is a separate flight mode. If you enter it you will remain in it until you do something to change modes. So if you tell it to "go here now", once it arrives there it will loiter at the Guided waypoint till you tell it to do something else. Something else could either be going to another Guided waypoint (staying in Guided mode) or changing to some other flight mode. If you change to Auto your mission will resume where it left off.

.. note:: :ref:`Go to this page <copter:ac2_guidedmode>` for a full description of how to use Guided Mode on Copter.

.. _mission-planner-adsb:

ADS-B Traffic
=============

.. image:: ../../../images/ADSB_MissionPlanner_tooltip.jpg
    :target: ../_images/ADSB_MissionPlanner_tooltip.jpg

Mission Planner shows nearby aircraft on the Flight Data map. Hovering over an aircraft shows its ICAO address, callsign, squawk, altitude, speed, vertical speed, heading and distance from the vehicle. Aircraft are orange, and turn red when the vehicle's ADS-B avoidance reports a high collision threat for them. Aircraft not heard from for 30 seconds are removed from the map.

Traffic can come from two sources:

- **The vehicle:** if the vehicle has an ADS-B receiver, Mission Planner displays the aircraft it reports with no setup in Mission Planner. See :ref:`copter:common-ads-b-receiver` for setting up the receiver and streaming its data to the ground station.
- **The ground station:** Mission Planner can read traffic itself from an ADS-B receiver attached to the PC, from a receiver on the network, or from an internet traffic service.

Receiving traffic at the ground station
---------------------------------------

Enable this with the **ADSB** checkbox on the CONFIG/Planner screen. When it is checked, Mission Planner asks for a server:

- **Internet service:** enter the base URL of a service that provides the ADS-B Exchange v2 API, e.g. ``https://api.adsb.lol`` (the default). Mission Planner requests aircraft around the vehicle, or around the map centre if the vehicle has no position, starting with a 100 nautical mile radius and widening it up to 250 nm while fewer than 10 aircraft are seen. An internet connection is required.
- **Network receiver:** enter the IP address or hostname of a computer running receiver software such as dump1090, and then its TCP port (default 30003). Mission Planner reads SBS-1 (BaseStation), AVR and Beast format data.

For receiver software running on the same PC, enter ``127.0.0.1`` as the server and the port the software uses:

+-----------------------+-------+
| Software and format   | Port  |
+=======================+=======+
| dump1090 SBS-1        | 30003 |
+-----------------------+-------+
| dump1090 AVR          | 30002 |
+-----------------------+-------+
| RTL1090 SBS-1         | 31004 |
+-----------------------+-------+
| RTL1090 AVR           | 31001 |
+-----------------------+-------+
| ADSB#                 | 47806 |
+-----------------------+-------+

Unchecking ADSB stops reception and clears the aircraft from the map.

Sending ground station traffic to the vehicle
---------------------------------------------

While connected, Mission Planner sends the aircraft it received itself (not those reported by the vehicle) to the vehicle as ``ADSB_VEHICLE`` messages. Only the 10 nearest aircraft within 10 km of the vehicle are sent, one message per second in turn, so each is updated every few seconds. The vehicle uses them if :ref:`ADSB_TYPE <copter:ADSB_TYPE>` is set to 1 (MAVLink), for example for ADS-B avoidance. Because of the delay through the ground station and the slow update rate, this should not be relied upon in place of a receiver on the vehicle.
