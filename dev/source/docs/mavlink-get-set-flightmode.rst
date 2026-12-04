.. _mavlink-get-set-flightmode:

======================
Get and Set FlightMode
======================

.. role:: unsupported
.. role:: unsupported-strong(strong)
   :class: unsupported

This page explains how MAVLink can be used by a ground station or companion computer to get or set the vehicle's flightmode.  The user wiki pages for flightmodes and links to the parameter with the flightmode's numbers are listed below

- :ref:`Copter flight modes <copter:flight-modes>`, see :ref:`FLTMODE1 <copter:FLTMODE1>` for flightmode numbers
- :ref:`Plane flight modes <plane:flight-modes>`, see :ref:`FLTMODE1 <plane:FLTMODE1>` for flightmode numbers
- :ref:`Rover flight modes <rover:rover-control-modes>`, see :ref:`MODE1 <rover:MODE1>` for flightmode numbers

The MAVLink enums for flight modes can be found `here <https://github.com/ArduPilot/mavlink/blob/master/message_definitions/v1.0/ardupilotmega.xml#L1072>`__

Get the Flightmode with HEARTBEAT
---------------------------------

The vehicle's current flight mode is sent once per second within the `HEARTBEAT <https://mavlink.io/en/messages/common.html#HEARTBEAT>`__ message's custom_mode field.  The flightmode number varies by vehicle type (e.g. Copter, Plane, Rover, etc) so please refer to the links above to convert the custom_mode number to a human readable flightmode name.

Set the Flightmode with MAV_CMD_DO_SET_MODE
-------------------------------------------

Attempt to set the vehicle's flightmode by sending a `COMMAND_LONG <https://mavlink.io/en/messages/common.html#COMMAND_LONG>`__ with the command and param2 fields set as specified for the `MAV_CMD_DO_SET_MODE <https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_MODE>`__ command.

.. csv-table::
   :header: "Command Field", "Type", "Description"
   :widths: auto

   **target_system**,                  uint8_t,  System ID of flight controller or just 0
   **target_component**,               uint8_t,  Component ID of flight controller or just 0
   **command**,                        uint16_t, MAV_CMD_DO_SET_MODE=176
   :unsupported-strong:`confirmation`, uint8_t,  0
   **param1**,                         float,    MAV_MODE_FLAG_CUSTOM_MODE_ENABLED=1
   **param2**,                         float,    flightmode number (see FLTMODE1 links above)
   :unsupported-strong:`param3`,       float,    not used
   :unsupported-strong:`param4`,       float,    not used
   :unsupported-strong:`param5`,       float,    not used
   :unsupported-strong:`param6`,       float,    not used
   :unsupported-strong:`param7`,       float,    not used

**Example**

The example commands below can be copy-pasted into MAVProxy (aka SITL) to test this command.  Before running these commands enter, "module load message"

+------------------------------------------------------+-----------------------------------------------------+
| Example MAVProxy/SITL Command                        | Description                                         |
+======================================================+=====================================================+
| ``message COMMAND_LONG 0 0 176 0 1 6 0 0 0 0 0``     | Copter: change to RTL mode (6)                      |
|                                                      | Plane: change to FBWB mode (6)                      |
|                                                      | Rover: change to Follow mode (6)                    |
+------------------------------------------------------+-----------------------------------------------------+

Set the Flightmode to Loiter, RTL or Land with COMMAND_INT
----------------------------------------------------------

The flight mode may be changed on some vehicle types to Loiter, RTL or Land by sending a `COMMAND_LONG <https://mavlink.io/en/messages/common.html#COMMAND_LONG>`__ with the command field set to one of the following:

- Loiter: `MAV_CMD_NAV_LOITER_UNLIM <https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LOITER_UNLIM>`__
- RTL: `MAV_CMD_NAV_RETURN_TO_LAUNCH <https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_RETURN_TO_LAUNCH>`__
- Land: `MAV_CMD_NAV_LAND <https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_LAND>`__ or `MAV_CMD_NAV_VTOL_LAND <https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_VTOL_LAND>`__

.. csv-table::
   :header: "Command Field", "Type", "Description"
   :widths: auto

   **target_system**,                  uint8_t,  System ID of flight controller or just 0
   **target_component**,               uint8_t,  Component ID of flight controller or just 0
   **command**,                        uint16_t, "MAV_CMD_NAV_LOITER_UNLIM=17, MAV_CMD_NAV_RETURN_TO_LAUNCH=20, MAV_CMD_NAV_LAND=21 or MAV_CMD_NAV_VTOL_LAND=85"
   :unsupported-strong:`confirmation`, uint8_t,  0
   :unsupported-strong:`param1`,       float,    not used
   :unsupported-strong:`param2`,       float,    not used
   :unsupported-strong:`param3`,       float,    not used
   :unsupported-strong:`param4`,       float,    not used
   :unsupported-strong:`param5`,       float,    not used
   :unsupported-strong:`param6`,       float,    not used
   :unsupported-strong:`param7`,       float,    not used

**Example**

The example commands below can be copy-pasted into MAVProxy (aka SITL) to test this command.  Before running these commands enter, "module load message"

+-------------------------------------------------+------------------------------------------+
| Example MAVProxy/SITL Command                   | Description                              |
+=================================================+==========================================+
| ``message COMMAND_LONG 0 0 17 0 0 0 0 0 0 0 0`` | Copter, Plane: change to Loiter mode     |
+-------------------------------------------------+------------------------------------------+
| ``message COMMAND_LONG 0 0 20 0 0 0 0 0 0 0 0`` | Copter, Plane, Rover: change to RTL mode |
+-------------------------------------------------+------------------------------------------+
| ``message COMMAND_LONG 0 0 21 0 0 0 0 0 0 0 0`` | Copter: change to Land mode              |
+-------------------------------------------------+------------------------------------------+
| ``message COMMAND_LONG 0 0 85 0 0 0 0 0 0 0 0`` | Copter: change to Land mode              |
+-------------------------------------------------+------------------------------------------+
