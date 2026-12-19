.. _code-overview-adding-a-new-mavlink-message:

============================
Adding a new MAVLink Message
============================

ArduPilot talks to ground stations (Mission Planner, QGroundControl, MAVProxy, etc.) and
companion computers using the `MAVLink protocol <https://mavlink.io/en/>`__. This page shows
how to add your own message: define it in a dialect file, build it into the firmware, send
or receive it from a Lua script or from C++, and decode it on the ground.

The firmware, Lua, C++, pymavlink and MAVProxy steps below were tested on Ubuntu 24.04 with
ArduCopter SITL. If you can build and run :ref:`SITL <sitl-simulator-software-in-the-loop>`,
you can follow this page.

.. note::

   Both ends must be built from the same message definition. Each message has a checksum
   seed (CRC_EXTRA) calculated from its name and each field's type, name and array length.
   If the sender and receiver were built from different versions of the message and its
   CRC_EXTRA differs, the receiver discards every frame of it, and MAVProxy shows no error by
   default. See
   :ref:`Keeping both ends in step <adding-mavlink-message-in-step>` below.

Do you need a new message?
==========================

Check the `existing messages <https://mavlink.io/en/messages/common.html>`__ first. For a few
values sent to a ground station for display or logging, `NAMED_VALUE_FLOAT
<https://mavlink.io/en/messages/common.html#NAMED_VALUE_FLOAT>`__ or `DEBUG_VECT
<https://mavlink.io/en/messages/common.html#DEBUG_VECT>`__ need no new definition; a Lua
script can send a named float with ``gcs:send_named_float(name, value)``.

Add a new message when you need several values sent together, with their own names and
types, or a message the ground station sends to the vehicle.

Step 1: Write a dialect file
============================

Put your messages in a dialect file of their own rather than editing ``common.xml`` or
``ardupilotmega.xml``. That keeps your change in one file, and keeps it separate from
upstream updates to those files.

Create ``modules/mavlink/message_definitions/v1.0/my_dialect.xml``:

.. code-block:: xml

   <?xml version="1.0"?>
   <mavlink>
     <include>common.xml</include>
     <messages>
       <message id="44000" name="MY_SENSOR">
         <description>Reading from a custom sensor.</description>
         <field type="uint32_t" name="time_boot_ms" units="ms">Time since boot.</field>
         <field type="float" name="temperature" units="degC">Temperature.</field>
         <field type="uint16_t" name="status">Sensor status flags.</field>
       </message>
       <message id="44001" name="MY_SENSOR_CONFIG">
         <description>Set how often MY_SENSOR is sent.</description>
         <field type="uint8_t" name="target_system">System ID.</field>
         <field type="uint8_t" name="target_component">Component ID.</field>
         <field type="float" name="rate_hz" units="Hz">Send rate; 0 stops it.</field>
       </message>
     </messages>
   </mavlink>

ArduPilot generates its MAVLink code from ``all.xml``, so add your dialect to it. In
``modules/mavlink/message_definitions/v1.0/all.xml``, add a line after the other
``<include>`` lines:

.. code-block:: xml

   <include>my_dialect.xml</include>

**Choosing message IDs:** every message ID and name must be unique across all the dialects
in ``all.xml``. The comments in ``all.xml`` list the ID ranges given to several dialects,
and the range that will be handed out next. Pick IDs that no dialect uses and that are outside
those ranges (44000 and 44001 above were outside every listed range when this page was
written). If an ID is
taken, the build stops with an error such as::

   ERROR: Duplicate message id 30 for MY_SENSOR (.../my_dialect.xml:5) also used by ATTITUDE (.../common.xml:5295)

If your message would be useful to others, propose it to the
`MAVLink project <https://github.com/mavlink/mavlink>`__ instead, which also allocates
ID ranges for dialects.

.. note::

   MAVLink 1 only carries message IDs up to 255, so these messages need MAVLink 2.
   ArduPilot's MAVLink ports use MAVLink 2 by default (``SERIALn_PROTOCOL`` = 2).

Step 2: Build
=============

Build as usual, for example ``./waf copter``. The MAVLink C headers are generated first,
into ``build/<board>/libraries/GCS_MAVLink/include/mavlink/v2.0/``, with a folder for your
dialect (``my_dialect/mavlink_msg_my_sensor.h`` and so on).

The firmware can only send messages it was built with. This includes Lua scripts:
``mavlink:send_chan`` refuses a message ID the firmware doesn't know. Receiving one in Lua
is not dependable either: such frames do reach scripts, but MAVLink 2 senders trim trailing
zero bytes and the firmware only restores them for messages it knows, so the trimmed fields
hold leftovers from an earlier frame. Rebuild the firmware with your dialect.

Step 3a: Send and receive it from a Lua script
==============================================

A :ref:`Lua script <copter:common-lua-scripts>` can send and receive your messages without
any more C++ changes. The script needs a small Lua module for each message it uses.
Generate them with pymavlink's ``mavgen`` (see
``libraries/AP_Scripting/modules/MAVLink/Readme.md``). The output folder must be inside a
folder called ``modules``:

::

    cd ardupilot/modules/mavlink
    python3 ./pymavlink/tools/mavgen.py --lang Lua ./message_definitions/v1.0/all.xml --out /tmp/mavlink_lua/modules/MAVLink --wire-protocol 2.0

This writes a module for every message. Copy ``mavlink_msgs.lua`` and the modules for your
messages (``mavlink_msg_MY_SENSOR.lua``, ``mavlink_msg_MY_SENSOR_CONFIG.lua``) to
``scripts/modules/MAVLink/`` next to your script: on the SD card (``APM/scripts/``) or, in
SITL, the ``scripts`` folder in the directory SITL runs in. Each module holds the message's
CRC_EXTRA, so regenerate it whenever you change the message.

This script sends ``MY_SENSOR`` on one MAVLink channel, and changes its rate when a
ground station sends ``MY_SENSOR_CONFIG``. Channel 0 is the first MAVLink port (in SITL, the
TCP port 5760 that MAVProxy connects to):

.. code-block:: lua

   local mavlink_msgs = require("MAVLink/mavlink_msgs")

   local MY_SENSOR_CONFIG_ID = mavlink_msgs.get_msgid("MY_SENSOR_CONFIG")
   local msg_map = {}
   msg_map[MY_SENSOR_CONFIG_ID] = "MY_SENSOR_CONFIG"

   mavlink:init(4, 1)
   mavlink:register_rx_msgid(MY_SENSOR_CONFIG_ID)

   local MY_SENSOR_CHAN = 0  -- MAVLink channel to send on
   local rate_hz = 1
   local last_send_ms = 0

   local function send_my_sensor()
       local msg = {
           time_boot_ms = millis():toint(),
           temperature = 21.5,  -- replace with your sensor reading
           status = 0,
       }
       mavlink:send_chan(MY_SENSOR_CHAN, mavlink_msgs.encode("MY_SENSOR", msg))
   end

   local function update()
       local raw = mavlink:receive_chan()
       if raw then
           local m = mavlink_msgs.decode(raw, msg_map)
           if m and m.msgid == MY_SENSOR_CONFIG_ID then
               rate_hz = m.rate_hz
               gcs:send_text(6, string.format("MY_SENSOR rate %.1f Hz", rate_hz))
           end
       end
       local now = millis():toint()
       if rate_hz > 0 and now - last_send_ms >= 1000 / rate_hz then
           last_send_ms = now
           send_my_sensor()
       end
       return update, 20
   end

   return update()

Set ``SCR_ENABLE`` to 1 and reboot. ``libraries/AP_Scripting/examples/MAVLink_Commands.lua``
shows the same pattern for receiving commands.

To send on more than one channel, call ``send_chan`` once for each channel. It returns
``nil`` for a channel with no MAVLink port, and raises an error for a channel number above
the board's limit, which stops the script.

All scripts share one MAVLink receive queue: the first script to call ``mavlink:init`` sets
its size and the number of message IDs that can be registered. This example assumes it is
the only script receiving MAVLink messages.

Step 3b: Send and receive it from C++
=====================================

To handle a message in the vehicle code, add a case to the vehicle's ``handle_message()``,
for example ``GCS_MAVLINK_Copter::handle_message()`` in
`GCS_MAVLink_Copter.cpp <https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/GCS_MAVLink_Copter.cpp>`__,
or to ``GCS_MAVLINK::handle_message()`` in
`libraries/GCS_MAVLink/GCS_Common.cpp <https://github.com/ArduPilot/ardupilot/blob/master/libraries/GCS_MAVLink/GCS_Common.cpp>`__
for all vehicles:

.. code-block:: cpp

   case MAVLINK_MSG_ID_MY_SENSOR_CONFIG: {
       mavlink_my_sensor_config_t packet;
       mavlink_msg_my_sensor_config_decode(&msg, &packet);
       // packet.rate_hz is now set; act on it here
       break;
   }

To send a message from a ``GCS_MAVLINK`` method, check there is room on the channel first:

.. code-block:: cpp

   if (HAVE_PAYLOAD_SPACE(chan, MY_SENSOR)) {
       mavlink_msg_my_sensor_send(chan, AP_HAL::millis(), temperature, status);
   }

Messages sent regularly are usually added to ``ap_message`` in
``libraries/GCS_MAVLink/ap_message.h`` and sent from ``try_send_message()``. To make one
follow the stream rates, also add it to one of the ``STREAM_*_msgs[]`` arrays in
``libraries/GCS_MAVLink/GCS_MAVLink_Parameters.cpp``. For ground stations to be able to
request it with ``SET_MESSAGE_INTERVAL``, add it to ``mavlink_id_to_ap_message_id()`` in
``GCS_Common.cpp``. Look at how an existing message is handled in each place and do the
same.

A new mission command
---------------------

To add a mission command (for example a ``MAV_CMD_NAV_TRICK`` that performs a flip during an
AUTO mission), add an entry to the ``MAV_CMD`` enum in your dialect, similar to
`MAV_CMD_NAV_WAYPOINT <https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_WAYPOINT>`__.
Then, for Copter:

-  Extend ``AP_Mission::mavlink_int_to_mission_cmd()`` and
   ``AP_Mission::mission_cmd_to_mavlink_int()`` in
   `AP_Mission <https://github.com/ArduPilot/ardupilot/tree/master/libraries/AP_Mission>`__
   to convert the command to and from an ``AP_Mission::Mission_Command``.
-  Add a case to ``ModeAuto::start_command()`` and ``ModeAuto::verify_command()`` in
   `mode_auto.cpp <https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/mode_auto.cpp>`__.
   ``start_command()`` is called once when the command starts; ``verify_command()`` is
   called repeatedly until it returns true, which moves the mission on to the next command.
-  A new NAV command's ID will be above ``MAV_CMD_NAV_LAST`` (95), so add it to
   ``AP_Mission::is_nav_cmd()``. Otherwise the mission treats it as a DO command and moves
   on to the next waypoint while it is still running.
-  Give the command a short name in ``AP_Mission::Mission_Command::type()``. The mission
   prints it when the command starts; without one, SITL stops with "Mission command with ID
   N has no string", and other boards print ``?``.

A Lua script can run a mission step without C++ changes, using a ``MAV_CMD_NAV_SCRIPT_TIME``
mission item and ``vehicle:nav_script_time()``: see ``copter-nav-script-time.lua`` in the
scripting examples. (``MAVLink_Commands.lua`` handles a command sent directly with
``COMMAND_LONG``; that doesn't make a new mission item run in AUTO.)

Step 4: Decode it on the ground
===============================

Ground stations and companion computers decode a message only if they were built with its
definition too.

**pymavlink and MAVProxy:** install pymavlink from ArduPilot's tree, in the same Python
environment as MAVProxy (``Tools/environment_install/install-prereqs-ubuntu.sh`` creates a
venv on recent Ubuntu releases, where ``sudo pip install`` is refused with
``externally-managed-environment``):

::

    cd ardupilot/modules/mavlink/pymavlink
    unset MAVLINK_DIALECT
    python3 -m pip install .

This generates pymavlink from the XML files in ``modules/mavlink/message_definitions``,
including your dialect. (If ``MAVLINK_DIALECT`` is set during the install, pymavlink's
``setup.py`` generates only the dialects it matches, so a value such as ``ardupilotmega``
leaves ``all`` without your messages.)
Repeat this step whenever you change the dialect, then restart MAVProxy: it loads the
dialect when it starts, so a session already running keeps showing ``UNKNOWN_44000``.

Your messages are in pymavlink's ``all`` dialect, not in ``ardupilotmega``. MAVProxy uses
``all`` by default, so ``watch MY_SENSOR`` in MAVProxy prints them. pymavlink 2.4.50 and
later also default to ``all``, but earlier releases default to ``ardupilotmega``, and the
``MAVLINK_DIALECT`` environment variable overrides the default. Passing ``dialect="all"``
works whichever default applies. This example listens on UDP port 14550, where
``sim_vehicle.py`` has MAVProxy forward the vehicle's messages. (SITL's TCP port 5760 takes one client at a time, and
MAVProxy is already using it; to connect there directly, start SITL with
``sim_vehicle.py --no-mavproxy``.) Under WSL2, ``sim_vehicle.py`` sends this output to the
Windows host instead of 127.0.0.1; start it with ``--no-wsl2-network``, or run
``output add 127.0.0.1:14550`` in MAVProxy.

.. code-block:: python

   import os
   os.environ["MAVLINK20"] = "1"
   from pymavlink import mavutil

   conn = mavutil.mavlink_connection("udpin:127.0.0.1:14550", dialect="all")
   if conn.wait_heartbeat(timeout=10) is None:
       raise SystemExit("no heartbeat on UDP 14550")
   conn.mav.my_sensor_config_send(1, 1, 5.0)
   print(conn.recv_match(type="MY_SENSOR", blocking=True, timeout=10))

To act on the message in MAVProxy, write a module. Save this as ``mavproxy_mysensor.py`` in
MAVProxy's modules folder (``python3 -c "import MAVProxy.modules, os;
print(os.path.dirname(MAVProxy.modules.__file__))"`` prints it), then run
``module load mysensor``:

.. code-block:: python

   '''Print MY_SENSOR messages'''

   from MAVProxy.modules.lib import mp_module


   class MySensorModule(mp_module.MPModule):
       def __init__(self, mpstate):
           super(MySensorModule, self).__init__(mpstate, "mysensor", "MY_SENSOR printer")

       def mavlink_packet(self, m):
           '''handle a MAVLink packet'''
           if m.get_type() == 'MY_SENSOR':
               print("MY_SENSOR temperature %.1f degC, status %u" % (m.temperature, m.status))


   def init(mpstate):
       '''initialise module'''
       return MySensorModule(mpstate)

**Mission Planner** decodes messages using ``ExtLibs/Mavlink/Mavlink.cs`` in its source,
which ``regenerate.bat`` in the same folder generates from
``ExtLibs/Mavlink/message_definitions/all.xml``. Add your dialect there the same way as in
Step 1, regenerate, and rebuild Mission Planner.

**QGroundControl** is built from the MAVLink repository given by the CMake options
``QGC_MAVLINK_GIT_REPO`` and ``QGC_MAVLINK_GIT_TAG``, using the ``all`` dialect. Point them
at a copy of the repository that includes your dialect in ``all.xml``, and rebuild.

.. _adding-mavlink-message-in-step:

Keeping both ends in step
=========================

A message's CRC_EXTRA comes from its name and each field's type, name and array length, in
the order the fields are sent. Changing any of these usually gives a different CRC_EXTRA (it
is only 8 bits, so occasionally it doesn't), and a receiver built from the old definition
discards every frame of that message. MAVProxy shows no error by default, and other
messages keep arriving, so it looks like the message is never sent. pymavlink returns these
frames as ``BAD_DATA`` with "invalid MAVLink CRC", and MAVProxy shows them with
``--show-errors``, which helps to spot the problem. For example, a ground station built
with ``temperature`` renamed to ``temp_c`` received none of the ``MY_SENSOR`` messages the
vehicle sent, while all other messages arrived normally.

- After any change to a message, rebuild everything that uses it: the firmware, the Lua
  modules, pymavlink and the ground stations.
- To add fields without breaking old receivers, add them at the end of the message after an
  ``<extensions/>`` tag. Extension fields are not part of CRC_EXTRA.
- Changing a field's description or units does not change CRC_EXTRA.

Contributing back
=================

Consider contributing your code back to the main code base. Discuss it with other developers
on `Discord <https://ardupilot.org/discord>`__ and/or
:ref:`raise a pull request <submitting-patches-back-to-master>`.

The XML files are in the ``modules/mavlink`` submodule, so changes to them need their own
pull request to `ArduPilot/mavlink <https://github.com/ArduPilot/mavlink>`__, separate from
the one with the vehicle code.
