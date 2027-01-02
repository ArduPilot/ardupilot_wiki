.. _common-MAVLink2-signing:

================
MAVLink2 Signing
================

ArduPilot and Mission Planner have the ability to add security to over-the-air MAVLink transmissions by adding packet signing using an encrypted key. This does NOT encrypt the data, just merely controls if the autopilot will respond to MAVLink commands or not.

When active in the autopilot, any non-USB serial port can be configured only to respond to MAVLink command requests from Mission Planner if they contain the passkey. This prevents other Ground Control Stations (GCS) that do not know the passkey from reading or writing parameters and sending commands. Something that is possible otherwise.

Telemetry downlink data is unaffected.

USB connections are unaffected, allowing full connection to an autopilot using an unknown passkey and allowing the user to erase (disable signing) or change the passkey it uses.

.. warning::

   Dataflash logs and crash dumps can contain the signing key. The ground station's telemetry log (tlog) can contain it too, if the key was set during that session, even over USB. Anyone who has the key, and can reach the vehicle's MAVLink connection, can send it signed commands.

   Do not share dataflash logs or crash dumps made while a signing key was configured, or at any time after that. The only exception is a dataflash log from ArduPilot 4.8 or later that passes every check in :ref:`Logging the Signing Key <common-MAVLink2-signing-key-logs>`. Do not share telemetry logs from a session in which you set the key, or downloaded such a log or crash dump over MAVLink. If you have already shared one, set a new signing key over USB, not over a radio link, because the key is sent unencrypted.

Configuration
=============

- Make sure the telemetry port protocol is set to option = 2 (MAVLink2). Communication with any serial port using MAVLink 1 is not protected.

- In Mission Planner, connect the autopilot, use the SETUP menu  and the Advanced submenu, and press "Mavlink Signing"

.. image:: ../../../images/signing.jpg
    :target: ../_images/signing.jpg

The dialog will show a list of all the passkeys already setup for Mission Planner. 

- This dialog can be used to create new keys using the ``ADD`` button.A key may be removed from the list by selecting and pressing delete on the PC and then the ``SAVE`` button5350. You can also do this while unconnected.

- To setup the autopilot to use a key from the list, press the ``USE`` button on a key while connected.

You can check if the link is now signing by clicking "Stats..." under the comm port drop down box used for selecting which port to connect.

- To remove and disable signing for a connected autopilot, press the ``Disable Signing`` button.

Use
===

Once the autopilot is using signing, USB connections are unaffected, but any link via a SERIAL port using MAVLink2 protocol will only respond to MAVLink commands if they are signed with the key the autopilot is using. But links will still receive telemetry updates even if they are not using signing with the active key.

When you connect Mission Planner over a link that is signing, it will see if it has the correct key stored in its keys table that you would have setup previously. If it does, the connection will use that key and commands will be acted upon by the autopilot, including parameter download at connection. If you connect, but parameter download does not occur, then the key was not present. Add the key, and re-connect.

.. note:

   In simulation, port 5760 effectively functions as your "USB" port.  This is also the port that ``sim_vehicle.py``'s MAVProxy connects to.  If you forward traffic from this MAVProxy (eg. via "output add") then it will also bypass ArduPilot's MAVLink2-signature checking code.   If you want to test MAVLink signature-checking is functional connect to TCP port 5762 instead.

.. _common-MAVLink2-signing-key-logs:

Logging the Signing Key
=======================

Before ArduPilot 4.8, the autopilot's storage (``@SYS/storage.bin``) can be copied into the dataflash log when arming, or trying to arm. If signing is set up, that copy includes the signing key.

From ArduPilot 4.8, firmware that has the ``LOG_OPTIONS`` parameter only does this if bit 0 of it is set. It is not set by default. A change to it takes effect at the next arming attempt.

If signing is, or ever was, set up, do not share a dataflash log if any of these are true, or if you are not sure:

- The log was recorded by firmware older than 4.8, or by a 4.8 development build without the ``LOG_OPTIONS`` parameter. Updating does not remove the key from logs already saved.
- Bit 0 of ``LOG_OPTIONS`` was set at any time between the autopilot starting up and the end of the log. Clearing it does not stop a copy that has already started, and the rest of that copy can end up in the next log.
- There was a crash dump on the autopilot or its SD card at any time between the autopilot starting up and the end of the log. Crash dumps can be copied into the log too, and can include the key whatever ``LOG_OPTIONS`` is set to.
- At any time between the autopilot starting up and the end of the log, there was a Lua script on the autopilot that contained the key, or that wrote the key or any files to the log. Scripts are also copied into the log by default.

Never share the crash dump file itself.

[copywiki destination="plane,copter,rover,sub,blimp,planner,dev"]
