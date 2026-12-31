.. _common-mavlink-over-can-ethernet:

============================
MAVLink Over CAN to Ethernet
============================

This page explains how to connect a ground station or a companion computer to the autopilot over Ethernet with a :ref:`CubePilot CubeNode ETH <common-cubepilot-cubenodeeth>` that is connected to the autopilot with only a CAN cable. The autopilot needs no Ethernet port and no free serial port, and most autopilots need no custom firmware.

.. figure:: ../../../images/mavlink_over_can_ethernet.png
    :target: ../_images/mavlink_over_can_ethernet.png

    The main settings of this page. Settings with the same number belong together.

.. note::

    The CubeNode ETH needs AP_Periph firmware 4.8 or later. Earlier versions can be set up in the same way, but they do not pass any data on and do not report an error. The autopilot needs ArduPilot 4.5 or later.

How it Works
============

The autopilot gets an additional serial port that exists only on the CAN bus (see :ref:`DroneCAN Serial PassThrough <common-dronecan-serial>`) and uses it for MAVLink. The CubeNode ETH sends everything that arrives for this port out through one of its network ports, and passes the replies back to the autopilot. For the autopilot this is one more telemetry port, and for the ground station it is a normal UDP or TCP connection.

The other way to connect a CubeNode ETH is :ref:`PPP <ppp-config>` over one of the autopilot's serial ports:

.. list-table::
    :header-rows: 1
    :widths: 24 38 38

    * -
      - MAVLink over CAN (this page)
      - PPP over a serial port
    * - Connection to the autopilot
      - CAN
      - A serial port, preferably with flow control
    * - Autopilot
      - Any autopilot with a CAN port and more than 1 MB of flash
      - H7 autopilots. The released firmware of the Cube Orange+ includes PPP (ArduPilot 4.6 or later). Most others need a custom firmware that includes it
    * - What it can be used for
      - MAVLink only: telemetry, parameters, missions, file transfer, log download (with limits, see `Things to Know`_)
      - All of :ref:`ArduPilot's networking <common-network>`, for example Ethernet gimbals and cameras
    * - Speed
      - In tests with Plane and a 1 Mbit/s CAN bus, 27 kB/s for a log and up to 34 kB/s for a file
      - Much faster, up to the 12.5 MBaud of the serial port

What You Need
=============

- An autopilot with a CAN port and ArduPilot 4.5 or later. The firmware of autopilots with 1 MB of flash does not include serial ports over CAN. They can be added with the `Custom Firmware Build Server <https://custom.ardupilot.org/>`__ (option "Enable DroneCAN virtual serial ports").
- A CubeNode ETH, a CAN cable that fits both devices, and an Ethernet cable for the 5-pin connector of the CubeNode ETH.
- A PC with Mission Planner 1.3.83 or later, and with an Ethernet port or a USB to Ethernet adapter.

Step 1: Connect the Hardware
============================

#. Connect the CAN port of the CubeNode ETH to a CAN port of the autopilot. This cable also powers the CubeNode ETH. Its UART connection is not used.
#. Connect the Ethernet port of the CubeNode ETH to the PC or to an Ethernet switch. The pins of the 5-pin connector are shown on the :ref:`CubeNode ETH page <common-cubepilot-cubenodeeth>`. If you make this cable yourself: on the RJ45 plug, pins 1 and 2 are one pair, and pins 3 and 6 are the other one. The Ethernet ports of most PCs work with a straight cable and with a crossed one.
#. Connect the autopilot to Mission Planner with a USB cable. This connection is needed for the setup only. A telemetry radio is too slow for the firmware update in step 4.

Step 2: Set Up CAN on the Autopilot
===================================

These parameters are on the autopilot. In Mission Planner they are in **Config**, **Full Parameter List**. If the autopilot already uses other CAN devices, read the note at the end of this step first.

#. If the CubeNode ETH is connected to the autopilot's CAN1 port, set :ref:`CAN_P1_DRIVER <CAN_P1_DRIVER>` = 1. If it is connected to CAN2, set :ref:`CAN_P2_DRIVER <CAN_P2_DRIVER>` = 1.
#. Check that :ref:`CAN_D1_PROTOCOL <CAN_D1_PROTOCOL>` = 1 (DroneCAN, the default).
#. Press **Write Params**.
#. Reboot the autopilot: open **Data**, select the **Actions** tab, select **Preflight_Reboot_Shutdown** in the list and press **Do Action**. Mission Planner connects again by itself after a few seconds. If it does not, or if it loses the connection again, press **Connect**.

Mission Planner shows several message boxes during these steps, for example "Raw Param Warning", "Confirm Parameter Changes" and "Reboot Required". Answer them with **OK** or **Yes**. This page only mentions the boxes that need another answer.

.. note::

    The number in ``CAN_D1_...`` is the number of the driver and not the number of the CAN port. All ``CAN_D1_...`` parameters on this page are correct for both CAN ports as long as the port's ``CAN_Px_DRIVER`` is 1. If it is 2, use the ``CAN_D2_...`` parameters.

    If the autopilot already uses other CAN devices, they must keep their settings. In these two cases, do the following instead of points 1 and 2, and then continue with point 3:

    - The CubeNode ETH is connected to a CAN port with ``CAN_Px_DRIVER`` = 2: leave it at 2, and check that ``CAN_D2_PROTOCOL`` is 1. If it is higher, other devices use driver 2 with another protocol. Do not change it. Connect the CubeNode ETH to the other CAN port and begin this step again.
    - ``CAN_D1_PROTOCOL`` is higher than 1: other devices use driver 1 with another protocol, for example ESCs with PiccoloCAN. Do not change it. Connect the CubeNode ETH to a CAN port that these devices are not connected to, set ``CAN_Px_DRIVER`` of this port to 2, and check that ``CAN_D2_PROTOCOL`` is 1.

Step 3: Find the CubeNode ETH
=============================

#. In Mission Planner, open **Setup**, **Optional Hardware**, **DroneCAN/UAVCAN**.
#. In the list at the top left, select ``MAVLinkCAN1`` (or ``MAVLinkCAN2`` if the CubeNode ETH is connected to CAN2) and press **Connect**.
#. After a few seconds "org.ardupilot.CubeNode-ETH" appears in the table (with some older firmware versions the name is "org.ardupilot.CubePilot-PPPGW"). The other lines are Mission Planner, the autopilot and any other CAN devices.
#. Write down the number in the *ID* column. This is the node ID. It is often 125, and 125 is used in the examples below.
#. Look at the *SW Version* column. It begins with the version of the firmware, 4.8 in the picture. If the version is lower than 4.8, do step 4. If it is 4.8, but the firmware may be from before the release of 4.8, do step 4 as well, because early development versions of 4.8 do not pass any data on. Otherwise continue with step 5.

.. figure:: ../../../images/mavlink_over_can_mp_dronecan.png
    :target: ../_images/mavlink_over_can_mp_dronecan.png

    The CubeNode ETH in Mission Planner's DroneCAN table. Here it is connected to CAN2.

.. _common-mavlink-over-can-ethernet-update:

Step 4: Update the CubeNode ETH
===============================

#. Download ``AP_Periph.bin`` from the `stable folder of the CubeNode ETH <https://firmware.ardupilot.org/AP_Periph/stable/CubeNode-ETH/>`__. The file ``firmware-version.txt`` in the same folder shows its version. If it is still lower than 4.8, look in the `beta folder <https://firmware.ardupilot.org/AP_Periph/beta/CubeNode-ETH/>`__ and then in the `latest folder <https://firmware.ardupilot.org/AP_Periph/latest/CubeNode-ETH/>`__.
#. In the line of the CubeNode ETH, press **Menu** and select **Update**.
#. Mission Planner asks "Do you want to search the internet for an update?". Press **No** and select the downloaded file.
#. Wait until the progress window closes. The file is sent over CAN, and this takes 2 to 3 minutes. Do not disconnect the power during this time.

The CubeNode ETH then restarts by itself and the table shows its new version. Its parameters are kept. If the table still shows a version lower than 4.8, start the update again. If it already showed 4.8 before the update, only the characters after ``4.8.`` change, or nothing if the CubeNode ETH already had the same firmware.

If the update is interrupted, the CubeNode ETH waits in its bootloader, and the table shows the version 2.0.0. Start the update again with the same file. If the CubeNode ETH kept its power, it continues where it was interrupted, otherwise it begins again. If the table then still shows 2.0.0, start the update once more.

Step 5: Set Up the CubeNode ETH
===============================

#. In the line of the CubeNode ETH, press **Menu** and select **Parameters**. A window with the parameters of the CubeNode ETH opens. The autopilot can have parameters with the same names (``NET_...``). They are not used on this page.
#. Set these parameters and press **Write Params**:

   .. list-table::
       :header-rows: 1
       :widths: 25 20 55

       * - Parameter
         - Value
         - Meaning
       * - ``CAN_NODE``
         - 125
         - The node ID from the table. With the default of 0 the autopilot assigns the node ID, and another autopilot can assign a different one.
       * - ``NET_DHCP``
         - 0
         - Use the fixed address below. With the default of 1 the CubeNode ETH asks a DHCP server for an address, and there is none when it is connected directly to a PC.
       * - ``NET_IPADDR0`` to ``NET_IPADDR3``
         - 192, 168, 144, 14
         - The address of the CubeNode ETH (default). If it is connected to an existing network, use a free address of that network.
       * - ``NET_P1_TYPE``
         - 2
         - Network port 1 is a UDP server: it waits for the ground station.

#. Press **Refresh Params**, and press **OK** in the box with the title "Error": it only asks you not to do this in flight. The other ``NET_P1_...`` parameters are shown now.
#. Set ``NET_P1_PORT`` = 14550 and press **Write Params**.
#. Press **Refresh Params** once more and check the values. Mission Planner also reports success when the CubeNode ETH has not received a value.
#. Close the window, press **Menu** again and select **Restart**.

.. figure:: ../../../images/mavlink_over_can_mp_node_params.png
    :target: ../_images/mavlink_over_can_mp_node_params.png

    The parameters of the CubeNode ETH that are used on this page. The window shows all of its parameters.

Leave ``NET_ENABLE``, ``NET_OPTIONS`` and ``NET_P1_PROTOCOL`` at their defaults. ``NET_P1_PROTOCOL`` stays at 0 because the CubeNode ETH only passes the data on (see `Things to Know`_).

Step 6: Set Up the Serial Port Over CAN
=======================================

These parameters are on the autopilot again (**Config**, **Full Parameter List**). If the CubeNode ETH is connected to a CAN port with ``CAN_Px_DRIVER`` = 2 (see the note in step 2), use the ``CAN_D2_...`` parameters here instead of the ``CAN_D1_...`` parameters.

#. Set :ref:`CAN_D1_UC_SER_EN <CAN_D1_UC_SER_EN>` = 1 and press **Write Params**. Mission Planner then reads all parameters again, because there are new ones now: the ``CAN_D1_UC_S1_...`` parameters. If they are not shown, press **Refresh Params**. The autopilot does not have to be rebooted yet.
#. Set these parameters and press **Write Params**:

   .. list-table::
       :header-rows: 1
       :widths: 30 15 55

       * - Parameter
         - Value
         - Meaning
       * - :ref:`CAN_D1_UC_S1_NOD <CAN_D1_UC_S1_NOD>`
         - 125
         - The node ID of the CubeNode ETH.
       * - :ref:`CAN_D1_UC_S1_IDX <CAN_D1_UC_S1_IDX>`
         - 11
         - The port of the CubeNode ETH: 11 is ``NET_P1``.
       * - :ref:`CAN_D1_UC_S1_PRO <CAN_D1_UC_S1_PRO>`
         - 2
         - MAVLink2.
       * - :ref:`CAN_D1_UC_S1_BD <CAN_D1_UC_S1_BD>`
         - 460800
         - This is not a real speed, because the data does not go over a serial line. ArduPilot 4.6 and later use the value to decide how fast they send files. In a test this was 12.5 kB/s with 460800, but only 1.7 kB/s with the default of 57600. For higher values see `Make File Transfers Faster`_.

#. Reboot the autopilot as in step 2.

``CAN_D1_UC_S1_IDX`` can have these values:

.. list-table::
    :header-rows: 1
    :widths: 25 75

    * - Value
      - Port of the CubeNode ETH
    * - 0, 1, ...
      - Its serial ports, ``SERIAL0``, ``SERIAL1``, ...
    * - 11
      - ``NET_P1``
    * - 12
      - ``NET_P2``
    * - 13
      - ``NET_P3``
    * - 14
      - ``NET_P4``

Step 7: Connect the Ground Station
==================================

#. Give the Ethernet adapter of the PC a fixed address in the same network. In Windows, press the Windows key and R, enter ``ncpa.cpl``, right-click the Ethernet adapter, and select **Properties**, **Internet Protocol Version 4**, **Properties**, **Use the following IP address**. Enter 192.168.144.99 as the address and 255.255.255.0 as the subnet mask. The gateway and the DNS server stay empty.
#. Test the network: open ``http://192.168.144.14`` in a web browser. A page with the title "ArduPilot PPP Gateway" should appear. The CubeNode ETH serves this page itself. It needs neither PPP nor a script on the autopilot.
#. In Mission Planner, press **Disconnect** to end the USB connection.
#. In the list at the top right, select **UDPCl** (not **UDP**) and press **Connect**. Enter 192.168.144.14 as the host and 14550 as the port.

.. figure:: ../../../images/mavlink_over_can_mp_udpcl.png
    :target: ../_images/mavlink_over_can_mp_udpcl.png

    UDPCl is selected at the top right, and Mission Planner asks for the address of the CubeNode ETH.

Mission Planner reads the parameters and shows the vehicle's data as with any other connection. The USB cable is not needed any more, but the autopilot needs its normal power supply.

MAVProxy connects with:

.. code-block:: bash

    mavproxy.py --master=udpout:192.168.144.14:14550

.. note::

    With ``NET_P1_TYPE`` = 2 the ground station has to send first, because the CubeNode ETH learns the address of the ground station from the first packet. Mission Planner and MAVProxy do this. For your own program see `Connect Your Own Program`_.

Things to Know
==============

- The data shares the CAN bus with all other devices on it. Telemetry needs only a small part of the bus, but the download of a log or a file can use most of it. ArduPilot refuses a log download while the vehicle is armed, but it allows file transfers with MAVFTP. If there are ESCs, servos or a GPS on the same CAN bus, do not transfer files in flight. Mission Planner also loads a file with the parameters each time it connects, so connect it before takeoff. The autopilot's other CAN port helps only if it has a driver of its own (if the other devices use driver 1: ``CAN_Px_DRIVER`` = 2 and the ``CAN_D2_...`` parameters, see the note in step 2), because the autopilot sends all data of a driver on all CAN ports of that driver.
- With Copter, Sub and QuadPlanes, do not use the log download of the ground station over this connection. Their loop rate (``SCHED_LOOP_RATE``) is 300 or 400 Hz by default instead of 50 Hz, and they send a log faster than the CAN bus can carry it. In a test with a loop rate of 400 Hz about half of the data was lost, and the ground station has to request it again. Copy the log file from the folder ``APM/LOGS`` of the SD card with MAVFTP instead (in Mission Planner: **Config**, **MAVFtp**). With the same loop rate, a file of 0.4 MB arrived complete after 34 seconds. With ArduPilot 4.5 this is much slower, so use the USB connection there.
- The setup on this page has not been tested in flight, and not with ESCs or servos on the same CAN bus.
- Use the USB connection for Mission Planner's **DroneCAN/UAVCAN** page, also for later changes. If you open it over the network connection, the autopilot sends all CAN traffic through this connection, and that includes the traffic of the connection itself. In a test almost no telemetry came through during this time.
- To change parameters of the CubeNode ETH without USB, open its web page (see step 7) and select the **Parameters** tab. Enter the new value and press **Save** in the same line. Then select the **Status** tab, press **Reboot** (not **Reboot for firmware update**) and confirm with **OK**.
- MAVLink over Ethernet is not encrypted. Without :ref:`MAVLink2 signing <common-MAVLink2-signing>`, anybody on the network can control the vehicle. Everybody on the network can also change the parameters of the CubeNode ETH on its web page. To switch this page off, set ``WEB_ENABLE`` = 0 on the CubeNode ETH and restart it.
- With the settings on this page, only MAVLink reaches the autopilot. For an Ethernet gimbal or camera use :ref:`PPP <ppp-config>`.
- Other DroneCAN nodes with Ethernet and AP_Periph 4.8, for example the :ref:`BotBlox DroneNet <common-botblox-dronenet>`, have the same parameters. The steps have been tested with the CubeNode ETH only.

Connect a Second Ground Station
===============================

A network port talks to one ground station at a time. For a second one, use the second serial port over CAN and the second network port:

#. On the CubeNode ETH, set ``NET_P2_TYPE`` = 2 and press **Write Params** and **Refresh Params**. Then set ``NET_P2_PORT`` = 14551 and press **Write Params**.
#. On the autopilot, set :ref:`CAN_D1_UC_S2_NOD <CAN_D1_UC_S2_NOD>` = 125, :ref:`CAN_D1_UC_S2_IDX <CAN_D1_UC_S2_IDX>` = 12, :ref:`CAN_D1_UC_S2_PRO <CAN_D1_UC_S2_PRO>` = 2 and :ref:`CAN_D1_UC_S2_BD <CAN_D1_UC_S2_BD>` = 460800.
#. Restart both. The second ground station connects to port 14551.

Autopilots without Ethernet have room for five MAVLink ports in all with ArduPilot 4.5, and for eight with later versions. Autopilots with 1 MB of flash have room for five with all versions.

Let the CubeNode ETH Start the Connection
=========================================

The CubeNode ETH can also start sending by itself. After a restart of the CubeNode ETH, a PC with Windows then gets the data sooner, in a test after 13 seconds instead of 72 seconds (see the last row of `Troubleshooting`_). The address of the ground station has to be known for this. Set these parameters on the CubeNode ETH and restart it:

- ``NET_P1_TYPE`` = 1 (UDP client)
- ``NET_P1_IP0`` to ``NET_P1_IP3`` = 192, 168, 144, 99 (the address of the ground station)
- ``NET_P1_PORT`` = 14550

In Mission Planner, select **UDP** instead of **UDPCl** and enter the port 14550. The firewall of the PC has to allow incoming connections for Mission Planner, also on public networks, because Windows treats a direct connection to a device as a public network.

The network port can also use TCP: ``NET_P1_TYPE`` = 4 is a TCP server, and in Mission Planner this is **TCP**. ``NET_P1_TYPE`` = 3 is a TCP client, for ground stations that accept TCP connections. Mission Planner does not.

Before you change ``NET_P1_TYPE`` from a client back to a server (2 or 4), set ``NET_P1_IP0`` to ``NET_P1_IP3`` back to 0. With the address of the PC in them, the server starts without an error message, but the ground station cannot reach it.

Connect Your Own Program
========================

Your own program connects to the CubeNode ETH like a ground station. It should send a heartbeat every second. Also note:

- Do not send more than 2 kB without a pause. The receive buffers on the way hold 2 kB, and what does not fit is lost.
- With UDP, do not put more than 300 bytes into one packet, because the CubeNode ETH reads only the first 300 bytes of a packet. A single MAVLink message always fits.
- With UDP, a message from the autopilot can begin in one packet and end in the next one. MAVLink libraries put such messages together. If your program needs whole messages in every packet, set ``NET_P1_PROTOCOL`` = 2. The CubeNode ETH then sends heartbeats of its own, also as system 1 and component 1, whenever the autopilot does not use the port, for example while the autopilot reboots.
- With UDP on Windows, connect the socket to the address of the CubeNode ETH. The data then comes back about 13 seconds after a restart of the CubeNode ETH instead of after more than a minute.

Make File Transfers Faster
==========================

With ArduPilot 4.6 and later, :ref:`CAN_D1_UC_S1_BD <CAN_D1_UC_S1_BD>` on the autopilot sets how fast it sends files with MAVFTP, for example a log file from the SD card. A higher value makes this faster, but it leaves less of the CAN bus for other devices during the transfer. These values were measured with a 1 Mbit/s CAN bus:

.. list-table::
    :header-rows: 1
    :widths: 30 30 40

    * - ``CAN_D1_UC_S1_BD``
      - Speed of the transfer
      - Part of the CAN bus in use
    * - 460800
      - 12.5 kB/s
      - About one third
    * - 921600
      - 24 kB/s
      - About 60 percent
    * - 1500000
      - 34 kB/s
      - More than 80 percent

Do not use a higher value: it gains little, and a transfer then uses more than 90 percent of the bus. A new value takes effect at once, although Mission Planner asks for a reboot. Telemetry and the log download of the ground station do not depend on this parameter.

Set the Telemetry Rates
=======================

Most ground stations request the rates they need when they connect. Mission Planner and MAVProxy do this, so nothing has to be set for them. In Mission Planner the rates are in **Config**, **Planner**, **Telemetry Rates**.

If nothing is requested, for example because a rate in Mission Planner is -1, the autopilot uses the rates that are set for this port. By default Plane and Rover send most messages once per second, Sub sends most messages 2 to 10 times per second, and Copter sends almost only heartbeats. To change this, set the rates in messages per second and reboot the autopilot:

- With ArduPilot 4.7 and later, the parameters are ``MAVn_EXTRA1`` (attitude), ``MAVn_POSITION`` (position) and the others in the :ref:`list of stream rates <mavlink_configuration>`.
- With ArduPilot 4.6 and earlier, they are ``SRn_EXTRA1``, ``SRn_POSITION`` and so on.

To find the number *n* of the port over CAN:

- With ArduPilot 4.8 and later, look at the ``MAVn_DEVID`` parameters: 196614 is ``CAN_D1_UC_S1``, 196870 is ``CAN_D1_UC_S2``, and 196622 is ``CAN_D2_UC_S1``.
- With earlier versions, count the ports of the autopilot that use MAVLink: first the ``SERIALn`` ports beginning with ``SERIAL0``, then the autopilot's own network ports (``NET_P1`` and so on in the parameters of the autopilot, if it has them), then the ports over CAN. For example, if ``SERIAL0``, ``SERIAL1`` and ``SERIAL2`` use MAVLink and no network port of the autopilot does, the first port over CAN is the fourth one. It has the ``MAV4_...`` parameters in 4.7, but the ``SR3_...`` parameters in 4.6 and earlier, because these begin with ``SR0_...``.

.. note::

    Plane saves the rates that a ground station requests in these parameters. With ArduPilot 4.7 and later, ``MAVn_OPTIONS`` = 4 makes the port ignore such requests, so that the rates stay as you have set them. If ``MAVn_OPTIONS`` is not 0, other options are already set: keep them and add "Ignore Streamrate" (bit 2).

Troubleshooting
===============

.. list-table::
    :header-rows: 1
    :widths: 35 65

    * - Problem
      - What to check
    * - The CubeNode ETH does not appear in the DroneCAN table
      - - Mission Planner is connected to the autopilot, and ``MAVLinkCAN1`` or ``MAVLinkCAN2`` is selected on the DroneCAN page. Do not use ``SLCAN``: it ends the connection to the autopilot.
        - ``CAN_Px_DRIVER`` of the CAN port that is used is 1 (or 2, see the note in step 2), and the autopilot was rebooted after the change.
        - The CAN cable is plugged in at both ends.
    * - The web page of the CubeNode ETH does not open
      - - Windows shows the Ethernet adapter as connected. If not, check the Ethernet cable and its pins.
        - ``NET_DHCP`` = 0 on the CubeNode ETH, and it was restarted after the change.
        - The first three numbers of the PC's address are the same as on the CubeNode ETH, and the last one is different.
        - After a restart of the CubeNode ETH, wait 20 seconds before you open the page.
    * - The web page opens, but the ground station does not connect
      - - **UDPCl** is selected in Mission Planner, not **UDP**, and the port is the value of ``NET_P1_PORT``.
        - The firmware of the CubeNode ETH is 4.8 or later. Early development versions of 4.8 do not pass the data on either, so update these as well (step 4).
        - On the autopilot, ``CAN_D1_UC_S1_NOD`` is the node ID in the DroneCAN table and ``CAN_D1_UC_S1_IDX`` is 11.
        - On the CubeNode ETH, ``NET_P1_TYPE`` is 2, and ``NET_P1_IP0`` to ``NET_P1_IP3`` are 0.
        - Both devices were restarted after the changes.
        - No other ground station is connected to the same port.
    * - The ground station connects, but shows no attitude, no position and an unknown type of vehicle
      - This is the CubeNode ETH itself. It answers when ``NET_P1_PROTOCOL`` is 1 or 2 and no data comes from the autopilot. Check the ``CAN_D1_UC_...`` parameters on the autopilot.
    * - It worked, and stopped after the autopilot was replaced
      - Do steps 2 and 6 on the new autopilot. If ``CAN_NODE`` of the CubeNode ETH is 0, its node ID can also be different now.
    * - The data comes only once per second, or only heartbeats come
      - The ground station does not request any rates, see `Set the Telemetry Rates`_.
    * - After a restart of the CubeNode ETH it takes more than a minute until the data comes back
      - This is normal when a PC with Windows is connected directly to the CubeNode ETH and also to another network, for example to Wi-Fi. While the CubeNode ETH starts, it does not answer. Windows then sends the packets to the other network, and tries the cable again only after a minute. The data comes back by itself, and connecting again does not make this faster. To avoid the wait, disconnect the ground station before the restart and connect again 20 seconds later, or let the CubeNode ETH start the connection (see `Let the CubeNode ETH Start the Connection`_).

To see what the CubeNode ETH reports, set :ref:`CAN_LOGLEVEL <CAN_LOGLEVEL>` = 3 on the autopilot and restart the CubeNode ETH. Its messages then appear in the ground station's *Messages* tab, for example "CAN[125] UDP[21]: bound to 0.0.0.0:14550". In these messages, 21 is ``NET_P1``. If "UDP[21]: connected to 192.168.144.99:..." appears, the packets of the ground station reach the CubeNode ETH, and the fault is on the CAN side: check the ``CAN_D1_UC_...`` parameters. Messages about PPP can be ignored, because PPP is not used here.
