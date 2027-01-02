.. _ros2-interfaces:

=================
ROS 2 Interfaces
=================

The purpose of this page is to document all the ROS 2 interfaces available in ArduPilot.
Content is organized by functional area the data is used.

.. note:: DDS update rates are constrained by :ref:`SCHED_LOOP_RATE<copter:SCHED_LOOP_RATE>`, which is typically 400Hz for copter and 50Hz for other vehicles. For example, if you have a topic that is published at 100Hz, but the ``SCHED_LOOP_RATE`` is 50Hz, then the topic will be published at 100Hz, but the data will only be updated at 50Hz. Ensure that your ``SCHED_LOOP_RATE`` is high enough to support the update rates you need for your application.

Sensors
=======

ArduPilot exposes "sensor" type data over DDS, that usually corresponds to a physical component, or some filtered version of it.

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Topic Name
     - Topic Type
     - Description
     - Default Frequency
   * - ap/navsat/navsat0
     - sensor_msgs/msg/NavSatFix
     - This is the reported GPS sensor position from the GPS subsystem. TODO It will include a frame ID as instance number
     - GPS-driven
   * - ap/battery
     - sensor_msgs/msg/BatteryState
     - This sends the battery state for each enabled battery. The battery instance is available in the frame ID. Each enabled battery will be have data published.
     - 1 Hz
   * - ap/imu/experimental/data
     - sensor_msgs/msg/IMU
     - This is the high rate IMU data from the IMU that is currently used in the EKF.
     - 200 Hz
   * - ap/airspeed
     - geometry_msgs/msg/Vector3Stamped
     - This is the 3D airspeed estimate of the vehicle in body frame.
     - 30 Hz

Pose, Rates, and Coordinates
============================

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Topic Name
     - Topic Type
     - Description
     - Frequency
   * - ap/gps_global_origin/filtered
     - geographic_msgs/msg/GeoPointStamped
     - This is the filtered AHRS's inertial navigation origin. This is NOT the same ask the HOME location.
     - 1 Hz
   * - ap/twist/filtered
     - geometry_msgs/msg/TwistStamped
     - This is the filtered AHRS's velocity in the local ENU frame relative to home.
     - 30 Hz
   * - ap/pose/filtered
     - geometry_msgs/msg/PoseStamped
     - This is the filtered AHRS's pose in the local ENU frame relative to home.
     - 30 Hz
   * - ap/geopose/filtered
     - geographic_msgs/msg/GeoPoseStamped
     - This is the filtered AHRS's pose (position+orientation) in global coordinates
     - 30 Hz
   * - ap/tf_static
     - tf2_msgs/msg/TFMessage
     - AP broadcasts its known static transforms on this topic. The transforms include the GPS sensor offsets relative to the vehicle origin.
     - N/A

Time
====

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Topic Name
     - Topic Type
     - Description
     - Frequency
   * - ap/time
     - builtin_interface/msg/Time
     - This sends time from AP's real time clock, or the simulation time if SITL is receiving ``/clock``.
     - 100 Hz
   * - ap/clock
     - rosgraph_msgs/msg/Clock
     - This sends time from AP's real time clock in a format suitable for aligning ROS time of a companion computer, or the simulation time if SITL is receiving ``/clock``.
     - 100 Hz
   * - /clock (subscribed, SITL only)
     - rosgraph_msgs/msg/Clock
     - Simulation clock from the ROS 2 simulation environment. Only subscribed when SITL is started with ``--use_sim_time true``. If received, it is used to timestamp all outgoing DDS topics.
     - \-

Simulation clock synchronisation
--------------------------------

In SITL, ArduPilot subscribes to the ROS 2 simulation ``/clock`` topic (an absolute topic name, not affected by the ``ap/`` prefix or namespacing) so that its DDS topic timestamps match simulation time, as described in the `ROS 2 clock and time design <https://design.ros2.org/articles/clock_and_time.html>`__. Simulators such as Gazebo publish ``/clock`` automatically.

The subscription is only made when SITL is started with ``--use_sim_time true``, which defaults to false. The ardupilot_sitl ROS 2 launch files pass it by default (``use_sim_time:=True``). When starting SITL with sim_vehicle.py, add ``-A "--use_sim_time true"``.

Until the first ``/clock`` message is received, ArduPilot uses its real time clock, or time since boot if the real time clock is not set. Once ``/clock`` has been received, timestamps follow the last received simulation time, and stay at that value if the publisher stops. The time in use is also published on ``ap/clock`` and ``ap/time``.

.. note:: This is available in firmware 4.8 and later, and is only compiled into SITL builds.

Control
=======

The control interfaces are how a companion computer can command the autopilot to move
either it's control surfaces, motors, or tell the autopilot to control to a setpoint position, velocity, acceleration.
Control includes the high level navigation objectives.

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Topic Name
     - Topic Type
     - Description
   * - ap/joy
     - sensor_msgs/msg/Joy
     - Receive joystick commands that override the RC input.
   * - ap/cmd_vel
     - geometry_msgs/msg/TwistStamped
     - Receive REP-147 velocity commands. Some vehicles support body frame while others support earth frame.
   * - ap/cmd_gps_pose
     - ardupilot_msgs/msg/GlobalPosition
     - Receive REP-147 "High level goal". This message is called "GlobalPosition" in REP-147. Consult the source code to determine which fields are supported on which vehicles.

For more information on the high level goal interface,
see the :ref:`Waypoint Goal Interface<ros2-waypoint-goal-interface>` 

Commands
========

ArduPilot exposes service servers for the following purposes:

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Service Name
     - Service Type
     - Description
   * - /ap/arm_motors
     - ardupilot_msgs/srv/ArmMotors
     - Arm or disarm the vehicle
   * - /ap/experimental/takeoff
     - ardupilot_msgs/srv/Takeoff
     - Command a copter to take off
   * - /ap/get_parameters
     - rcl_interfaces/srv/GetParameters
     - Get a parameter; works with "ros2 param get ..."
   * - /ap/mode_switch
     - ardupilot_msgs/srv/ModeSwitch
     - Change the drive/flight mode
   * - /ap/prearm_check
     - std_srvs/srv/Trigger
     - Check if the vehicle can be armed
   * - /ap/set_parameters
     - rcl_interfaces/srv/SetParameters
     - Set a parameter; works with "ros2 param set ..."

After building ``ardupilot_msgs`` and sourcing your workspace, you can inspect the message definitions likes so:

.. code-block:: bash
  
    ros2 interface show ardupilot_msgs/srv/ArmMotors

To check the vehicle can be armed using the ROS 2 CLI:

.. code-block:: bash

    ros2 service call /ap/prearm_check std_srvs/srv/Trigger

To arm the vehicle using the ROS 2 CLI:

.. code-block:: bash
  
    ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors "{arm: true}"


Odometry
========

Ardupilot may not have a good estimate of where it is relative to where it started moving.
A companion computer can interface with sensors that provide odometry, which is the computation of the dynamic transform
from the ``odom`` frame to the ``base_link`` frame. This data is fed into ArduPilot's ``AP_VisualOdom`` library.
This data may come from visual sensors, however other technologies such as radar and lidar can 
also provide odometry data. Regardless of the method of odometry, 
ArduPilot has a single ROS interface to receive it.

This data typically comes from a `TF2 Transform Tree <https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Tf2-Main.html>`_.
For more information on the coordinate systems used, review `ROS REP-105 <https://www.ros.org/reps/rep-0105.html>`_.

.. list-table::
   :header-rows: 1
   :widths: auto

   * - Topic Name
     - Topic Type
     - Description
   * - ap/tf
     - tf2_msgs/msg/TFMessage
     - Receive the odometry dynamic transform on the normal tf2 dynamic transform topic.

.. warning:: 
   Only the dynamic transformations on ``/ap/tf`` that have parent_frame ``odom`` and child_frame ``base_link`` are fed into ``AP_VisualOdom``. 
   Other frame configurations will be gracefully ignored, so feel free to populate this topic with other transforms if that's convenient.

For more information on how to setup ArduPilot with an external odometry source, see the :ref:`cartographer SLAM example<ros2-cartographer-slam>`.

Configuring Interfaces at Compile Time
======================================

ArduPilot strives to only consume the resources it needs.
The DDS interface is no exception.

Every topic and service can be individually enabled or disabled
at compile time. See 
:ref:`common-oem-customizations`.

Refer to the `AP_DDS_Config.h <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_DDS/AP_DDS_config.h>`_
file on what is exposed.

Additionally, publish rates form ArduPilot also all individually configurable at compile time.

When deploying ArduPilot on a resource constrained autopilot, developers
can disable interfaces they do not use and tune data rates to only
what their applications need.

Adding New Interfaces
=====================

ArduPilot's DDS interface is designed to be extensible.
Interfaces for pub/sub and services are easily added.

If the interfaces are generic, consider contributing them to ArduPilot.
Custom application-specific interfaces are also easy to add and maintain
on private forks of ArduPilot.

Interfaces that use custom messages that aren't already used commonly in
the ROS 2 ecosystem are typically added with an ``experimental`` designator.


Namespacing and Multi-Vehicle Support
=====================================

By default, all ROS 2 topics and services are published under the ``ap/`` namespace (for example, ``ap/navsat/navsat0``). When operating multiple vehicles on the same ROS 2 network or connecting through a single Micro-ROS Agent, topics and client IDs can conflict.

ArduPilot provides the :ref:`DDS_USE_NS <DDS_USE_NS>` parameter to support multi-vehicle configurations:

- When :ref:`DDS_USE_NS <DDS_USE_NS>` is set to ``1`` (enabled), topic and service names include a ``v<SYSID>`` namespace based on :ref:`MAV_SYSID <MAV_SYSID>` (formerly ``SYSID_THISMAV``). For example, for a vehicle with ``MAV_SYSID = 1``:

  - Topics are namespaced as ``ap/v1/<topic_name>`` (e.g. ``ap/v1/navsat/navsat0``, ``ap/v1/geopose/filtered``).
  - Services are namespaced as ``/ap/v1/<service_name>`` (e.g. ``/ap/v1/arm_motors``).

- The Micro-XRCE-DDS client session key is also derived from ``MAV_SYSID``, allowing multiple vehicles to connect to the same Micro-ROS Agent without session key conflicts.
- A reboot is required after changing :ref:`DDS_USE_NS <DDS_USE_NS>` for the namespace configuration to take effect.


ABI Stability Guarantees
========================

ArduPilot's DDS interface is intended to be ABI stable within an ArduPilot minor release.
Common interfaces such as ``NavSatFix`` are unlikely to change, however experimental interfaces
such as ``IMU`` may change, and are denoted with the ``experimental`` topic prefix.
In extenuating circumstances, non-experimental topics may require bugfixes that
change behavior, however message definitions will be kept compatible.

Because the ROS way of updating messages is to not change messages
within a ROS release, many tools do not cope well with messages.
Different versions of the message between an autopilot and companion computer
can lead to receiving junk data without any errors, or cryptic serialization
errors. Thus, ArduPilot will do it's best to avoid changing messages.
If breaking changes are required, the ArduPilot release notes will make that clear.

Developers should not expect ABI stability on ``experimental`` interfaces.

Because ArduPilot does not follow the same release timeline as ROS 2, and
the development team for the ROS interface is still in its early stages,
ArduPilot does not yet support a stable ABI across multiple ROS distributions.
The current ROS version supported is ``humble``.
