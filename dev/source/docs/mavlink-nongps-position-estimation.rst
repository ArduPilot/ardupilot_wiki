.. _mavlink-nongps-position-estimation:

===========================
Non-GPS Position Estimation
===========================

.. role:: unsupported
.. role:: unsupported-strong(strong)
   :class: unsupported

This page explains how MAVLink can be used to send in external position and velocity estimates to ArduPilot's EKF allowing it to maintain a position estimate and thus control itself without a GPS

This is also called "External Navigation" although to be more precise it involves estimation rather than navigation or control.

.. note::

    The user wiki pages for :ref:`Non-GPS navigation is here <copter:common-non-gps-navigation-landing-page>` and :ref:`GPS/Non-GPS transitions is here <copter:common-non-gps-to-gps>`

Any of the following messages should be sent to the autopilot at 4hz or higher:

- `ODOMETRY <https://mavlink.io/en/messages/common.html#ODOMETRY>`__ (the preferred method)
- `VISION_POSITION_ESTIMATE <https://mavlink.io/en/messages/common.html#VISION_POSITION_ESTIMATE>`__ and optionally `VISION_SPEED_ESTIMATE <https://mavlink.io/en/messages/common.html#VISION_SPEED_ESTIMATE>`__
- `VISION_POSITION_DELTA <https://mavlink.io/en/messages/ardupilotmega.html#VISION_POSITION_DELTA>`__
- `VICON_POSITION_ESTIMATE <https://mavlink.io/en/messages/common.html#VICON_POSITION_ESTIMATE>`__
- `ATT_POS_MOCAP <https://mavlink.io/en/messages/common.html#ATT_POS_MOCAP>`__
- `GLOBAL_VISION_POSITION_ESTIMATE <https://mavlink.io/en/messages/common.html#GLOBAL_VISION_POSITION_ESTIMATE>`__ (not recommended)
- `GPS_INPUT <https://mavlink.io/en/messages/common.html#GPS_INPUT>`__ (not recommended)

ArduPilot's parameters should be setup as if a :ref:`ModalAI VOXL <copter:common-modalai-voxl>` is used which includes:

- Set :ref:`VISO_TYPE <copter:VISO_TYPE>` = 3 (VOXL)
- Set :ref:`VISO_POS_X <copter:VISO_POS_X>`, :ref:`VISO_POS_Y <copter:VISO_POS_Y>`, :ref:`VISO_POS_Z <copter:VISO_POS_Z>` to the camera's position on the vehicle
- Set :ref:`EK3_SRC1_POSXY <copter:EK3_SRC1_POSXY>` = 6 (ExternalNav)
- Set :ref:`EK3_SRC1_VELXY <copter:EK3_SRC1_VELXY>` = 6 (ExternalNav) or 0 (None)
- Set :ref:`EK3_SRC1_POSZ <copter:EK3_SRC1_POSZ>` = 6 (ExternalNav) or 1 (Baro)
- Set :ref:`EK3_SRC1_VELZ <copter:EK3_SRC1_VELZ>` = 6 (ExternalNav) or 0 (None)
- Set :ref:`EK3_SRC1_YAW <copter:EK3_SRC1_YAW>` = 6 (ExternalNav) or 1 (Compass)

In addition it may be useful to setup :ref:`GPS/Non-GPS transitions <copter:common-non-gps-to-gps>` to allow switching between GPS and External Navigation

If no GPS is attached to the autopilot then the :ref:`EKF origin must be set <mavlink-get-set-home-and-origin>` before the EKF can start estimating its position.  If the vehicle will always be flown at the same location the `ahrs-set-origin.lua script <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Scripting/applets/ahrs-set-origin.lua>`__ may be used

ODOMETRY message
----------------

The preferred method is to send an `ODOMETRY <https://mavlink.io/en/messages/common.html#ODOMETRY>`__ with the fields populated as described below:

.. csv-table::
   :header: "Field Name", "Type", "Description"
   :widths: auto

   **time_usec**,                             uint64_t,  Timestamp since system boot. This does not need to be synchronised with the autopilot's time
   **frame_id**,                              uint8_t,   MAV_FRAME_BODY_FRD (12) or MAV_FRAME_LOCAL_FRD (20)
   **child_frame_id**,                        uint8_t,   MAV_FRAME_BODY_FRD (12) or MAV_FRAME_LOCAL_FRD (20)
   **x**,                                     float,     X position in meters
   **y**,                                     float,     Y position in meters
   **z**,                                     float,     Z position in meters (positive is down)
   **q**,                                     float[4],  "Quaternion components, w, x, y, z (1 0 0 0 is the null-rotation)"
   **vx**,                                    float,     X axis linear speed in m/s
   **vy**,                                    float,     Y axis linear speed in m/s
   **vz**,                                    float,     Z axis linear speed in m/s (positive is down)
   **rollspeed**,                             float,     Roll angular speed in rad/s (backwards is positive)
   **pitchspeed**,                            float,     Pitch angular speed in rad/s (forward is positive)
   **yawspeed**,                              float,     Yaw angular speed in rad/s (clockwise is positive)
   **pos_covariance**,                        float[21], "elements 0, 6 and 11 are x, y and z-axis position error. 15, 18, 20 are roll, pitch and yaw angle error. Ignored if NaN"
   :unsupported-strong:`velocity_covariance`, float[21], not used
   **reset_counter**,                         uint8_t,   "External estimator reset counter. This should be incremented when the estimate resets position, velocity, attitude or angular speed"
   :unsupported-strong:`estimator_type`,      uint8_t,   not used
   **quality**,                               uint8_t,   "quality metric as a percentage. -1 = odometry has failed, 0 = unknown/unset quality, 1 = worst quality, 100 = best quality"

Six "pos_covariance" array elements are used to calculate the position error and angle error

- 0: x-axis position error (m)
- 6: y-axis position error (m)
- 11: z-axis position error (m)
- 15: roll angle error (rad)
- 18: pitch angle error (rad)
- 20: yaw angle error (rad)

For both position and angle error, the 3 elements are combined to create a single error which is used during EKF sensor fusion

.. image:: ../images/nongps-position-estimation-poserr.png
    :target: ../_images/nongps-position-estimation-poserr.png

In addition the position error is constrained to be between :ref:`VISO_POS_M_NSE <copter:VISO_POS_M_NSE>` and 100 and the angle error between :ref:`VISO_YAW_M_NSE <copter:VISO_YAW_M_NSE>` and 1.5

Messages with "quality" below the :ref:`VISO_QUAL_MIN <copter:VISO_QUAL_MIN>` parameter value are ignored

OPTICAL_FLOW message
--------------------

An offboard optical flow sensor can send its horizontal flow sensor data to the autopilot using the `OPTICAL_FLOW <https://mavlink.io/en/messages/common.html#OPTICAL_FLOW>`__ message

Users should set :ref:`FLOW_TYPE<copter:FLOW_TYPE>` = 5 (MAVLink) and then perform the :ref:`Optical Flow Setup procedure <copter:common-optical-flow-sensor-setup>` before use

.. csv-table::
   :header: "Field Name", "Type", "Description"
   :widths: auto

   **time_usec**,   uint64_t, Timestamp since system boot. This does not need to be synchronised with the autopilot's time
   sensor_id,       uint8_t,  not used
   **flow_x**,      int16_t,  Flow rate around X-axis
   **flow_x**,      int16_t,  Flow rate around Y-axis
   flow_comp_m_x,   float,    not used
   flow_comp_m_y,   float,    not used
   **quality**,     uint8_t,  "Optical flow quality 0:bad, 255:best"
   ground_distance, float,    not used
   flow_rate_x,     float,    not used
   flow_rate_y,     float,    not used

Please see this `issue 29131 <https://github.com/ArduPilot/ardupilot/issues/29131>`__ for improvements we should make to the handling of this message

GPS/Non-GPS Transitions
-----------------------

The user wiki page for :ref:`GPS/Non-GPS transitions is here <copter:common-non-gps-to-gps>`

The EKF's active source set can be changed in real-time by sending a `COMMAND_LONG <https://mavlink.io/en/messages/common.html#COMMAND_LONG>`__ or `COMMAND_INT <https://mavlink.io/en/messages/common.html#COMMAND_INT>`__ message with the "command" field set to `MAV_CMD_SET_EKF_SOURCE_SET (42007) <https://github.com/ArduPilot/mavlink/blob/master/message_definitions/v1.0/ardupilotmega.xml#L144>`__ and "param1" set to a number between 1 and 3

MAV_CMD_EXTERNAL_POSITION_ESTIMATE
-----------------------------------

Unlike the continuous position/velocity streams described above, `MAV_CMD_EXTERNAL_POSITION_ESTIMATE (43003) <https://mavlink.io/en/messages/common.html#MAV_CMD_EXTERNAL_POSITION_ESTIMATE>`__ provides a single, occasional position correction while the EKF is dead reckoning without GPS.  It is intended for cases such as a remote pilot spotting a known landmark over an FPV video feed and nudging the vehicle's estimated position back onto it.

This is only supported by EKF3 (not EKF2) and, like the rest of non-GPS navigation, requires a :ref:`board with more than 1MB of flash <copter:common-non-gps-navigation-landing-page>`.

The command must be sent as a `COMMAND_INT <https://mavlink.io/en/messages/common.html#COMMAND_INT>`__ with ``frame`` set to ``MAV_FRAME_GLOBAL``:

- **param1** (transmission_time, seconds): time the message was sent, in the sender's own time domain.  ArduPilot uses this together with the transport delay to align the correction in time.
- **param2** (processing_time, seconds): time spent processing the sensor data used to generate the position estimate.  Set to 0 if unknown.
- **param3** (accuracy, metres): estimated one standard deviation accuracy of the position estimate.
- **x**, **y**: latitude/longitude, scaled by 1e7 as with other ``COMMAND_INT`` position commands.
- **z**: must be sent as NaN; altitude is not used.

If the EKF is still being fed a position source such as GPS, the command is rejected (``MAV_RESULT_FAILED``) since it is only intended to correct drift while dead reckoning, not to override a live position source.

MAVProxy's map module can send this command: right-click the map and choose **Set Position**, or click a location on the map and run ``map setposition``.
