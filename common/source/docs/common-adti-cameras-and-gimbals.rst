.. _common-adti-cameras-and-gimbals:


[copywiki destination="plane,copter,rover,sub"]


========================
ADTi Cameras and Gimbals
========================


`ADTi <https://www.adti.camera/>`__ manufactures high-resolution mapping
cameras for survey drones, often paired with Gremsy gimbals. Documentation, specifications,
flight-controller connection guides for each model are
maintained on GitHub at https://github.com/adti-camera

.. image:: ../../../images/adti-title-image.png


Current Models
--------------

ADTi in-house cameras:

- `ADTi 26S V3 <https://github.com/adti-camera/adti-26s-v3>`__ — 26MP APS-C.
  Built-in POS/CTRL module: geolocation is written directly into image
  EXIF metadata over MAVLink, no external module required. Firmware:
  https://github.com/adti-camera/adti-26s-v3/tree/main/firmware
- `ADTi 45MAX V2 <https://github.com/adti-camera/adti-45max-v2>`__ — 45MP
  full-frame. Direct geotagging requires the separate ADTi POS & CTRL
  module.
- `ADTi 61MAX V2 <https://github.com/adti-camera/adti-61max-v2>`__ — 61MP
  full-frame. Direct geotagging requires the separate ADTi POS & CTRL
  module.

Sony-based cameras:

- `ADTi 24L V2 <https://github.com/adti-camera/adti-24l-v2>`__ — 24MP APS-C.
- `ADTi 61PRO V2 <https://github.com/adti-camera/adti-61pro-v2>`__ — 61MP
  full-frame, E-mount.

Gimbal camera:

- `ADTi ILX-LR1 PRO <https://github.com/adti-camera/adti-ilx-lr1-pro>`__ —
  based on the Sony ILX-LR1, 61MP full-frame, built-in computer for
  positioning and MAVLink, Ethernet video. Note the 10–18 V power range.


Where to Buy
------------

Cameras can be purchased directly from
`ADTi <https://www.adti.camera/pages/contact>`__


Connecting to the Autopilot
---------------------------

For PWM or relay triggering, connect the camera's SHUTTER pin to one
of the autopilot's PWM outputs (e.g. AUXOUT 5), and set the camera's
trigger mode switch to match the wiring (PWM or GPIO). MAVLink
triggering needs no trigger pin. The wiring diagram below is for the
ADTi 24S V3 and shows a 12-28 V supply; check your camera's own
voltage range before wiring power (for example 12-24 V for the
26S V3, 10-25 V for the 24L V2, 10-18 V for the ILX-LR1 PRO). The
port location may be different for each camera type; refer to the
model documentation linked above, or the
`ADTi support site <https://www.adti.camera/tools/docs>`__, for the
SHUTTER pin location of your camera.

.. image:: ../../../images/adti-autopilot-wiring.png
    :target: ../_images/adti-autopilot-wiring.png
    :width: 450px

To control the camera shutter using PWM set the following parameters.
These parameters assume the autopilot's AUXOUT 5 is connected to the
camera's shutter trigger

- :ref:`CAM1_TYPE <CAM1_TYPE>` = 1 (Servo)

- :ref:`CAM1_DURATION <CAM1_DURATION>` = 0.4 seconds

- :ref:`CAM1_SERVO_OFF <CAM1_SERVO_OFF>` = 1250

- :ref:`CAM1_SERVO_ON <CAM1_SERVO_ON>` = 1850

- :ref:`SERVO13_FUNCTION <SERVO13_FUNCTION>` = 10 (CameraTrigger)


To control the camera shutter using a :ref:`Relay <common-relay>` set
the following parameters. These parameters assume the autopilot's
AUXOUT 5 is connected to the camera's shutter trigger

- :ref:`CAM1_TYPE <CAM1_TYPE>` = 2 (Relay)

- :ref:`CAM1_DURATION <CAM1_DURATION>` = 0.4 seconds

- :ref:`CAM1_RELAY_ON <CAM1_RELAY_ON>` = 0 (Low)

- :ref:`RELAY1_PIN <RELAY1_PIN>` = 54 (AUXOUT5)

- :ref:`RELAY1_FUNCTION <RELAY1_FUNCTION>` = 4 (Camera)

Reboot the autopilot after changing the relay pin.

- :ref:`SERVO13_FUNCTION <SERVO13_FUNCTION>` = -1 (GPIO)


Optionally the camera shutter can be triggered from a transmitter
auxiliary switch. The parameter below assumes the pilot wishes to use
RC channel 9

- :ref:`RC9_OPTION <RC9_OPTION>` = 9 ("Camera Trigger") to take a picture

For MAVLink connection, camera parameter configuration in
QGroundControl / Mission Planner, and model-specific notes, see the
guides in each model repository linked above.


Configuring the Gimbal
----------------------

Please refer to the :ref:`Gremsy gimbal setup instructions <common-gremsy-pixyu-gimbal>` for details on how to configure the gimbal


Control and Testing
-------------------

See :ref:`Gimbal / Mount Controls <common-mount-targeting>` and :ref:`Camera Controls <common-camera-controls>`  for details on how to control the camera and
gimbal using RC, GCS or Auto mode mission commands

Model Details
-------------

ADTi 26S V3 (in-house)
~~~~~~~~~~~~~~~~~~~~~~

26MP APS-C mapping camera with Sony IMX571 sensor, mechanical shutter
and fixed-focus 16/25/35 mm f/5.6 lenses. Trigger by PWM, GPIO or
MAVLink. The built-in POS/CTRL module writes flight-controller
position and time synchronization into photo EXIF in real time, so no
external POS module is required. Shutter speed and ISO can be set from
QGroundControl over MAVLink; H.264 network streaming and Micro HDMI
output; 12-24 V DC, 165 g with lens. Documentation, user manual, SDK
and firmware: https://github.com/adti-camera/adti-26s-v3

ADTi 45MAX V2 (in-house)
~~~~~~~~~~~~~~~~~~~~~~~~

45MP full-frame mapping camera with Sony IMX366 sensor (44.7 effective
MP, 8192 x 5460), mechanical shutter and fixed-focus 35/50 mm f/5.6
lenses. Ethernet live video and HDMI output; PPK hot-shoe output.
Direct geotagging with Pixhawk requires the separate ADTi POS & CTRL
unit. 12-28 V DC, 270 g with lens. Documentation:
https://github.com/adti-camera/adti-45max-v2

ADTi 61MAX V2 (in-house)
~~~~~~~~~~~~~~~~~~~~~~~~

61MP full-frame mapping camera with Sony IMX455 sensor (9576 x 6388),
mechanical shutter and fixed-focus 35/50 mm f/5.6 lenses. Ethernet
live video and HDMI output; PPK hot-shoe output. Direct geotagging
with Pixhawk requires the separate ADTi POS & CTRL unit. 12-28 V DC,
270 g with lens. Documentation:
https://github.com/adti-camera/adti-61max-v2

ADTi 24L V2 (Sony-based)
~~~~~~~~~~~~~~~~~~~~~~~~

24MP APS-C mapping camera with ADTi SDK camera control system, stated
compatible with ArduPilot MAVLink, active cooling fan and 2 inch touch
screen. JPEG/RAW stills, HDMI output, 10-25 V DC, 122 g.
Documentation: https://github.com/adti-camera/adti-24l-v2

ADTi 61PRO V2 (Sony-based)
~~~~~~~~~~~~~~~~~~~~~~~~~~

61MP full-frame camera compatible with Sony E-mount lenses, Bionz XR
processor, RAW and downsampled RAW, 8K video, PPK hot-shoe output.
12-28 V DC. Documentation:
https://github.com/adti-camera/adti-61pro-v2

ADTi ILX-LR1 PRO (gimbal camera)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Based on the Sony ILX-LR1: 61MP full-frame, E-mount lenses, built-in
computer providing geotagging and MAVLink, network-port video
streaming, intelligent cooling and aviation-grade connectors.
10-18 V DC (narrower range than other models), 303 g. Documentation:
https://github.com/adti-camera/adti-ilx-lr1-pro

Firmware and Software
---------------------

- Firmware releases and flashing instructions are currently published
  for the 26S V3:
  https://github.com/adti-camera/adti-26s-v3/tree/main/firmware
- ADTi Camera Assistant (Windows 64) is used for camera connection,
  parameter adjustment and firmware upgrade on supported models; see
  the software page in each model repository.
- Only flash firmware that matches your camera model, and do not
  disconnect power during an upgrade.
