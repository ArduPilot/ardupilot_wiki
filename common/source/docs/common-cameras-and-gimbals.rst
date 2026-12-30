.. _common-cameras-and-gimbals:

===================
Cameras and Gimbals
===================

.. note:: This feature and gimbal drivers are NOT normally included on standard firmware for smaller flash (F4) boards. Use the `Custom Firmware Build Server <https://firmware.ardupilot.org/>`__ to create firmware that includes it.

Copter, Plane and Rover support up to 3-axis gimbals, including advance
features like automated aiming of the camera at a Region of Interest
(ROI), and automatic triggering of a camera shutter.  Follow the links below
to explanations of how to configure gimbals and shutter triggering.

.. image:: ../../../images/cameras-and-gimbals-title.png
    :target: ../_images/cameras-and-gimbals-title.png

Gimbals
=======

ArduPilot supports both brushless direct drive gimbals (Tarot, SimpleBGC, SToRM32)
that have their own self-stabilization controllers and the simpler servo-driven
gimbals in which ArduPilot controls the stabilisation. Some gimbals also integrate still or video cameras.

-  :ref:`ADTi cameras and gimbals <common-adti-cameras-and-gimbals>`
-  :ref:`AP Camera Gimbal <common-ap-camera-gimbal>` - open source software that runs on Siyi and XFRobot camera gimbals
-  :ref:`AVT CM41/CM62 Gimbal/Cameras <common-avt-gimbal>`
-  :ref:`Brushless PWM <common-brushless-pwm-gimbal>` - brushless gimbals that accept PWM or SBUS input for angle control
-  :ref:`CADDX GM1, GM2, GM3 / XFRobot C-20T gimbals <common-caddx-gimbal>`
-  :ref:`DJI RS2 and RS3-Pro gimbals <common-djirs2-gimbal>`
-  :ref:`Gremsy Mio, Pixy, S1, T3, T7 and ZIO <common-gremsy-pixyu-gimbal>` - high quality 3-axis gimbals
-  :ref:`Servo Gimbals <common-camera-gimbal>` — older-style servo-driven gimbal where ArduPilot provides stabilisation
-  :ref:`SimpleBGC (aka AlexMos) Gimbal Controller <common-simplebgc-gimbal>` - a popular 2-axis or 3-axis brushless gimbal controller which uses a custom serial interface
-  :ref:`Siyi A8, ZR10, ZR30, ZT6, and ZT30 <common-siyi-zr10-gimbal>` - 3-axis gimbal and camera
-  :ref:`SToRM32 Gimbal Controller <common-storm32-gimbal>` — an inexpensive 2-axis or 3-axis brushless gimbal controller which responds to MAVLink commands (a richer format than PWM) over a serial interface
-  :ref:`Topotek Gimbal <common-topotek-gimbal>`
-  :ref:`ViewPro gimbals <common-viewpro-gimbal>`
-  :ref:`Xacti gimbals <common-xacti-gimbal>`
-  :ref:`XFRobot gimbals <common-xfrobot-gimbal>`

Gimbals may be attached to retractable mounts to prevent ground contact or to reduce air resistant in flight. Mount control is covered on the :ref:`common-mount-targeting` page.

.. _common-cameras-and-gimbals_camera_shutter_triggering:

Cameras
=======

Camera manufacturers use many differing mechanisms for remote control of the
camera (including its shutter or video recording). The following topics explain how to configure camera shutter and controls, and list a number of different approaches for converting
the output signal into the form expected by your particular camera. If the camera is integrated with the gimbal, control of the camera is detailed in that gimbals setup.

General Camera Control and Parameters
-------------------------------------

-  :ref:`Camera General Parameters and Control<common-camera-controls>`

Shutter Controllers
-------------------

-  :ref:`Servo or Relay controlled camera shutter <common-camera-shutter-with-servo>` (servo, relay).
-  :ref:`Seagull IR Camera Trigger <common-camera-trigger-seagull-ir>`
-  :ref:`Seagull MAP2 Camera Trigger <common-camera-trigger-seagull-map2>`
-  :ref:`Seagull MAP-X2 Camera Trigger and Logger <common-camera-trigger-seagull-mapx2>`
-  :ref:`Seagull REC Camera Trigger <common-camera-trigger-seagull-rec>`
-  :ref:`StratosnapperV2 Camera Trigger <common-camera-trigger-stratosnapperv2>`
-  :ref:`DIY Camera Trigger using Relay <common-pixhawk-camera-trigger-setup>`

Control of Specific Camera Models
---------------------------------

-  :ref:`ADTi cameras and gimbals <common-adti-cameras-and-gimbals>`
-  :ref:`Airpixel Entire Geotagger <common-geotagging-airpixel-entire>`
-  :ref:`Airpixel TAG-E Geotagger <common-geotagging-airpixel-tag-e>`
-  :ref:`FLIR Vue Pro Thermal Camera <common-flir-vue-pro>`
-  :ref:`RunCam Camera Control <common-camera-runcam>`


Common fixes for poor video quality
===================================

Some of the more common causes and solutions for poor video are listed
below:

-  "Jello" effect (or rolling shutter) is a by-product of using a camera
   with a CMOS sensor (GoPro, et al) caused by vibration from unbalanced
   props/motors and can be mitigated by mounting the camera on soft
   rubber, silicone, foam ear plugs or sometimes just on velcro.
-  digital and optical stabilization systems found in many cameras often
   do not perform well because of the vibrations found on many
   multicopters.

   -  Exceptions: the Sony video camera balanced steady shot system is
      very effective even at maximum 30 power zoom.

-  For better and smoother Yaw, use Expo control on your RC and lower
   the [site wiki="copter"]:ref:`ACRO_Y_RATE<ACRO_Y_RATE>`\ [/site][site wiki="plane,rover,sub"]:ref:`ACRO_Y_RATE<copter:ACRO_Y_RATE>`\ [/site] gain in the autopilot.

It is important to remember that even with a perfect setup, photography
is an art as well as a science. Using the camera pointing straight to
the ground is a good place to start, but more dramatic viewpoints can be
achieved with angles other than vertical. Mount about 40 degrees
deviation from vertical to obtain mainly ground photos but with an oblique
view. About 70 degrees off vertical will give you a lot more sky thus giving
more scenic photos. ArduPilot will stabilize the gimbal to whatever position you set.

.. toctree::
    :hidden:

    ADTi Cameras and Gimbals <common-adti-cameras-and-gimbals>
    AP Camera Gimbal <common-ap-camera-gimbal>
    AP Camera Gimbal Cloud Upload <common-ap-camera-gimbal-cloud-upload>
    AVT Gimbals <common-avt-gimbal>
    Brushless PWM <common-brushless-pwm-gimbal>
    CADDXFPV GM1, GM2, GM3 gimbals <common-caddx-gimbal>
    DJI RS2 and RS3-Pro gimbals <common-djirs2-gimbal>
    Gremsy Pixy U Gimbal <common-gremsy-pixyu-gimbal>
    Servo Gimbal <common-camera-gimbal>
    SimpleBGC Gimbal Controller <common-simplebgc-gimbal>
    Siyi ZR10, ZR30 and A8 <common-siyi-zr10-gimbal>
    SToRM32 Gimbal Controller <common-storm32-gimbal>
    ViewPro gimbals <common-viewpro-gimbal>
    Xacti gimbals <common-xacti-gimbal>
    XFRobot gimbals <common-xfrobot-gimbal>
    FLIR Vue Pro Thermal Camera <common-flir-vue-pro>
    Airpixel ENTIRE Geotagger <common-geotagging-airpixel-entire>
    Airpixel TAG-E Geotagger <common-geotagging-airpixel-tag-e>
    Seagull IR Camera Trigger <common-camera-trigger-seagull-ir>
    Seagull MAP2 Camera Trigger <common-camera-trigger-seagull-map2>
    Seagull MAP-X2 Camera Trigger and Logger <common-camera-trigger-seagull-mapx2>
    Seagull REC Camera Trigger <common-camera-trigger-seagull-rec>
    StratosnapperV2 Camera Trigger <common-camera-trigger-stratosnapperv2>
    DIY Camera Trigger using Relay <common-pixhawk-camera-trigger-setup>
    Camera Triggering Configuration <common-camera-shutter-with-servo>
    RunCam Camera Control <common-camera-runcam>
    Gimbal / Mount Controls <common-mount-targeting>
    Camera Controls <common-camera-controls>
    Topotek Gimbal <common-topotek-gimbal>
