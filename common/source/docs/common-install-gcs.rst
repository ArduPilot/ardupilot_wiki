.. _common-install-gcs:

========================================
Installing Ground Station (GCS) software
========================================

ArduPilot can be used with :ref:`many different ground stations <common-choosing-a-ground-station>`.

Developers typically use a *desktop* GCS, as these tend to provide deeper access to vehicle setup parameters and advanced debugging features. 
If you just want to fly you may instead choose to use a GCS running on a mobile OS (iOS, Android).

Installation links for some of the more popular GCS systems are provided below:

- :ref:`Mission Planner <planner:home>` (Windows, Linux, Android): :ref:`Install Mission Planner <planner:install-mission-planner>` This GCS is the most compatible and closely tracks new features and updates in ArduPilot. It is recommended for first-time users and power users alike.  It functions best in the Windows environment.

- `QGroundControl <http://qgroundcontrol.com/>`__ (Windows, Mac OS X, Linux, Android and iOS).This is the most popular GCS for Android based systems and provides the best presentation on small format devices like cellphones. Does not have all the capabilities of Mission Planner, but has a more user-friendly interface for some functions. Operates well on all platforms

   - `Download and Install <https://docs.qgroundcontrol.com/en/getting_started/download_and_install.html>`__ (stable)
   - `Daily builds <https://docs.qgroundcontrol.com/en/releases/daily_builds.html>`__
   
- :ref:`APM Planner 2 <planner2:home>` (Windows, Mac OS X, Linux): :ref:`Install APM Planner 2 <planner2:installing-apm-planner-2>` -Provides basic functionality, but is not currently well maintained and updated.

-  `ArduDeck <https://ardudeck.com>`__ (Windows, Mac OS X, Linux, with a mobile app for Android and iOS): **Currently in Beta, feedback welcomed.** A free, open-source ground control station built with a modern UI. Supports real-time telemetry, mission planning with terrain-aware altitude profiles, full parameter management, calibration wizards, firmware flashing, visual Lua script editor, and MAVLink signing. Also supports Betaflight and iNav via MSP protocol.

   -  `Download and Install <https://ardudeck.com/docs/Getting-Started/>`__
   -  `Source Code <https://github.com/rubenCodeforges/ardudeck>`__
   -  `Android (Google Play, open beta) <https://play.google.com/store/apps/details?id=com.ardudeck.gcs>`__
   -  `iOS (TestFlight beta) <https://testflight.apple.com/join/FMPtzrAz>`__

-  `CORV GCS <https://xarin94.github.io/Corv-GCS/>`__ (Windows, Mac OS X, Linux): Open source GCS with a 3D view of the terrain.

   -  `Download and Install <https://github.com/Xarin94/Corv-GCS/releases/latest>`__
   -  `Source Code <https://github.com/Xarin94/Corv-GCS>`__

[copywiki destination="copter,plane,rover,sub,blimp"]

