.. _common-webtools:

=======================================================================
`ArduPilot WebTools <https://firmware.ardupilot.org/Tools/WebTools/>`__
=======================================================================

This is a collection of web-based tools, mostly for log analysis.

:ref:`UAV Log Viewer <common-uavlogviewer>`
===========================================
For plotting log file data versus time, 3D earth track of flight,access to parameters,etc.

.. image:: ../../../images/UAVLogViewer_Icon.gif

`Hardware Report <https://firmware.ardupilot.org/Tools/WebTools/HardwareReport/>`__
===================================================================================
Provides a overview of connected hardware from a parameter file or log. If a log is used, more information can be provided, such as sensor health status and exact firmware version. A range of options are available to extract mission, lua scripts used, and parameters from logs: all, only changed, or minimal removing calibration parameters. Includes visualization for sensor position offsets.

.. image:: ../../../images/HardwareReport_Icon.png

`MAGFit <https://firmware.ardupilot.org/Tools/WebTools/MAGFit/>`__
==================================================================
Used to calibrate or fine tune calibration of compass from flight log. This tool fits the logged magnetometer data to the world magnetic model providing offsets, iron correction, scale, motor compensation and checks for proper orientation.

.. image:: ../../../images/MAGFit_Icon.png

`Filter Review <https://firmware.ardupilot.org/Tools/WebTools/FilterReview/>`__
===============================================================================
Gyro noise and filter configuration tool. Uses raw or batch IMU logs to show the vehicle's noise profile. Filters can be applied to logged pre-filter data to see the effect without the need to fly again. Raw IMU logging is preferred; batch sampling is for autopilots that cannot keep up with raw logging. Advanced user tool, see `Using the Filter Review Tool <https://ardupilot.org/copter/docs/common-raw-imu-logging.html#using-the-filter-review-tool>`__ for step by step instructions.

.. image:: ../../../images/FilterReview_Icon.png

`Filter Tool <https://firmware.ardupilot.org/Tools/WebTools/FilterTool/>`__
===========================================================================
Bode plot tool to give insight into gyro low pass and notch filter setup. This tool visualizes the attenuation and phase lag of a filter setup loaded from a parameter file. For filter setup the FilterReview tool it is recommended it provides the same bode plot feedback. This filter tool allows the attenuation and phase lag of each filter to be plotted individually, something which the filter review tool cannot do. This tool also provides a estimated response for the rate PID gains. Advance user tool.

.. image:: ../../../images/FilterTool_Icon.png

`PID Review <https://firmware.ardupilot.org/Tools/WebTools/PIDReview/>`__
=========================================================================
Review PID tune in the frequency domain. Step response estimate is generated. Results are split based on parameter changes. Advance user tool.

.. image:: ../../../images/PIDReview_Icon.png

`OSD Parameter Editor <https://firmware.ardupilot.org/Tools/WebTools/OSDParamScreenEditor/>`__
==============================================================================================
Configures the nine adjustable parameter slots on OSD screens 5 and 6. Slots can be edited offline and saved or loaded as JSON files, or read from and written to the autopilot directly over USB. See [site wiki="copter,plane,rover,sub"]:ref:`OSD based parameter menu <common-paramosd>`\ [/site][site wiki="dev,antennatracker,planner"]:ref:`OSD based parameter menu <copter:common-paramosd>`\ [/site] for details.

.. image:: ../../../images/OSDParamScreenEditor_Icon.png

.. toctree::
    :hidden:

    UAV LogViewer <common-uavlogviewer>

[copywiki destination="copter,plane,rover,dev,sub,antennatracker,planner"]