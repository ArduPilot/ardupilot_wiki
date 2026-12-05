.. _common-mfe-pos3:

=============================
MFE POS3 DroneCAN GPS/Compass
=============================

MFE POS3 GPS is a DroneCAN GPS/Compass available from `MakeFlyEasy <http://www.makeflyeasy.com>`__

.. image:: ../../../images/MFE_POS3_CAN-1.png
    :target: ../_images/MFE_POS3_CAN-1.png
    :width: 480px


Key Features
============

- Positioning accuracy  1.5m (with SBAS)
- Update frequency  25hz(Max)
- Cold start    24S
- Hot start     2S
- Tracking sensitivity  -167dBm
- Magnetic Compass Accuracy     ±0.1 degrees
- Magnetic compass resolution   22nT/LSB 
- Input voltage                 4.7~5.2V
- Operating temperature         -10~70℃
- Size                          60*60*17mm
- Weight                        54g(no cable）


Where to buy
============

`MakeFlyEasy <http://www.makeflyeasy.com/index.php/mfe-pos3-cps/>`__.

Pinout
======

Connector pin assignments
=========================


CAN1 ports
---------------
.. list-table::
   :header-rows: 1
   :widths: auto

   * - PIN
     - SIGNAL
     - VOLT
   * - 1
     - VCC
     - +5V
   * - 2
     - CAN_H
     - +12V
   * - 3
     - CAN_L
     - +12V
   * - 4
     - GND
     - GND


Setup
=====
See :ref:`common-canbus-setup-advanced` and :ref:`common-uavcan-setup-advanced` for more information.

Set the following parameters in all parameter tables of Mission planner and restart after writing (example shows connection to first CAN port on autopilot):

- :ref:`CAN_P1_DRIVER<CAN_P1_DRIVER>`     set to 1.
- :ref:`CAN_D1_PROTOCOL<CAN_D1_PROTOCOL>` set to 1.
- :ref:`GPS1_TYPE<GPS1_TYPE>`               set to 9.
