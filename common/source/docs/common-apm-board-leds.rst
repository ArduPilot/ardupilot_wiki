.. _common-apm-board-leds:

=======================
Archived:LEDs (APM 2.x)
=======================

.. warning::

    **ARCHIVED**
    
    The APM2.x is end of life for use with ArduPilot. 
    This article is made available for existing users.

APM 2.5 board
=============

.. list-table::
   :header-rows: 1
   :widths: auto

   * - LED:
     - Behavior:
   * - Power
     - On when powered
   * - **A (red)**
     - | Solid = armed, motors will spin when throttle raised
       | Single Blink = disarmed, motors will not spin
       | Double Blink = disarmed, motors will not spin, cannot arm because of failure in pre-arm checks
   * - **B (yellow)**
     - Only flashes along with A and B during calibration or as part of the in-flight auto trim feature
   * - **C (blue)**
     - | Solid = GPS working, 3D lock
       | Blinking = GPS working, no Lock
       | OFF = GPS not attached or not working
   * - PPM/Serial
     - Flashing when data detected

.. image:: ../../../images/APM25leds2.jpg
    :target: ../_images/APM25leds2.jpg

..  youtube:: IeOB4Iz4tpw
    :width: 100%

APM 2.0 board
=============

.. list-table::
   :header-rows: 1
   :widths: auto

   * - LEDs:
     - Behavior:
   * - Power
     - On when powered
   * - 3D Fix
     - Flashing while GPS is waiting for a fix; solid once it has a fix
   * - ABC
     - See below

.. image:: ../../../images/LED_and_their_meaning_APM2.jpg
    :target: ../_images/LED_and_their_meaning_APM2.jpg
