.. _common-orca-motor:

=======================================
Iris Dynamics ORCA™ Series Linear Motor
=======================================

.. image:: ../../../images/orca-motor.png

ArduPilot supports controlling `ORCA motors <https://irisdynamics.com/products/orca-series>`__ via a Lua driver module communicating over an RS422 Modbus RTU serial interface. Multiple motor instances can be controlled simultaneously to actuate surfaces, steering mechanisms, payloads, or force-controlled assemblies.

.. note::

   It is recommended to test and familiarize yourself with your ORCA motor using Iris Dynamics' native ``IrisControls`` software and review the ORCA motor reference documentation prior to integrating with ArduPilot Lua scripting.

Required Hardware
=================

- ORCA motor
- Power supply or battery rated for your specific ORCA motor model (see power specifications under *View Product Details* on the ORCA motor product page)
- RS422-to-UART (TTL) converter board
- RJ45 female breakout connector
- Serial cable compatible with your autopilot's UART port

Autopilot Connection
====================

The ORCA motor communicates over full-duplex differential RS422 via its RJ45 interface. An RS422-to-UART converter bridges the differential signals (`T+`, `T-`, `R+`, `R-`) to a free UART port on the autopilot.

Wire the ORCA motor's RJ45 breakout connector, the RS422-to-UART converter, and the autopilot serial port according to the table below. (`Cube Orange+ pin numbers shown, consult your reference manual for other boards.`)

.. list-table::
   :widths: 10 20 25 20 25
   :header-rows: 1

   * - RJ45 Pin
     - ORCA motor RJ45 Signal
     - Connect to Converter (RS422 Side)
     - Autopilot UART Signal
     - Connect to Converter (TTL Side)
   * - 1
     - RX2+
     - T+
     - VCC
     - VCC
   * - 2
     - RX2-
     - T-
     - TX
     - RX
   * - 3
     - TX2+
     - R+
     - RX
     - TX
   * - 4
     - —
     - —
     - CTS
     - — (Not used)
   * - 5
     - —
     - —
     - RTS
     - — (Not used)
   * - 6
     - TX2-
     - R-
     - GND
     - GND
   * - 7
     - +5V
     - —
     - —
     - —
   * - 8
     - GND
     - — (Optional)
     - —
     - —

This sample wiring diagram is provided for reference; ensure terminal pins are screwed tightly to the wire core. (`RJ45 locking clip is faced up in the image.`)

.. image:: ../../../images/orca-motor-wiring.jpg

.. note::

   - **Pin 7 (+5V Logic Power):** When the ORCA motor is connected to main DC power and turned on, it supplies +5V on Pin 7. If main motor power is switched off (for example, via an external battery cutoff switch prior to actuation), you can supply +5V externally to Pin 7 to keep the motor's logic controller powered for configuration and telemetry.
   - **Differential Grounding:** Connecting GND (Pin 8) between the RJ45 breakout and the RS422 side of the converter is not strictly required, as RS422 is fully differential. However, GND and VCC **must** be connected between the autopilot UART port and the TTL side of the converter.
   - **TX/RX Polarity:** Double-check your specific RS422-to-UART converter schematic, as ``TX``/``RX`` and ``T+``/``R+`` labeling conventions vary across breakout boards and are easy to swap.

Setup and Configuration
=======================

1. **Enable Lua Scripting and Serial Port:**

   Connect to the autopilot with a ground station and configure the scripting engine and the UART port connected to the RS422 converter (``SERIAL1`` is used as an example below; substitute ``SERIALx`` for your chosen port):

   - :ref:`SCR_ENABLE <SCR_ENABLE>` = 1 (Enabled)
   - :ref:`SERIAL1_PROTOCOL <SERIAL1_PROTOCOL>` = 28 (Scripting)
   - :ref:`SERIAL1_BAUD <SERIAL1_BAUD>` = 19 (19200 bps)

2. **Install the Driver Module and User Script:**

   - Copy the ORCAMotor.lua driver module to the autopilot SD card's ``APM/scripts/modules/`` directory.
   - Copy your control script (or one of the provided example scripts such as ``ORCAMotor_pitch_control.lua`` or ``ORCAMotor_kinematics.lua``) into the ``APM/scripts/`` directory.
   - If using an example script, ensure you have correctly set the distance limits before uploading.
   - Reboot the autopilot.

3. **Configure Motor Parameters:**

   Once the script runs for the first time, it registers an ``ORCA<instance>_`` parameter group for each motor instance (e.g., ``ORCA1_`` for instance 1) with default values. 
   - On the first run, adjust parameter tuning and limits for your motor while the ORCA is still disabled, save parameters then reboot 
   - Set ``ORCA1_ENABLE`` to ``1``, and write the configuration to the motor by setting ``ORCA1_APPLY`` to ``1``.
   - On subsequent runs, use the driver's ``load_params`` function to write the saved parameters at the beginning of the script.

Driver Parameters
=================

Each motor instance creates the following parameters (shown for instance 1 with prefix ``ORCA1_``):

.. list-table::
   :widths: 22 12 66
   :header-rows: 1

   * - Parameter
     - Default
     - Description
   * - ``ORCA1_ENABLE``
     - 0
     - Enables the ORCA driver instance (``0``: Disabled, ``1``: Enabled). A reboot is recommended after enabling.
   * - ``ORCA1_FORCE_SAT``
     - 300000
     - Global maximum force saturation limit in millinewtons (``0`` to ``300000`` mN) applied in either direction.
   * - ``ORCA1_P_PID``
     - 1000
     - Position controller proportional gain (N/mm, scaled 64x).
   * - ``ORCA1_I_PID``
     - 2000
     - Position controller integral gain (N/mm/s, scaled 64x).
   * - ``ORCA1_D_PID``
     - 100
     - Position controller derivative gain (N*s/mm, scaled 2x).
   * - ``ORCA1_SPD_LIM``
     - 1000
     - Maximum shaft velocity in Position Mode in mm/s (``0`` = unlimited).
   * - ``ORCA1_ACC_LIM``
     - 1000
     - Maximum shaft acceleration in Position Mode in mm/s² (``0`` = unlimited).
   * - ``ORCA1_DEC_LIM``
     - 1000
     - Maximum shaft deceleration in Position Mode in mm/s² (``0`` = unlimited).
   * - ``ORCA1_SOFT_MS``
     - 3000
     - Soft-start ramp duration in milliseconds when entering Position Mode (``0`` = disabled).
   * - ``ORCA1_INV_POS``
     - 0
     - Invert positive shaft movement direction so positive values move toward the cable harness (``0``: Disabled, ``1``: Enabled).
   * - ``ORCA1_AZ_MODE``
     - 0
     - Auto-zeroing mode (``0``: Zero negative positions, ``1``: Manual zeroing, ``2``: Auto-zero enabled, ``3``: Auto-zero on boot, ``4``: IOSH auto-zero).
   * - ``ORCA1_AZ_FORCE``
     - 30
     - Maximum force in Newtons (N) applied during the auto-zero routine.
   * - ``ORCA1_AZ_SPD``
     - 50
     - Shaft travel speed in mm/s during the auto-zero routine.
   * - ``ORCA1_APPLY``
     - 0
     - Action trigger: set to ``1`` to write all ``ORCA1_`` parameters to the motor's Modbus registers (automatically resets to ``0``).
   * - ``ORCA1_ZERO_POS``
     - 0
     - Action trigger: set to ``1`` to zero the motor's current physical shaft position (automatically resets to ``0``).
   * - ``ORCA1_MODE_SW``
     - 0
     - Action trigger to switch operating mode (``0``: None, ``1``: Sleep, ``2``: Force, ``3``: Position, ``5``: Kinematic, ``55``: Auto-Zero; automatically resets to ``0``).

.. warning::

   Different ORCA motor models have different physical stroke lengths, continuous force ratings, and thermal limits. Parameter values and position targets are not clamped to model-specific hardware bounds by the driver. Always zero the motor shaft at startup and ensure commanded targets and force limits remain within your motor's physical specifications.

Batch Configuration via Parameter File
--------------------------------------

For quick initial setup, you can load a ``.parm`` file from your ground station (e.g., ``param load orca1.parm`` in MAVProxy). Placing ``ORCA1_ENABLE 1`` and ``ORCA1_APPLY 1`` at the end of the file automatically queues the configuration to the motor's registers as soon as the upload finishes:

.. code-block:: text

   ORCA1_FORCE_SAT 200000
   ORCA1_P_PID 800
   ORCA1_I_PID 1100
   ORCA1_D_PID 150
   ORCA1_SPD_LIM 750
   ORCA1_ACC_LIM 900
   ORCA1_DEC_LIM 950
   ORCA1_SOFT_MS 100
   ORCA1_AZ_MODE 2
   ORCA1_AZ_FORCE 15
   ORCA1_AZ_SPD 65
   ORCA1_ENABLE 1
   ORCA1_APPLY 1

Software Usage and Developer Documentation
==========================================

Because ``ORCAMotor.lua`` is a Lua module designed to be imported into custom user scripts, full software documentation—including the public API methods, operating modes, kinematic motion routines, telemetry state fields, error resolution behavior, and sample scripts—is available in the associated ORCAMotor markdown file.

[copywiki destination="rover"]