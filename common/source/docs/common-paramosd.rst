.. _common-paramosd:

========================
OSD based parameter menu
========================

This allows to set and adjust parameters using the ArduPilot onboard OSD and an RC transmitter's stick input. 
There's two additional OSD screens available (OSD5 and OSD6), with 9 "slots" each to hold parameters. The screens 
display a default set of parameters to start with. Additionally, it is possible to change the parameter used in a 
respective slot directly (on-screen) using stick inputs, using the :ref:`ArduPilot OSD Parameter Editor <osd-param-screen-editor>` web tool, which can be used whether or not the autopilot is connected to the PC, using Mission Planner's ``OSD / Telemetry Slots Config`` button on the OSD Screen 5 or 6 configuration pages, or using plain text commands in MAVProxy after loading its osd-module. Copter and Plane have default parameters already set up. On other vehicles the slots start empty.

.. note:: OpenTX/EdgeTX CRSF lua scripts allow access to this feature in some radio transmitters.

Copter default screens
======================

.. image:: ../../../images/paramscreens_copter.jpg
    :target: ../_images/paramscreens_copter.jpg
    :width: 450px



Plane default screens
=====================

.. image:: ../../../images/paramscreens_plane.jpg
    :target: ../_images/paramscreens_plane.jpg
    :width: 450px


The RC transmitter's roll and pitch stick input is used to navigate through the screen, pick 
a parameter and adjust the parameter value. Parameter values can be adjusted in disarmed state only. 

Additionally there's a "save and reboot" button on each screen that allows to save the adjusted settings and reboot the 
flight controller if required. It defaults to "reboot", will auto-switch to "save" if a parameter value has been altered, 
and switch back to "reboot" after saving is completed. 

.. note::

   Using the "save" button after adjusting a parameter will make the adjustments persistent, otherwise the value will be reset to its prior state after a reboot.

Accessing parameter screens
===========================

To enable the parameter screens, set :ref:`OSD5_ENABLE <OSD5_ENABLE>` and :ref:`OSD6_ENABLE <OSD6_ENABLE>` = 1.
Parameter screens can be accessed in the same way the conventional osd screens are accessed. 
See the documentation on :ref:`OSD screens and switching <screen-switching>` for reference.
When one of the parameter screens is selected, adjustments can be made in disarmed state only. If a parameter screen is selected inflight, the screen allows display only. This allows live monitoring of automatic parameter adjustments, i.e. when performing autotune procedures or automatic servo trims.

.. note:: For systems not using an actual OSD, as when using CRSF with no OSD or DJI OSD, and running OpenTX transmitters with CRSF configuration script, setting :ref:`OSD_TYPE<OSD_TYPE>` =3 (MSP), will allow the OpenTX CRSF script on the transmitter to change these parameters.

Menu navigation
===============

Use the RC transmitter's roll and pitch input to navigate through the parameter screen. UP / DOWN and LEFT / RIGHT will navigate through 
the OSD screen's parameter slots. The selected parameter will blink. Move right on the selected parameter to adjust its value using 
up or down stick input. Leave the selection with left roll stick input. On a typical mode 2 type transmitter this would be the right 
gimbal stick:

.. image:: ../../../images/stickinput.jpg
    :target: ../_images/stickinput.jpg
    :width: 450px


Parameter slot scroll-selection
===============================

Holding roll right for > 3 seconds on a parameter's value will highlight both the selected parameter and its value (blink). This allows 
you to scroll through the full list of parameters and place another parameter into that respective slot using pitch up and down stick input. 
Move left to exit parameter selection and get back into standard screen navigation.

.. note::

   OSD based parameter adjustment is designed to allow basic adjustments without any additional data link or GCS setup required. However, 
   some parameters with exceptionally wide value ranges, as well as complex bitmap-type parameters might not be ideal for adjustment using parameter OSD.


Parameter range, increment and type-mnemonics
=============================================

OSD based parameter menu uses parameter metadata to estimate a useful value range and incrementation for each parameter. Additionally, support for the 
display of human-readable abbreviations instead of numeric values is provided for the following parameter types: 

- flightmodes

- servo functions

- serial protocols

- RC aux options

- failsafe actions

.. note::

   This feature may have limitations on certain parameters with exceptionally wide value ranges and when handling bitmap-type parameters. 

.. _osd-param-screen-editor:

ArduPilot OSD Parameter Editor
==============================

The `OSD Parameter Editor <https://firmware.ardupilot.org/Tools/WebTools/OSDParamScreenEditor/>`__
is a browser-based tool in the :ref:`ArduPilot WebTools <common-webtools>` for configuring the
user-adjustable parameters displayed on ArduPilot OSD parameter screens 5 and 6.
Each screen supports up to nine parameter slots. The editor provides a graphical
interface for choosing parameters, setting adjustment limits and increments,
and transferring the configuration to a flight controller. Nothing needs to be installed.

.. image:: ../../../images/OSD_param_editor_web.png
    :target: ../_images/OSD_param_editor_web.png
    :width: 450px

Features
--------

- Can be used when not connected to the autopilot
- Configure up to nine parameter slots on each of OSD screens 5 and 6.
- Search for parameter names in a searchable dropdown.
- Uses parameter metadata for Plane, Copter, and Rover, including while offline.
- Set minimum, maximum, and increment values for each slot.
- Read existing assignments and display current parameter values when connected.
- Disable individual parameter slots.
- Save and load configurations as JSON files, and import or export the numeric slot settings as a ``.param`` file.
- Connect to the autopilot over USB.
- Review status, success, and warning messages in the activity log.

Browser requirements
--------------------

Offline editing works in any browser. A USB connection needs desktop Chrome or Edge, or Firefox on
Windows. On Linux, the snap builds of Firefox and Chromium cannot access serial ports; use Chrome
from Google's ``.deb`` package. Close Mission Planner or any other program using the autopilot's
USB port before connecting.

Using the Editor
----------------

Select a Vehicle Type
~~~~~~~~~~~~~~~~~~~~~

Choose **Plane**, **Copter**, or **Rover** in the **Vehicle** dropdown. The editor
loads the corresponding ArduPilot parameter metadata, allowing you to
search for parameters and prepare a configuration without connecting to a flight
controller.

Configure Parameter Slots
~~~~~~~~~~~~~~~~~~~~~~~~~

#. Select **Screen 5** or **Screen 6**.
#. Tick the checkbox under the slot number to enable the slot. A disabled slot cannot be edited.
#. In the slot's parameter dropdown, browse or begin typing a parameter name and select a
   match from the suggestions.
#. Enter the **Min**, **Max**, and **Increment** values. These define the limits
   and step size for adjustments made through the OSD. Changing a slot's parameter keeps
   the previous values, so re-enter or clear all three.
#. Repeat for the remaining slots. Select **<BLANK / DISABLED>** for any slot you
   do not want displayed.
#. Optionally use **Fill missing ranges** to populate empty fields from
   available metadata. Many parameters have no metadata for some of these values, so fill in any that are still
   blank. A blank value in any changed, enabled slot stops the whole write.

.. note:: Some default slots have a type, such as an RC aux option or failsafe action, so that the OSD shows names instead of numbers. The autopilot uses fixed ranges for these and ignores the values entered here. Assigning a different parameter to the slot removes the type.

.. note:: For slots without a type, changing a parameter's value on the OSD parameter screen and saving it there replaces the slot's custom range and increment with values estimated by the autopilot.

Connect and Read from the Flight Controller
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

#. Connect the autopilot to the PC with USB and select the **USB baud** rate.
#. Click **Connect USB** and choose the autopilot's port.
#. Click **Read from FC** to retrieve the current OSD parameter assignments and
   settings, and the current values of the assigned parameters.
#. Check that the activity log reports 18/18 OSD slots read. Any slot that did not respond is
   skipped when writing, so read again if some are missing, or if the log warns that an enable
   flag could not be read.

.. warning::

   **Read from FC** replaces the configuration shown in the editor. Save an
   offline configuration to JSON first (see below) if you want to keep it.
   The editor only allows writing after a successful read, so to write an offline
   configuration: save it to JSON, connect, click **Read from FC**, load the JSON file, then
   click **Write to FC**.

.. warning::

   A JSON file holds all 18 slots, including the disabled ones. Writing one that was started from an
   empty editor disables every other active slot on both screens. To avoid this, start from a JSON file saved
   after a **Read from FC**, or check the write confirmation for slots listed as DISABLED.

Write the Configuration
~~~~~~~~~~~~~~~~~~~~~~~

#. Review the parameter assignments and adjustment ranges.
#. Make sure the vehicle is disarmed.
#. Click **Write to FC** and confirm. Only slots that differ from the last read are written, and each is then read back and checked.
#. Check the activity log for success messages or warnings.

.. note::

   Writing a configuration changes the OSD parameter-slot assignments and their
   adjustment settings. It does **not** directly change the corresponding/underlying flight
   parameter values. Once loaded into the autopilot, use the OSD display screen to actually change
   the parameter values.

Save and Load Configurations
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Use **Save JSON** to store the displayed configuration for later use. Use
**Load JSON** to reopen a saved configuration, including when preparing settings
offline or configuring another vehicle. A slot that is disabled in the file is only disabled on the
other vehicle, which keeps its own stored parameter and range for that slot, so check the slot before enabling it there.

**Load .param** imports the numeric slot settings from a ``.param`` file, and
**Export numeric .param** saves them. A ``.param`` file holds the enable, min, max
and increment values only, not the parameters assigned to the slots, so use JSON
to keep a complete configuration.

Limitations and Notes
---------------------

- The editor configures parameter screens 5 and 6; it does not edit the entire
  OSD layout.
- The relevant OSD screen must be enabled in ArduPilot for its entries to appear. The editor does not
  set :ref:`OSD5_ENABLE <OSD5_ENABLE>` or :ref:`OSD6_ENABLE <OSD6_ENABLE>`.
- Available parameters and adjustment ranges vary with vehicle type and
  firmware version. Metadata ranges are suggestions; check each value against your firmware.
- The parameter lists are bundled with the editor, so recently added or changed parameters
  may not appear in them.
- Always check the configuration on the OSD after writing.

Using Mission Planner to change parameters on the screens
=========================================================

#. Go to CONFIG->Onboard OSD->Screen 5 or Screen 6.
#. Enable the screen. If it was disabled, click **Write customization** and then **Refresh**, otherwise its slots are not listed in the next step.
#. Click **OSD / Telemetry Slots Config** and edit the parameter slots as desired, as shown below:

.. image:: ../../../images/MP_ParamScreen_Editor.jpg
    :target: ../_images/MP_ParamScreen_Editor.jpg

4. Click **Done & Refresh** to send the changes to the autopilot. Closing the dialog any other way discards them.

Populating a screen's parameter slots using MAVProxy's OSD module
=================================================================
 
OSD based parameter setting includes a `MAVProxy module <https://ardupilot.org/mavproxy/>`__ to populate each screen's parameter slots.
Connect your autopilot, connect to MAVProxy and load the OSD module by typing :code:`module load osd`

.. note::
   
   The osd module is supported by MAVProxy 1.8.21 and later. Type :code:`pip install --upgrade pymavlink MAVProxy --user` 
   to update MAVProxy if required.


Use the following syntax to set and show a parameter, its type, minimum, maximum and increments:

:code:`osd param-set <screen> <index> <name> (<type> | <min> <max> <increment>)` 

:code:`osd param-show <screen> <index>` 

where 

:code:`screen` is the desired parameter screen number (5 or 6)

:code:`index`  is the desired parameter slot (1 - 9)

:code:`NAME` is the desired parameter's full name (case sensitive)

:code:`type` allows to set mnemonics to 

- :code:`FLIGHT_MODE`
- :code:`SERIAL_PROTOCOL`
- :code:`SERVO_FUNCTION`
- :code:`AUX_FUNCTION` (for RC options)
- :code:`FAILSAFE_ACTION` (plane: battery low and critical failsafe actions; copter: failsafe options)
- :code:`FAILSAFE_ACTION_1` (plane: short failsafe actions; copter: throttle and GCS failsafe options)
- :code:`FAILSAFE_ACTION_2` (plane: long failsafe actions; copter: battery failsafe actions)
- :code:`NONE`

:code:`MIN` allows to set a lower limit to the setteable range

:code:`MAX` allows to limit the settable range's maximum

:code:`INCREMENT` allows to use specific increments if required

Examples
--------

To set OSD5 parameter1 to TRIM_THROTTLE, type :code:`osd param-set 5 1 TRIM_THROTTLE`

To set OSD6 parameter2 to FLTMODE1 using respective mnemonics, type :code:`osd param-set 6 2 FLTMODE1 FLIGHT_MODE`

To set OSD5 parameter2 to LIM_ROLL_CD, limiting range from 2000 - 6000 with increments of 100, type :code:`osd param-set 5 2 LIM_ROLL_CD 2000 6000 100`

To show what OSD6 parameter2 is set to, type :code:`osd param-show 6 2`


.. note::
   
   Be aware that some :code:`TYPE` mnemonic options are vehicle-specific. Make sure to apply mnemonics to the correct vehicle type in order to avoid unexpected results



