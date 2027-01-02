.. _common_temperature_sensors:
[copywiki destination="plane,copter,rover,sub"]

===================
Temperature Sensors
===================

ArduPilot supports up to 15 individual temperature sensors:

- `MAX31865 <https://www.analog.com/media/en/technical-documentation/data-sheets/MAX31865.pdf>`__
- `MCP9600 <https://ww1.microchip.com/downloads/en/DeviceDoc/MCP960X-Data-Sheet-20005426.pdf>`__
- `SHT3x <https://sensirion.com/media/documents/213E6A3B/63A5A569/Datasheet_SHT3x_DIS.pdf>`__
- `TMP119 <https://www.ti.com/lit/ds/symlink/tmp119.pdf>`__
- `TSYS01 <https://www.te.com/usa-en/product-G-NICO-018.datasheet.pdf>`__
- `TSYS03 <https://www.te.com/usa-en/product-CAT-DTS0001.datasheet.pdf>`__
- `MLX90614 <https://media.melexis.com/-/media/files/documents/datasheets/mlx90614-datasheet-melexis.pdf>`__
- Analog sensors (thermistors, `LM35 <https://www.ti.com/product/LM35>`__, `TMP36 <https://www.analog.com/media/en/technical-documentation/data-sheets/TMP35_36_37.pdf>`__, etc)

.. image:: ../../../images/temperature-sensor.jpg
   :target: ../_images/temperature-sensor.jpg

In addition, analog temperature monitors and DroneCAN based sensors can be used.

ArduPilot already has numerous possible sources for temperature reports: ESCs, Smart Batteries, Motor EFI and these independent sensors can be used to replace those devices temperature reports which already exist in ArduPilot. They can also just be logged.

I2C Sensor Setup
================

Attach the sensor to one of the autopilot's I2C ports using SDA and SCL pins. Then set (examples shown for the first sensor):

- :ref:`TEMP1_TYPE<TEMP1_TYPE>` = 0:Disabled, 1:TSYS01, 2:MCP9600, 3:MAX31865 2 or 4 wire, 4:TSYS03, 7:MLX90614, 8:SHT3x, 9:MAX31865 3 wire, 10:TMP119
- :ref:`TEMP1_BUS<TEMP1_BUS>` = the I2C port on which the sensor is attached (0-3).
- :ref:`TEMP1_ADDR<TEMP1_ADDR>` = the sensor's I2C address (0-127).
- :ref:`TEMP1_SRC<TEMP1_SRC>` = the temperature reporting device type that should have its temperature report replaced with this sensor's. (Optional)
- :ref:`TEMP1_SRC_ID<TEMP1_SRC_ID>` = identifies the individual device, of the above type, that should have its report replaced. (Optional)

.. note:: Each I2C device on any single bus must have a unique address. If more than one of the same type of I2C temperature sensor is used, ensure each is configured with a unique address. Some breakout boards include jumpers for this purpose. Refer to the product datasheet for specific instructions regarding I2C address configuration.

.. note:: The MAX31865 is an SPI device, which uses the same parameters and basic configuration procedure as I2C sensors but must be connected to an SPI port rather than an I2C port. Some autopilots do not expose an external SPI port, in which case the MAX31865 cannot be easily used.

.. note:: The MLX90614 sensor is an infrared thermometer for non-contact temperature measurements. Its I2C address is 90 so :ref:`TEMP1_ADDR<TEMP1_ADDR>` = 90 for this type of sensor.

Analog Sensor Setup
===================

Attach the sensor to an analog input pin (an unused rssi input, analog airspeed input, battery voltage input, or current monitor input pin, for example). The pin number can be determined from the autopilot's wiki page. Use care not to exceed the pin's rated voltage (typically 3.3 volts) with the sensor output. Then set (examples shown for the first sensor):

- :ref:`TEMP1_TYPE<TEMP1_TYPE>` = 5 : Analog
- :ref:`TEMP1_PIN<TEMP1_PIN>` = the analog pin number (for example: 2:Pixhawk/Pixracer/Navio2/Pixhawk2_PM1, 5:Navigator, 13:Pixhawk2_PM2/CubeOrange_PM2, 14:CubeOrange, 16:Durandal, 100:PX4-v1, etc.)

The output voltage vs temperature curve of the sensor can be adjusted to match its characteristic via a polynomial (up to 4th order). Fit the curve via the product datasheet, a spreadsheet application, MATLAB, Python/numpy, etc:

``deg = a0 + a1*voltage + a2*voltage^2 + a3*voltage^3 + a4*voltage^4``

- :ref:`TEMP1_A0<TEMP1_A0>` = a0 
- :ref:`TEMP1_A1<TEMP1_A1>` = a1
- :ref:`TEMP1_A2<TEMP1_A2>` = a2
- :ref:`TEMP1_A3<TEMP1_A3>` = a3
- :ref:`TEMP1_A4<TEMP1_A4>` = a4

DroneCAN Setup
==============

Make sure the CAN port is setup. (example below for first CAN port using first driver):

- :ref:`CAN_P1_DRIVER<CAN_P1_DRIVER>` = 1 (First driver)
- :ref:`CAN_D1_PROTOCOL<CAN_D1_PROTOCOL>` = 1 (DroneCAN)

Then set (examples shown for first sensor):

- :ref:`TEMP1_TYPE<TEMP1_TYPE>` = 6 (DroneCAN)

Sensor Device ID
================

In firmware 4.8 and later, each temperature sensor has a read-only :ref:`TEMP1_DEV_ID<TEMP1_DEV_ID>` parameter, similar to the device IDs of compasses and other sensors. It encodes the sensor's bus type, bus, address and sensor type, and lets a ground station identify which sensor is which. It is zero if the sensor has not been detected, so it can be used to check that a sensor has been set up correctly.

- For analog sensors, the analog pin number is used as the address. The ID follows changes to :ref:`TEMP1_PIN<TEMP1_PIN>` without a reboot. It is nonzero once the pin has been accepted, even if nothing is connected, so it cannot be used to check that an analog sensor is present.
- For DroneCAN sensors, the address is the node ID of the first node heard since boot that sends the ID set in :ref:`TEMP1_MSG_ID<TEMP1_MSG_ID>`, so sensors on the same node share a device ID. Every node sending that ID updates the reading, so give each temperature source its own ID. If you change :ref:`TEMP1_MSG_ID<TEMP1_MSG_ID>`, reboot before using :ref:`TEMP1_DEV_ID<TEMP1_DEV_ID>` to identify the new source.

Logging/OSD
===========

Several peripherals have the possibility of reporting temperature if their hardware permits: ESCs, EFIs, Smart Batteries, etc. However, if their hardware does not include a temperature sensor, it's possible to redirect a discrete temperature sensor's report to be included with another device's report. We will use the first temperature sensor below as an example. This also allows the OSD ESC or Airspeed (if DroneCAN) temperature panel to be used for OSD display of the temperature sensor if an ESC temperature is not being reported.

- :ref:`TEMP1_SRC<TEMP1_SRC>` will designate which device's temperature report will be replaced by this temperature sensor's data. ie: if set to 1, then an ESC's report of temperature(usually null due to lack of hardware capability).
- :ref:`TEMP1_SRC_ID<TEMP1_SRC_ID>` replaces a specific instance of a system component's temperature report with this temp sensor's. ie: if set to 4, with the above param set to 1, the fourth instance of an ESC (ie 4th motor/servo output with a motor/throttle function) will have its temperature report replaced.

- :ref:`TEMP_LOG<TEMP_LOG>` = 0: No logging, 1: Log temperature reports from all temperature sensors, including those also being reported in other device reports, 2: Only those with ``TEMPx_SRC`` set to NONE, eg. not being logged elsewhere.
