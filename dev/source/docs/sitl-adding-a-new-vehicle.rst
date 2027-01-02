.. _sitl-adding-a-new-vehicle:

=================================
Adding a Vehicle Dynamics Model
=================================

SITL includes simple built-in physics models for multicopters and fixed-wing
planes. JSON files can set the parameters of these models without changing
ArduPilot source code. This is different from the :ref:`JSON simulator
interface <sitl-with-JSON>`, which connects an external physics simulator to
SITL.

The model files below are examples of the built-in model formats:

* `Multicopter: Callisto.json
  <https://github.com/ArduPilot/ardupilot/blob/master/Tools/autotest/models/Callisto.json>`__
* `Plane: skywalker_2013.json
  <https://github.com/ArduPilot/ardupilot/blob/master/Tools/autotest/models/skywalker_2013.json>`__

Using a model file
==================

The JSON file sets physics-model values; it does not define all aspects of a
vehicle. For a multicopter, choose a supported frame layout (such as
``quad``, ``x`` or ``octa-quad``) as well. For a plane, the JSON file supplies
aerodynamic coefficients for the built-in plane model. Neither file replaces
the autopilot parameter file, which configures such things as the motor
outputs, control surfaces and tuning.

To try a file from an ArduPilot checkout, put it in
``Tools/autotest/models/`` and refer to it from the SITL model name. For
example, from the ArduPilot checkout root:

.. code-block:: bash

    ./build/sitl/bin/arducopter --model="octa-quad-cwx:@ROMFS/models/Callisto.json"
    ./build/sitl/bin/arduplane --model="plane:@ROMFS/models/skywalker_2013.json"

The part before the colon selects the built-in frame/model; the part after it
names the JSON file. ``@ROMFS/models/`` refers to files embedded in the SITL
binary, so rebuild SITL after adding a model file. The model loaders also
accept a file path accessible to SITL instead of an ``@ROMFS`` path.

Multicopter models
==================

The multicopter model file contains optional numeric values. Values not
specified use the built-in defaults. The Callisto example is an octa-quad
model; its ``num_motors`` value should agree with the motor count of the
selected frame.

The main fields are:

* ``mass``: total mass in kg.
* ``diagonal_size``: diagonal motor-to-motor distance in m.
* ``refSpd``, ``refAngle``, ``refVoltage``, ``refCurrent``, ``refAlt`` and
  ``refBatRes``: values from a reference flight at steady speed and fixed
  lean angle, used to estimate drag. Use speed in m/s, lean angle in degrees,
  voltage in V, current in A, altitude AMSL in m, and battery resistance in
  ohms. The Callisto example comments describe the test conditions.
  ``refTempC`` is also accepted as a temperature in degrees C, but is
  currently unused.
* ``maxVoltage`` and ``battCapacityAh``: full battery voltage in V and
  capacity in Ah. A capacity of zero means unlimited.
* ``hoverThrOut``: throttle output at hover, from 0 to 1.
* ``propExpo``: thrust expo, corresponding to ``MOT_THST_EXPO``.
* ``refRotRate``: approximate terminal yaw rate in degrees/s.
* ``pwmMin``, ``pwmMax``, ``spin_min`` and ``spin_max``: motor output limits
  and spin fractions, corresponding to the motor parameters noted in the
  example.
* ``slew_max``: maximum motor slew rate in throttle fraction per second; zero
  disables slew limiting.
* ``disc_area``: total effective rotor disc area in m^2. Coaxial rotors count
  as one rotor for this value.
* ``mdrag_coef`` and ``bbdrag_coef``: momentum-drag and bluff-body-drag
  scaling coefficients.
* ``moment_inertia``: optional moment of inertia as a three-number
  ``[x, y, z]`` array in kg m^2. If omitted or any component is zero, SITL
  estimates it from mass and diagonal size.
* ``num_motors``: motor count; it should match the selected frame layout.

The model can also override motor geometry for individual motors. Use
``motor1_position`` through ``motorN_position`` for each motor's position
vector, ``motor1_vector`` through ``motorN_vector`` for its thrust vector, and
``motor1_yaw`` through ``motorN_yaw`` for its yaw factor. Position, thrust and
moment-of-inertia vectors are three-number arrays. Motor positions are in
metres; thrust vectors specify the direction of thrust (the default is
``[0, 0, -1]``), and positive yaw factor is clockwise. These values adjust
the motors of an existing supported frame; they do not add a new frame
layout or motor mixer.

Plane models
============

The plane file contains aerodynamic coefficients and geometry for the
built-in fixed-wing model. The ``skywalker_2013.json`` file is a complete
example, based on the Skywalker aerodynamic data. Fields are optional; an
omitted field keeps the built-in default. The main groups are:

* ``s``, ``b`` and ``c``: wing area (m^2), wingspan (m) and mean chord (m).
* ``c_lift_0``, ``c_lift_deltae``, ``c_lift_a`` and ``c_lift_q``: lift
  coefficients for zero angle of attack, elevator, angle of attack and pitch
  rate.
* ``mcoeff``, ``oswald`` and ``alpha_stall``: stall-transition shape,
  Oswald efficiency and stall angle. ``alpha_stall`` is in radians.
* ``c_drag_p``, ``c_drag_q`` and ``c_drag_deltae``: parasite, pitch-rate and
  elevator drag coefficients.
* ``c_y_*``: side-force coefficients; ``c_l_*``: rolling-moment
  coefficients; ``c_m_*``: pitching-moment coefficients; and ``c_n_*``:
  yawing-moment coefficients. Suffixes identify the relevant state or
  control input (for example, ``_b`` for sideslip, ``_p`` and ``_r`` for
  roll/yaw rate, and ``_deltaa``, ``_deltae`` or ``_deltar`` for control
  surfaces).
* ``deltaa_max``, ``deltae_max`` and ``deltar_max``: maximum aileron,
  elevator and rudder deflections in radians.
* ``CGOffset``: three-number ``[x, y, z]`` array for the centre-of-gravity
  offset, in metres.

The aerodynamic coefficients are model coefficients, not autopilot
parameters. Keep angles in radians where specified, and use the example's
field names exactly.

Making a model available by name
================================

To let ``sim_vehicle.py`` select a new model by a short frame name, add its
JSON file under ``Tools/autotest/models/`` and add a frame entry to
``Tools/autotest/pysim/vehicleinfo.json``. Set the entry's ``model`` field to
the base frame followed by the embedded JSON path, as in the existing
``Callisto`` entry:

.. code-block:: json

    "MyCopter": {
        "model": "octa-quad-cwx:@ROMFS/models/MyCopter.json",
        "waf_target": "bin/arducopter",
        "default_params_filename": [
            "default_params/copter.parm",
            "default_params/copter-octaquad.parm"
        ]
    }

For a plane, use a plane model name and ``bin/arduplane`` as the target. Set
``default_params_filename`` to the appropriate existing or model-specific
parameter file(s); those parameter files are separate from the physics JSON.
Then run SITL with the frame name, for example
``sim_vehicle.py -v ArduCopter -f MyCopter``. Rebuild SITL so both the new
model file and the updated vehicle information are embedded.

When testing, check the startup output for the model-load message and confirm
that the selected frame's motor count and autopilot parameters match the
aircraft. Multicopter JSON values become defaults for ``SIM_FRM_*``
parameters, so previously saved SITL parameter values can override them; use
a fresh parameter store or reset those parameters when validating changes.
