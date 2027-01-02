.. _extended-kalman-filter:

=====================================================
Extended Kalman Filter Navigation Overview and Tuning
=====================================================

This article describes the Extended Kalman Filter (EKF3) algorithm used
to estimate vehicle position, velocity and angular
orientation based on rate gyroscopes, accelerometer, compass
(magnetometer), GPS, airspeed and barometric pressure measurements. It
includes both an overview of the algorithm and information about the
available tuning parameters.

Overview
========

The EKF3 estimates the vehicle's:

- Attitude (roll, pitch and yaw)
- Velocity
- Position
- Gyro biases
- Accelerometer biases
- Wind velocity (horizontal)
- Earth's magnetic field
- Magnetic field offsets in the vehicle's body frame (aka compass biases)
- Height of the terrain below the vehicle (when using optical flow or a range finder)

It can use data from these sensors:

- Gyroscopes and accelerometers (the IMU)
- Compass (magnetometer)
- GPS position and velocity, and GPS yaw from a dual-antenna GPS
- Barometer
- Airspeed sensor
- Range finder
- Optical flow sensor
- Range beacons
- External navigation systems (position, velocity and yaw)
- Body frame odometry (e.g. visual odometry)
- Wheel encoders

Which sensors are used depends on the vehicle and its configuration. See
:ref:`EKF Source Selection and Switching <copter:common-ekf-sources>`.

The EKF's advantages over simpler complementary filter algorithms (e.g. DCM) include:

- It is better able to reject measurements with significant errors, so the vehicle is less susceptible to faults that affect a single sensor. It can do this because it fuses the measurements that its sources select and that pass its consistency checks.
- It estimates offsets (aka biases) in the vehicle's compass readings and also the earth's magnetic field, making it less sensitive to compass calibration errors.
- It supports optional sensors such as optical flow and laser range finders to assist navigation.

.. _extended-kalman-filter_states:

States
======

The filter estimates 24 states. They are:

=========== ============================================================
States      Description
=========== ============================================================
0 to 3      Attitude, as a quaternion
4 to 6      Velocity in the North, East and Down directions
7 to 9      Position in the North, East and Down directions
10 to 12    Gyro biases (X, Y and Z axes)
13 to 15    Accelerometer biases (X, Y and Z axes)
16 to 18    Earth's magnetic field (North, East and Down directions)
19 to 21    Magnetic field offsets, aka compass biases (X, Y and Z axes in the vehicle's body frame)
22 to 23    Wind velocity (North and East directions)
=========== ============================================================

Not all states are always in use. For example the wind states are not
estimated unless the vehicle is a fly-forward vehicle (which assumes zero sideslip) or
the drag model is in use, and the
magnetic field states are not estimated when the compass is not being used. A
state that is not in use normally has its variance and covariances held at zero.

The filter's 24 states (all of the above except the terrain height) are defined
in the ``state_elements`` struct in
`AP_NavEKF3_core.h <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_NavEKF3/AP_NavEKF3_core.h>`__
(search for "struct state_elements").

.. _extended-kalman-filter_terminology:

Terminology
===========

**Bias**: A steady error in a sensor's output. For example a gyroscope that reports a
small rotation rate when it is not rotating has a gyro bias. The filter
estimates biases as states so that it can remove them from the sensor
data. The magnetic field offsets in the vehicle's body frame (aka compass
biases) are another example.

**Core (or lane)**: One running copy of the filter. EKF3 runs one core per enabled IMU (see :ref:`EK3_IMU_MASK<copter:EK3_IMU_MASK>`) and the primary
core is the one whose estimates the vehicle uses. See
:ref:`EKF3 Affinity and Lane Switching <copter:common-ek3-affinity-lane-switching>`.

.. _extended-kalman-filter_term_covariance:

**Covariance**: A measure of how the errors in two states are related. If the covariance is
non-zero, learning the true value of one state also tells the filter something
about the other. This is how a measurement of one thing, such as GPS
velocity, can correct a state that is not measured directly, such as a gyro
bias. The covariances are all of the elements of the state covariance matrix except
the diagonal.

**Delayed time horizon**: The filter does its fusion on data from a short time in the past, so that
measurements from sensors with different delays can be lined up in time.
An output predictor then brings the result forward to the present.
See :ref:`Sensor lag, Delayed Time Horizon and Output Predictor <extended-kalman-filter_delayed_horizon>`.

**Fusion**: Using a measurement to correct the states and to reduce their uncertainty.
Also called the correction or the measurement update.

**Gate**: A check that a measurement is consistent with the filter before it is used.
A measurement is normally rejected if its innovation is too large compared with its
expected size, in standard deviations. Parameters that end in ``_I_GATE`` set
the gates.

**Innovation**: The difference between the value the filter predicted for a
measurement from the current states and the measurement itself (predicted minus
measured). A large innovation means the measurement and
the filter disagree. Also called the residual.

.. _extended-kalman-filter_term_jacobian:

**Jacobian (H)**: A row of 24 numbers, one for each of the 24 :ref:`states<extended-kalman-filter_states>`
and in the same order, that specifies how much a measurement would change if that state changed
by a small amount. This is the opposite direction to the Kalman gain, which says how much a
state is changed by a measurement. See
:ref:`Covariance Correction (KHP)<extended-kalman-filter_khp>` for more details.

.. _extended-kalman-filter_term_kalman_gain:

**Kalman gain (K)**: A column of 24 numbers, one for each of the 24 :ref:`states<extended-kalman-filter_states>`
and in the same order. Each number specifies how much that state is changed per unit of innovation, and is
larger when the filter is more certain of the measurement than of that state.

**KHP**: A matrix (24 x 24, the same size and shape as the state covariance matrix) which holds
the correction that a single measurement makes to each element of the state covariance matrix.
It mainly makes the variances smaller. This matrix is subtracted from the state covariance matrix after each fusion. See
:ref:`Covariance Correction (KHP)<extended-kalman-filter_khp>`.

**Measurement**: A value from a sensor, for example a GPS position or a compass reading.
Also called an observation.

**Measurement noise**: How noisy the filter assumes a sensor is. A larger value means the filter
places less weight on that sensor. Parameters that end in ``_M_NSE`` set
measurement noise.

**NED and body frame**: The earth frame has axes pointing North, East and Down. The body frame has
axes fixed to the vehicle: X forward, Y right and Z down.

**Process noise**: How quickly the filter assumes the uncertainty of a state grows during
:ref:`state prediction<extended-kalman-filter_term_state_prediction>`. Parameters that end in ``_P_NSE`` set process noise.

**Quaternion**: Four numbers that describe the vehicle's attitude without the singularities
that roll, pitch and yaw angles have.

**Reset**: Setting a state directly to a measurement, instead of gradually correcting
it, for example a yaw reset or a position reset. Resets are used when the
filter's estimate has drifted too far from the measurements to be corrected
gradually, or to align the yaw after takeoff.

**State**: A quantity the filter estimates, for example the vehicle's North velocity
or the Z gyro bias. The full list is in the States section above.

.. _extended-kalman-filter_term_state_covariance_matrix:

**State covariance matrix (P)**: The 24 x 24 matrix the filter keeps of how uncertain it is about
each state and how the errors in the states are related. The diagonal elements are the
variances and all the other elements are covariances. See
:ref:`State Covariance Matrix<extended-kalman-filter_covariance>`.

.. _extended-kalman-filter_term_state_prediction:

**State prediction**: Moving the states forward in time using the IMU's gyroscope and
accelerometer data, without using any other sensor. These are the first four steps in the
:ref:`Fusion<extended-kalman-filter_fusion>` description. It is also called the prediction,
the forward prediction or the time update. The uncertainty of the states grows during state
prediction because the IMU measurements contain errors.

.. _extended-kalman-filter_term_variance:

**Variance**: A measure of how uncertain the filter is about one state. It is the square
of the standard deviation, so a state with a larger variance is less certain.
The filter's variances are the diagonal of the state covariance matrix.

.. _extended-kalman-filter_structure:

EKF3 Architecture
=================

EKF3 can be thought of as three parts:

#. **Measurements**: Reads data from the sensor
   libraries (IMU, GPS, compass, barometer, airspeed, optical flow, etc)
   and stores it in buffers until the filter is ready to consume it. The
   filter runs on data from a short time in the past (the "delayed time
   horizon") so that every sensor's measurements can be lined up in
   time, whatever delay each sensor has.
#. **Interface**: The set of functions
   that return the filter's results (attitude, velocity, position, wind,
   sensor biases, health and so on) and accept a few commands (for
   example a yaw or position reset). The
   `NavEKF3 <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_NavEKF3/AP_NavEKF3.h>`__
   class is the front end that owns one core per enabled IMU, and the
   `NavEKF3_core <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_NavEKF3/AP_NavEKF3_core.h>`__
   class holds the filter itself. This interface is normally called only by the AHRS
   library (``AP_AHRS``).

   .. note::

      Most code should never need to call the EKF3 interface directly.
      Use the AHRS library instead, which also handles the cases when EKF3
      is not available.

#. **Fusion**: The most complex part that predicts how the states
   change by first adding the latest IMU samples and then correcting the estimate with the latest sensor data.

The following sections describe the state covariance matrix and the fusion part.

.. _extended-kalman-filter_covariance:

State Covariance Matrix
=======================

Alongside the states, the filter keeps a 24 x 24 matrix, called **P**, of
how uncertain it is about each state and how those uncertainties are
related.

-  The **diagonal** elements are the **variances**. Each is the
   uncertainty (squared) of one state, for example the position North or
   the Z gyro bias.
-  All the other elements are **covariances**. Each one describes how
   the errors in two different states are related. For example if the
   estimated velocity is too high, the estimated position will tend to
   be wrong as well, so the velocity and position states have a non-zero
   covariance.

.. image:: ../images/ekf3-covariance-matrix.svg
    :target: ../_images/ekf3-covariance-matrix.svg

Because the covariance between state A and state B is the same as the
covariance between B and A, the matrix is symmetric.

Covariances are what allow a measurement of one thing to correct another.
A GPS velocity measurement, for example, can improve the estimate of
the gyro biases because the filter knows how they are related.

The state covariance matrix is held in the ``Pmut`` variable in `AP_NavEKF3_core.h <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_NavEKF3/AP_NavEKF3_core.h#L1115>`__.
The code accesses ``Pmut`` through the read-only macro ``P`` `defined here <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_NavEKF3/AP_NavEKF3_core.cpp#L10>`__.

.. _extended-kalman-filter_fusion:

Fusion
======

The underlying equations are generated by the scripts in
`libraries/AP_NavEKF3/derivation <https://github.com/ArduPilot/ardupilot/tree/master/libraries/AP_NavEKF3/derivation>`__.
This algorithm is implemented in the
`AP_NavEKF3 <https://github.com/ArduPilot/ardupilot/tree/master/libraries/AP_NavEKF3>`__
library and is based on initial work documented here:
https://github.com/priseborough/InertialNav

The following is a greatly simplified non-mathematical description of
how the filter works:

#. IMU angular rates are integrated to calculate the angular position
#. IMU accelerations are converted using the angular position from body
   X,Y,Z to earth North,East and Down axes and corrected for gravity
#. Accelerations are integrated to calculate the velocity
#. Velocity is integrated to calculate the position

   This process from 1) to 4) is referred to as
   :ref:`'State Prediction'<extended-kalman-filter_term_state_prediction>`. A
   'state' is a variable we are trying to estimate like roll, pitch, yaw,
   height, wind speed, etc. The filter has other states besides
   position, velocity and angles that are assumed to change slowly.
   These include gyro biases, accelerometer biases, wind velocities,
   compass biases and the earth's magnetic field. These other states
   aren't modified directly by the 'State Prediction' step but can be
   modified by measurements as described later.
#. Estimated gyro and accelerometer noise (:ref:`EK3_GYRO_P_NSE<copter:EK3_GYRO_P_NSE>`
   and :ref:`EK3_ACC_P_NSE<copter:EK3_ACC_P_NSE>`) are used to estimate the growth in error in
   the angles, velocities and position calculated using IMU data. Making
   these parameters larger causes the filter's error estimate to grow
   faster. If no corrections are made using other measurements (eg GPS),
   this error estimate will continue to grow. These estimated errors are
   captured in a large matrix called the 'State Covariance Matrix'.

   Steps 1) to 5) are repeated by the main filter for each batch of accumulated IMU
   data (see the delayed time horizon below) until a
   new measurement from another sensor is available.

   If we had a perfect initial estimate, perfect IMU measurements and
   perfect calculations, then we could keep repeating 1) to 4)
   throughout the flight with no other calculations required. However,
   errors in the initial values, errors in the IMU measurements and
   rounding errors in our calculations mean that we can only go for a
   few seconds before the velocity and position errors become too large.

   The Extended Kalman Filter algorithm provides us with a way of
   combining or fusing data from the IMU, GPS, compass, airspeed,
   barometer and other sensors to calculate a more accurate and reliable
   estimate of our position, velocity and angular orientation.

   The following example describes how GPS horizontal position
   measurements are used, however the same principle applies to other
   measurement types (barometric altitude, GPS velocity, etc)

#. When a GPS measurement arrives, the filter calculates the difference
   between the predicted position from 4) and the position from the GPS.
   This difference is called an 'Innovation'.
#. The 'Innovation' from 6), 'State Covariance Matrix' from 5), and the
   GPS measurement error specified by :ref:`EK3_POSNE_M_NSE<copter:EK3_POSNE_M_NSE>` are combined
   to calculate a correction to each of the filter states. This is
   referred to as a 'State Correction'.

   The covariances between the errors in different states, held in the
   off-diagonal elements of the 'State Covariance Matrix', let the EKF
   correct states other than the one being measured. For
   example GPS position measurements are able to correct errors in
   position, velocity, angles and gyro bias.

   The amount of correction is controlled by the assumed ratio of the
   error in the states to the error in the measurements. This means if
   the filter thinks its own calculated position is more accurate than
   the GPS measurement, then the correction from the GPS measurement
   will be smaller. If it thinks its own calculated position is less
   accurate than the GPS measurement, then the correction from the GPS
   measurement will be larger. The assumed accuracy of the GPS
   measurement is controlled by the :ref:`EK3_POSNE_M_NSE<copter:EK3_POSNE_M_NSE>` parameter.
   When the GPS reports its own horizontal accuracy, the filter uses the larger of that
   accuracy and :ref:`EK3_POSNE_M_NSE<copter:EK3_POSNE_M_NSE>`, so the parameter acts as a minimum.
   Making it larger than the reported accuracy causes the filter to think the
   GPS position is less accurate.

#. Because we have now taken a measurement, the amount of uncertainty in
   each of the states that have been updated is reduced. The filter
   calculates the reduction in uncertainty due to the 'State
   Correction' (called 'KHP', see :ref:`Covariance Correction (KHP)<extended-kalman-filter_khp>`),
   subtracts it from the 'State Covariance Matrix' and returns to
   step 1)

Fusion in the Code
------------------

A measurement is used in the filter in two steps, which are repeated for
each sensor each time it provides new data:

#. The ``Select...`` function for the sensor decides if the measurement
   can be used now. For example ``SelectVelPosFusion()`` for GPS and
   barometer data, ``SelectMagFusion()`` for the compass,
   ``SelectFlowFusion()`` for optical flow, ``SelectTasFusion()`` for airspeed
   and ``SelectBetaDragFusion()`` for the sideslip and drag measurements.
#. The ``Fuse...`` function does the work. For example
   ``FuseVelPosNED()``, ``FuseMagnetometer()``, ``FuseOptFlow()``,
   ``FuseAirspeed()``, ``FuseSideslip()`` and ``FuseDragForces()``.

Each ``Fuse...`` function:

-  calculates the **innovation**, which is the difference between the
   value predicted by the states and the measurement,
-  calculates the **Kalman gain** (K), which says how much each state
   should be changed per unit of innovation. A larger measurement noise or
   a smaller uncertainty in the state makes the gain smaller, and
-  calculates **KHP**, which is the correction to each element of the state
   covariance matrix because the measurement has been used. It is a matrix
   the same size as P. See :ref:`Covariance Correction (KHP)<extended-kalman-filter_khp>`.

The state corrections and KHP are then applied by ``FinishFusion()``, which
the ``Fuse...`` functions call at their end. It:

-  corrects the states, ``state = state - K * innovation``, and
-  corrects the state covariance matrix, ``P = P - KHP``.

Using a measurement makes the filter more certain, so it reduces the
variances. If the correction would make a variance negative,
``FinishFusion()`` skips the fusion (except for the airspeed, sideslip and drag
fusions, which skip this check).

.. _extended-kalman-filter_khp:

Covariance Correction (KHP)
---------------------------

The "Fusion" section above ends with the filter reducing its uncertainty because
it has successfully fused a sensor measurement. "Fusion in the Code" shows the step in the code that
does this, ``P = P - KHP``. This section explains what KHP is.

**What it is for.** The :ref:`state covariance matrix<extended-kalman-filter_term_state_covariance_matrix>` P is the filter's record of how certain it
is about each of its states. The more certain it is about a state, the less a sensor
measurement will correct it. KHP is how P is corrected when a measurement is used, which mainly makes P smaller (i.e. more certain). Without it the
filter would never become more certain as measurements arrive, and would keep correcting its
states too much. If KHP is wrong, P is wrong. If P is too low (i.e. overconfident), the filter
mostly ignores measurements. The filter needs P to stay a valid state covariance matrix, with
every :ref:`variance<extended-kalman-filter_term_variance>` zero or larger, so that its corrections stay correct.

P grows during each :ref:`state prediction<extended-kalman-filter_term_state_prediction>` step because of IMU noise, and each fusion corrects it by KHP.
How certain the filter is depends on the balance between the two.

**What it contains.** KHP is a 24 x 24 matrix, the same size as P. The name
is the product of its three parts, ``K * H * P``:

-  **K** is the :ref:`Kalman gain<extended-kalman-filter_term_kalman_gain>`, one value for each of the 24 states.
-  **H** is the measurement :ref:`Jacobian<extended-kalman-filter_term_jacobian>`, also one value
   for each of the 24 states. Most of them are zero.
-  **P** is the :ref:`state covariance matrix<extended-kalman-filter_term_state_covariance_matrix>`.

``H * P`` is one value for each of the 24 states. It
says how strongly each state is correlated with the measurement. Then
``KHP[i][j] = K[i] * (H * P)[j]``. Row ``i`` is the Kalman gain ``K[i]`` of state ``i``
multiplied by the same row (H * P) every time.

.. image:: ../images/ekf3-khp.svg
    :target: ../_images/ekf3-khp.svg

**How it is used.** Each ``Fuse...`` function calculates K and KHP. Then
``FinishFusion()``:

#. checks that no variance would go negative. If ``KHP[s][s] > P[s][s]`` for
   any state ``s``, the fusion is skipped. The airspeed, sideslip and drag fusions skip this check,
#. corrects the states,
#. averages KHP with its transpose, so the correction is symmetric, and
   subtracts the result from P, and
#. limits the variances to keep the matrix well conditioned.

**States that are left out.** A fusion can leave a state out by setting its Kalman gain
``K[i]`` to zero. The state is then not changed by this measurement. For example the
wind states are left out while wind learning is inhibited, and the magnetic
field states are left out while the magnetometer states are inhibited.

This also zeros the whole of that state's row in KHP, because every value in
row ``i`` is multiplied by ``K[i]``. Column ``i`` is not zero, because it
contains the other states' Kalman gains. When KHP is averaged with its transpose, the
:ref:`covariance<extended-kalman-filter_term_covariance>` between the left-out state and the other states receives only half
of the correction.

**In the code.** KHP is the ``KHP`` variable and the gain K is the ``Kfusion`` variable.
Both are
`declared here <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_NavEKF/AP_NavEKF_core_common.h#L45>`__.

.. _extended-kalman-filter_delayed_horizon:

Sensor lag, Delayed Time Horizon and Output Predictor
-----------------------------------------------------

This section explains how EKF3 deals with sensor lag.

Sensors report their data some time after the measurement was actually taken.
While an IMU has almost no lag, a barometer or optical flow sensor often lags by tens of
milliseconds, a typical GPS lags by 100 to 200ms.

The EKF gives its most accurate result when each measurement is fused with the
states from the moment it was taken, together with the other sensors' data from
that same moment. The filter therefore does its fusion at a time slightly in
the past, when the data from all of the sensors for that moment is available.

EKF3 handles this with two parts that work at different times:

-  **The delayed time horizon**: the main filter runs a short time in the past.
   The IMU samples and the measurements from each sensor are stored in buffers,
   and each measurement is fused when the delayed time horizon reaches its time,
   using the newest stored sample at or before that time. Older samples are
   discarded, and a sample more than 100 ms behind the delayed time horizon is
   not used. This lines up all the sensors in time, whatever their individual lags.
-  **The output predictor**: the result at the delayed time horizon is too old
   to fly with so the output predictor propagates it forward to the present by
   applying the IMU measurements that have arrived since. It uses only IMU
   data. No GPS, compass, barometer or other sensor data goes into this
   prediction directly.

How far in the past the delayed time horizon is depends on the longest of the
sensor delays. The filter stores enough history to cover the largest of the
following and, within the ranges of the parameters, this is never more than
250 ms. The delays set by the ``EK3_`` parameters are always included, even
if that sensor is not in use, while the GPS, airspeed and visual odometry delays
are only included if that sensor is in use:

-  one filter time step (12 ms)
-  :ref:`EK3_FLOW_DELAY<copter:EK3_FLOW_DELAY>` (default 10 ms)
-  :ref:`VISO_DELAY_MS<copter:VISO_DELAY_MS>` (default 10 ms), if visual odometry is
   enabled
-  :ref:`EK3_BCN_DELAY<copter:EK3_BCN_DELAY>` (default 50 ms)
-  :ref:`EK3_HGT_DELAY<copter:EK3_HGT_DELAY>` (default 60 ms)
-  a fixed 60 ms for the magnetometer
-  a fixed 100 ms for the airspeed sensor (if one is present)
-  the GPS delay, if a GPS is in use. This is set by
   :ref:`GPS1_DELAY_MS<copter:GPS1_DELAY_MS>` (or
   :ref:`GPS2_DELAY_MS<copter:GPS2_DELAY_MS>` for the second GPS) or, if that is
   zero, is the default for the detected type of GPS

The history is stored in whole filter time steps. A time step is 12 ms, or one
main loop period if that is longer, which is 20 ms at the 50 Hz loop rate that
is the default on Plane and Rover. The time covered can therefore be somewhat
longer than the largest delay, and the delayed time horizon is longer at lower
loop rates.

The output predictor integrates only IMU data, so errors in that data (such as
the gyro and accelerometer biases) make it drift away from the true state. To
reduce this, the filter compares the output predictor's state at the delayed
time horizon with the filter's own state for that same moment, and corrects the
output predictor's state by a fraction of the difference at each step. Velocity and position are corrected
through a PI controller whose time constant is set by
:ref:`EK3_TAU_OUTPUT<copter:EK3_TAU_OUTPUT>`. Attitude is corrected through a
gain that becomes gentler as the delay gets longer. The longer the delayed time
horizon, the longer the predictor must run on the IMU alone, and the more error
builds up before it is corrected. The size of the difference, before the
correction is applied, is logged as the XKF5 **eAng**, **eVel** and **ePos** fields (see
:ref:`Interpreting Log Data <extended-kalman-filter_interpreting_log_data>`).

Tuning Parameters
=================

Which sensors are used depends on the vehicle and its configuration. See
:ref:`EKF Source Selection and Switching <copter:common-ekf-sources>`.

To use more than one sensor of the same type, see
:ref:`EKF3 Affinity and Lane Switching <copter:common-ek3-affinity-lane-switching>`.

General
-------

.. _extended-kalman-filter_ahrs_ekf_use:

:ref:`AHRS_EKF_TYPE<copter:AHRS_EKF_TYPE>`
++++++++++++++++++++++++++++++++++++++++++

This selects which Kalman filter is used for attitude and position
estimation: 3 = EKF3 (the default), 2 = EKF2, 0 = no EKF (the DCM is used
instead, on vehicles that support this).

Gyroscopes and Accelerometers
-----------------------------

:ref:`EK3_GYRO_P_NSE<copter:EK3_GYRO_P_NSE>`
++++++++++++++++++++++++++++++++++++++++++++

This noise controls the growth of estimated error due to gyro
measurement errors excluding bias. Increasing it makes the filter trust
the gyro measurements less and other measurements more.

:ref:`EK3_GBIAS_P_NSE<copter:EK3_GBIAS_P_NSE>`
++++++++++++++++++++++++++++++++++++++++++++++

This noise controls the growth of gyro bias state error estimates.
Increasing it makes rate gyro bias estimation faster and noisier.

:ref:`EK3_ACC_P_NSE<copter:EK3_ACC_P_NSE>`
++++++++++++++++++++++++++++++++++++++++++

This noise controls the growth of estimated error due to accelerometer
measurement errors excluding bias. Increasing it makes the filter trust
the accelerometer measurements less and other measurements more.

:ref:`EK3_ABIAS_P_NSE<copter:EK3_ABIAS_P_NSE>`
++++++++++++++++++++++++++++++++++++++++++++++

This noise controls the growth of the accelerometer bias state
error estimates. Increasing it makes accelerometer bias estimation faster
and noisier.

Compass
-------

:ref:`EK3_MAG_CAL<copter:EK3_MAG_CAL>`
++++++++++++++++++++++++++++++++++++++

This parameter controls when the filter uses the 3-axis magnetometer
fusion, which estimates the earth's magnetic field and the body's magnetic
field offsets (the "compass offsets"), and when it uses the simpler heading
fusion, which does not:

-  ``EK3_MAG_CAL = 0``: heading fusion on the ground, 3-axis fusion in flight
-  ``EK3_MAG_CAL = 1``: 3-axis fusion only when manoeuvring
-  ``EK3_MAG_CAL = 2``: heading fusion at all times
-  ``EK3_MAG_CAL = 3``: heading fusion on the ground, 3-axis fusion after
   the first in-air field and yaw reset has completed
-  ``EK3_MAG_CAL = 4``: 3-axis fusion at all times
-  ``EK3_MAG_CAL = 7``: 3-axis fusion on the ground and after the first
   in-air field and yaw reset has completed
-  ``EK3_MAG_CAL = 8``: same as 3, but the first in-air field and yaw reset
   can also happen after descending more than 2.5m below the takeoff height,
   for vehicles dropped in :ref:`Throw mode<copter:throw-mode>`

3-axis fusion is only suitable when the external magnetic field
environment is stable. The default is 3 for Copter, 0 for Plane and 2 for Rover.

:ref:`EK3_MAG_M_NSE<copter:EK3_MAG_M_NSE>`
++++++++++++++++++++++++++++++++++++++++++

This is the RMS value of noise in magnetometer measurements, in Gauss.
Increasing this noise parameter reduces the weighting on magnetometer
measurements. This would make the filter yaw less affected by magnetometer
errors, but more affected by Z gyro drift. See the section on
interpreting EKF3 log data for more information on using log data to
help set this parameter.

:ref:`EK3_MAG_I_GATE<copter:EK3_MAG_I_GATE>`
++++++++++++++++++++++++++++++++++++++++++++

This parameter scales the threshold used for the magnetometer
measurement innovation consistency check. Decreasing it makes it more
likely that good measurements will be rejected. Increasing it makes it
more likely that bad measurements will be accepted. It is set as a percentage of the standard deviation of the innovation (which includes the filter's own uncertainty). For example a
setting of 300 means that innovations greater than 3 x that standard
deviation will cause the measurement to be rejected.

:ref:`EK3_MAGB_P_NSE<copter:EK3_MAGB_P_NSE>`
++++++++++++++++++++++++++++++++++++++++++++

This noise controls the growth of body magnetic field state error
estimates. Increasing it makes compass offset estimation faster and
noisier.

:ref:`EK3_MAGE_P_NSE<copter:EK3_MAGE_P_NSE>`
++++++++++++++++++++++++++++++++++++++++++++

This noise controls the growth of earth magnetic field state error
estimates. Increasing it makes earth magnetic field estimation
faster and noisier.

Airspeed and Wind
-----------------

:ref:`EK3_EAS_M_NSE<copter:EK3_EAS_M_NSE>`
++++++++++++++++++++++++++++++++++++++++++

This is the RMS value of noise in equivalent airspeed measurements used by
planes. Increasing it reduces the weighting on these measurements, which makes
the wind speed estimate less noisy and slower to converge, but also increases
navigation errors when dead-reckoning without GPS. See the section on
interpreting EKF3 log data for more information on using log data to
help set this parameter.

:ref:`EK3_EAS_I_GATE<copter:EK3_EAS_I_GATE>`
++++++++++++++++++++++++++++++++++++++++++++

This parameter scales the threshold used for the airspeed measurement
innovation consistency check. Decreasing it makes it more likely that
good measurements will be rejected. Increasing it makes it more likely
that bad measurements will be accepted. It is set as a percentage of the standard deviation of the innovation (which includes the filter's own uncertainty). For example a
setting of 300 means that innovations greater than 3 x that standard
deviation will cause the measurement to be rejected.

:ref:`EK3_WIND_P_NSE<copter:EK3_WIND_P_NSE>`
++++++++++++++++++++++++++++++++++++++++++++

This noise controls the growth of wind state error estimates. Increasing
it makes wind estimation faster and noisier.

:ref:`EK3_WIND_PSCALE<copter:EK3_WIND_PSCALE>`
++++++++++++++++++++++++++++++++++++++++++++++

This controls how much the process noise on the wind states is increased when
gaining or losing altitude, to take into account changes in wind speed and
direction with altitude. Increasing this parameter increases how rapidly the
wind states adapt when changing altitude, but does make wind speed estimation noisier.

Optical Flow
------------

:ref:`EK3_FLOW_M_NSE<copter:EK3_FLOW_M_NSE>`
++++++++++++++++++++++++++++++++++++++++++++

This parameter allows for optical flow rate measurement errors and
noise. It represents the expected RMS error in rad/sec. If set too large
the position will drift more. If set too small the position and velocity
output from the EKF will become noisy and there is a risk that the EKF
could start rejecting optical flow measurements during manoeuvres.

:ref:`EK3_FLOW_I_GATE<copter:EK3_FLOW_I_GATE>`
++++++++++++++++++++++++++++++++++++++++++++++

This parameter controls the maximum difference between the
measured optical flow rates and the predicted rates before the EKF
starts to reject the measurements. Reducing this parameter makes it more
likely that valid optical flow rate measurements will be rejected.
Increasing this parameter makes it more likely that invalid optical flow
rate measurements will be accepted. It is set as a percentage of the standard deviation of the innovation (which includes the filter's own uncertainty). For example a
setting of 300 means that innovations greater than 3 x that standard
deviation will cause the measurement to be rejected.

:ref:`EK3_FLOW_DELAY<copter:EK3_FLOW_DELAY>`
++++++++++++++++++++++++++++++++++++++++++++

This is the number of msec that the optical flow measurements lag behind
the IMU measurements. It is the time from the end of the optical flow
averaging period and does not include the delay due to the 100 msec of
averaging within the flow sensor.

:ref:`EK3_FLOW_MAX<copter:EK3_FLOW_MAX>`
++++++++++++++++++++++++++++++++++++++++

This parameter controls the maximum amount of optical flow rate (in
rad/sec) that will be accepted as a valid measurement by the EKF. This
helps to reject measurements corrupted during data transfer or when the
flow sensor is unable to keep up with the motion of the vehicle.

Position and Velocity (GPS and External Navigation)
---------------------------------------------------

:ref:`EK3_VELNE_M_NSE<copter:EK3_VELNE_M_NSE>`
++++++++++++++++++++++++++++++++++++++++++++++

This sets a lower limit, in m/s, on the speed accuracy reported by the GPS
receiver that is used to set the horizontal velocity observation noise. If the
GPS receiver does not provide a speed accuracy estimate, this parameter value is
used. If you increase this parameter, the filter will think the GPS is
more noisy and will place less weighting on the horizontal GPS velocity
measurements.

If this parameter is set too small, then the filter will constantly
react to noise in the GPS measurement which will cause the filter roll
and pitch angles to be noisy. If you have the vehicle outside with a
clear view of the sky and away from buildings and other large objects,
then the HUD in Mission Planner should be steady. If it is moving around
noticeably, then it is likely the GPS noise is too high for the filter
setting. This will also result in continual and rapid small angle and
position changes in copters during loiter.

If this parameter is set too high then the filter will not take full
advantage of the GPS velocity information, will wander more in position
and will be more susceptible to GPS position glitches.

See the section on interpreting EKF3 log data for more information on
using log data to help set this parameter.

:ref:`EK3_VELD_M_NSE<copter:EK3_VELD_M_NSE>`
++++++++++++++++++++++++++++++++++++++++++++

This sets a lower limit, in m/s, on the speed accuracy reported by the GPS
receiver that is used to set the vertical velocity observation noise. If the
GPS receiver does not provide a speed accuracy estimate, this parameter value is
used. If you increase this parameter, the filter will think the GPS is
more noisy and will place less weighting on the vertical GPS velocity
measurements.

If this parameter is set too small, then the filter will constantly
react to noise in the GPS measurement which will cause the filter height
to be noisy. In copters this will cause the copter to jiggle up and down.

If this parameter is set too high then the filter will not take full
advantage of the GPS velocity information, and will be more susceptible
to Barometer height glitches.

See the section on interpreting EKF3 log data for more information on
using log data to help set this parameter.

:ref:`EK3_VEL_I_GATE<copter:EK3_VEL_I_GATE>`
++++++++++++++++++++++++++++++++++++++++++++

This parameter scales the threshold used for the GPS velocity
measurement innovation consistency check. Decreasing it makes it more
likely that good measurements will be rejected. Increasing it makes it
more likely that bad measurements will be accepted. It is set as a percentage of the standard deviation of the innovation (which includes the filter's own uncertainty). For example a
setting of 300 means that innovations greater than 3 x that standard
deviation will cause the measurement to be rejected.

If :ref:`EK3_GLITCH_RAD<copter:EK3_GLITCH_RAD>` is 0 the velocity innovations
are fused instead of rejected if they exceed the gate size.

:ref:`EK3_POSNE_M_NSE<copter:EK3_POSNE_M_NSE>`
++++++++++++++++++++++++++++++++++++++++++++++

This is the RMS value of noise in the GPS horizontal position
measurements. If the GPS receiver reports its position accuracy, this
parameter is the lower limit on the noise used, otherwise it is used directly.
If you increase this parameter, the filter will think the
GPS is more noisy and will place less weighting on the horizontal GPS
position measurements.

If this parameter is set too small, then the filter will constantly react
to noise in the GPS position which can cause continual and rapid small
attitude and position changes in copters during loiter.

If this parameter is set too large, then the inertial sensor errors will
cause the filter position to wander slowly as errors in the inertial
calculations are not corrected enough by the GPS. This can cause
excessive wander in position for copters during loiter.

See the section on interpreting EKF3 log data for more information on
using log data to help set this parameter.

:ref:`EK3_POS_I_GATE<copter:EK3_POS_I_GATE>`
++++++++++++++++++++++++++++++++++++++++++++

This parameter scales the threshold used for the GPS position
measurement innovation consistency check. Decreasing it makes it more
likely that good measurements will be rejected. Increasing it makes it
more likely that bad measurements will be accepted. It is set as a percentage of the standard deviation of the innovation (which includes the filter's own uncertainty). For example a
setting of 300 means that innovations greater than 3 x that standard
deviation will cause the measurement to be rejected.

If :ref:`EK3_GLITCH_RAD<copter:EK3_GLITCH_RAD>` is 0 the horizontal position
innovations are fused instead of rejected if they exceed the gate size.

:ref:`EK3_GLITCH_RAD<copter:EK3_GLITCH_RAD>`
++++++++++++++++++++++++++++++++++++++++++++

This parameter controls the maximum radial uncertainty in the filter's
horizontal position (in m). If the uncertainty grows larger than this, for
example because GPS measurements have been rejected for a long time, the
filter position is normally reset to the GPS position. Making this value larger allows
the filter to ignore larger GPS glitches but also means that non-GPS errors
such as IMU and compass can create a larger error in position before the
filter is forced back to the GPS position.

If this is set to 0, GPS innovations are fused instead of rejected if they
exceed the gate size set by :ref:`EK3_VEL_I_GATE<copter:EK3_VEL_I_GATE>` and
:ref:`EK3_POS_I_GATE<copter:EK3_POS_I_GATE>`. This can be useful if poor
quality sensor data is causing GPS rejection and loss of navigation, but it makes
the EKF more susceptible to GPS glitches. The filter position is also not reset
to the GPS position by this check while GPS measurements keep arriving, although
it can still be reset for other reasons, such as a change of GPS receiver or
no GPS measurement having been fused for a while.

Barometer and Range Finder (Height)
-----------------------------------

.. _extended-kalman-filter_ekf_alt_noise:

:ref:`EK3_ALT_M_NSE<copter:EK3_ALT_M_NSE>`
++++++++++++++++++++++++++++++++++++++++++

This is the RMS value of noise in the altitude measurement. If you
increase this parameter, the filter will think the barometer is more
noisy and will place less weighting on its measurements.

A larger value may be required when there is no height source (``EK3_SRCx_POSZ`` = 0).
In that case this parameter also sets the noise of the "synthetic" zero height
measurement while flying, with a minimum of 2 m. On the ground a fixed 2 m is
used.

If this parameter is set too small, then the filter will constantly
react to noise in the barometer measurement which will cause the filter
height to be noisy. In copters this will cause the copter to jiggle up
and down during altitude hold.

If this parameter is set too high, then the height will tend to wander
more and will be more susceptible to GPS vertical velocity glitches.

See the section on interpreting EKF3 log data for more information on
using log data to help set this parameter.

:ref:`EK3_HGT_I_GATE<copter:EK3_HGT_I_GATE>`
++++++++++++++++++++++++++++++++++++++++++++

This parameter scales the threshold used for the height measurement
innovation consistency check. Decreasing it makes it more likely that
good measurements will be rejected. Increasing it makes it more likely
that bad measurements will be accepted. It is set as a percentage of the standard deviation of the innovation (which includes the filter's own uncertainty). For example a setting of 300 means that
innovations greater than 3 x that standard
deviation will cause the
measurement to be rejected. On the ground, while no navigation aiding is in use
(before the filter has started navigating), the check accepts a test ratio up to 3
instead of 1, so this threshold applies once the filter is navigating.

If :ref:`EK3_GLITCH_RAD<copter:EK3_GLITCH_RAD>` is 0 and GPS is the height
source, the vertical position innovations are fused instead of rejected if they
exceed the gate size.

:ref:`EK3_RNG_I_GATE<copter:EK3_RNG_I_GATE>`
++++++++++++++++++++++++++++++++++++++++++++

This parameter controls the maximum difference between the
measured range to ground and the predicted range before the terrain and
height-above-ground estimators start to reject the measurements. (When the range
finder is used as the primary height source, the height measurement is checked
against :ref:`EK3_HGT_I_GATE<copter:EK3_HGT_I_GATE>` instead.) Reducing this parameter makes it more likely
that valid range finder measurements will be rejected. Increasing this
parameter makes it more likely that invalid range finder measurements
will be accepted. It is set as a percentage of the standard deviation of the innovation (which includes the filter's own uncertainty). For example a
setting of 300 means that innovations greater than 3 x that standard
deviation will cause the measurement to be rejected.

.. _extended-kalman-filter_rng_use_hgt:

:ref:`EK3_RNG_USE_HGT<copter:EK3_RNG_USE_HGT>`
++++++++++++++++++++++++++++++++++++++++++++++

The range finder can be used as the primary height source when the vehicle is
below this percentage of the range finder's maximum range (``RNGFNDx_MAX``) and
the primary height source (``EK3_SRCx_POSZ``) is the barometer or GPS. A value
of -1 disables this. The switch to the range finder happens a little below this
height (at 70% of it) and also requires fresh range finder data, a recent terrain
height estimate that is stable (on Copter this is only the case during takeoff
and landing), a low tilt angle and, if the horizontal velocity is known, low
horizontal speed.

.. warning::

   Using the range finder for height is only suitable for low altitude
   and low speed operation over flat surfaces, not for up and away flight. It should
   not be used for terrain following. It is designed for vertical takeoff and
   landing vehicles that climb above the range finder use height before
   commencing the mission, with horizontal position changes below that height
   being limited to a flat region around the takeoff and landing point.

:ref:`EK3_TERR_GRAD<copter:EK3_TERR_GRAD>`
++++++++++++++++++++++++++++++++++++++++++

This parameter specifies the maximum gradient of the terrain below the
vehicle (as a fraction, for example 0.1 is a 10% slope) that is assumed when
fusing range finder data. It influences how rapidly the estimated terrain
height responds to changes in the measurement. It can be increased when
operating over uneven terrain to allow the terrain estimate to change more rapidly.

.. _extended-kalman-filter_interpreting_log_data:

Interpreting Log Data
=====================

Correctly tuning the navigation filter is not possible without some
analysis of the data logged by the filter in the flash logs. The EKF data is
contained in the XKF1, XKF2, XKF3, XKF4 and XKF5 log messages. EKF3 runs one
core ("lane") per enabled IMU and the **C** field of each message gives the core
it is for. How much of this is logged is set by
:ref:`EK3_LOG_LEVEL<copter:EK3_LOG_LEVEL>`. This section describes the meaning of the
various EKF log data and shows examples obtained from plotting data using the
Mission Planner DataFlash log review feature.

XKF1
----

**TimeUS** - time in usec from startup

**C** - EKF3 core this data is for

**Roll** - Roll angle (deg)

**Pitch** - Pitch angle (deg)

**Yaw** - Yaw angle (deg)

**VN,VE,VD** - North,East,Down velocities (m/s)

**PN,PE,PD** - North,East,Down positions (m) relative to the EKF origin

**dPD** - filtered derivative of the vertical position (down)

**GX,GY,GZ** - X,Y,Z Gyro biases (deg/s)

**OH** - height of the EKF origin (normally above mean sea level)

The following figure shows the gyro biases from a plane with a Pixhawk
controller. The gyro biases can be seen to vary at the start and
stabilise about new values as the sensor warms up and reaches its
operating temperature. The cheap MEMS inertial sensors used by our
controllers can have significant bias variation with temperature.

.. image:: ../images/GXYZ.jpg
    :target: ../_images/GXYZ.jpg

XKF2
----

**TimeUS** - time in usec from startup.

**C** - EKF3 core this data is for.

**AX,AY,AZ** - X, Y, Z accelerometer biases.

**VWN,VWE** - North and East wind velocity (m/s). A positive value means
the wind is moving in the direction of that axis, eg a positive North
wind velocity is blowing from the South.

**MN,ME,MD** - North, East, Down earth magnetic field strength (sensor
units). If the filter is learning the magnetic field (which depends on the
:ref:`EK3_MAG_CAL<copter:EK3_MAG_CAL>` setting), these will slowly change during flight as the
filter 'learns' the earth's magnetic field.

.. image:: ../images/MagNED.jpg
    :target: ../_images/MagNED.jpg

**MX,MY,MZ** - X, Y, Z body magnetic field offsets (sensor units). If the
filter is learning the magnetic field (which depends on the :ref:`EK3_MAG_CAL<copter:EK3_MAG_CAL>` setting),
these will slowly change during flight as the filter 'learns' the
offsets of the compass. These have the same meaning as the compass
offsets, but are the opposite sign (eg in the following figure MX
stabilises at a value of +35, indicating that :ref:`COMPASS_OFS_X<copter:COMPASS_OFS_X>`
should be changed by -35, if the core uses the first compass. For the second and
third compasses it is :ref:`COMPASS_OFS2_X<copter:COMPASS_OFS2_X>` and
:ref:`COMPASS_OFS3_X<copter:COMPASS_OFS3_X>`).

.. image:: ../images/MagXYZ.jpg
    :target: ../_images/MagXYZ.jpg

**IDX,IDY** - Innovations in the vehicle's drag acceleration (X and Y axes).

**IS** - Innovation in the vehicle's sideslip.

XKF3
----

This message contains the innovations for each sensor (GPS, barometer,
magnetometer and airspeed). Innovations are the difference between the
value predicted using the IMU data before corrections are applied, and
the value measured by the sensor.

**TimeUS** - Time in usec from startup

**C** - EKF3 core this data is for

**IVN,IVE,IVD** - Innovations for the North,East,Down velocity
measurements (m/s), normally from the GPS but possibly from external navigation. These are an important measure of health for the
navigation filter. If you have good quality IMU and GPS data they will be
small and around zero as shown in the following figure:

.. image:: ../images/VelInnov.jpg
    :target: ../_images/VelInnov.jpg

The noise level on these innovations when the vehicle is not maneuvering
can be used to set the value of :ref:`EK3_VELNE_M_NSE<copter:EK3_VELNE_M_NSE>` and
:ref:`EK3_VELD_M_NSE<copter:EK3_VELD_M_NSE>`. For example in the above figure, the velocity noise
when the vehicle was non-manoeuvring was around +-0.3 m/s for both the
North,East and Down velocities. This means that a good starting value
for \ :ref:`EK3_VELNE_M_NSE<copter:EK3_VELNE_M_NSE>` and :ref:`EK3_VELD_M_NSE<copter:EK3_VELD_M_NSE>` for this example would
be 0.3 m/s.

**IPN,IPE** - Innovations in the North, East position measurements
(m), normally from the GPS but possibly from external navigation. Similarly to the velocity innovations, they should be small and
centred on zero as in the following example:

.. image:: ../images/PosInnov.jpg
    :target: ../_images/PosInnov.jpg

The noise levels on these innovations can be used to set the value of
:ref:`EK3_POSNE_M_NSE<copter:EK3_POSNE_M_NSE>`. In the above figure, the noise sits within a band
of +-0.5m, so a good starting value for :ref:`EK3_POSNE_M_NSE<copter:EK3_POSNE_M_NSE>`
in this example would be 0.5m.

**IPD** - Innovations on the height measurement (m), which is normally the barometer. They
should be small and centered on zero as in the following example,
although transients of around 2m are common when sudden height changes
or manoeuvres are performed due to IMU errors, sensor lag and the effect
of changes in airflow on the barometer reading.

.. image:: ../images/PosDInnov.jpg
    :target: ../_images/PosDInnov.jpg

In the above figure it can be seen that there is a small 1m negative
offset that is removed after 2min. This is due to bias errors on the Z
accelerometers which take time to be learned by the filter and
compensated for. In this example, the underlying sensor noise is low at
about +-0.15m, which indicates a good starting value for
:ref:`EK3_ALT_M_NSE<copter:EK3_ALT_M_NSE>` for plane applications would be 0.15m.

Note: For copter, experience has shown the value of
:ref:`EK3_ALT_M_NSE<copter:EK3_ALT_M_NSE>` normally has to be increased above the theoretical
value to smooth out the height response

**IMX,IMY,IMZ** - Innovations for the Magnetometer X,Y,Z measurements.
These should be centered around zero and not exceed +- 50 during
manoeuvres as shown in the following figure:

.. image:: ../images/MagInnov.jpg
    :target: ../_images/MagInnov.jpg

In the above example :ref:`EK3_MAG_CAL<copter:EK3_MAG_CAL>` was set to 1, so the copter quickly
learnt the magnetometer biases (compass offsets). Although the
underlying noise of the magnetometer is relatively low (5 or less in
most cases), there are other errors due to differences in scale factors
between axes, magnetometer misalignment, and varying magnetic fields
produced by electrical power systems that cause larger errors. Typically
these result in sharp transients of about 50 in the innovations, as can
be seen in the above figure. For this reason the default value of
:ref:`EK3_MAG_M_NSE<copter:EK3_MAG_M_NSE>` is set to 0.05 (which represents a noise of 50 in
sensor units).

The following figure is taken from a slow speed copter flight with a bad
magnetometer calibration and :ref:`EK3_MAG_CAL<copter:EK3_MAG_CAL>` = 0. The innovations vary
noticeably as the vehicle changes its orientation.

.. image:: ../images/BadMagInnov1.jpg
    :target: ../_images/BadMagInnov1.jpg

**IVT** - Innovation for the true airspeed measurement (m/s). This will
be zero or hold its last value if the airspeed is not being used (e.g. the vehicle is on the
ground). It is also calculated when the measurement is then rejected by the gate. On
fly-forward vehicles without an airspeed sensor it shows the innovation of
the synthetic airspeed, which is only used under additional conditions. It should be centered around zero if the airspeed sensor is
calibrated correctly, but will vary in noise level depending on how
gusty the flight conditions are. The following is an example from a
flight with a well calibrated airspeed sensor in moderate wind
conditions of around 7m/s in low turbulence:

.. image:: ../images/ekf_innovation_for_true_airspeed.jpg
    :target: ../_images/ekf_innovation_for_true_airspeed.jpg

A constant offset of 1m/s from zero indicates a steady disagreement between the measured
airspeed and the airspeed the filter predicts from its velocity and wind estimates. This
is often an airspeed error, but errors in those estimates also contribute. Steady airspeed
errors can be caused if the airspeed
sensor is uncovered during initialisation on a windy day resulting in a
significant pressure offset, is out of cal, or has experienced a large
change in temperature since initialisation.

This figure can also be used to set the value for :ref:`EK3_EAS_M_NSE<copter:EK3_EAS_M_NSE>`. For
the example shown above, the total noise (including gusts) is around 1.4
m/s, so this would be a good starting value for :ref:`EK3_EAS_M_NSE<copter:EK3_EAS_M_NSE>`
(which is in equivalent airspeed, so it will differ a little from this true airspeed value).

**IYAW** - Innovation in the yaw angle (deg). This is used when
the yaw is fused as an angle, for example with simple heading fusion or a GPS
yaw measurement.

**RErr** - The accumulated error of this core relative to the active primary
core. It is used to decide when to switch lanes.

**ErSc** - A consolidated error score for this core. Higher numbers are less
healthy. Lane switching uses this score together with the accumulated relative error.
:ref:`EK3_PRIMARY<copter:EK3_PRIMARY>` sets the preferred lane, and selects the lane
when automatic lane switching is disabled, but is not part of the comparison.

XKF4
----

This message contains plots showing how each sensor is performing
relative to the error gates set by the :ref:`EK3_POS_I_GATE<copter:EK3_POS_I_GATE>`,
:ref:`EK3_VEL_I_GATE<copter:EK3_VEL_I_GATE>`, :ref:`EK3_HGT_I_GATE<copter:EK3_HGT_I_GATE>`, :ref:`EK3_MAG_I_GATE<copter:EK3_MAG_I_GATE>` and
:ref:`EK3_EAS_I_GATE<copter:EK3_EAS_I_GATE>`. These parameters control how inconsistent a
measurement is allowed to be before the filter won't use it. When we
refer to inconsistency of measurements in this section, we are talking
about the amount of difference between the measurement predicted by the
filter and the measurement taken by the sensor. Checking measurements
for inconsistencies is particularly important with GPS, because GPS
measurements can have very large transient position and velocity errors
that would cause a crash if they were to be used by the filter. The
following fields are available in XKF4. Each of the **SV**, **SP**, **SH**,
**SM** and **SVT** fields is the square root of the test ratio, so a value below
1 means the measurement passed its gate and a value above 1 means it failed.
The exception is **SH** while the vehicle is on the ground and the filter has
not started navigating, when the height gate accepts a test ratio up to 3, so
**SH** up to about 1.7 can still pass. 1 is the usual threshold.
The filter normally does not use a measurement that fails its gate, although
in some cases (for example when
:ref:`EK3_GLITCH_RAD<copter:EK3_GLITCH_RAD>` is 0) it is still fused. A ratio
can also be reset to zero, for example after a timeout reset, so the ratios
show the result of the gate checks and do not by themselves prove whether a
measurement was fused:

**TimeUS** - Time in usec from startup

**C** - EKF3 core this data is for

**SV** - ratio of the combined GPS velocity inconsistency to the limit
set by the :ref:`EK3_VEL_I_GATE<copter:EK3_VEL_I_GATE>` parameter. For a flight with good GPS data,
this can have the occasional spike to over 1/2, but should never go
above 1. If this line goes above 1, then it indicates that the filter
normally stopped using the GPS velocity data for that period in flight. This
should never happen with good sensor data. The following figure shows
**SV** taken from a quadrotor flight with 9 to 10 satellites in good GPS
conditions, using the default parameters. If this line is too high and
goes above 1 with good GPS, then the :ref:`EK3_VEL_I_GATE<copter:EK3_VEL_I_GATE>` parameter should
be increased. If :ref:`EK3_GLITCH_RAD<copter:EK3_GLITCH_RAD>` is 0, keep both GPS gates at 300 or below to limit the effect of GPS transients.

.. image:: ../images/normalised-gps-velocity-error.jpg
    :target: ../_images/normalised-gps-velocity-error.jpg

**SP** - ratio of the GPS total position inconsistency to the limit set
by the :ref:`EK3_POS_I_GATE<copter:EK3_POS_I_GATE>` parameter. For a flight with good GPS data, this
can have the occasional spike to over 1/2, but should never go above 1.
If this line goes above 1, then it indicates that the filter normally stopped
using the GPS position data for that period in flight. This should never
happen with good sensor data. The following figure shows **SP** taken
from a quadrotor flight with 9 to 10 satellites in good GPS conditions,
using the default parameters. If this line is too high and goes above 1
with good GPS, then the :ref:`EK3_POS_I_GATE<copter:EK3_POS_I_GATE>` parameter should be
increased. If :ref:`EK3_GLITCH_RAD<copter:EK3_GLITCH_RAD>` is 0, keep both GPS gates at 300 or below to limit the effect of GPS transients.

.. image:: ../images/normalised-gps-position-error.jpg
    :target: ../_images/normalised-gps-position-error.jpg

**SH** - ratio of the height inconsistency (normally of the barometer, or of the
active height source) to the limit set by
the :ref:`EK3_HGT_I_GATE<copter:EK3_HGT_I_GATE>` parameter. This can have the occasional spike to
over 1/2, but should never go above 1. If this line goes above 1, then
it indicates that the filter normally stopped using the height data for that
period in flight. This should never happen with good sensor data. The
following figure shows **SH** taken from a quadrotor flight at airspeeds
up to 16 m/s, using the default parameters. If this line is too high and
goes above 1 in flight, then the :ref:`EK3_HGT_I_GATE<copter:EK3_HGT_I_GATE>` parameter should be increased.
Factors that can cause this to be high include airflow past the
autopilot affecting the barometer reading and accelerometer errors due
to sensor drift or aliasing.

.. image:: ../images/normalised-baro-alt-error.jpg
    :target: ../_images/normalised-baro-alt-error.jpg

**SM** - ratio of the worst of the magnetometer X, Y and Z measurement
inconsistencies and the yaw inconsistency (each against its own limit, set by the
:ref:`EK3_MAG_I_GATE<copter:EK3_MAG_I_GATE>` and :ref:`EK3_YAW_I_GATE<copter:EK3_YAW_I_GATE>`
parameters). Only one of these is normally in use, depending on the heading fusion method. This
can have the occasional spike to over 1/2, but should never go above 1.
If this line goes above 1, then it indicates that the filter normally stopped
using the magnetometer data for that period in flight (when 3-axis fusion is used, a failed
axis causes the whole magnetometer sample to be skipped).
This should never happen with good sensor data. The following figure
shows the SM data taken from a quadrotor flight using the
default parameters. If this line is too high and goes above 1 on a
regular basis, then it indicates a problem with the compass calibration
or installation, or, when the yaw gate is used instead (for example for simple
heading, GPS yaw or external navigation yaw), a problem with that yaw source.
It is recommended that the reasons for the errors be investigated first before
resorting to increasing the :ref:`EK3_MAG_I_GATE<copter:EK3_MAG_I_GATE>`
parameter, which applies only to 3-axis magnetometer fusion.

.. image:: ../images/normalised-magnetometer-errors.jpg
    :target: ../_images/normalised-magnetometer-errors.jpg

The next figure shows **SM** taken from a rover
log, with the throttle demand **ThrOutR** also plotted.

.. image:: ../images/roverMagSpikes.jpg
    :target: ../_images/roverMagSpikes.jpg

The large spikes above 1 every time the throttle steps up, and the large
values during throttle operation can be clearly seen. In this example it
would be recommended that steps be taken to reduce the amount of compass
interference.

**SVT** - ratio of the airspeed measurement inconsistency to the limit
set by the :ref:`EK3_EAS_I_GATE<copter:EK3_EAS_I_GATE>` parameter. This can have the occasional
spike to over 1/2, but should rarely go above 1. If this line goes above
1, then it indicates that the filter normally stopped using the airspeed data for
that period in flight. Factors that can cause this to be high include
airspeed calibration errors, the presence of strong gusts and
turbulence, and rapid changes in wind speed. It is normal for this to be
higher at the start of the flight before the filter has estimated the
wind velocity.

.. image:: ../images/SVT.png
    :target: ../_images/SVT.png

**errRP** - Estimated one-sigma uncertainty of the roll and pitch (tilt) estimate (radians).

**OFN,OFE** - The change in the North and East position caused by the most recent position reset (m).

**FS** - Filter fault status bitmask. A non-zero value means the filter has
detected a fault. Each bit is a different fault.

**TS** - Filter timeout status bitmask. Bits 0 to 5 are set when the position,
velocity, height, magnetometer, airspeed or drag measurements have timed out.

**SS** - Filter solution status bitmask. It says which parts of the solution
are valid, for example attitude, horizontal and vertical velocity and
position, and whether the filter is using GPS.

**GPS** - Filter GPS status.

**PI** - Index of the primary core.

XKF5
----

This message contains the optical flow and range finder innovations, the terrain
estimate and the errors of the output predictor.

**NI** - Optical flow innovation test ratio (the larger of the X and Y ratios), multiplied by 100 and limited to 255.

**FIX,FIY** - Optical flow line of sight rate innovations from the main
navigation filter (X and Y axes).

**AFI** - Magnitude of the optical flow line of sight rate innovation from the terrain
offset estimator.

**HAGL** - Height above ground level (m).

**TOfs** - Estimated vertical position of the terrain relative to the navigation
filter zero datum (m).

**RI** - Range finder innovation (m).

**rng** - Measured range (m).

**Herr** - Standard deviation of the filter's ground offset state.

**eAng,eVel,ePos** - Magnitude of the error between the output predictor and the
filter, for angle, velocity and position. If these are large the
output predictor is not tracking the filter well.

**BOf** - Barometer offset subtracted from the raw barometer measurement
when fusing barometer height.

XKV1 and XKV2
-------------

These messages contain the variance of each of the 24 states for the primary
core. They are the diagonal elements of the state covariance matrix. XKV1
holds states 0 to 11 (**V00** to **V11**) and XKV2 holds states 12 to 23
(**V12** to **V23**). The state numbers are those listed in the
:ref:`States <extended-kalman-filter_states>` section. A state that is
not in use normally has a variance of zero.

XKQ
---

The EKF3 attitude quaternion (**Q1** to **Q4**) defining the rotation from
the NED earth frame to the autopilot's body frame.

XKFS
----

The sensors selected by each core: the compass (**MI**), barometer (**BI**),
GPS (**GI**) and airspeed (**AI**) index, and the source set in use (**SS**:
0 = primary, 1 = secondary, 2 = tertiary). It also reports if the
GPS is good to align (**GPS_GTA**), if the filter is waiting for the GPS checks to
pass (**GPS_CHK_WAIT**), and the magnetometer fusion mode (**MAG_FUSION**:
0 = not fusing, 1 = fusing yaw, 2 = fusing the magnetometer, 3 = fusing the
magnetometer with yaw anchored).

XKFM
----

Diagnostics for the check that the vehicle is on the ground and not moving:
**OGNM** is true when the check is passed. **GLR** and **ALR** are the gyroscope
and accelerometer length ratios and **GDR** and **ADR** are their rate
of change ratios.

XKT
---

Timing information. For the IMU, **IMUMin** and **IMUMax** are the smallest
and largest running-average sample intervals. For the filter, **EKFMin** and **EKFMax** are the
low-passed minimum and maximum average time step. **AngMin**, **AngMax**,
**VMin** and **VMax** are the smallest and largest accumulated measurement
intervals of the delta angle and delta velocity. **Cnt** is the number of
samples used for the message.

XKTV
----

The tilt error variance calculated from the symbolic equations (**TVS**) and by
the difference method (**TVD**), in rad\ :sup:`2`. This is a development aid for
comparing the two calculations. This message is only logged in SITL.

XKY0 and XKY1
-------------

The states of the Gaussian Sum Filter (GSF) yaw estimator, which estimates yaw
from the IMU and GPS velocity without using the compass. XKY0 has the combined
yaw estimate (**YC**) and its 1-sigma uncertainty (**YCS**), and the yaw estimate (**Y0**
to **Y4**) and weighting (**W0** to **W4**) of each of the 5 filters. XKY1 has the
North and East velocity innovations of each filter (**IVN0** to **IVN4** and
**IVE0** to **IVE4**).

XKFA
----

The state of the above ground level (AGL) Kalman filter that is optionally used
in optical flow scaling: the AGL height (**HAgl**) and velocity (**VAgl**) estimates,
their standard deviations (**HAglStd** and **VAglStd**), and **Valid**, which is 1
when the range finder has been fused in the last 5 seconds.

XKFD
----

Body frame odometry innovations (**IX**, **IY**, **IZ**) and innovation variances (**IVX**,
**IVY**, **IVZ**) of the velocity in each axis.

XKF0
----

Range beacon diagnostics: the beacon ID (**ID**), range (**rng**), innovation (**innov**),
square root of the innovation variance (**SIV**), innovation test ratio (**TR**), beacon position
(**BPN**, **BPE**, **BPD**), the high and low estimates of the vertical offset of
the beacons relative to the EKF origin (**OFH**, **OFL**), and the position of the receiver
relative to the EKF origin (**OFN**, **OFE**, **OFD**).
