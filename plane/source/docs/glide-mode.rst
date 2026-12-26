.. _glide-mode:

==========
GLIDE Mode
==========

GLIDE mode (mode number 27) is a failsafe mode that holds the wings level with the throttle at zero, letting the plane glide down. The flight sticks are ignored. Throttle is held at zero regardless of :ref:`THR_MIN<THR_MIN>`, except that a running combustion engine (:ref:`ICE_ENABLE<ICE_ENABLE>` = 1) is still kept at its idle throttle (:ref:`ICE_IDLE_PCT<ICE_IDLE_PCT>`).

The pitch target is nose down by the full :ref:`STAB_PITCH_DOWN<STAB_PITCH_DOWN>` (2 degrees by default) to keep up airspeed, limited by :ref:`PTCH_LIM_MIN_DEG<PTCH_LIM_MIN_DEG>`. It is not applied while a QuadPlane is in VTOL flight (for example, with Q_ASSIST active). The flare switch (:ref:`RCx_OPTION<RC1_OPTION>` = 89) does not change the pitch or throttle in GLIDE mode, but on a QuadPlane its middle or high position still disables Q_ASSIST.

.. note:: GLIDE mode is available in firmware 4.8 and later. In earlier versions, the "Glide" failsafe actions switched to FBWA mode instead (with minimum throttle and wings level only while RC was lost; a GCS failsafe with a working RC link left the sticks active), so the reported mode did not reflect that the plane was in a failsafe glide.

GLIDE mode is entered when the following occur, subject to the per-mode failsafe rules in :ref:`apms-failsafe-function` (for example, no short failsafe action is taken in CIRCLE, TAKEOFF or RTL, and a long failsafe in RTL does not switch to GLIDE):

- an RC short failsafe occurs with :ref:`FS_SHORT_ACTN<FS_SHORT_ACTN>` = 2 (Glide)
- a long failsafe (RC or GCS) occurs with :ref:`FS_LONG_ACTN<FS_LONG_ACTN>` = 2 (Glide)
- an RC or GCS failsafe occurs while an :ref:`RC Auxiliary switch <common-auxiliary-functions>` set to "157" (Force-enable Glide failsafe action) is active. This overrides the normal failsafe action, allowing an emergency landing beyond RC range without the plane turning back toward home. The switch only takes effect in MANUAL, STABILIZE, ACRO, FBWA, FBWB, CRUISE, AUTOTUNE, TRAINING and GLIDE, and for a long failsafe also in CIRCLE, LOITER, THERMAL and TAKEOFF. In AUTO and GUIDED it is ignored and the normal failsafe action is taken. The switch is checked when the short failsafe starts and again when the long failsafe starts. During the initial climb in TAKEOFF, a long failsafe is only acted on once the climb is complete, unless :ref:`FS_LONG_ACTN<FS_LONG_ACTN>` is 2 (Glide) or 3 (Parachute).

It may also be selected as a :ref:`flight mode switch <flight-modes>` position or from a GCS, for example to test the failsafe behaviour.

When a short failsafe clears, the plane returns to the mode it was in before the failsafe. If the failsafe becomes a long failsafe, the long failsafe action is taken, which replaces GLIDE unless :ref:`FS_LONG_ACTN<FS_LONG_ACTN>` = 2 or the "157" switch is active. After a long failsafe that selects GLIDE, the plane stays in GLIDE mode until the pilot changes mode once the RC link is restored. See :ref:`apms-failsafe-function` for details.
