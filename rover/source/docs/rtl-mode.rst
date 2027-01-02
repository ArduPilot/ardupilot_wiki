.. _rtl-mode:

========
RTL Mode
========

RTL stands for Return-To-Launch.  When switched into RTL mode the vehicle will turn and attempt to directly return to the position where it was last armed (unless the home position has been changed via the ground station). Once at the destination it will hold position if a surface vehicle, or loiter/circle around the destination if it is a boat.

-  The :ref:`RTL_SPEED <RTL_SPEED>` parameter can be used to set the speed (in meters/second) at which the vehicle will return to home.  By default this parameter is zero meaning it will use the :ref:`WP_SPEED <WP_SPEED>`.
-  ``RTL_OPTIONS`` bit 0 ("Switch to Hold on arrival") makes the vehicle switch to :ref:`Hold mode <hold-mode>` when it reaches the destination, so the operator can see from the mode change that it has arrived. On boats this replaces the usual loiter on arrival. By default this parameter is zero, meaning the vehicle stays in RTL mode. Requires Rover-4.8 (or higher).
