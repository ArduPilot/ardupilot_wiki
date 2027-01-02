.. _common-do-return-path-start:
[copywiki destination="plane,copter,planner"]
==========================================
Using DO_RETURN_PATH_START Mission Command
==========================================

While the :ref:`DO_LAND_START <common-do-land-start>` mission command provides a means of defining a "landing sequence" that can be directly jumped to for autolandings or failsafe actions, in some cases this direct path might result in breaching fences or flying into obstacles.

The DO_RETURN_PATH_START mission command can be used to mark a place or places in the mission sequence, before the :ref:`DO_LAND_START <common-do-land-start>`, that the vehicle should directly rejoin the mission path at the closet point on the mission leading toward the :ref:`DO_LAND_START <common-do-land-start>` sequence, rather than directly to the :ref:`DO_LAND_START <common-do-land-start>`. As shown below:

.. image:: ../../../images/do-return-path-start.jpg
    :target: ../_images/do-return-path-start.jpg

Imagine above that the vehicle takes off, flies to WP2 and 3, and if one were to fly up and look at the lake but then have a failsafe, the vehicle would fly directly back to the DO_LAND_START tag, crashing thru the tree, exclusion fence, etc. But if a DO_RETURN_PATH_START mission item is inserted after WP 3, then the vehicle would return to the mission path, proceed to the waypoint after the DO_LAND_START tag and LAND safely.

Multiple DO_RETURN_PATH_START items can be placed in the mission sequence to tailor the return. It is not necessary that the sequence include a :ref:`DO_LAND_START <common-do-land-start>`, but if it does, the return to the mission will occur after the DO_RETURN_PATH_START mission command but before the :ref:`DO_LAND_START <common-do-land-start>`.

Rejoining the Return Path
=========================

The return path is made up of the legs between the navigation commands that follow a DO_RETURN_PATH_START. Other commands with a location, such as DO_SET_ROI_LOCATION or DO_LAND_START, are not corners of the path.

The vehicle finds the closest point on any leg of the return path. If that point is part way along a leg, the vehicle flies straight to it and then follows the rest of the leg, including any DO commands within it. If it is a waypoint, the vehicle flies straight to that waypoint and the DO commands before it are skipped. Until a part way rejoin point is reached, the ground station shows the waypoint at the start of the leg as the current mission item. The altitude of the rejoin point is interpolated along the leg, using the altitude frame of the waypoint at the end of the leg.

.. note:: In firmware before 4.8, the vehicle flew straight to the waypoint at the end of the closest leg, so it could fly well off the planned track, and the DO commands in that leg were skipped.

The vehicle flies directly to the waypoint at the end of the leg instead if:

- the leg ends in a spline waypoint, arc waypoint or landing
- the leg crosses a DO_JUMP
- either end of the leg has an altitude of 0, or the leg end has a latitude and longitude of 0
- the rejoin altitude cannot be calculated, for example a leg that mixes terrain and non-terrain altitude frames when no terrain data is available

If the vehicle leaves AUTO before reaching the rejoin point, the mission resumes at the waypoint at the end of the leg, or restarts from the beginning if [site wiki="plane,copter"]:ref:`MIS_RESTART<MIS_RESTART>`\ [/site][site wiki="planner"]:ref:`MIS_RESTART<copter:MIS_RESTART>`\ [/site] is 1.

A return path that has no navigation command with a location is not used. If no other return path exists, a DO_RETURN_PATH_START command sent from the ground station is refused. If AUTO is already flying a landing sequence or return path, the command is accepted and the vehicle continues with it.

[site wiki="plane"]
In Plane, set :ref:`RTL_AUTOLAND<RTL_AUTOLAND>` to 4 to use this. If no usable return path exists, the vehicle stays in RTL.
[/site]
[site wiki="copter"]
In Copter, set the action for the throttle (:ref:`FS_THR_ENABLE<FS_THR_ENABLE>`), GCS (:ref:`FS_GCS_ENABLE<FS_GCS_ENABLE>`), dead reckoning (:ref:`FS_DR_ENABLE<FS_DR_ENABLE>`) or battery (:ref:`BATT_FS_LOW_ACT<BATT_FS_LOW_ACT>`, :ref:`BATT_FS_CRT_ACT<BATT_FS_CRT_ACT>`) failsafe to 6 (Auto DO_RETURN_PATH_START/DO_LAND_START or RTL), whether or not the mission has a DO_LAND_START. In firmware 4.8 and later, :ref:`FENCE_ACTION<FENCE_ACTION>` can also be set to 9 to do the same after a fence breach. If no usable return path exists, Auto RTL uses the DO_LAND_START landing sequence instead.

.. note:: if a DO_LAND_START or DO_RETURN_PATH_START does not exist in the mission, RTL will occur.
[/site]
