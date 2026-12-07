.. _sitl-with-project-airsim:

===============================
Using SITL with Project AirSim
===============================

`Project AirSim <https://github.com/iamaisim/ProjectAirSim>`__ was developed by Microsoft
as the evolution of AirSim. Although the project was discontinued, it is currently
maintained by IAMAI Simulations as an MIT-licensed, open-source simulator for
autonomous vehicles. It provides an Unreal Engine simulation environment with
simulated sensors and an ArduPilot SITL integration using the existing
``airsim-copter`` backend.

.. note::

    The Project AirSim documentation states that this integration has not been
    recently validated against the latest ArduPilot release. Start with the
    supplied vehicle examples and parameter files before adapting another vehicle.

Getting Started
===============

#. Follow the installation and client setup instructions in the
   `Project AirSim documentation <https://iamaisim.github.io/ProjectAirSim/>`__.
#. Set up :ref:`ArduPilot SITL <sitl-simulator-software-in-the-loop>`.
#. Follow the `Project AirSim ArduPilot guide <https://iamaisim.github.io/ProjectAirSim/controllers/ardupilot.html>`__.
   It includes quadrotor and hexarotor examples, matching parameter files,
   simulator controller settings and UDP networking instructions.

The integration uses the ``ardupilot-api`` controller in Project AirSim and the
``airsim-copter`` frame in ArduPilot. Control the vehicle from the ArduPilot
console or a ground control station such as Mission Planner or QGroundControl;
Project AirSim Client API flight commands are not supported by this controller.

For WSL2 or separate hosts, follow the networking section of the guide and
allow the required UDP traffic through the firewall. Stop Project AirSim before
stopping ArduPilot, then restart ArduPilot before starting another session.

Transitioning from AirSim v1
============================

For existing AirSim v1 users, the
`transition guide <https://iamaisim.github.io/ProjectAirSim/transition_from_airsim.html>`__
covers Unreal environment conversion, configuration changes and client API
migration, including API reference tables and migrated script examples.
Use this guide when adapting existing environments or scripts to Project AirSim.

Getting Help
============

Report simulator-specific problems on the
`Project AirSim issue tracker <https://github.com/iamaisim/ProjectAirSim/issues>`__.
