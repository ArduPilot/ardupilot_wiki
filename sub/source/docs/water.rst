.. _water:

=====================================
Understanding Underwater Environments
=====================================

.. note:: Most of the information and diagrams in this section are taken from `this presentation <https://www.youtube.com/watch?v=nlb4M2t6Odk>`__, at the 2026 ArduPilot Developer Conference.

Where is the water, and what's in it?
=====================================

With a vehicle in water, it’s important to recognise the boundaries, from the surface down to the sea floor, and horizontal limits like river banks, beaches, tunnel/cave walls, and waterfalls/dams.

.. image:: ../images/water-environment.png
    :width: 75%

What we refer to as “water” is not a pure liquid, even if you’re operating in a drinking water tank or reservoir. Sometimes there are things in the water that you’re looking for, like lost jewellery or a shipwreck, but there are also more unusual obstacles, like plastic bags floating in the water column, hanging fishing lines and nets, and moored floating vessels and infrastructure like buoys.

Water is an ecosystem, rich with obstacle-sized life, like fish, seaweed, and coral, as well as microbiology like phytoplankton, which can result in growths on your equipment, including biofouling on camera ports or in cracks/seals and porous materials. It also contains dissolved salts, that increase conductivity (which electronics need to be isolated from), and can corrode metals or cause mineral buildup that can seize or wear down moving parts.

.. tip:: After dives rinse off your vehicle with fresh/clean water, and flush thrusters to clear out buildup or caught sediment.


Visibility
==========

Particles suspended in or sinking through the water column may show up as "marine snow" or more general haziness, but can also exhibit as reflected “backscatter” when light is shining aligned with the camera’s field of view:

.. figure:: ../images/water-snow-backscatter.png

   A `simulated underwater environment <https://github.com/bluerobotics/bluesim>`__ with strong vehicle lights, showing bright reflections from marine snow, and backscatter that completely saturates the central region of the camera view.


.. tip:: In hazy/highly reflective environments, *less* light from your vehicle can help its camera see farther.

Particles also have colour (i.e. absorb some light frequencies), so some minerals make the water seem brown or yellow, while the chlorophyll in phytoplankton preferentially absorbs blue and red, which often makes the water extra green during algal blooms (though it can also be other colours - just like plants on the surface).

An exciting part of underwater environments is that it’s quite common for light to shine back as a different colour than the source of illumination, either instantaneously (via photoluminescence) or fading out over time (like phosphorescent glow-in-the-dark stickers/signs). There are also bio-chemical light sources, including some bioluminescent algae that light up when they get disturbed by movement of the surrounding water.

It’s not just the particles that absorb light, the water itself does too:

.. figure:: ../images/water-sunlight-penetration.png

   Base chart sourced from `NOAA light and color fact sheet <https://oceanexplorer.noaa.gov/wp-content/uploads/2025/04/light-and-color-fact-sheet.pdf>`__, with labels updated for clarity.


This results in a distance-based colour-shifting - i.e. things that are far away appear less red. Water's light absorption depends on both its physical and biological composition - you can generally see much farther in open ocean than in coastal waters, because water near land has more impurities.

.. note:: Sunlight is much brighter than artificial light sources, and doesn’t suffer from the light spreading out in a local region, so practical lighting from your own lights is substantially shorter-range, especially when the lighting is onboard the main vehicle rather than using a separate lighting vehicle/diver.


Electromagnetic Technologies
============================

The electromagnetic spectrum is much broader than just the light we see with our eyes, and longer wavelengths are used in common technologies for local positioning / obstacle detection (infrared lidar), global positioning (GPS/GNSS), high bandwidth wireless communication (wifi/Bluetooth), and lower bandwidth (but longer range) telemetry radios. Unfortunately, water heavily absorbs and/or scatters most of the non-visible spectrum, so all of those technologies are impractical to use underwater:

.. figure:: ../images/water-electromagnetics.png

   Base chart sourced from the excellent `Ocean Optics Book <https://oceanopticsbook.info/view/optical-constituents-of-the-ocean/water>`__, with annotations added to aid interpretation and highlight regions used by common technologies.

In this chart:

- the red line (and left axis) plots out the refraction of different light wavelengths through water, where low refraction means light travels straight (a camera sees a sharp image), and high values mean it’s scattered in different directions and the view is blurry/incoherent
- the green line (and right axis) shows absorption, where low values give bright/vibrant images, and high values mean that wavelength gets quickly absorbed (so a camera would see that colour as darker, or not see it at all)
- the blue highlighted region is visible to humans, with the minimum light reduction in the blue/green wavelengths (like on the sunlight penetration chart)
- the vertical axes are on a logarithmic scale, so each tick mark up is an order of magnitude worse for visibility.

.. note:: There has been some research into using the visible spectrum for both communication and lidar applications (and green lasers are commonly used as a scaling reference for cameras), but there are significant range limitations which require high power light sources to be practical, and the brightness can be dangerous to the eyes of nearby humans or marine life.

.. tip:: Non-autonomous missions typically require some kind of tether to communicate with the surface (which can allow powering vehicles for longer deployments, and helps with vehicle retrieval, but also adds drag and risks getting snagged or knotted while diving). A tether can either provide a direct connection to the vehicle operator, or can go to a buoy or boat with a radio or cellular/satellite connection to the operator.

.. tip:: Basic horizontal positioning can involve letting the vehicle sink at a known GPS location, or visually following a weighted rope or other hanging/moored infrastructure. Precise positioning requires more advanced technologies.


Acoustics
=========

Unlike light, sound in water gets a turbo boost to >4x faster than its speed through air, and travels much farther as well. The `piezoelectric effect <https://en.wikipedia.org/wiki/Piezoelectricity>`__ can be used to turn electrical signals into pressure waves (sound) and vice-versa, which enables electronic devices to both generate and measure sound. This enables some minimal communication with acoustic modems, but the bandwidth is still much lower than even a telemetry radio (when in air) - light is two orders of magnitude faster.

.. tip:: Various marine life forms use sounds to communicate, so hydrophones can pick up all kinds of interesting sounds, many of which are outside the frequency range of human hearing.

Aside from communication, sonar technology is often used for operational awareness / obstacle detection, with more complex sensors enabling local positioning and/or mapping. Basic echosounders, scanning sonars, and multi-beam sonars can use time-of-flight measurements to estimate distances given a known/assumed `speed of sound <https://bluerobotics.com/learn/speed-of-sound-in-water-calculator/>`__, and high frequency measurements of the returning waveforms can be used to measure the `Doppler shift <https://en.wikipedia.org/wiki/Doppler_effect>`__ and estimate the vehicle's speed. Advanced Doppler velocity loggers (DVLs) can even estimate speed relative to the sea floor *and* particles throughout the water column, providing both "ground speed" and "water speed" simultaneously.

.. note:: There's a reference and explanation of various acoustic technologies `here <https://bluerobotics.com/learn/a-smooth-operators-guide-to-underwater-sonars-and-acoustic-devices/>`__.

.. tip:: High frequency pulses can measure distances quite accurately, though long distance measurements are less certain because the speed of sound varies with both water temperature and salinity.

Echosounding can only measure what the sound successfully bounces back from, which depends on the relative density of the object relative to the surrounding water, as well as the object's structure and orientation relative to an incoming sound wave. There is a substantial density difference between water and air, which allows detecting fish `swim bladders <https://en.wikipedia.org/wiki/Swim_bladder>`__ and certain types of kelp, but also means the water surface forms a 'ceiling' for acoustic measurements, and is a significant source of multi-path reflections (just like tall buildings cause uncertainty in GPS measurements, from extra bouncing around of the signals).

.. note:: Underwater acoustic devices have traditionally been proprietary and very expensive, but costs have come down substantially in recent years, and there are even some `open source firmware <https://github.com/bluerobotics/ping-firmware-oss>`__ options for those who want to develop their own signal processing or custom functionalities.


Effects of Density
==================

Water is much denser than air, which makes it easier to push against, but also means it drags against anything moving through it (which limits maximum velocity), and it isn’t even consistently there (e.g. at the surface, or in places with lots of bubbles (geysers, some infrastructure, etc)), which can cause significant inefficiency or even loss of control:

.. image:: ../images/water-density-thrusters.png
    :width: 75%

.. note:: When something moves fast enough through water, the low pressure region in its wake can locally cause small regions of water to momentarily vaporise into gas. The collapse of the resulting bubbles causes shock waves that can gouge pits/holes out of nearby material (like the edges and backs of propellers), in an effect called `cavitation <https://en.wikipedia.org/wiki/Cavitation>`__. Generally that's not a major concern for small scale vehicles, but it's important to be aware of for high power/speed applications, and large "working class" vehicles. Cavitation can also be generated intentionally, and is sometimes used as a cleaning technology.

Water’s high density also means pressure increases rapidly with depth, and the higher pressure below an object provides an upwards buoyancy force equivalent to the weight of the displaced volume of water. This means you can trim a vehicle's volume and/or mass to ‘hover’ for free (when buoyancy and object weight cancel each other), or adjust them dynamically (e.g. with a buoyancy engine or drop weight) to control vertical motion/position (which is not yet well-supported by ArduSub's control systems).

With an uneven density distribution an object's center of volume floats up while its center of mass swings down beneath it (like a pendulum), which can be used to make a vehicle design that's passively self-righting:

.. image:: ../images/water-density-forces.png
    :width: 50%

To quantify, the combined pressure from 10s of thousands of meters of gas in Earth’s atmosphere (1 atm) gets added on every 10m in water. Accordingly, depth can be very precisely measured with barometers, but that measurement is relative to a moving surface (waves, tides, rivers, etc), which `can be problematic <https://github.com/ArduPilot/ardupilot/issues/33827#issuecomment-5084548120>`__ if you need accurate vertical positioning relative to fixed infrastructure or terrain.

Many things are also not designed to withstand high pressures, so it’s often necessary to have pressure-rated enclosures, which is an additional expense and thing to carry around.

.. tip:: It's possible to reduce an enclosure wall's bending strength requirements by filling it with a non-conductive oil (or avoid an enclosure entirely by potting the components in epoxy), but doing so transfers  pressure to the internals, which may cause failures of components like the electrolytic capacitors commonly used on ESCs, and can be problematic for moving or optical components (like gimbals and cameras), as well as making things much harder/messier to service or adjust.

.. tip:: Water's density contributes to its high thermal conductivity, and the water is almost always cooler than your electronics, so getting them close to it (e.g. with metal enclosure walls and thermal paths (e.g. conduction through thermal pads, or airflow from a fan) can help avoid things overheating. There are also thermal epoxies, designed to allow sealing without preventing heat transfer.
