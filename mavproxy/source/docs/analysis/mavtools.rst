=============
Offline Tools
=============

There are a couple of offline tools within the MAVLink package that can
be used for a postflight analysis.

.. _mavproxy-mavgraph:

mavgraph.py
===========

This can graph any of the flight data.

.. code:: bash

    mavgraph.py flight.tlog VFR_HUD.alt

Other than specifying the tlog file, the commands are exactly the same
as the :ref:`graph <mavproxy-modulegraph>` module in MAVProxy.

mavtogpx.py
===========

Exports the GPS points in a logfile to the GPX format, which can be read
by Google Earth.

.. code:: bash

    mavtogpx.py flight.tlog

mavparms.py
===========

Finds the ArduPilot parameters in a logfile and displays them on the console.

.. code:: bash

    mavparms.py flight.tlog

mavflighttime.py
================

Prints out the total time spent in the air. Note that a threshold of
3m/s defines the difference between air time and ground time. This can
be changed by the ``--groundspeed=`` argument.

.. code:: bash

    mavflighttime.py flight.tlog

mavflightmodes.py
=================

Prints out the timestamp and name of each flight mode change in a
logfile.

.. code:: bash

    mavflightmodes.py flight.tlog

mavlogdump.py
=============

Dumps the messages in a logfile to the console. It accepts telemetry
logs (``.tlog``) as well as DataFlash logs (``.bin`` and ``.log``).

.. code:: bash

    mavlogdump.py flight.tlog

Useful options include:

- ``--types`` to only show messages of the given types (comma
  separated, wildcards allowed), and ``--nottypes`` to exclude types:

  .. code:: bash

      mavlogdump.py --types GPS,ATT flight.bin

  Note that message type names differ between log types: ``GPS`` and
  ``ATT`` above are DataFlash names. For a telemetry log use MAVLink
  names instead, for example
  ``mavlogdump.py --types GPS_RAW_INT,ATTITUDE flight.tlog``.

- ``--condition`` to only show messages matching a condition. The
  condition uses the message and field names of the log type, for
  example ``--condition "GPS.Alt>100"`` for a DataFlash log. Combine
  with ``--types`` to limit the output, and include the type used in
  the condition, for example ``--types GPS,ATT``
- ``--format`` to change the output format between ``standard``,
  ``json``, ``csv`` and ``mat``. CSV output requires ``--types`` to
  select the columns, using full type names without wildcards (and
  exactly one type for DataFlash logs), and MAT output requires
  ``--mat_file``
- ``--no-bad-data`` to not output corrupted messages
- ``--show-types`` to list the message types present in the log
- ``--source-system`` and ``--source-component`` to filter by source
  system and component ID (telemetry logs only)

Run ``mavlogdump.py --help`` for the full list of options.
