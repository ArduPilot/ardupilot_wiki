===============================
Windows Development Environment
===============================

You will need to have `Python <https://www.python.org>`_ 3. MAVProxy's Windows build is tested with Python 3.10.

It is assumed that Python and pip are on the system path. If not, see `here <https://datatofish.com/add-python-to-windows-path/>`_ for instructions.

To install the required libraries:

.. code:: bash

    python -m pip install -U wheel setuptools pip
    python -m pip install pywin32 lxml pymavlink numpy matplotlib pyserial opencv-python PyYAML Pygame Pillow wxpython prompt-toolkit scipy av
    python -m pip install -U openai pyaudio requests
    python -m pip install -U pyinstaller==6.22.3 packaging

The list of packages used by the Windows build is kept in `MAVProxyWinBuild.bat <https://github.com/ArduPilot/MAVProxy/blob/master/windows/MAVProxyWinBuild.bat>`_. If the commands above fail, check it for any changes.

Download the MAVProxy `source <https://github.com/ArduPilot/MAVProxy>`_.

After making the desired changes, MAVProxy is required to be compiled 
into the Python directory (the modules won't work otherwise).
This needs to happen after any changes to the source code. This can be
done by running the :file:`./MAVProxy/MAVProxyWinUSB.bat` or 
:file:`./MAVProxy/MAVProxyWinLAN.bat` file. This will
perform the necessary build actions and then run MAVProxy. Some of the 
details in the batch files (port numbers, etc) may need to be altered to 
match the user's system configuration.

To create a one-click windows installer for MAVProxy, run ``MAVProxyWinBuild.bat``, 
which is in the ``./windows`` directory. The installer will be created in the 
``./windows/output`` directory. The `Inno Setup <http://www.jrsoftware.org/isdl.php#stable>`_ 
program will be required for this process and is assumed to be installed in the 
``C:\Program Files (x86)\Inno Setup 6\`` folder

