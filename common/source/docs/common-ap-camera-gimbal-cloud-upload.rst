.. _common-ap-camera-gimbal-cloud-upload:

[copywiki destination="plane,copter,rover,sub"]

=============================
AP Camera Gimbal Cloud Upload
=============================

:ref:`AP Camera Gimbal <common-ap-camera-gimbal>` can copy the photos and videos recorded on the camera to the user's own Google Drive or Dropbox account.  This page explains how to set it up and also contains the feature's :ref:`privacy policy <common-ap-camera-gimbal-cloud-upload-privacy>` and :ref:`terms of service <common-ap-camera-gimbal-cloud-upload-terms>`.

Cloud upload is available on the Siyi A8 mini, ZR10, ZT30 and MT11, the XFRobot Z-1 mini and the RPi CM4.  It is not available on the C11 or C13.

Setup
-----

First ensure that camera has internet access and its date and time are correct on the camera web page's "Status" screen.  The date and time normally come from the autopilot, but if the time shown is incorrect, click "Sync" to set it from the browser.

Open the camera's web page, go to the "Parameters" screen and select the "Cloud Upload" tab.  Then follow the instructions for the service to be used.

Google Drive
^^^^^^^^^^^^

- Set "Cloud service" to "Google Drive"
- Click "Sign in with Google". The page shows a short code
- On any phone or computer open `google.com/device <https://www.google.com/device>`__, enter the code, sign in and click "Allow". The camera's web page then shows that it is signed in
- Set "Folder" to a name for this camera (e.g. "Plane1"). The camera creates the folder in the user's Google Drive. It appears in "My Drive" with "photos" and "recordings" folders inside it
- Choose what to upload (photos, recordings or both) and what to do with the camera's copies afterwards ("keep" is recommended at first)
- Set "Upload to cloud" to "Enabled" and click "Save settings"

Photos and recordings are uploaded in the background while the vehicle is disarmed.  The file currently being recorded is uploaded after the recording ends.  Full details, including troubleshooting, are in the `step-by-step guide <https://github.com/ArduPilot/AP_CameraGimbal/blob/master/docs/cloud-upload-setup.md>`__.

The camera can see only the files and folders it creates itself in Google Drive, not the rest of the user's Drive.

Dropbox
^^^^^^^

- Set "Cloud service" to "Dropbox"
- Click "Sign in with Dropbox" and then "Open Dropbox's sign-in page"
- Sign in to Dropbox and click "Allow"
- Dropbox shows a code. Copy it into the camera's web page and finish the sign-in
- Set "Folder" to a name for this camera (e.g. "Plane1"). The camera creates the folder in the user's Dropbox, inside "Apps/AP_CameraGimbal", so "Plane1" ends up at "Apps/AP_CameraGimbal/Plane1"
- Choose what to upload (photos, recordings or both) and what to do with the camera's copies afterwards ("keep" is recommended at first)
- Set "Upload to cloud" to "Enabled" and click "Save settings"

Photos and recordings are uploaded in the background while the vehicle is disarmed.  The file currently being recorded is uploaded after the recording ends.  Full details, including troubleshooting, are in the `step-by-step guide <https://github.com/ArduPilot/AP_CameraGimbal/blob/master/docs/cloud-upload-setup.md>`__.

The camera can use only its own folder, "Apps/AP_CameraGimbal", in the user's Dropbox.

.. _common-ap-camera-gimbal-cloud-upload-privacy:

Privacy Policy
--------------

This policy applies to the cloud upload feature of the AP Camera Gimbal software, which is open source software published by the ArduPilot project.  The software runs on the user's own camera.  The ArduPilot project does not operate a server that the camera sends this data to.

**What the software accesses**

- Google Drive: only the files and folders that the camera itself creates. The software requests the ``https://www.googleapis.com/auth/drive.file`` permission only. It cannot see the user's other files
- Dropbox: only the camera's own app folder, "Apps/AP_CameraGimbal", and nothing else in the user's Dropbox. The software requests the ``files.metadata.read`` and ``files.content.write`` permissions only

The software does not request or read the user's name, email address, contacts or any other profile information.

**What it does with the data**

- The photos and videos recorded by the camera are uploaded directly from the camera to Google or Dropbox over an encrypted (HTTPS) connection. They do not pass through any ArduPilot server
- The sign-in token that Google or Dropbox gives the camera is stored only on the camera, in a file that only the camera software can read. The camera's web page never displays it
- The ArduPilot project does not receive, store or share the user's files, sign-in tokens or account details, and does not use them for advertising or any other purpose
- The software uses data received from Google APIs only to upload the camera's files and does not transfer it to anyone. Its use of information received from Google APIs adheres to the `Google API Services User Data Policy <https://developers.google.com/terms/api-services-user-data-policy>`__, including the Limited Use requirements

**Control and deletion**

- Click "Sign out" on the camera's Cloud Upload tab to delete the saved sign-in token from the camera
- Remove the camera's access in the cloud account: for Google at `myaccount.google.com/permissions <https://myaccount.google.com/permissions>`__ select "AP_CameraGimbal" and click "Remove access". For Dropbox at `dropbox.com/account/connected_apps <https://www.dropbox.com/account/connected_apps>`__ select "AP_CameraGimbal" and click "Disconnect". Do this too if the camera is lost
- Files already uploaded stay in the user's cloud account until the user deletes them there. The ArduPilot project cannot delete them
- Google and Dropbox handle the stored files under their own privacy policies

**Questions**

Please raise questions or concerns on the `AP_CameraGimbal issues page <https://github.com/ArduPilot/AP_CameraGimbal/issues>`__ or in the `ArduPilot discussion forum <https://discuss.ardupilot.org>`__.

.. _common-ap-camera-gimbal-cloud-upload-terms:

Terms of Service
----------------

- AP Camera Gimbal is free, open source software licensed under the `GNU General Public License version 3 <https://github.com/ArduPilot/AP_CameraGimbal/blob/master/COPYING.txt>`__
- The software is provided "as is", without warranty of any kind. The ArduPilot project and its contributors are not liable for any loss of or damage to files, including files deleted from the camera when the "delete" option is chosen, or for any failure to upload
- The user is responsible for the content of the files that are uploaded, for keeping the camera and its stored sign-in token physically secure, and for complying with the terms and storage limits of their Google or Dropbox account
- Cloud upload is a convenience and is not a substitute for backing up important files
- The ArduPilot project is not affiliated with, or endorsed by, Google or Dropbox
