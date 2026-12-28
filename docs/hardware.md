# Hardware setup and calibration

You need [QGroundControl](https://qgroundcontrol.com/) and a Pixhawk. Install the PX4 firmware from QGroundControl's Firmware page.

We kept almost all PX4 parameters at their defaults, including the failsafes.

## Radio and flight modes

Calibrate the radio controller on the Radio page. We mapped the flight modes to a 3-position switch on **channel 5**:

| Switch | Flight mode |
|---|---|
| Up | Stabilized |
| Middle | Altitude hold |
| Down | Land |

This switch is also how the pilot takes over from an autonomous mission.

## Sensors

Calibrate the compass, gyroscope, accelerometer, level horizon and orientations on the Sensors page.

## Power

Connect the USB cable on the Power page, then calibrate the ESCs by connecting and disconnecting the battery when told to. **Remove the propellers first.**

## Actuators

With the USB cable connected and the propellers off:

* Assign each motor its number and direction.
* Assign **RC AUX 1** to the channel that drives the gripper, for manual control.
* The missions drive the gripper with PX4's actuator command, so the gripper's AUX output must be set to **Peripheral via Actuator Set 1**.
