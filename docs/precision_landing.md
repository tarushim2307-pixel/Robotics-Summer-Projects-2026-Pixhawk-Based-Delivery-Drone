# Precision landing on an ArUco marker

`mavlink_tools.delivery_mission` flies a GPS mission. When it is near the last waypoint, it lands on the marker using the camera.

> This has been tested only against scripted messages and rendered images, **not** in PX4's simulator or in flight.

## Before the first flight

1. **Calibrate the camera.** Print the 7 x 9 ChArUco board described in [charuco_board.py](../vision/charuco_board.py), measure it, then run `capture_calibration_images` and `calibrate_camera`.
2. **Measure the marker.** Use a marker from the `DICT_5X5_1000` family. The size is the black square's side, for example `--marker-size 0.29`.
3. **Check the position** with `marker_pose_live` and a tape measure.
4. **Set up PX4.** In QGroundControl, set `LTEST_SENS_ROT` to match how the camera is mounted. The `landing_target_estimator` module must be running. See PX4's [precision landing guide](https://docs.px4.io/main/en/advanced_features/precland.html).

## Run it

```bash
python3 -m mavlink_tools.delivery_mission /dev/ttyUSB0 57600 --marker-size 0.29 --marker-id 0
```

Enter the waypoints as `latitude, longitude`. The last one must be the marker. Landing starts only when the drone is airborne, on its final leg and within 8 m of the marker.

Press **Q** in the video window to stop landing and hover. The pilot's mode switch always works too.
