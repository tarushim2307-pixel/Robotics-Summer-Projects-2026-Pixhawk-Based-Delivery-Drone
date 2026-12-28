# Archive

Older versions of our scripts, kept to show how the project developed.

> **Do not fly these.** The navigation scripts switch back to OFFBOARD and re-arm even when the pilot is trying to take over. The first three pick-and-place scripts move on after a fixed time, even if the drone has not arrived.

Use the current versions in [ros2_ws/src/delivery_drone](../ros2_ws/src/delivery_drone) and [vision](../vision) instead.

| Folder | Versions, oldest first |
|---|---|
| `pick_and_place` | Fixed coordinates → runtime coordinates → smooth movement → parcel → parcel with runtime coordinates |
| `navigation` | Runtime waypoints → smooth movement |
| `vision` | Marker position without smoothing |
