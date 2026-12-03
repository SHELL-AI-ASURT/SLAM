# Coordinate frames (TF2)

```mermaid
flowchart TD
  map --> odom --> base_link
  base_link --> zed_camera_link
  base_link --> velodyne_link
  base_link --> wheel_left_link
  base_link --> wheel_right_link
  zed_camera_link --> zed_imu_link
  zed_camera_link --> zed_left_camera_frame
  zed_camera_link --> zed_right_camera_frame
```

| Frame | Meaning |
|---|---|
| `map` | Global frame, corrected by SLAM loop closures to limit drift. May jump. |
| `odom` | Local, continuous frame that drifts. `odom→base_link` is to be published by the ESKF. |
| `base_link` | Vehicle body frame. Location still unresolved (rear axle, centre of gravity or front axle). |

## Rules

- Exactly one node publishes each dynamic transform.
- `base_link` to sensor transforms are static and calibrated.
- Frame chains are no longer than necessary.
