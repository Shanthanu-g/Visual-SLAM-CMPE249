# Experiment protocol

## Paired drives

Both cars follow a saved CARLA lane centerline with the same vehicle, cameras, scalar speed measurement, steering limits and Pure Pursuit gains. Ground truth supplies the control pose in the first arm. In the second, ORB receives synchronized left and right images and supplies the online control pose. The starting vehicle pose anchors the local map once. Every later pose comes from stereo tracking. ORB also runs as a diagnostic in the ground-truth arm.

The urban route is 185.11 m in Town02, with turns near 51 and 99 m. Four cars occupy the opposing lane and start moving at times stored in the route file. The target is 4 m/s. Both arms start in daylight. At 25 s the requested weather fields change together. The matrix uses a fresh world per arm, seed 249 and 0.05 s simulation steps. For interactive trials, variable-step mode also records the driving wall time and pose age.

## Measurements

| Field | Definition |
|---|---|
| `frame`, `time_s` | Simulator frame and elapsed driving time after stationary initialization |
| `gt_x/y`, `est_x/y`, yaw columns | Actual and estimated body pose in CARLA coordinates, meters and radians |
| `position_error_m`, `heading_error_deg` | Planar distance and signed wrapped heading difference from the matched true pose |
| `cross_track_m` | Signed perpendicular displacement of the actual rear axle from the reference route |
| `completion` | Maximum measured route arclength reached, divided by route length |
| `localization_valid`, `tracking_state`, `map_id` | Pose validity, native tracker state and map identity |
| `speed_mps`, `steer`, `throttle`, `brake` | Measured speed and commands sent to CARLA |
| `tracking_ms`, `roundtrip_ms` | Native tracking time and Python-to-worker request time |
| `lane_departure`, `lane_invasion_count`, `collision_count` | Instantaneous corridor exceedance, cumulative marking events and cumulative collisions |

The evaluator flags a burst when valid position error exceeds 1 m or absolute heading error exceeds 5° for at least 0.25 s. It measures the available response over the following two seconds. These are analysis thresholds. Failure times come from the terminal event in the runner.

## Stop conditions

- A lane departure requires absolute rear-axle cross-track error plus half the vehicle width to exceed half the reference lane width for 0.5 s. CARLA marking events are recorded independently.
- A collision ends either drive. ORB commands full braking with no usable pose. A sustained 0.5 s loss or a map reset ends the ORB drive. A confirmed native numerical abort is separately logged.
- The finish zone requires less than 2 m of route remaining and the rear axle within 3 m of the endpoint. Reports retain the measured percentage.
- Each arm initializes with the car stationary. Initialization failure and infrastructure errors have separate outcomes. If ground truth fails, the pair cannot establish a localization-specific route failure.

## Earlier experiments

The first demo used a 105 m route, no traffic, a 3 m/s reference speed and 20 Hz lockstep timing. The higher-speed variant used 6 m/s. The daylight, wet, low-light and higher-speed pairs each finished. The earlier 24-drive proposal in `configs/experiment_matrix.proposed.json` describes a different study. The executed urban conditions and observations are in [the failure analysis](urban_failures.md).
