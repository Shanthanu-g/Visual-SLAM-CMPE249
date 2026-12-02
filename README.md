# When does visual localization make a car leave its lane?

CMPE 249 · Shanthanu Gopikrishnan and Bhavdeep Randhawa

We drive the same CARLA route twice. Pure Pursuit steers from the simulator's vehicle pose on the first drive and from stereo ORB-SLAM3 on the second. CARLA measures the actual path of both cars. A scalar speedometer and one known starting pose are available in both runs.

The December 3 demo uses a 185 m Town02 route with two turns and four oncoming cars. At 25 seconds the weather changes near the second turn. Watch the estimated pose, actual distance from lane center, and route progress. ORB can keep reporting valid tracking while giving the controller the wrong heading.

- [Set up and run the demo on Windows](START_HERE.md)
- [Failure conditions and paired measurements](docs/urban_failures.md)
- [Experiment protocol and telemetry fields](docs/experiment_protocol.md)
- [Team roles and report schedule](TEAM_PLAN.md)
- [Related work](literature_survey.md)

## Project files

| Path | Purpose |
|---|---|
| `configs/routes/town02_urban.json` | Lane centerline, spawn, lane widths, traffic start times |
| `src/carla_demo/run.py` | Paired trials, sensors, scoring and stop conditions |
| `src/carla_demo/urban.py` | Oncoming vehicles and weather factors |
| `src/carla_demo/controller.py` | Shared Pure Pursuit steering and speed controller |
| `src/orb_stream.cpp`, `src/carla_demo/localization.py` | Stereo tracking, pose conversion and validity |
| `src/carla_demo/analysis.py` | Error bursts, driving metrics, figures and tables |
| `scripts/run_urban_matrix.sh` | Eight weather settings, a full-storm repeat, and two camera obstructions |
| `src/stereo_runner.cpp`, `scripts/evaluate_kitti.py` | Recorded KITTI stereo odometry and trajectory errors |

## Earlier checks

Both cars finished the original 105 m route in daylight, rain, low light and at a higher speed. ORB cross-track RMSE ranged from 0.160 to 0.211 m. Each setting had one pair. On the first 300 stereo frames of KITTI sequence 07, ORB returned 300 valid poses and online position RMSE was 0.460 m after one starting-pose alignment.
