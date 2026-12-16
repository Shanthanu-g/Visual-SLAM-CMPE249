# When does visual localization make a car leave its lane?

CMPE 249 · Shanthanu Gopikrishnan and Bhavdeep Randhawa

We wanted to see when a bad pose estimate actually makes a car leave its lane. We drove the same 185 m route in CARLA with the same Pure Pursuit controller. One car used ground truth and the other used stereo ORB-SLAM3.

Ground truth finished all 11 drives. ORB finished four, left the lane six times and stopped once after losing tracking. During all six departures, ORB still reported valid tracking.


- [Set up and run the demo on Windows](START_HERE.md)
- [Failure conditions and paired measurements](docs/urban_failures.md)
- [Experiment protocol and telemetry fields](docs/experiment_protocol.md)
- [Team roles and report schedule](TEAM_PLAN.md)
- [Related work](literature_survey.md)

## Reproduce the results

[Final paper (PDF)](report/final_report.pdf) · [LaTeX source](report/final_report.tex) · [Demo recording script](docs/DEMO_RECORDING.md)

1. Follow [START_HERE.md](START_HERE.md) to install CARLA 0.9.15 on Windows and build ORB-SLAM3 in Ubuntu 22.04 under WSL 2.
2. From the clone in PowerShell, run `powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\demo.ps1` for the matched storm pair.
3. With CARLA running, run `bash scripts/run_urban_matrix.sh` in the clone from Ubuntu to repeat all eleven pairs. Run `bash scripts/verify_carla.sh` for the software tests.

To review the paper's results without CARLA, extract [urban_evidence.zip](docs/urban_evidence.zip). Each condition contains its manifest and both drives' telemetry and summaries. Run `python scripts/analyze_carla.py pair <extracted-root>/storm` inside the project's Python environment for the storm comparison. [urban_trials.csv](docs/urban_trials.csv) is the source for the paper's outcome table. The paper's vector plots use the matched storm telemetry in `report/storm.csv` and `report/ground_truth.csv`.

Build the paper from `report/` with `tectonic final_report.tex`.

Shanthanu worked on the CARLA and stereo integration, the controller, and simulator runs. Bhavdeep worked on the experiment protocol, telemetry analysis, and results interpretation. [Team notes](TEAM_PLAN.md)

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
