# Run the December 3 demo

The Windows CARLA 0.9.15 server renders the cameras. Ubuntu 22.04 under WSL 2 runs ORB-SLAM3, Pure Pursuit and the scoring code. The demo runs offscreen and saves telemetry, a plot and a results table. A GPU capable of running CARLA with two RGB cameras is required. Our test desktop has an RTX 4070 SUPER and 32 GB RAM.

## 1. Install once

In Windows PowerShell, check `wsl -l -v`. If Ubuntu-22.04 is missing, run `wsl --install -d Ubuntu-22.04` in an administrator PowerShell, restart if prompted, and finish Ubuntu's first launch. Confirm it is using WSL version 2.

Clone the project onto a Windows drive with space for the simulator and the Ubuntu build. The CARLA download alone is about 7.2 GiB. From the directory where you want the clone, run in PowerShell:

```powershell
git clone https://github.com/Shanthanu-g/Visual-SLAM-CMPE249.git
cd Visual-SLAM-CMPE249
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\setup\install_carla_windows.ps1
wsl --distribution Ubuntu-22.04 --user root
```

WSL normally starts in the clone when launched there. Check that `ls CMakeLists.txt` works. If necessary, use `cd /mnt/d/path/to/Visual-SLAM-CMPE249` for a D-drive clone. Run in Ubuntu:

```bash
bash scripts/setup/bootstrap_ubuntu.sh
bash scripts/setup/install_carla_client.sh
bash scripts/build_localization.sh
bash scripts/verify_carla.sh
exit
```

The first build downloads the pinned ORB-SLAM3 and Pangolin revisions and compiles them under `/opt/cmpe249`. Build logs are in `results/setup`. The bootstrap uses two parallel build jobs by default. KITTI data is optional for this demo.

## 2. Run one pair

From the clone in Windows PowerShell:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\demo.ps1
```

This starts or reuses the offscreen server on port 2000. Both drives begin in daylight, and both get the same weather change at 25 simulated seconds. The terminal prints the drive name, time, progress, cross-track error and tracking state. Ground truth runs first. Use `-Condition clear` for the daylight control or `-Condition night_fog` to try just those two factors.

## 3. Present the result

Open the newest directory printed after `Artifacts`. Its `evaluation/comparison.png` shows the trajectories and errors. Read `ground_truth/summary.json` and `orb_slam3/summary.json` for the recorded outcome and progress. In the storm example, compare the two cars at the same time as the ORB lane departure. A tracking state of 2 means ORB returned a pose. Check the heading and position errors to see whether that pose was accurate.

The measured results in [the failure analysis](docs/urban_failures.md) are available before installing CARLA. Each drive in the [data archive](docs/urban_evidence.zip) includes telemetry, settings and a summary.

## Repeat the weather study

With the offscreen server running, open Ubuntu from the project directory. Run `bash scripts/run_urban_matrix.sh`. The script prints its output path and runs eleven pairs serially, including two camera-obstruction checks. Pass an existing campaign directory to skip finished pairs. Each new campaign gets a new directory.

If the server connection fails, check that CARLA is listening on Windows port 2000 and that the Windows firewall allows the CARLA executable on the WSL network. The runner tries the WSL gateway and localhost. To specify the host explicitly, run `bash scripts/run_carla.sh pair --urban storm --no-video --host <Windows-IP>` in Ubuntu. A client/server version mismatch requires CARLA 0.9.15 on both sides.
