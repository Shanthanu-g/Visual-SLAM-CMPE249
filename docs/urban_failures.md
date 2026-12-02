# Urban driving failures

This study asks when the choice of localization source changes whether a car can finish a route. Ground truth completed all eleven runs. Three weather settings also let ORB finish: daylight, night alone and rain alone. Dense fog alone, every two-factor combination and the full storm produced a sustained lane departure with ORB at the wheel. During each of those weather failures the estimator kept returning valid poses.

## Conditions

The car drives 185.11 m through Town02 at a target of 4 m/s. There are turns near 51 and 99 m, and four vehicles scheduled to move in the opposing lane. Pure Pursuit uses a 4 m lookahead in both arms. The cameras are 960 × 540 with a 0.54 m baseline. Each drive starts in daylight. The weather changes at 25 simulated seconds, near 47% progress and just before the second turn. These runs use 20 Hz lockstep to compare the same simulator phase across arms.

| Factor | Before 25 s | After 25 s when enabled |
|---|---|---|
| Night | Sun altitude +45° | −45° |
| Rain group | Cloudiness 5%, dry road, no precipitation | Cloudiness, precipitation, surface deposits and wetness all 100% |
| Dense fog | Density 2%, distance 0.75 m, falloff 0.1 | Density 100%, distance 0 m, falloff 0 |
| Stereo obstruction | Unmodified camera images | Separate daylight tests replace both images with uniform black pixels for 0.20 s or 1.00 s. Timestamps, calibration and estimator inputs otherwise follow the normal pipeline. |

The weather comparison covers all eight combinations of the three factors. The full storm has two repetitions. Each other setting has one pair. Both arms start from fresh worlds and use the same route file, scheduled traffic and speed controller. Full telemetry, summaries and weather readbacks are in the [evidence archive](urban_evidence.zip).

## Results

Progress is measured arclength along the lane centerline. The finish zone begins within 2 m of the endpoint. Peak pose errors use frames with a valid estimate. Availability is the fraction of all driving frames with a usable pose.

| Condition | ORB outcome | Progress | End time (s) | Peak pose error (m) | Peak heading error (°) | Valid poses |
|---|---|---:|---:|---:|---:|---:|
| Daylight | completed | 99.0% | 51.35 | 0.30 | 0.3 | 100.0% |
| Night | completed | 99.0% | 51.35 | 0.46 | 0.3 | 100.0% |
| Rain group | completed | 99.0% | 51.35 | 0.44 | 0.5 | 100.0% |
| Dense fog | lane departure | 79.7% | 41.65 | 1.81 | 2.3 | 100.0% |
| Night + rain | lane departure | 63.0% | 33.30 | 1.90 | 1.6 | 100.0% |
| Night + fog | lane departure | 61.8% | 32.70 | 2.53 | 6.6 | 100.0% |
| Rain + fog | lane departure | 61.4% | 32.50 | 2.49 | 3.1 | 100.0% |
| Full storm, first pair | lane departure | 61.5% | 32.60 | 3.04 | 9.2 | 100.0% |
| Full storm, repeat | lane departure | 61.2% | 32.45 | 3.01 | 7.9 | 100.0% |
| 0.20 s obstruction | completed | 99.0% | 51.40 | 0.41 | 0.2 | 99.6% |
| 1.00 s obstruction | tracking loss | 47.5% | 25.50 | 0.16 | 0.2 | 97.8% |

## Critical driving failures

We count a sustained lane departure as a critical driving failure. The car's body crosses the lane corridor when its absolute rear-axle cross-track error plus half its width exceeds half the local lane width. The crossing must persist for 0.5 s. A tire touching a marking can produce a separate CARLA event before that point.

Fog alone was sufficient for a departure on this route. The first sustained pose-error burst occurred at 30.80 s. The car continued driving for 10.85 s before it left the corridor. Adding night or rain to fog moved the departure forward to the exit of the second turn. Night and rain together also caused a departure, even though both single-factor runs finished. Peak heading error in that pair was only 1.6°, so a 5° heading alarm alone would have missed it.

| Failed weather pair | Burst onset (s) | Seconds from onset to departure | Actual lateral error at departure (m) | Ground-truth car at the same time (m) |
|---|---:|---:|---:|---:|
| Dense fog | 30.80 | 10.85 | 0.99 | 0.00 |
| Night + rain | 30.95 | 2.35 | 1.02 | 0.01 |
| Night + fog | 30.80 | 1.90 | 1.26 | 0.03 |
| Rain + fog | 30.40 | 2.10 | 1.04 | 0.03 |
| Full storm, first pair | 30.65 | 1.95 | 1.31 | 0.03 |
| Full storm, repeat | 30.65 | 1.80 | 1.39 | 0.04 |

A burst starts when valid position error first exceeds 1 m or absolute heading error exceeds 5° and the exceedance lasts at least 0.25 s. The times above refer to the first sample of that sustained interval. They measure warning time retrospectively; an online detector must wait for the interval to elapse.

### What the controller did in the first storm

At 30.0 s, both cars were about a quarter meter from the centerline. By 31.0 s, the ORB position estimate was 1.74 m off and the heading was off by 4.97°. The ORB-driven car commanded −0.372 steering while the ground-truth car commanded −0.071 on the same normalized scale. At 31.5 s the ORB heading error reached 7.97°. By 32.6 s the actual car was 1.31 m from the centerline, against 0.03 m for ground truth. ORB continued returning valid poses and the brake command stayed at zero through the terminal sample. The repeat reached the same failure 0.15 s earlier.

![Actual paths, errors and progress in the first full-storm pair](urban_storm.png)

## Complete localization loss and collisions

Both cameras were fully obstructed in the two sensor-fault tests. With a 0.20 s obstruction, ORB stopped supplying poses and the controller commanded full braking for four ticks. Tracking returned at 25.20 s and the car finished. With a 1.00 s scheduled obstruction, ORB lost tracking at 25.00 s and the controller again commanded full braking. At 25.50 s the configured tracking-loss timeout ended the drive at 47.5% progress. Ground truth finished despite receiving the same obstruction in its diagnostic cameras. The timeout ended the ORB drive while the cameras were still blocked, so its later recovery time is unknown.

These are two distinct mission failures: an estimator can keep steering from a wrong pose, or it can lose localization completely and trigger the stop policy. No vehicle collided in any of the 22 drives. The stop rules end data collection at a sustained departure or tracking timeout. Whether a departed car would subsequently crash is unmeasured.

A separate exploratory 312 m run also exposed a fatal estimator error. Around 38.6 s, after the storm transition, the native rotation solver logged `SO3::exp failed! omega: -nan -nan -nan` and the worker exited. Ground truth was driving in that attempt. It demonstrates a process failure on that input; it supplies no collision outcome. A later ground-truth run also left the corridor on the longer route's third bend, which is why the paired study ends on the straight after turn two.

## Scope and reproduction

These measurements locate failures at the tested settings. Only the full storm was repeated. Fog density between 2% and 100%, intermediate sun angles, and different traffic schedules were not swept. The night-plus-rain condition also changes cloud cover, wetness and deposits together. This experiment cannot assign its failure to one member of that group or give a universal fog threshold.

[Download the per-pair numbers](urban_trials.csv) or [the telemetry archive](urban_evidence.zip). Each archive directory contains both arms and the execution manifest. To reproduce the numbers on the project machine, run `python3 scripts/export_urban_results.py results/urban_matrix/dec03 docs`. To inspect a single pair offline, extract the archive and run `python scripts/analyze_carla.py pair <extracted-directory>/storm` in the project Python environment. The [startup guide](../START_HERE.md) covers a new machine.
