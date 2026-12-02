# Team plan

| Owner | Work |
|---|---|
| Shanthanu | Windows CARLA server, stereo cameras, C++ ORB worker, coordinate transforms, Pure Pursuit, routes and simulator runs |
| Bhavdeep | Telemetry checks, paired analysis, error-burst timing, tables, figures and report interpretation |
| Both | Rehearse the demo on Bhavdeep's machine. Check every reported failure against the ground-truth drive at the same time and route position. |

The runtime writes one directory per pair. Each arm has a `telemetry.csv`, a `summary.json` and an ORB log. The pair's `manifest.json` records the route, controller settings and software hashes. Bhavdeep's evaluator reads those files and writes to `evaluation/`. Coordinate changes to the CSV columns before merging producer or analysis changes.

## Handoffs

- **December 3 demo.** Shanthanu runs the matched storm pair. Bhavdeep explains the car's measured lane error, the estimator error just before departure, and the corresponding daylight result.
- **December 10 results freeze.** Shanthanu supplies run IDs, settings, raw telemetry and any failed runs. Bhavdeep checks time alignment and outcome counts, and selects the figures.
- **December 14 final report.** Shanthanu covers implementation and reproducibility. Bhavdeep covers evaluation, results and related work. Both review the figures and conclusions.

Start each change from current `main` and merge through a pull request. Run the tests and analyze a measured pair after changing telemetry or failure definitions.
