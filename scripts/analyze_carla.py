#!/usr/bin/env python3
"""
Offline CARLA analysis CLI. Works from exported run bundles; no simulator needed.

  # one pair -> evaluation/comparison.json / .md / .png inside the pair dir
  python scripts/analyze_carla.py pair results/carla/<run_id>

  # all pairs under a root -> per_trial.csv, summary_by_condition.csv, summary.md
  python scripts/analyze_carla.py summary results/carla --out results/carla/_summary
  python scripts/analyze_carla.py summary results/carla --include-pilots
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from carla_demo import analysis  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("pair")
    p.add_argument("pair_dir", type=Path)
    s = sub.add_parser("summary")
    s.add_argument("results_root", type=Path)
    s.add_argument("--out", type=Path, default=None)
    s.add_argument("--include-pilots", action="store_true")
    s.add_argument('--kinds', nargs='+', choices=['formal', 'demo', 'pilot', 'unlabeled'], default=['formal'])
    a = ap.parse_args()

    if a.cmd == "pair":
        res = analysis.write_pair_report(a.pair_dir)
        print((a.pair_dir / 'evaluation' / "comparison.md").read_text())
        infra = [a for a, r in res["trials"].items() if r["outcome"] == "infrastructure_error"]
        if res["pair_issues"] or infra:
            print(f"WARNING: pair has issues; infrastructure errors in: {infra or 'none'}",
                  file=sys.stderr)
            sys.exit(2)
    else:
        kinds = tuple(dict.fromkeys([*a.kinds, *(['pilot'] if a.include_pilots else [])]))
        out = a.out or a.results_root / "_summary"
        analysis.write_aggregate_report(a.results_root, out, include_kinds=kinds)
        print((out / "summary.md").read_text())


if __name__ == "__main__":
    main()
