#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
out="${1:-results/urban_matrix/$(date -u +%Y%m%dT%H%M%SZ)}"
mkdir -p "$out"
for condition in storm clear night rain fog night_fog night_rain rain_fog storm-repeat blackout_short blackout_long; do
  pair="$out/$condition"
  if [[ -s "$pair/evaluation/comparison.json" ]]; then continue; fi
  if [[ -e "$pair" ]]; then echo "Incomplete pair at $pair. Choose a fresh output path." >&2; exit 1; fi
  repetition=1
  if [[ "$condition" == storm-repeat ]]; then repetition=2; fi
  bash scripts/run_carla.sh pair --urban "${condition%-repeat}" --kind formal --repetition "$repetition" --no-video --output "$pair"
done
echo "Telemetry and paired reports: $out"
