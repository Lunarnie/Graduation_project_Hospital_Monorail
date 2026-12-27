#!/usr/bin/env bash
# End-to-end check: MODE=quick or MODE=full.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
MODE="${MODE:-quick}"
OUT="${OUT:-e2e_${MODE}}"
rm -rf "$OUT"
mkdir -p "$OUT"

echo "[1/4] Compile Python modules and regression tests"
python3 -m py_compile monorail_network.py fleet_analysis.py \
  dbg/bypass_policy_test.py dbg/lift_priority_policy_test.py dbg/rebuild_bypass_summary.py

echo "[2/4] Bypass/topology policy regression"
python3 -I dbg/bypass_policy_test.py | tee "$OUT/bypass_policy_test.txt"

echo "[3/4] Lift-priority regression (includes a REAL non-preemptive booking)"
python3 -I dbg/lift_priority_policy_test.py | tee "$OUT/lift_priority_policy_test.txt"
grep -q 'REAL booking non-preemption' "$OUT/lift_priority_policy_test.txt" || {
  echo "LIFT PRIORITY TEST DID NOT CONFIRM REAL BOOKING REGRESSION" >&2
  exit 1
}

echo "[4/4] Curve resource-leak mutation test"
python3 -I dbg/mutation.py | tee "$OUT/curve_mutation_test.txt"
grep -q 'fixed (curve released) *leaks=0' "$OUT/curve_mutation_test.txt"
grep -q 'MUTANT.*leaks=[1-9]' "$OUT/curve_mutation_test.txt"

case "$MODE" in
  full)
    python3 monorail_network.py --validate --workers 3 --output-dir "$OUT/preflight"
    python3 fleet_analysis.py --out "$OUT/fleet" --seeds 8 --hours 250 \
      --warmup 25 --bays 1 3 6 --workers 3
    ;;
  quick)
    python3 monorail_network.py --quick --workers 3 --output-dir "$OUT/des_quick"
    python3 fleet_analysis.py --quick --out "$OUT/fleet" --cs 3 4 5 6 \
      --bays 1 3 --alphas 0.0 0.2 --workers 3
    ;;
  *)
    echo "MODE must be quick or full, got: $MODE" >&2
    exit 2
    ;;
esac

python3 dbg/rebuild_bypass_summary.py --fleet-dir "$OUT/fleet"
for f in grid_summary.csv bottleneck_by_resource.csv bottleneck_by_category.csv \
         timeseries_all.csv grid_congestion_episodes.csv congestion_episodes_timeline.csv \
         recommendation.csv charts/fig1_rho_over_time.png charts/fig2_backlog_over_time.png \
         charts/fig3_throughput_over_time.png charts/fig4_resource_utilization_over_time.png \
         charts/fig5_fleet_bay_comparison.png charts/fig6_bottleneck_by_category.png; do
  if [[ "$f" == *episodes* ]]; then
    test -e "$OUT/fleet/$f" || { echo "MISSING $f"; exit 1; }
  else
    test -s "$OUT/fleet/$f" || { echo "MISSING $f"; exit 1; }
  fi
done

echo "E2E $MODE OK"
