#!/usr/bin/env python3
"""Rebuild grid_summary.csv with bypass wait/reroute confidence intervals."""
import argparse
import csv
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import fleet_analysis as fa


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fleet-dir', type=Path, default=ROOT / 'results_full_bypass' / 'fleet')
    args = ap.parse_args()
    path = args.fleet_dir / 'grid_replications.csv'
    if not path.exists():
        raise SystemExit(f'Missing {path}')
    with path.open(newline='', encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f))
    required = {'bypass_wait_events', 'bypass_wait_total_min', 'bypass_reroutes'}
    missing = required - set(rows[0]) if rows else required
    if missing:
        raise SystemExit(f'Missing bypass columns: {sorted(missing)}')
    summaries = fa.summarize_grid(rows, args.fleet_dir)
    print(f'Rebuilt {args.fleet_dir / "grid_summary.csv"}; groups={len(summaries)}; replications={len(rows)}')
    for k in sorted(required):
        print(f'  {k}: mean={sum(float(r[k]) for r in rows)/len(rows):.6f}, total={sum(float(r[k]) for r in rows):.6f}')


if __name__ == '__main__':
    main()
