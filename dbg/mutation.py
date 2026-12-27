import sys, tempfile
from pathlib import Path
# Locate monorail_v4_9.py relative to this file (works under `python -I`, Colab, any machine)
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import monorail_v4_9 as m
def run(label):
    g, sn = m.build_graph(); T = m.all_pairs(g)
    sim = m.NetworkDES(g, sn, T, alpha=0.1, vehicles=4, seed=m.BASE_SEED, sim_hours=60.0, warmup_hours=6.0)
    sim.keep_snapshots=False
    r = sim.run()
    print(f"{label:28s} leaks={r['resource_leaks']} ex={r['leaked_resource_examples'][:70]!r} completed={r['n_completed_total']} deadlock={r['deadlock_events']} global_stall={r['global_stall_events']}")
run("fixed (curve released)")
m.TIMED_RELEASE_KINDS = ("track","crossrail","switch","reversible")
run("MUTANT (curve omitted)")
