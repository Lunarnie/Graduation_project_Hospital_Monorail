#!/usr/bin/env python3
"""Focused regression checks for direction locks, Dijkstra legality and lane-neutral service."""
import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import monorail_v4_9 as m


def main():
    g, station_nodes = m.build_graph()
    T = m.all_pairs(g)

    # Reverse arcs must exist only in the two bypass lanes, never on the clockwise perimeter.
    reverse_edges = [e for e in g.edges if e.edge_id.endswith("_REVERSE")]
    assert reverse_edges, "missing reverse bypass arcs"
    assert all(e.lane in ("BYPASS_L1", "BYPASS_L2") for e in reverse_edges)
    assert not any(e.edge_id.endswith("_REVERSE") and e.lane in ("L1", "L2") for e in g.edges)

    # C -> B is reachable via the reverse L1 bypass; the route must not reverse mainline arcs.
    source, target = "F1_L1_C", "F1_L1_B"
    d, pn, pe = m.dijkstra(g, source)
    nodes, edges = m.reconstruct_path(source, target, d, pn, pe)
    assert edges and any(e.edge_id.endswith("_REVERSE") and e.lane == "BYPASS_L1" for e in edges), (nodes, [e.edge_id for e in edges])
    assert all(not (e.edge_id.endswith("_REVERSE") and e.lane in ("L1", "L2")) for e in edges)

    sim = m.NetworkDES(g, station_nodes, T, alpha=0.0, vehicles=2, seed=123,
                       sim_hours=0.05, warmup_hours=0.0)
    f1_l1 = "F1:BYPASS_L1"
    f1_l2 = "F1:BYPASS_L2"
    entry_forward_l1 = next(e for e in g.edges if e.floor == "F1" and e.lane == "BYPASS_L1"
                            and "ENTRY_CURVE" in e.edge_id and not e.edge_id.endswith("_REVERSE"))
    entry_reverse_l1 = next(e for e in g.edges if e.floor == "F1" and e.lane == "BYPASS_L1"
                            and "EXIT_CURVE_REVERSE" in e.edge_id)

    # Same-direction convoy can enter; opposite-direction entry is blocked.
    sim.bypass_direction[f1_l1] = "FORWARD"
    sim.bypass_active[f1_l1] = {0}
    sim.vehicles[0].bypass_lanes_held.add(f1_l1)
    assert sim._edge_available(entry_forward_l1, 1), "same-direction convoy was incorrectly blocked"
    assert not sim._edge_available(entry_reverse_l1, 1), "opposing direction entered occupied bypass"

    # L1 and L2 locks are independent.
    sim.bypass_direction[f1_l2] = "REVERSE"
    sim.bypass_active[f1_l2] = {1}
    assert sim._edge_available(entry_forward_l1, 1), "L2 lock incorrectly blocked independent L1"

    # S3 transfer cannot enter the other lane while that lane holds opposing flow.
    s3_l1_to_l2 = next(e for e in g.edges if e.floor == "F1" and "S3_CROSSOVER" in e.resource
                       and e.u.endswith("_L1") and e.v.endswith("_L2"))
    assert not sim._edge_available(s3_l1_to_l2, 0), "S3 transfer entered an oppositely locked lane"
    sim.bypass_direction[f1_l2] = "FORWARD"
    assert sim._edge_available(s3_l1_to_l2, 0), "S3 transfer blocked despite matching direction"
    sim.bypass_direction[f1_l2] = None
    sim.bypass_active[f1_l2].clear()

    # Delivery service is triggered by arrival at the designated L2 station node.
    # No L1-only or S1/S2/S3 precondition is allowed.
    node = "F1_L2_B"
    v = sim.vehicles[1]
    v.pos = node
    v.busy = True
    v.batch = [m.Task(1, 0.0, "A", "B", "DRUG", "ROUTINE")]
    v.event_plan = [("D", 0, node)]
    v.event_index = 0
    v.current_target = node
    sim.occupied_resources[f"node:{node}"] = 1
    sim.try_move_vehicle(1, 0.0)
    assert v.node_service_in_progress, "delivery service did not start at the designated L2 node"
    assert any(event[3] == "NODE_SERVICE_DONE" for event in sim.events)

    # Cost-aware rerouting: a long predicted lock wait selects a legal detour;
    # a short release estimate keeps the vehicle waiting on its intended route.
    def prepare_wait_case(release_in_min):
        case = m.NetworkDES(g, station_nodes, T, alpha=0.0, vehicles=2, seed=456,
                            sim_hours=0.2, warmup_hours=0.0)
        car = case.vehicles[1]
        car.pos = "BYPASS_F1_BOTTOM_L1"
        car.busy = True
        car.current_target = "F1_L1_B"
        car.event_plan = [("D", 0, "F1_L1_B")]
        car.batch = [m.Task(2, 0.0, "A", "B", "DRUG", "ROUTINE")]
        car.bypass_wait_start_h = 0.0
        case.occupied_resources.pop("node:G_PARK_1", None)
        case.occupied_resources["node:BYPASS_F1_BOTTOM_L1"] = 1
        for key in ("F1:BYPASS_L1", "F1:BYPASS_L2"):
            case.bypass_direction[key] = "FORWARD"
            case.bypass_active[key] = {0}
            case.vehicles[0].bypass_lanes_held.add(key)
            case.push_event(0.03 + release_in_min / 60.0, 2, "RELEASE_BYPASS_LOCK", (key, 0))
        case.try_move_vehicle(1, 0.03)  # after the 1.5-minute threshold
        return case, car

    long_wait_case, long_wait_car = prepare_wait_case(8.0)
    assert long_wait_case.bypass_reroutes == 1, "long predicted wait did not trigger Dijkstra detour"
    assert long_wait_car.current_edge_id is not None, "detour did not start moving"
    short_wait_case, short_wait_car = prepare_wait_case(0.1)
    assert short_wait_case.bypass_reroutes == 0, "short predicted wait should not trigger detour"
    assert short_wait_car.current_edge_id is None and short_wait_car.bypass_wait_start_h is not None

    print("BYPASS POLICY TESTS OK")
    print(f"reverse_arcs={len(reverse_edges)}; C_to_B_path={len(edges)} edges; L1/L2 locks independent; S3 reservation guarded; L2 delivery allowed; wait-vs-detour cost test passed")


if __name__ == "__main__":
    main()
