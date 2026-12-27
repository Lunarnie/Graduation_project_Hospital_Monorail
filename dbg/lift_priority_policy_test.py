#!/usr/bin/env python3
"""Focused regression tests for the v4.9 shared-lift priority policy.

These tests cover priority ranking, FIFO/aging, a REAL booked lift trip that must
remain non-preemptive while its owner is still waiting_for_lift=True, and a short
DES regression for the previously observed global stall.

Run from the package root:
    python dbg/lift_priority_policy_test.py
"""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import monorail_v4_9 as m  # noqa: E402


def make_vehicle(vid, *, priority="ROUTINE", carries=False, request_min=0.0, active_task=True):
    v = m.Vehicle(vid, f"F1_WAIT_{vid}")
    v.waiting_for_lift = True
    v.lift_request_time_h = request_min / 60.0
    if active_task:
        task = m.Task(vid + 1, 0.0, "W", "F1_L1_A", "DRUG", priority)
        v.batch = [task]
        v.event_plan = ([('P', 0, 'W'), ('D', 0, 'F1_L1_A')] if carries
                        else [('P', 0, 'W'), ('D', 0, 'F1_L1_A')])
        v.event_index = 1 if carries else 0
    return v


def regression_real_booking_owner_non_preemptive():
    """A real booking owner must continue even if a later urgent waiter outranks it.

    This reproduces the exact dangerous state from the aging/global-stall bug:
    - owner owns resource:lift and has a real destination/exit reservation;
    - owner is still waiting_for_lift=True in its safe bay;
    - a higher-priority urgent blood request is waiting in another bay;
    - the owner must proceed to its reserved source landing, not be sent back to
      road-wait, and the urgent waiter must not take over the booked cabin.
    """
    g, station_nodes = m.build_graph(wait_bays=3)
    T = m.all_pairs(g)
    live = m.NetworkDES(g, station_nodes, T, alpha=0.1, vehicles=3, seed=987,
                        sim_hours=1.0, warmup_hours=0.0)

    owner_id = 0
    owner = live.vehicles[owner_id]
    owner.pos = "F2_WAIT_0"
    owner.busy = True
    owner.current_target = "F1_L1_A"

    # This call creates an actual booking and reserves the cabin, source/destination
    # landings, destination exit connector, and the first node beyond that connector.
    live.try_move_vehicle(owner_id, 0.01)
    assert owner_id in live.lift_booking_by_vehicle, "owner did not obtain a real lift booking"
    booking = live.lift_booking_by_vehicle[owner_id]
    assert live.occupied_resources.get("resource:lift") == owner_id
    assert owner.waiting_for_lift is True, "regression setup must retain waiting_for_lift=True"
    assert booking["source_dock"] == "X2" and booking["dest_dock"] == "X1", booking
    assert live.occupied_resources.get("node:X2") == owner_id
    assert live.occupied_resources.get("node:X1") == owner_id
    assert live.occupied_resources.get(booking["dest_exit_resource"]) == owner_id
    assert live.occupied_resources.get(f"node:{booking['dest_exit_node']}") == owner_id

    # Model the booked cabin having completed its empty reposition to the source
    # floor. Clear only the road-wait marker so try_move_vehicle can retry the
    # already-booked movement from WAIT_0 to X2.
    live.lift_level = "F2"
    booking["ready"] = True
    if owner.waiting_for_route:
        live.waiting_vehicle_ids.discard(owner_id)
        owner.waiting_for_route = False

    # A later-arriving urgent task has strictly higher queue priority than owner.
    rival_id = 1
    rival = live.vehicles[rival_id]
    rival.pos = "F1_WAIT_0"
    rival.busy = True
    rival.current_target = "F2_L1_E"
    rival.waiting_for_lift = True
    rival.lift_request_time_h = 0.0
    rival.batch = [m.Task(1001, 0.0, "H", "F2_L1_E", "BLOOD", "URGENT")]
    now = 0.02
    assert live._has_higher_priority_lift_waiter(owner_id, now), \
        "the urgent rival must outrank the routine booking owner in the queue"

    events_before = len(live.events)
    live.try_move_vehicle(owner_id, now)

    # The owner must advance onto its already-reserved source landing connector.
    assert not owner.waiting_for_route, "booked owner was incorrectly returned to road-wait"
    assert owner.waiting_for_lift is True, \
        "owner should remain marked as waiting until it boards the lift edge"
    assert owner.current_edge_id == "WAIT_F2_0_TO_LANDING", \
        f"booked owner did not start its reserved approach: {owner.current_edge_id}"
    assert len(live.events) > events_before, "booked owner did not schedule its movement"

    # The booking and all reserved resources remain owned by the original vehicle.
    assert live.lift_booking_by_vehicle.get(owner_id) is booking, "owner lost its booking"
    assert live.occupied_resources.get("resource:lift") == owner_id, "owner lost the cabin token"
    assert live.occupied_resources.get("node:X2") == owner_id, "source landing reservation was lost"
    assert live.occupied_resources.get("node:X1") == owner_id, "destination landing reservation was lost"
    assert live.occupied_resources.get(booking["dest_exit_resource"]) == owner_id, \
        "destination exit reservation was lost"
    assert rival_id not in live.lift_booking_by_vehicle, "urgent rival stole the booked cabin"
    assert rival.waiting_for_lift is True, "urgent rival should remain safely queued"


def regression_no_global_stall_short_run():
    """End-to-end guard: the seed/config that stalled before the fix must stay clean."""
    g, station_nodes = m.build_graph(1)
    T = m.all_pairs(g)
    sim = m.NetworkDES(g, station_nodes, T, alpha=0.1, vehicles=4, seed=m.BASE_SEED + 1,
                        sim_hours=40.0, warmup_hours=4.0)
    sim.keep_snapshots = False
    res = sim.run()
    assert res["global_stall_events"] == 0, f"global stall: {res['global_stall_events']}"
    assert res["deadlock_events"] == 0 and res["resource_leaks"] == 0, res
    assert hasattr(m.NetworkDES, "_mark_reroute_if_needed"), \
        "reroute accounting helper _mark_reroute_if_needed is missing"


def main():
    sim = m.NetworkDES.__new__(m.NetworkDES)
    sim.vehicles = {
        0: make_vehicle(0, priority="URGENT", carries=False, request_min=4.0),
        1: make_vehicle(1, priority="ROUTINE", carries=True, request_min=4.0),
        2: make_vehicle(2, priority="ROUTINE", carries=False, request_min=4.0),
        3: make_vehicle(3, priority="ROUTINE", carries=False, request_min=0.0),
        4: make_vehicle(4, priority="ROUTINE", active_task=False, request_min=4.0),
    }

    now = 4.0 / 60.0
    keys = {vid: sim._lift_request_priority_key(vid, now) for vid in sim.vehicles}
    ordered = sorted(sim.vehicles, key=lambda vid: keys[vid])
    assert ordered[0] == 0, f"urgent must be first, got {ordered}"
    assert keys[1][0] < keys[2][0], "loaded routine must precede empty routine at equal age"
    assert keys[2][0] < keys[4][0], "active routine pickup must precede no-task empty reposition"

    # Ageing: an empty routine waiting 25 min is promoted above a new loaded
    # routine request, while never overtaking urgent blood transport.
    aged_now = 25.0 / 60.0
    aged_empty_key = sim._lift_request_priority_key(3, aged_now)
    fresh_loaded = make_vehicle(5, priority="ROUTINE", carries=True, request_min=25.0)
    sim.vehicles[5] = fresh_loaded
    fresh_loaded_key = sim._lift_request_priority_key(5, aged_now)
    urgent_key = sim._lift_request_priority_key(0, aged_now)
    assert aged_empty_key[0] < fresh_loaded_key[0], "aged routine should gain queue priority"
    assert urgent_key[0] < aged_empty_key[0], "routine aging must not overtake urgent blood"

    # Same effective-priority group uses FCFS, then vehicle ID as deterministic tie-break.
    same_time_a = make_vehicle(6, priority="URGENT", request_min=3.0)
    same_time_b = make_vehicle(7, priority="URGENT", request_min=3.0)
    sim.vehicles[6] = same_time_a
    sim.vehicles[7] = same_time_b
    assert sim._lift_request_priority_key(6, aged_now) < sim._lift_request_priority_key(7, aged_now)

    # The global wake-up sweep processes lift waiters by the effective queue key.
    sim.waiting_vehicle_ids = set(sim.vehicles)
    visited = []
    sim.try_move_vehicle = lambda vid, _now: visited.append(vid)
    sim.wake_waiting_vehicles(aged_now)
    assert visited[0] in (0, 6, 7), f"urgent should be woken first, got {visited}"
    assert all(sim.vehicles[vid].batch and sim.vehicles[vid].batch[0].priority == "URGENT"
               for vid in visited[:3]), f"all urgent requests should precede routine, got {visited}"

    # A lower-priority unbooked request detects a higher-priority waiter.
    assert sim._has_higher_priority_lift_waiter(2, aged_now)
    assert not sim._has_higher_priority_lift_waiter(6, aged_now)

    # Exact non-preemption regression: use a real booking, not a manually assigned
    # resource:lift owner with no entry in lift_booking_by_vehicle.
    regression_real_booking_owner_non_preemptive()
    regression_no_global_stall_short_run()
    print("PASS: urgent-first, routine aging, FIFO key, waiter arbitration, REAL booking non-preemption, booking-owner regression, no-stall regression")


if __name__ == "__main__":
    main()
