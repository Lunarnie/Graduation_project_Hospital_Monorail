# -*- coding: utf-8 -*-
"""Hospital monorail: two-loop directed graph + Dijkstra + K=4 Network-DES v4.9.

Version 4.9 keeps clockwise perimeter loops and adds two independently interlocked,
two-way central bypass lanes. Opposing flows are serialized per floor and lane.
S3 cross-connects the bypass lanes and branches into a separate third-lane WAIT
siding; the through-bypass does not traverse WAIT or the elevator landing.
It deliberately keeps all uncertain values in the CONFIG section.

Topology assumptions (editable):
- Floor 1 stations: A (upper-left), B (upper-right), C (lower-right), D (lower-left).
- Floor 2 stations: E (upper-left), F (upper-right), G (lower-right), H (lower-left).
- W is the pharmacy/loading point at ground floor and the lift shaft.
- Lane 1 is the outer loop; lane 2 is offset 80 mm inward. Both loops run clockwise.
- The perimeter remains clockwise: A -> B -> C -> D -> A and E -> F -> G -> H -> E.
  The top and bottom segments A->B, C->D, E->F and G->H are ordinary directed
  straight track segments, not cross-lane bypasses.
- Each floor has two parallel two-way central bypass lanes. Reverse arcs are confined
  to bypass resources; the clockwise L1/L2 perimeter remains strictly one-way.
  Each bypass lane has an independent same-direction convoy / opposing-flow interlock.
- S1/S2 remain bidirectional crossovers between perimeter L1/L2 on the left/right
  straight sections. S3 cross-connects the two bypass lanes and has a one-way turnout
  to the separate third-lane WAIT siding.
- Elevator access remains a separate safe-waiting-bay branch. Each upper floor has
  six WAIT bays but only one physical landing, and both floor junctions remain
  connected through the directed loop network.
- Track is split into short blocks. The shared lift queue is globally ordered:
  urgent blood tasks first, routine vehicles currently carrying cargo next, and
  empty routine pickup/reposition trips after them. Routine requests gain priority
  gradually with lift-wait age but never overtake urgent blood requests. Equal
  effective priority is FIFO. A booked lift trip is non-preemptive and reserves the
  destination landing/exit envelope before boarding. When a block/switch/landing/lift
  is occupied, Dijkstra replans around unavailable resources. S1/S2 and the S3
  crossover are exclusive bidirectional switch resources; the S3-to-WAIT turnout is
  separately interlocked.
- This is still a conceptual topology. Switches, node clearances, block lengths and
  interlocking require CAD/prototype validation before being treated as physical facts.

Scaling note:
- SCALE_FACTOR=1 models the current 1000 x 2000 mm prototype footprint.
- To represent a 1:100 full-size footprint, use --scale-factor 100, BUT do not treat
  the measured prototype speed as the real hospital vehicle speed without an explicit
  scale/speed assumption. Fleet decisions are only as credible as that calibration.

Demand placeholders:
- A-F represent D1-D6 (six clinical departments), G represents D7 (lab),
  H represents D8 (blood bank); W is pharmacy. Change STATION_FUNCTION_MAP if needed.
- Routine demand = 15.2727 tasks/hour, split into W->A-F medication and A-F->G specimen
  according to the benchmark proportions. Urgent scenario demand = alpha*15.2727 tasks/h,
  representing H->A/B/C blood requests, as in the agreed pre-network scenario.

No external packages are required. CSV outputs are written to --output-dir.
"""
from __future__ import annotations

import argparse
import csv
import heapq
import itertools
import math
import os
from concurrent.futures import ProcessPoolExecutor
import random
import statistics
from collections import deque
from functools import lru_cache
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple, Set, Iterable

# =============================================================================
# CONFIG — edit these values when dimensions/speed are measured more accurately
# =============================================================================
WIDTH_MM = 1000.0
HEIGHT_MM = 2000.0
OUTER_RADIUS_MM = 280.0                 # estimated corner centerline radius
LANE_OFFSET_MM = 80.0                  # lane-2 centerline offset inward
INNER_RADIUS_MM = OUTER_RADIUS_MM - LANE_OFFSET_MM
SCALE_FACTOR = 1.0                     # 1 = current model; 100 = 1:100 full-size lengths
VEHICLE_SPEED_M_MIN = 10.0             # measured prototype speed: 10 m/min = 0.167 m/s
# Cargo Box drawing: footprint 100 x 145 mm, height 126 mm, four compartments.
# Drawing title scale 1:2 is print/view scale; labeled dimensions are already mm.
CARGO_BOX_WIDTH_MM = 100.0
CARGO_BOX_LENGTH_MM = 145.0               # assume 145 mm is aligned with travel direction
CARGO_BOX_HEIGHT_MM = 126.0
CARGO_COMPARTMENTS = 4

# The PDF only dimensions the cargo box, not the complete trolley/wheel/motor envelope.
# Set this from the complete vehicle assembly CAD when available. Zero means an
# intentionally provisional lower bound, not a measured complete-vehicle length.
VEHICLE_OVERHANG_TOTAL_MM = 0.0
VEHICLE_ENVELOPE_LENGTH_MM = CARGO_BOX_LENGTH_MM + VEHICLE_OVERHANG_TOTAL_MM
SAFETY_GAP_MM = 30.0                       # illustrative separation assumption
VEHICLE_CLEARANCE_S = ((VEHICLE_ENVELOPE_LENGTH_MM + SAFETY_GAP_MM) * SCALE_FACTOR) / ((VEHICLE_SPEED_M_MIN * 1000.0) / 60.0)
DEADLOCK_THRESHOLD_MIN = 10.0          # assumed threshold for detecting a fleet-wide stall
BYPASS_MAX_WAIT_MIN = 1.5               # separate reroute threshold for an opposing-flow bypass lock
# Lift queue priority is separate from MAX_ROUTINE_HOLD_MIN (batch formation).
# Lower score means earlier access to the next available lift trip.
LIFT_PRIORITY_URGENT = 0.0              # urgent blood transport: always first
LIFT_PRIORITY_ROUTINE_LOADED = 10.0     # routine vehicle currently carrying cargo
LIFT_PRIORITY_ROUTINE_EMPTY = 20.0      # routine vehicle repositioning to its pickup (incl. W)
LIFT_PRIORITY_EMPTY_REPOSITION = 30.0   # no active task / non-cargo reposition
LIFT_ROUTINE_AGING_RATE_PER_MIN = 0.5   # routine score improves by 0.5 per waiting minute
LIFT_ROUTINE_PRIORITY_FLOOR = 1.0       # routine aging never overtakes urgent blood priority
BASE_SEED = 20261010

# Maximum discretization length for each graph resource segment. This is NOT the
# vehicle length. Segment resources remain occupied until the vehicle tail clears.
MAX_BLOCK_LENGTH_MM = math.ceil((VEHICLE_ENVELOPE_LENGTH_MM + SAFETY_GAP_MM) / 50.0) * 50.0
SWITCH_PATH_LENGTH_MM = 140.0           # provisional path length for lane-change switch connectors
SWITCH_DELAY_S = 2.0                    # assumed switch actuation time
LANE_SWITCH_COUNT_PER_FLOOR = 3         # S1/S2 side crossovers plus S3 central crossover
LANE_SWITCH_OFFSET_FROM_MID_MM = 180.0  # keep the lane switch off the lift/bay junction itself

# Lift geometry: ground -> floor 1 = 385 mm; floor 1 -> floor 2 = 375 mm; total = 760 mm.
GROUND_TO_F1_MM = 385.0
F1_TO_F2_MM = 375.0
GROUND_TO_F2_MM = GROUND_TO_F1_MM + F1_TO_F2_MM
LIFT_REFERENCE_TRAVEL_MM = 385.0
LIFT_REFERENCE_TRAVEL_S = 6.0            # assumed/measured prototype travel time for 385 mm
LIFT_TRANSFER_S = 3.0                    # assumed transfer/locking time at a landing

# Keep the single-task baseline aligned with mu_1=5 tasks/(vehicle*h) = 12 min/task.
# The decomposition 10 + 1 + 1 = 12 min is a model assumption, not a measurement.
T_FIXED_MIN = 10.0                       # fixed time per batch
T_LOAD_MIN = 1.0                         # per task
T_UNLOAD_MIN = 1.0                       # per task
MAX_ROUTINE_HOLD_MIN = 6.0

LAMBDA_PEAK_REF = 42.0
N_REFERENCE_WARDS = 22
N_SYSTEM_WARDS = 8
LAMBDA_PEAK_SYS = (LAMBDA_PEAK_REF / N_REFERENCE_WARDS) * N_SYSTEM_WARDS
N_PW = 42430
N_WL = 36360
P_PW = N_PW / (N_PW + N_WL)
P_WL = N_WL / (N_PW + N_WL)
ALPHAS = (0.0, 0.05, 0.10, 0.20)
K_FIXED = 4
C_CANDIDATES = (3, 4, 5, 6)             # fleet sizes compared (v4.9 extends the grid to c=6)
WAIT_BAY_COUNT = 6                       # default safe waiting bays per level (varied in the fleet/bay study)
PARK_SLOT_COUNT = 6                      # dedicated idle-parking slots per floor; independent of WAIT_BAY_COUNT
# Edge kinds whose resource is released by a timed RELEASE_RESOURCE event after the tail clears.
# "curve" MUST be listed: bypass entry/exit curves are kind="curve"; omitting it leaks the resource forever.
TIMED_RELEASE_KINDS = ("track", "crossrail", "switch", "reversible", "curve")
# Congestion-episode detector (assumptions; tune to your own definition of "congested")
CONG_QUEUE_ON = 12          # queued tasks (= 3 full K=4 batches) that mark congestion onset
CONG_QUEUE_OFF = 6          # queued tasks below which the system counts as recovered
CONG_BLOCKED_FRAC = 0.5     # share of the fleet stopped waiting for track/lift that marks blocking congestion
CONG_MIN_SNAPSHOTS = 2      # consecutive snapshots required to open/close an episode
SNAPSHOT_H = 0.25           # metric snapshot period, hours
RESOURCE_CATEGORIES = ("perimeter_L1", "perimeter_L2", "bypass_lane", "bypass_curve", "crossover_switch",
                       "wait_spur_switch", "wait_connector", "landing_exit", "ground_access", "parking_spur",
                       "lift_cabin", "lift_landing", "wait_bay", "station_node", "switch_node", "parking_node",
                       "track_node")
WAIT_BAY_CONNECTOR_MM = 140.0            # provisional siding turnout length; validate in CAD
CENTRAL_BYPASS_LENGTH_MM = HEIGHT_MM - 2.0 * OUTER_RADIUS_MM  # 1440 mm outer-lane vertical straight; provisional
CENTRAL_BYPASS_TURN_MM = 140.0  # curved entry/exit connector path; provisional
RHO_TARGET = 0.85
URGENT_SLA_MIN = 5.0
P_URGENT_TARGET = 0.90
BACKLOG_SLOPE_TOLERANCE = 0.01  # tasks/hour; near-zero numerical tolerance for stable backlog
DEPT_WEIGHTS = {
    "A": 0.20, "B": 0.20, "C": 0.15,
    "D": 0.17, "E": 0.12, "F": 0.16,
}
STATION_FUNCTION_MAP = {
    "A": "D1", "B": "D2", "C": "D3", "D": "D4",
    "E": "D5", "F": "D6", "G": "D7_LAB", "H": "D8_BLOOD_BANK", "W": "PHARMACY",
}
assert CARGO_COMPARTMENTS == K_FIXED, "K_FIXED must match the designed cargo-box compartment count."
assert VEHICLE_ENVELOPE_LENGTH_MM > 0 and SAFETY_GAP_MM >= 0

# =============================================================================
# Graph data structures
# =============================================================================
@dataclass(frozen=True)
class Edge:
    edge_id: str
    u: str
    v: str
    length_mm: float
    travel_s: float
    kind: str
    lane: str
    floor: str
    resource: str


@dataclass
class DirectedGraph:
    adj: Dict[str, List[Edge]] = field(default_factory=dict)
    edges: List[Edge] = field(default_factory=list)

    def add_node(self, node: str) -> None:
        self.adj.setdefault(node, [])

    def add_edge(self, edge: Edge) -> None:
        self.add_node(edge.u)
        self.add_node(edge.v)
        self.adj[edge.u].append(edge)
        self.edges.append(edge)


@dataclass(frozen=True)
class Task:
    task_id: int
    arrival_h: float
    origin: str
    destination: str
    task_type: str              # DRUG, SPECIMEN, BLOOD
    priority: str               # ROUTINE, URGENT


@dataclass
class Vehicle:
    vehicle_id: int
    pos: str = "W"
    busy: bool = False
    batch: List[Task] = field(default_factory=list)
    event_plan: List[Tuple[str, int, str]] = field(default_factory=list)  # kind, task index, node
    event_index: int = 0
    current_target: Optional[str] = None
    current_edge_id: Optional[str] = None
    planned_edge_ids: List[str] = field(default_factory=list)
    leg_visited_nodes: Set[str] = field(default_factory=set)
    batch_id: int = -1
    waiting_for_route: bool = False
    road_wait_start_h: Optional[float] = None
    node_service_in_progress: bool = False  # prevent duplicate service-completion events
    routing_to_bay: Optional[str] = None   # temporary safe holding destination while lift is occupied
    routing_to_station_staging: Optional[str] = None  # inner-lane station node used when the L1 destination is occupied
    routing_to_congestion_bay: Optional[str] = None  # safe siding while a target station and its L2 staging node are occupied
    waiting_for_lift: bool = False         # parked in bay until the shared lift token is free
    returning_to_park: bool = False        # vehicle is repositioning to a dedicated local-floor parking slot
    parking_node: Optional[str] = None
    lift_request_time_h: Optional[float] = None
    lift_request_dest_level: Optional[str] = None
    local_stall_reported: bool = False
    avoid_resources: Set[str] = field(default_factory=set)   # resources this vehicle must not re-enter (swap yield)
    wait_blocker: Optional[str] = None                        # resource currently blocking this vehicle
    wait_seg_start_h: Optional[float] = None
    bypass_wait_start_h: Optional[float] = None
    bypass_lanes_held: Set[str] = field(default_factory=set)


# =============================================================================
# Geometry and graph construction
# =============================================================================
def rail_speed_mm_s() -> float:
    return (VEHICLE_SPEED_M_MIN * 1000.0) / 60.0


def vehicle_clearance_s() -> float:
    """Tail-clear time; all lengths, including safety gap, use the current scale."""
    return ((VEHICLE_ENVELOPE_LENGTH_MM + SAFETY_GAP_MM) * SCALE_FACTOR) / rail_speed_mm_s()


def rail_travel_s(length_mm: float) -> float:
    scaled_mm = length_mm * SCALE_FACTOR
    return scaled_mm / rail_speed_mm_s()


def lift_travel_s(vertical_mm: float) -> float:
    scaled_mm = vertical_mm * SCALE_FACTOR
    speed_mm_s = LIFT_REFERENCE_TRAVEL_MM / LIFT_REFERENCE_TRAVEL_S
    return scaled_mm / speed_mm_s + LIFT_TRANSFER_S


def top_or_bottom_length_mm(width_mm: float, radius_mm: float) -> float:
    """Top/bottom side path: tangent straight plus two quarter-circle corners.

    Each horizontal side contains two quarter-circle arcs (one at each end),
    whose combined length is pi*R. Across top and bottom this accounts for
    all four rounded corners.
    """
    return max(0.0, width_mm - 2.0 * radius_mm) + (math.pi * radius_mm)


def _edge_time_s(length_mm: float, kind: str) -> float:
    t = rail_travel_s(length_mm)
    if kind == "switch":
        t += SWITCH_DELAY_S
    return t


def add_split_edge(g: DirectedGraph, u: str, v: str, length_mm: float,
                   floor: str, lane: str, kind: str, segment_id: str,
                   resource_prefix: Optional[str] = None) -> None:
    """Add a directed line/curve path split into block resources.

    Splitting provides a basic block-occupancy model so a blocked block can be
    excluded from Dijkstra and the vehicle can use a switch/bypass if available.
    """
    g.add_node(u); g.add_node(v)
    if not math.isfinite(length_mm) or length_mm <= 0:
        raise ValueError(f"Non-positive or invalid track length for {segment_id}: {length_mm}. Check geometry coordinates.")
    n_blocks = max(1, int(math.ceil(length_mm / MAX_BLOCK_LENGTH_MM)))
    prev = u
    prefix = resource_prefix or f"block:{floor}:{lane}:{segment_id}"
    for i in range(1, n_blocks):
        mid = f"BLK_{floor}_{lane}_{segment_id}_{i}"
        g.add_node(mid)
        block_len_model = length_mm / n_blocks
        edge_id = f"E_{floor}_{lane}_{segment_id}_{i}"
        g.add_edge(Edge(edge_id, prev, mid, block_len_model * SCALE_FACTOR,
                        _edge_time_s(block_len_model, kind), kind, lane, floor,
                        f"{prefix}:{i}"))
        prev = mid
    block_len_model = length_mm / n_blocks
    edge_id = f"E_{floor}_{lane}_{segment_id}_{n_blocks}"
    g.add_edge(Edge(edge_id, prev, v, block_len_model * SCALE_FACTOR,
                    _edge_time_s(block_len_model, kind), kind, lane, floor,
                    f"{prefix}:{n_blocks}"))


def add_switch(g: DirectedGraph, u: str, v: str, floor: str, switch_id: str,
               lane_label: str = "L1-L2", bidirectional: bool = True) -> None:
    """Add a switch connector; side bypass turnouts are forward-only, station crossovers may be bidirectional."""
    arcs = [(u, v, "uv")]
    if bidirectional:
        arcs.append((v, u, "vu"))
    for a, b, suffix in arcs:
        edge_id = f"SW_{floor}_{switch_id}_{suffix}"
        g.add_edge(Edge(edge_id, a, b, SWITCH_PATH_LENGTH_MM * SCALE_FACTOR,
                        SWITCH_PATH_LENGTH_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                        "switch", lane_label, floor, f"switch:{floor}:{switch_id}"))


def add_floor(g: DirectedGraph, floor: str, stations: Tuple[str, str, str, str],
              xnode: str) -> None:
    """Build clockwise L1/L2 loops plus two-way, independently interlocked bypass lanes.

    The central bypass follows the diagram: it branches from the upper AB
    section, runs top-to-bottom on two parallel lanes, and rejoins the lower CD
    section. S3 cross-connects those two lanes and provides a separate turnout
    into the third-lane WAIT siding.
    """
    ul, ll, ur, lr = stations
    outer = {s: f"{floor}_L1_{s}" for s in stations}
    inner = {s: f"{floor}_L2_{s}" for s in stations}
    for n in list(outer.values()) + list(inner.values()) + [xnode]:
        g.add_node(n)

    inner_width = WIDTH_MM - 2.0 * LANE_OFFSET_MM
    mid_y = HEIGHT_MM / 2.0
    y_top_outer, y_bottom_outer = OUTER_RADIUS_MM, HEIGHT_MM - OUTER_RADIUS_MM
    y_top_inner, y_bottom_inner = INNER_RADIUS_MM, HEIGHT_MM - INNER_RADIUS_MM

    left_switch_y = mid_y - LANE_SWITCH_OFFSET_FROM_MID_MM
    right_switch_y = mid_y + LANE_SWITCH_OFFSET_FROM_MID_MM
    if not (y_top_outer < left_switch_y < mid_y < right_switch_y < y_bottom_outer):
        raise ValueError("S1/S2 positions must lie inside the outer straight side segments.")
    if not (y_top_inner < left_switch_y < mid_y < right_switch_y < y_bottom_inner):
        raise ValueError("S1/S2 positions must lie inside the inner straight side segments.")

    # Perimeter-side junctions and the original S1/S2 straight-section switches.
    jl, jr = f"JL_{floor}", f"JR_{floor}"
    jl2, jr2 = f"JL_{floor}_L2", f"JR_{floor}_L2"
    o_s1, i_s1 = f"{floor}_L1_LANE_SWITCH_S1", f"{floor}_L2_LANE_SWITCH_S1"
    o_s2, i_s2 = f"{floor}_L1_LANE_SWITCH_S2", f"{floor}_L2_LANE_SWITCH_S2"
    s3_l1, s3_l2, s3_wait = (f"S3_{floor}_L1", f"S3_{floor}_L2",
                             f"S3_{floor}_WAIT")

    # Central bypass entry/exit nodes lie on the upper AB and lower CD paths.
    top_l1, top_l2 = f"BYPASS_{floor}_TOP_L1", f"BYPASS_{floor}_TOP_L2"
    bot_l1, bot_l2 = f"BYPASS_{floor}_BOTTOM_L1", f"BYPASS_{floor}_BOTTOM_L2"
    in_l1, in_l2 = f"BYPASS_{floor}_IN_L1", f"BYPASS_{floor}_IN_L2"
    out_l1, out_l2 = f"BYPASS_{floor}_OUT_L1", f"BYPASS_{floor}_OUT_L2"
    for n in (jl, jr, jl2, jr2, o_s1, i_s1, o_s2, i_s2,
              s3_l1, s3_l2, s3_wait, top_l1, top_l2, bot_l1, bot_l2,
              in_l1, in_l2, out_l1, out_l2):
        g.add_node(n)

    # Corrected perimeter lengths: each horizontal side contains two quarter arcs.
    outer_top_len = top_or_bottom_length_mm(WIDTH_MM, OUTER_RADIUS_MM)
    inner_top_len = top_or_bottom_length_mm(inner_width, INNER_RADIUS_MM)
    # Split each AB/CD segment at its midpoint to create bypass branch nodes.
    add_split_edge(g, outer[ul], top_l1, outer_top_len / 2.0, floor, "L1", "track", "outer_top_to_bypass")
    add_split_edge(g, top_l1, outer[ur], outer_top_len / 2.0, floor, "L1", "track", "outer_top_from_bypass")
    add_split_edge(g, outer[lr], bot_l1, outer_top_len / 2.0, floor, "L1", "track", "outer_bottom_to_bypass")
    add_split_edge(g, bot_l1, outer[ll], outer_top_len / 2.0, floor, "L1", "track", "outer_bottom_from_bypass")
    add_split_edge(g, inner[ul], top_l2, inner_top_len / 2.0, floor, "L2", "track", "inner_top_to_bypass")
    add_split_edge(g, top_l2, inner[ur], inner_top_len / 2.0, floor, "L2", "track", "inner_top_from_bypass")
    add_split_edge(g, inner[lr], bot_l2, inner_top_len / 2.0, floor, "L2", "track", "inner_bottom_to_bypass")
    add_split_edge(g, bot_l2, inner[ll], inner_top_len / 2.0, floor, "L2", "track", "inner_bottom_from_bypass")

    # Outer L1 clockwise side straights, retaining S1/S2.
    add_split_edge(g, outer[ur], jr, mid_y - y_top_outer, floor, "L1", "track", "outer_right_upper")
    add_split_edge(g, jr, o_s2, right_switch_y - mid_y, floor, "L1", "track", "outer_right_lower_mid")
    add_split_edge(g, o_s2, outer[lr], y_bottom_outer - right_switch_y, floor, "L1", "track", "outer_right_lower")
    add_split_edge(g, outer[ll], jl, y_bottom_outer - mid_y, floor, "L1", "track", "outer_left_lower")
    add_split_edge(g, jl, o_s1, mid_y - left_switch_y, floor, "L1", "track", "outer_left_upper_mid")
    add_split_edge(g, o_s1, outer[ul], left_switch_y - y_top_outer, floor, "L1", "track", "outer_left_upper")

    # Inner L2 side straights use their own tangent coordinates:
    # y_top_inner=200 and y_bottom_inner=1800, so the vertical straight is 1600 mm.
    # Do NOT force this to 1440 mm unless CAD changes these tangent coordinates.
    add_split_edge(g, inner[ur], jr2, mid_y - y_top_inner, floor, "L2", "track", "inner_right_upper")
    add_split_edge(g, jr2, i_s2, right_switch_y - mid_y, floor, "L2", "track", "inner_right_lower_mid")
    add_split_edge(g, i_s2, inner[lr], y_bottom_inner - right_switch_y, floor, "L2", "track", "inner_right_lower")
    add_split_edge(g, inner[ll], jl2, y_bottom_inner - mid_y, floor, "L2", "track", "inner_left_lower")
    add_split_edge(g, jl2, i_s1, mid_y - left_switch_y, floor, "L2", "track", "inner_left_upper_mid")
    add_split_edge(g, i_s1, inner[ul], left_switch_y - y_top_inner, floor, "L2", "track", "inner_left_upper")

    # Original S1/S2 are bidirectional perimeter lane changes.
    add_switch(g, o_s1, i_s1, floor, "S1_LEFT_STRAIGHT", bidirectional=True)
    add_switch(g, o_s2, i_s2, floor, "S2_RIGHT_STRAIGHT", bidirectional=True)

    # Central bypass straight spans are derived from the same tangent coordinates
    # as the corresponding perimeter lanes. With the current layout: L1=1440 mm,
    # L2=1600 mm. This is geometrically consistent with y=280..1720 and y=200..1800.
    # Confirm the actual bypass endpoint coordinates and connector curves in CAD.
    outer_bypass_len = HEIGHT_MM - 2.0 * OUTER_RADIUS_MM
    inner_bypass_len = HEIGHT_MM - 2.0 * INNER_RADIUS_MM
    half_outer, half_inner = outer_bypass_len / 2.0, inner_bypass_len / 2.0

    # Curved entry from upper AB and curved exit to lower CD. The 140 mm
    # connector path is provisional until the actual CAD curve is dimensioned.
    # These are passive curves, so they do not incur switch actuation delay.
    for top_node, in_node, lane in ((top_l1, in_l1, "BYPASS_L1"),
                                    (top_l2, in_l2, "BYPASS_L2")):
        g.add_edge(Edge(f"BYPASS_{floor}_{lane}_ENTRY_CURVE", top_node, in_node,
                        CENTRAL_BYPASS_TURN_MM * SCALE_FACTOR,
                        CENTRAL_BYPASS_TURN_MM * SCALE_FACTOR / rail_speed_mm_s(),
                        "curve", lane, floor, f"curve:{floor}:BYPASS_ENTRY:{lane}"))
    for out_node, bottom_node, lane in ((out_l1, bot_l1, "BYPASS_L1"),
                                        (out_l2, bot_l2, "BYPASS_L2")):
        g.add_edge(Edge(f"BYPASS_{floor}_{lane}_EXIT_CURVE", out_node, bottom_node,
                        CENTRAL_BYPASS_TURN_MM * SCALE_FACTOR,
                        CENTRAL_BYPASS_TURN_MM * SCALE_FACTOR / rail_speed_mm_s(),
                        "curve", lane, floor, f"curve:{floor}:BYPASS_EXIT:{lane}"))

    add_split_edge(g, in_l1, s3_l1, half_outer, floor, "BYPASS_L1", "track", "central_bypass_L1_upper")
    add_split_edge(g, s3_l1, out_l1, half_outer, floor, "BYPASS_L1", "track", "central_bypass_L1_lower")
    add_split_edge(g, in_l2, s3_l2, half_inner, floor, "BYPASS_L2", "track", "central_bypass_L2_upper")
    add_split_edge(g, s3_l2, out_l2, half_inner, floor, "BYPASS_L2", "track", "central_bypass_L2_lower")

    # Reverse-direction arcs exist ONLY inside each bypass lane. They reuse the
    # same physical block/curve resource IDs as their forward counterparts.
    # The clockwise L1/L2 perimeter arcs above remain untouched and one-way.
    for lane in ("BYPASS_L1", "BYPASS_L2"):
        forward_edges = [e for e in list(g.edges)
                         if e.floor == floor and e.lane == lane and e.kind in ("track", "curve")
                         and ("central_bypass_" in e.edge_id or "_ENTRY_CURVE" in e.edge_id or "_EXIT_CURVE" in e.edge_id)]
        for e in forward_edges:
            if e.edge_id.endswith("_REVERSE"):
                continue
            g.add_edge(Edge(e.edge_id + "_REVERSE", e.v, e.u, e.length_mm, e.travel_s,
                            e.kind, e.lane, e.floor, e.resource))

    # S3: bidirectional transfer between bypass lanes plus a one-way turnout
    # into the independent third-lane WAIT siding.
    add_switch(g, s3_l1, s3_l2, floor, "S3_CROSSOVER", bidirectional=True)
    for lane_node, suffix in ((s3_l1, "L1"), (s3_l2, "L2")):
        g.add_edge(Edge(f"SW_{floor}_S3_TO_WAIT_{suffix}", lane_node, s3_wait,
                        SWITCH_PATH_LENGTH_MM * SCALE_FACTOR,
                        SWITCH_PATH_LENGTH_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                        "switch", "WAIT_SPUR", floor, f"switch:{floor}:S3_TO_WAIT"))

    # The elevator landing exit remains a separate access branch into JL on L1.

def level_floor_name(level: str) -> str:
    return "GROUND" if level == "G" else level


def build_graph(wait_bays: Optional[int] = None) -> Tuple[DirectedGraph, Dict[str, str]]:
    """Build one physical landing per level plus separate safe waiting bays.

    A vehicle that must change floors waits at a bay node. The lift token and both
    landing nodes are reserved before the empty cabin repositions or the vehicle
    leaves its bay. Thus the six bay nodes are not six fictitious lift berths: each
    level has exactly one landing (X0/X1/X2) and one exclusive lift resource.
    """
    n_bays = WAIT_BAY_COUNT if wait_bays is None else int(wait_bays)
    if n_bays < 1:
        raise ValueError("wait_bays must be >= 1")
    g = DirectedGraph()
    x1, x2 = "X1", "X2"
    add_floor(g, "F1", ("A", "D", "B", "C"), x1)
    add_floor(g, "F2", ("E", "H", "F", "G"), x2)
    g.add_node("W")
    # Dedicated ground-floor idle-vehicle parking slots at the pharmacy.
    for i in range(PARK_SLOT_COUNT):
        park = f"G_PARK_{i}"
        g.add_node(park)
        g.add_edge(Edge(f"PARK_G_IN_{i}", "W", park, WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR,
                        WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                        "switch", "PARKING", "GROUND", f"parking:GROUND:{i}"))
        g.add_edge(Edge(f"PARK_G_OUT_{i}", park, "W", WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR,
                        WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                        "switch", "PARKING", "GROUND", f"parking:GROUND:{i}"))
    x0 = "X0"  # the single ground-floor elevator landing
    g.add_node(x0)

    wait_bays: Dict[str, List[str]] = {
        "G": [f"G_WAIT_{i}" for i in range(n_bays)],
        "F1": [f"F1_WAIT_{i}" for i in range(n_bays)],
        "F2": [f"F2_WAIT_{i}" for i in range(n_bays)],
    }
    docks = {"G": x0, "F1": x1, "F2": x2}

    # Each upper-floor waiting bay branches from the dedicated third-lane
    # siding at S3. The two central bypass lanes remain through-routes and do not
    # pass through WAIT or X1. Ground-floor pharmacy access remains separate.
    g.add_node("G_ENTRY"); g.add_node("G_EXIT")
    for level, bays in wait_bays.items():
        for i, bay in enumerate(bays):
            g.add_node(bay)
            if level == "G":
                incoming = ("G_ENTRY", bay, f"GROUND_BAY_{i}_ENTRY")
            else:
                incoming = (f"S3_{level}_WAIT", bay, f"{level}_BAY_{i}_ENTRY")
            u, v, label = incoming
            g.add_edge(Edge(f"WAIT_{label}", u, v, WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR,
                            WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                            "switch", "LIFT_ACCESS", level_floor_name(level),
                            f"switch:{level}:BAY_{i}_ENTRY"))
            g.add_edge(Edge(f"WAIT_{level}_{i}_TO_LANDING", bay, docks[level],
                            WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR,
                            WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                            "switch", "LIFT_ACCESS", level_floor_name(level),
                            f"switch:{level}:BAY_{i}_TO_LANDING"))

    # Dedicated local-floor parking pockets branch from the clockwise perimeter
    # at D/H. Parking exit rejoins the same one-way mainline direction; no reverse
    # perimeter arcs or additional S3/WAIT dependencies are introduced.
    for level, station in (("F1", "D"), ("F2", "H")):
        for i in range(PARK_SLOT_COUNT):
            park = f"{level}_PARK_{i}"
            g.add_node(park)
            g.add_edge(Edge(f"PARK_{level}_IN_{i}", f"{level}_L1_{station}", park,
                            WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR,
                            WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                            "switch", "PARKING", level, f"parking:{level}:{i}"))
            g.add_edge(Edge(f"PARK_{level}_OUT_{i}", park, f"{level}_L1_{station}",
                            WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR,
                            WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                            "switch", "PARKING", level, f"parking:{level}:{i}"))

    # Ground access to the pharmacy. The landing has one exit to the station loop.
    g.add_edge(Edge("GROUND_TO_ENTRY", "W", "G_ENTRY", WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR,
                    WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                    "switch", "LIFT_ACCESS", "GROUND", "switch:GROUND:TO_ENTRY"))
    g.add_edge(Edge("LANDING_GROUND_EXIT", x0, "G_EXIT", WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR,
                    WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                    "switch", "LIFT_ACCESS", "GROUND", "switch:GROUND:LANDING_EXIT"))
    g.add_edge(Edge("GROUND_TO_PHARMACY", "G_EXIT", "W", WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR,
                    WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                    "switch", "LIFT_ACCESS", "GROUND", "switch:GROUND:FROM_EXIT"))

    # Single exit from each upper-floor landing into its one-way floor network.
    for level, dock in (("F1", x1), ("F2", x2)):
        g.add_edge(Edge(f"LANDING_{level}_EXIT", dock, f"JL_{level}",
                        WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR,
                        WAIT_BAY_CONNECTOR_MM * SCALE_FACTOR / rail_speed_mm_s() + SWITCH_DELAY_S,
                        "switch", "LIFT_ACCESS", level,
                        f"switch:{level}:LANDING_EXIT"))

    level_height = {"G": 0.0, "F1": GROUND_TO_F1_MM, "F2": GROUND_TO_F2_MM}
    lift_speed_mm_s = LIFT_REFERENCE_TRAVEL_MM / LIFT_REFERENCE_TRAVEL_S
    for source_level, source_dock in docks.items():
        for dest_level, dest_dock in docks.items():
            if source_level == dest_level:
                continue
            vertical_mm = abs(level_height[dest_level] - level_height[source_level])
            # Scale physical travel distance and travel time consistently. The
            # transfer/locking delay remains a fixed mechanical time assumption.
            travel_s = vertical_mm * SCALE_FACTOR / lift_speed_mm_s + LIFT_TRANSFER_S
            g.add_edge(Edge(f"LIFT_{source_level}_TO_{dest_level}", source_dock, dest_dock,
                            vertical_mm * SCALE_FACTOR, travel_s, "lift", "LIFT", "VERTICAL",
                            "resource:lift"))

    station_nodes = {"W": "W"}
    for station, floor in [("A", "F1"), ("B", "F1"), ("C", "F1"), ("D", "F1"),
                           ("E", "F2"), ("F", "F2"), ("G", "F2"), ("H", "F2")]:
        station_nodes[station] = f"{floor}_L1_{station}"
    return g, station_nodes


# =============================================================================
# Dijkstra and route helpers
# =============================================================================
def dijkstra(g: DirectedGraph, source: str,
             unavailable_resources: Optional[Set[str]] = None,
             unavailable_nodes: Optional[Set[str]] = None,
             unavailable_edge_ids: Optional[Set[str]] = None) -> Tuple[Dict[str, float], Dict[str, Optional[str]], Dict[str, Optional[Edge]]]:
    unavailable_resources = unavailable_resources or set()
    unavailable_nodes = unavailable_nodes or set()
    unavailable_edge_ids = unavailable_edge_ids or set()
    dist = {n: math.inf for n in g.adj}
    prev_node: Dict[str, Optional[str]] = {n: None for n in g.adj}
    prev_edge: Dict[str, Optional[Edge]] = {n: None for n in g.adj}
    if source not in g.adj:
        return dist, prev_node, prev_edge
    dist[source] = 0.0
    pq = [(0.0, source)]
    while pq:
        du, u = heapq.heappop(pq)
        if du > dist[u] + 1e-12:
            continue
        for e in g.adj[u]:
            if e.edge_id in unavailable_edge_ids or e.resource in unavailable_resources:
                continue
            if e.v in unavailable_nodes and e.v != source:
                continue
            candidate = du + e.travel_s
            if candidate < dist[e.v] - 1e-12:
                dist[e.v] = candidate
                prev_node[e.v] = u
                prev_edge[e.v] = e
                heapq.heappush(pq, (candidate, e.v))
    return dist, prev_node, prev_edge


def reconstruct_path(source: str, target: str, dist: Dict[str, float],
                     prev_node: Dict[str, Optional[str]], prev_edge: Dict[str, Optional[Edge]]) -> Tuple[List[str], List[Edge]]:
    if source not in dist or target not in dist or not math.isfinite(dist[target]):
        return [], []
    if source == target:
        return [source], []
    nodes = [target]
    edges: List[Edge] = []
    cur = target
    while cur != source:
        edge = prev_edge.get(cur)
        prev = prev_node.get(cur)
        if edge is None or prev is None:
            return [], []
        edges.append(edge)
        nodes.append(prev)
        cur = prev
    return list(reversed(nodes)), list(reversed(edges))


def all_pairs(g: DirectedGraph):
    result = {}
    for source in g.adj:
        dist, prev_n, prev_e = dijkstra(g, source)
        for target in g.adj:
            nodes, edges = reconstruct_path(source, target, dist, prev_n, prev_e)
            result[(source, target)] = (dist[target], nodes, edges)
    return result


def compress_path(nodes: Iterable[str]) -> str:
    important = []
    for n in nodes:
        if n.startswith("BLK_"):
            continue
        if not important or important[-1] != n:
            important.append(n)
    return " -> ".join(important)


@dataclass(frozen=True)
class BatchPlan:
    travel_s_static: float
    events: Tuple[Tuple[str, int, str], ...]
    end_node: str


_BATCH_PLAN_CACHE: Dict[tuple, BatchPlan] = {}


def best_batch_plan(T: dict, vehicle_pos: str, tasks: Tuple[Task, ...]) -> BatchPlan:
    """Find the minimum-time pickup/delivery event order for up to K_FIXED tasks.

    Dynamic programming enumerates only precedence-valid event sequences. Since
    the set of station origins/destinations is small, the same ordered task pattern
    recurs frequently. Cache by (starting station, ordered O-D pattern) to avoid
    re-solving the same dynamic program on every batch in long replications.
    """
    n = len(tasks)
    if n < 1 or n > K_FIXED:
        raise ValueError(f"This model supports batches from 1 to K_FIXED={K_FIXED} tasks.")
    cache_key = (vehicle_pos, tuple((task.origin, task.destination) for task in tasks))
    cached = _BATCH_PLAN_CACHE.get(cache_key)
    if cached is not None:
        return cached
    full_mask = (1 << n) - 1

    @lru_cache(maxsize=None)
    def solve(current: str, picked_mask: int, delivered_mask: int):
        if delivered_mask == full_mask:
            return 0.0, tuple()
        best_cost = math.inf
        best_events = tuple()

        # Pickup any not-yet-picked task; capacity is respected because n <= K_FIXED.
        for i, task in enumerate(tasks):
            bit = 1 << i
            if not (picked_mask & bit):
                next_node = task.origin
                leg = T.get((current, next_node), (math.inf, [], []))[0]
                if math.isfinite(leg):
                    rest_cost, rest_events = solve(next_node, picked_mask | bit, delivered_mask)
                    total = leg + rest_cost
                    if total < best_cost:
                        best_cost = total
                        best_events = (("P", i, next_node),) + rest_events
            elif not (delivered_mask & bit):
                next_node = task.destination
                leg = T.get((current, next_node), (math.inf, [], []))[0]
                if math.isfinite(leg):
                    rest_cost, rest_events = solve(next_node, picked_mask, delivered_mask | bit)
                    total = leg + rest_cost
                    if total < best_cost:
                        best_cost = total
                        best_events = (("D", i, next_node),) + rest_events
        return best_cost, best_events

    cost, events = solve(vehicle_pos, 0, 0)
    if not events or not math.isfinite(cost):
        result = BatchPlan(math.inf, tuple(), vehicle_pos)
    else:
        result = BatchPlan(cost, events, events[-1][2])
    # Bound memory for pathological future demand patterns without affecting
    # correctness; if full, discard the oldest-inserted entry (FIFO cache).
    if len(_BATCH_PLAN_CACHE) >= 100000:
        _BATCH_PLAN_CACHE.pop(next(iter(_BATCH_PLAN_CACHE)))
    _BATCH_PLAN_CACHE[cache_key] = result
    return result


# =============================================================================
# Output tables: graph, shortest paths, batch examples
# =============================================================================
def demand_od_pairs():
    ods = [("DRUG", "W", d) for d in "ABCDEF"]
    ods += [("SPECIMEN", o, "G") for o in "ABCDEF"]
    ods += [("BLOOD_URGENT", "H", d) for d in "ABC"]
    return ods


def write_static_outputs(g: DirectedGraph, T: dict, station_nodes: dict, outdir: Path) -> None:
    outdir.mkdir(parents=True, exist_ok=True)
    with (outdir / "directed_edges_assumptions.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["edge_id", "from", "to", "edge_type", "lane", "floor", "distance_mm_scaled", "travel_time_s", "resource_id"])
        for e in g.edges:
            w.writerow([e.edge_id, e.u, e.v, e.kind, e.lane, e.floor,
                        round(e.length_mm, 3), round(e.travel_s, 6), e.resource])

    logical_nodes = list("ABCDEFGH") + ["W"]
    with (outdir / "dijkstra_time_matrix_min.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f); w.writerow(["from\\to"] + logical_nodes)
        for o in logical_nodes:
            row = [o]
            for d in logical_nodes:
                row.append(round(T[(station_nodes[o], station_nodes[d])][0] / 60.0, 6)
                           if math.isfinite(T[(station_nodes[o], station_nodes[d])][0]) else "UNREACHABLE")
            w.writerow(row)

    with (outdir / "dijkstra_demand_routes.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["flow", "origin", "destination", "node_path", "distance_m_scaled", "travel_time_min"])
        for flow, o, d in demand_od_pairs():
            seconds, nodes, edges = T[(station_nodes[o], station_nodes[d])]
            distance_mm = sum(e.length_mm for e in edges)
            w.writerow([flow, o, d, compress_path(nodes), round(distance_mm / 1000, 4), round(seconds / 60, 6)])

    # Validation example: if the L1 station node C is occupied, a vehicle
    # approaching from B may stage at the paired L2 node C through the right-side
    # straight switch S2. This checks the actual staging behavior; blocking A->B
    # would not be bypassable because no lane switch exists before that top segment.
    test_source = station_nodes["B"]
    l1_target = station_nodes["C"]
    l2_staging_target = "F1_L2_C"
    d0, p0, e0 = dijkstra(g, test_source)
    base_nodes, base_edges = reconstruct_path(test_source, l1_target, d0, p0, e0)
    d1, p1, e1 = dijkstra(g, test_source)
    alt_nodes, alt_edges = reconstruct_path(test_source, l2_staging_target, d1, p1, e1)
    switch_edges = [e for e in alt_edges if e.kind == "switch" and e.resource and ":S" in e.resource]
    uses_s2 = any("S2_RIGHT_STRAIGHT" in (e.resource or "") for e in switch_edges)
    if not (alt_edges and any(e.lane == "L2" for e in alt_edges) and uses_s2):
        raise RuntimeError("L1-occupied station staging test failed: B cannot reach paired L2 node C through S2")
    with (outdir / "lane_switch_reroute_test.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["test", "occupied_station_node", "staging_node", "baseline_path_to_L1", "baseline_min", "staging_path", "staging_min", "uses_L2", "uses_S1", "uses_S2", "staging_route_found"])
        w.writerow(["B_to_C_L2_staging_when_C_L1_occupied", l1_target, l2_staging_target,
                    compress_path(base_nodes), round(d0[l1_target] / 60, 6),
                    compress_path(alt_nodes), round(d1[l2_staging_target] / 60, 6),
                    any(e.lane == "L2" for e in alt_edges),
                    any("S1_LEFT_STRAIGHT" in (e.resource or "") for e in switch_edges),
                    uses_s2, True])






# =============================================================================
# Network-DES: priority, hold-fill K=4, dynamic edge occupancy + rerouting
# =============================================================================
def sample_weighted(rng: random.Random, weights: Dict[str, float]) -> str:
    items = list(weights.items())
    r = rng.random() * sum(w for _, w in items)
    acc = 0.0
    for key, value in items:
        acc += value
        if r <= acc:
            return key
    return items[-1][0]


def sample_routine_task(rng: random.Random, task_id: int, arrival_h: float) -> Task:
    if rng.random() < P_PW:
        dest = sample_weighted(rng, DEPT_WEIGHTS)
        return Task(task_id, arrival_h, "W", dest, "DRUG", "ROUTINE")
    origin = sample_weighted(rng, DEPT_WEIGHTS)
    return Task(task_id, arrival_h, origin, "G", "SPECIMEN", "ROUTINE")


def sample_urgent_task(rng: random.Random, task_id: int, arrival_h: float) -> Task:
    # Provisional urgent flow: D8/H blood bank -> D1/D2/D3 (A/B/C), equal split.
    destination = rng.choice(["A", "B", "C"])
    return Task(task_id, arrival_h, "H", destination, "BLOOD", "URGENT")


def t_critical_95(df: int) -> float:
    try:
        from scipy.stats import t as student_t
        return float(student_t.ppf(0.975, df))
    except Exception:
        table = {
            1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571,
            6: 2.447, 7: 2.365, 8: 2.306, 9: 2.262, 10: 2.228,
            11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145, 15: 2.131,
            16: 2.120, 17: 2.110, 18: 2.101, 19: 2.093, 20: 2.086,
            21: 2.080, 22: 2.074, 23: 2.069, 24: 2.064, 25: 2.060,
            26: 2.056, 27: 2.052, 28: 2.048, 29: 2.045, 30: 2.042,
        }
        return table.get(df, 1.96 if df > 30 else 2.0)


def ci_mean(values: List[float], reps: int) -> Tuple[float, float, float]:
    clean = [x for x in values if math.isfinite(x)]
    if not clean:
        return math.nan, math.nan, math.nan
    mean = statistics.mean(clean)
    if len(clean) < 2:
        return mean, math.nan, math.nan
    sd = statistics.stdev(clean)
    half = t_critical_95(len(clean) - 1) * sd / math.sqrt(len(clean))
    return mean, mean - half, mean + half


def percentile(values: List[float], p: float) -> float:
    """Linearly interpolated percentile; returns NaN for an empty sample."""
    clean = sorted(x for x in values if math.isfinite(x))
    if not clean:
        return math.nan
    if len(clean) == 1:
        return clean[0]
    pos = max(0.0, min(100.0, p)) / 100.0 * (len(clean) - 1)
    lo = int(math.floor(pos)); hi = int(math.ceil(pos))
    if lo == hi:
        return clean[lo]
    return clean[lo] + (clean[hi] - clean[lo]) * (pos - lo)


def detect_congestion_episodes(snaps, c: int, warmup_h: float, sim_h: float,
                               q_on: int = CONG_QUEUE_ON, q_off: int = CONG_QUEUE_OFF,
                               blocked_frac: float = CONG_BLOCKED_FRAC,
                               min_snaps: int = CONG_MIN_SNAPSHOTS) -> List[dict]:
    """Hysteresis episode detector on compact snapshots (t, queue, waiting, top_blocker, top_min, warm).

    An episode opens after `min_snaps` consecutive snapshots with queue >= q_on OR at least
    blocked_frac of the fleet stopped on the network; it is *recovered* when queue <= q_off AND
    the blocked share is below the threshold for `min_snaps` consecutive snapshots. Start time is the
    first flagged snapshot; end time the first snapshot of the recovery run. Episodes still open at
    the horizon are reported with recovered=False.
    """
    wait_thr = max(2, math.ceil(blocked_frac * c))
    rows = [r for r in snaps if not r[5]]
    episodes: List[dict] = []
    cur = None
    on_run, off_run = [], []
    for r in rows:
        t, q, w, tb, tbm, _ = r
        flagged = (q >= q_on) or (w >= wait_thr)
        calm = (q <= q_off) and (w < wait_thr)
        if cur is None:
            on_run = on_run + [r] if flagged else []
            if len(on_run) >= min_snaps:
                first = on_run[0]
                cur = {"start_h": first[0], "peak_queue": max(x[1] for x in on_run),
                       "peak_waiting": max(x[2] for x in on_run), "peak_t": max(on_run, key=lambda x: x[1])[0],
                       "trig_q": any(x[1] >= q_on for x in on_run), "trig_w": any(x[2] >= wait_thr for x in on_run),
                       "blk": {}}
                for x in on_run:
                    if x[3]:
                        cur["blk"][x[3]] = cur["blk"].get(x[3], 0.0) + x[4]
                on_run = []
                off_run = []
        else:
            if q > cur["peak_queue"]:
                cur["peak_queue"], cur["peak_t"] = q, t
            cur["peak_waiting"] = max(cur["peak_waiting"], w)
            cur["trig_q"] |= q >= q_on
            cur["trig_w"] |= w >= wait_thr
            if tb:
                cur["blk"][tb] = cur["blk"].get(tb, 0.0) + tbm
            off_run = off_run + [r] if calm else []
            if len(off_run) >= min_snaps:
                end_h = off_run[0][0]
                episodes.append(_finish_episode(cur, end_h, True))
                cur = None
                off_run = []
    if cur is not None:
        episodes.append(_finish_episode(cur, sim_h, False))
    return episodes


def _finish_episode(cur: dict, end_h: float, recovered: bool) -> dict:
    top = max(cur["blk"].items(), key=lambda kv: kv[1]) if cur["blk"] else ("", 0.0)
    trig = "queue+blocking" if (cur["trig_q"] and cur["trig_w"]) else ("queue" if cur["trig_q"] else "blocking")
    return {"start_h": cur["start_h"], "end_h": end_h, "duration_min": (end_h - cur["start_h"]) * 60.0,
            "recovered": recovered, "peak_queue": cur["peak_queue"], "peak_waiting_vehicles": cur["peak_waiting"],
            "time_to_peak_min": (cur["peak_t"] - cur["start_h"]) * 60.0, "trigger": trig,
            "dominant_blocker": top[0], "dominant_blocker_vehicle_min": top[1]}


class NetworkDES:
    def __init__(self, g: DirectedGraph, station_nodes: dict, T: dict,
                 alpha: float, vehicles: int, seed: int, sim_hours: float,
                 warmup_hours: float, max_wait_min: float = MAX_ROUTINE_HOLD_MIN,
                 dedicated_urgent_vehicle: bool = False,
                 urgent_setup_min: Optional[float] = None,
                 t_fixed_min: float = T_FIXED_MIN,
                 deadlock_threshold_min: float = DEADLOCK_THRESHOLD_MIN):
        self.g = g; self.station_nodes = station_nodes; self.T = T
        self.edge_by_id = {e.edge_id: e for e in g.edges}
        self.alpha = alpha; self.c = vehicles; self.seed = seed
        self.sim_hours = sim_hours; self.warmup_hours = warmup_hours
        self.max_wait_h = max(0.0, max_wait_min) / 60.0
        self.dedicated_urgent_vehicle = dedicated_urgent_vehicle
        self.urgent_setup_min = urgent_setup_min
        self.t_fixed_min = t_fixed_min
        self.deadlock_threshold_min = max(0.1, deadlock_threshold_min)

        # Common-random-number streams: arrival and destination streams are separate.
        # Thus routine traffic is paired across alpha/c, while urgent inter-arrivals
        # use the same exponential variates scaled by the alpha-specific rate.
        self.rng_r_arr = random.Random(seed + 101)
        self.rng_r_dest = random.Random(seed + 100_003)
        self.rng_u_arr = random.Random(seed + 200_003)
        self.rng_u_dest = random.Random(seed + 300_007)

        self.events = []
        self.event_counter = itertools.count()
        self.task_id_counter = itertools.count(1)
        self.batch_counter = itertools.count(1)
        self.q_u: deque[Task] = deque()
        # Per-type FIFO queues avoid repeated O(n) scans/deletions of a growing
        # mixed routine queue in overloaded fleet scenarios.
        self.q_r: Dict[str, deque[Task]] = {"DRUG": deque(), "SPECIMEN": deque()}
        # Only the head of each underfilled routine queue needs a hold-expiry event.
        # Older stale timers are ignored by task ID; this avoids one timer per task.
        self.routine_timeout_scheduled: Dict[str, Optional[int]] = {"DRUG": None, "SPECIMEN": None}
        self.wait_bays = sum(1 for n in g.adj if n.startswith("G_WAIT_"))
        if vehicles > PARK_SLOT_COUNT:
            raise ValueError(f"Fleet size {vehicles} exceeds dedicated parking capacity {PARK_SLOT_COUNT}.")
        self.vehicles = {i: Vehicle(i, f"G_PARK_{i}") for i in range(vehicles)}
        self.free_vehicle_ids = list(range(vehicles))
        self.busy_count = 0
        self.occupied_resources: Dict[str, int] = {f"node:G_PARK_{i}": i for i in range(vehicles)}
        self.waiting_vehicle_ids: Set[int] = set()
        # Per-floor/per-lane directional interlocks. Same-direction convoys are
        # allowed; opposing traffic is held outside until every tail clears.
        self.bypass_direction: Dict[str, Optional[str]] = {
            f"{floor}:{lane}": None for floor in ("F1", "F2") for lane in ("BYPASS_L1", "BYPASS_L2")}
        self.bypass_active: Dict[str, Set[int]] = {k: set() for k in self.bypass_direction}
        self.bypass_wait_events = 0
        self.bypass_wait_total_min = 0.0
        self.bypass_reroutes = 0

        self.waiting_u: List[float] = []
        self.waiting_r: List[float] = []
        self.response_u: List[float] = []
        self.response_r: List[float] = []
        self.response_p95_u_by_rep: float = math.nan
        self.batch_sizes: List[int] = []
        self.road_wait_events_min: List[float] = []
        self.road_wait_total_min = 0.0
        self.rerouted_legs = 0
        self._reroute_counted_keys: Set[Tuple[int, int]] = set()
        self.queue_area = 0.0
        self.busy_area = 0.0
        self.max_queue = 0
        self.max_stuck_vehicles = 0
        self.deadlock_events = 0
        self.deadlock_total_min = 0.0
        self.global_stall_events = 0
        self.global_stall_total_min = 0.0
        self.global_stall_active = False
        self.global_stall_started_h: Optional[float] = None
        self.deadlock_active = False
        self.deadlock_started_h: Optional[float] = None
        self.local_stall_events = 0
        self.wait_for_cycle_events = 0
        self.wait_for_cycle_active = False
        self.max_local_stall_min = 0.0
        self.queue_snapshots: List[Tuple[float, int]] = []
        self.metric_snapshots: List[dict] = []
        self.resource_busy_area_h: Dict[str, float] = {}
        self.last_progress_h = 0.0
        self.last_t = 0.0

        self.arrived_u_obs = 0
        self.arrived_r_obs = 0
        self.completed_u_obs = 0
        self.completed_r_obs = 0

        # The lift starts parked at ground-floor W. Position is updated after empty
        # reposition and after the loaded vehicle arrives at its requested floor.
        self.lift_level = "G"
        self.lift_empty_travel_min = 0.0
        self.lift_empty_moves = 0
        # One exclusive lift token, booked from a safe waiting bay before the
        # vehicle enters a landing; the booking survives until the vehicle clears
        # the destination landing on its exit connector.
        self.lift_booking_by_vehicle: Dict[int, dict] = {}

        # ---- v4.9 diagnostics -------------------------------------------------
        self.snapshot_h = SNAPSHOT_H
        self.keep_snapshots = True
        self._cat_cache: Dict[str, str] = {}
        self.cat_busy_area_all: Dict[str, float] = {c: 0.0 for c in RESOURCE_CATEGORIES}
        self.res_busy_area_obs_h: Dict[str, float] = {}        # all resources incl. nodes, post-warm-up
        self.blocker_closed_all_min: Dict[str, float] = {}     # closed wait segments, whole horizon
        self.blocker_wait_min: Dict[str, float] = {}           # post-warm-up
        self.blocker_wait_events: Dict[str, int] = {}
        self._prev_cum_blocker: Dict[str, float] = {}
        self._prev_cat_area: Dict[str, float] = {c: 0.0 for c in RESOURCE_CATEGORIES}
        self._prev_snap_t = 0.0
        self.delivered_all = 0
        self.delivered_obs = 0
        self.arrived_all = 0
        self.head_on_swaps_resolved = 0
        self.first_deadlock_h: Optional[float] = None
        self._prev_leaked: Set[str] = set()
        self.leaked_resources_seen: Set[str] = set()

    def push_event(self, t: float, priority: int, kind: str, payload) -> None:
        heapq.heappush(self.events, (t, priority, next(self.event_counter), kind, payload))

    def _arrival_rng(self, kind: str) -> random.Random:
        return self.rng_u_arr if kind == "ARRIVAL_U" else self.rng_r_arr

    def schedule_next_arrival(self, rate: float, now: float, kind: str) -> None:
        if rate <= 0:
            return
        next_t = now + self._arrival_rng(kind).expovariate(rate)
        if next_t <= self.sim_hours:
            self.push_event(next_t, 0, kind, None)

    def initialize(self) -> None:
        self.schedule_next_arrival(LAMBDA_PEAK_SYS, 0.0, "ARRIVAL_R")
        self.schedule_next_arrival(self.alpha * LAMBDA_PEAK_SYS, 0.0, "ARRIVAL_U")
        self.push_event(min(1.0, self.sim_hours), 4, "QUEUE_SNAPSHOT", None)
        self.push_event(min(self.snapshot_h, self.sim_hours), 5, "METRIC_SNAPSHOT", None)

    def update_areas(self, t: float) -> None:
        a = max(self.last_t, self.warmup_hours)
        b = min(t, self.sim_hours)
        if b > a:
            q_len = len(self.q_u) + self.routine_queue_len()
            self.queue_area += q_len * (b - a)
            self.busy_area += self.busy_count * (b - a)
            dt = b - a
            # Integrate occupied edge resources (exclude node reservations).
            for resource in self.occupied_resources:
                if not resource.startswith("node:"):
                    self.resource_busy_area_h[resource] = self.resource_busy_area_h.get(resource, 0.0) + dt
                self.res_busy_area_obs_h[resource] = self.res_busy_area_obs_h.get(resource, 0.0) + dt
        # Whole-horizon category occupancy (incl. warm-up) feeds the time-resolved snapshots.
        dt_all = min(t, self.sim_hours) - self.last_t
        if dt_all > 0:
            seen = {}
            for resource in self.occupied_resources:
                cat = self.classify_resource(resource)
                seen[cat] = seen.get(cat, 0) + 1
            for cat, n_busy in seen.items():
                self.cat_busy_area_all[cat] += n_busy * dt_all
        self.last_t = t

    def classify_resource(self, resource: str) -> str:
        """Map a resource key to a coarse category (cached)."""
        cat = self._cat_cache.get(resource)
        if cat is not None:
            return cat
        if resource == "resource:lift":
            cat = "lift_cabin"
        elif resource.startswith("node:"):
            n = resource[5:]
            if n in ("X0", "X1", "X2"):
                cat = "lift_landing"
            elif "_WAIT_" in n:
                cat = "wait_bay"
            elif n.startswith(("G_PARK_", "F1_PARK_", "F2_PARK_")):
                cat = "parking_node"
            elif "LANE_SWITCH" in n or n.startswith("S3_"):
                cat = "switch_node"
            elif n == "W" or (len(n) > 0 and n[-1] in "ABCDEFGH" and "_L" in n and n.count("_") == 2):
                cat = "station_node"
            else:
                cat = "track_node"
        elif resource.startswith("curve:"):
            cat = "bypass_curve"
        elif resource.startswith("parking:"):
            cat = "parking_spur"
        elif resource.startswith("switch:"):
            tail = resource.split(":", 2)[2]
            if "S3_TO_WAIT" in tail:
                cat = "wait_spur_switch"
            elif tail.startswith("S1") or tail.startswith("S2") or tail.startswith("S3"):
                cat = "crossover_switch"
            elif "LANDING_EXIT" in tail:
                cat = "landing_exit"
            elif "BAY_" in tail:
                cat = "wait_connector"
            else:
                cat = "ground_access"
        elif resource.startswith("block:"):
            if "BYPASS" in resource:
                cat = "bypass_lane"
            elif ":L2:" in resource:
                cat = "perimeter_L2"
            else:
                cat = "perimeter_L1"
        else:
            cat = "track_node"
        self._cat_cache[resource] = cat
        return cat

    # ---- blocker attribution ---------------------------------------------------
    def _blocking_key(self, v: Vehicle) -> str:
        vid = v.vehicle_id
        if v.waiting_for_lift:
            return "resource:lift"
        booking = self.lift_booking_by_vehicle.get(vid)
        if booking is not None and not booking.get("ready", True):
            return "resource:lift"
        if v.planned_edge_ids:
            e = self.edge_by_id.get(v.planned_edge_ids[0])
            if e is not None:
                ro = self.occupied_resources.get(e.resource)
                if ro not in (None, vid):
                    return e.resource
                no = self.occupied_resources.get(f"node:{e.v}")
                if no not in (None, vid):
                    return f"node:{e.v}"
        if v.current_target:
            no = self.occupied_resources.get(f"node:{v.current_target}")
            if no not in (None, vid):
                return f"node:{v.current_target}"
        return "unattributed(no_route)"

    def _close_wait_segment(self, v: Vehicle, end_h: float) -> None:
        if v.wait_seg_start_h is None or v.wait_blocker is None:
            return
        key = v.wait_blocker
        dur_all = max(0.0, end_h - v.wait_seg_start_h) * 60.0
        self.blocker_closed_all_min[key] = self.blocker_closed_all_min.get(key, 0.0) + dur_all
        start_obs = max(v.wait_seg_start_h, self.warmup_hours)
        if end_h > start_obs:
            self.blocker_wait_min[key] = self.blocker_wait_min.get(key, 0.0) + (end_h - start_obs) * 60.0
            self.blocker_wait_events[key] = self.blocker_wait_events.get(key, 0) + 1
        v.wait_seg_start_h = None

    def _yield_head_on_swap(self, vehicle: Vehicle, edge: Edge, now: float) -> bool:
        """Resolve a two-vehicle swap on a bidirectional switch.

        Vehicle A sits at the switch end u and wants u->v while vehicle B sits at v and
        wants v->u over the same exclusive switch resource: each holds the node the
        other needs, so neither can ever move. The higher vehicle id yields by
        replanning without that switch (priority = lower id). Returns True if a
        yield was triggered.
        """
        if edge.kind != "switch":
            return False
        owner_id = self.occupied_resources.get(f"node:{edge.v}")
        if owner_id is None or owner_id == vehicle.vehicle_id:
            return False
        other = self.vehicles[owner_id]
        if other.pos != edge.v or not other.planned_edge_ids:
            return False
        oe = self.edge_by_id.get(other.planned_edge_ids[0])
        if oe is None or oe.resource != edge.resource or oe.u != edge.v or oe.v != edge.u:
            return False
        yielder = vehicle if vehicle.vehicle_id > other.vehicle_id else other
        yielder.avoid_resources.add(edge.resource)
        yielder.planned_edge_ids.clear()
        self.head_on_swaps_resolved += 1
        if yielder is other:
            self.try_move_vehicle(other.vehicle_id, now)
            return False  # let the caller re-evaluate (it will wait, then be woken)
        self.try_move_vehicle(vehicle.vehicle_id, now)
        return True

    def routine_queue_len(self) -> int:
        return sum(len(queue) for queue in self.q_r.values())

    def _ensure_routine_timeout(self, task_type: str, now: float) -> None:
        """Schedule a hold-expiry event only for an underfilled queue's head."""
        queue = self.q_r[task_type]
        if not queue or len(queue) >= K_FIXED:
            self.routine_timeout_scheduled[task_type] = None
            return
        head = queue[0]
        expiry = head.arrival_h + self.max_wait_h
        if expiry <= now + 1e-12:
            # The hold has already expired. A later vehicle-free event will call
            # try_dispatch, so do not keep generating zero-delay timeout events.
            self.routine_timeout_scheduled[task_type] = None
            return
        if self.routine_timeout_scheduled.get(task_type) == head.task_id:
            return
        self.routine_timeout_scheduled[task_type] = head.task_id
        self.push_event(expiry, 2, "ROUTINE_TIMEOUT", (task_type, head.task_id))

    def blocked_nodes(self) -> Set[str]:
        return {r[5:] for r in self.occupied_resources if r.startswith("node:")}

    @staticmethod
    def _lift_level_for_node(node: str) -> str:
        if node in ("W", "X0") or node.startswith("G_WAIT_"):
            return "G"
        if node == "X1" or node.startswith("F1_WAIT_"):
            return "F1"
        if node == "X2" or node.startswith("F2_WAIT_"):
            return "F2"
        raise ValueError(f"Cannot determine lift level for node {node!r}")

    @staticmethod
    def _route_level_for_node(node: str) -> str:
        if node == "W" or node.startswith("G_") or node == "X0":
            return "G"
        if node.startswith("F1_") or node == "X1":
            return "F1"
        if node.startswith("F2_") or node == "X2":
            return "F2"
        raise ValueError(f"Cannot determine route level for node {node!r}")

    @staticmethod
    def _level_height_mm(level: str) -> float:
        return {"G": 0.0, "F1": GROUND_TO_F1_MM, "F2": GROUND_TO_F2_MM}[level]

    def _lift_empty_time_s(self, current_level: str, requested_level: str) -> float:
        distance_mm = abs(self._level_height_mm(current_level) - self._level_height_mm(requested_level)) * SCALE_FACTOR
        if distance_mm <= 1e-9:
            return 0.0
        speed_mm_s = LIFT_REFERENCE_TRAVEL_MM / LIFT_REFERENCE_TRAVEL_S
        # Includes a landing/positioning transfer time for an empty reposition.
        return distance_mm / speed_mm_s + LIFT_TRANSFER_S

    def _note_progress(self, now: float) -> None:
        self.last_progress_h = now
        if self.deadlock_active and self.deadlock_started_h is not None:
            self.deadlock_total_min += max(0.0, now - self.deadlock_started_h) * 60.0
        self.deadlock_active = False
        self.deadlock_started_h = None
        if self.global_stall_active and self.global_stall_started_h is not None:
            self.global_stall_total_min += max(0.0, now - self.global_stall_started_h) * 60.0
        self.global_stall_active = False
        self.global_stall_started_h = None
        self.wait_for_cycle_active = False

    def _check_deadlock(self, now: float) -> None:
        busy_ids = {vid for vid, v in self.vehicles.items() if v.busy}
        stuck_ids = busy_ids.intersection(self.waiting_vehicle_ids)
        self.max_stuck_vehicles = max(self.max_stuck_vehicles, len(stuck_ids))
        threshold_h = self.deadlock_threshold_min / 60.0
        for vid in busy_ids:
            v = self.vehicles[vid]
            if v.waiting_for_route and v.road_wait_start_h is not None:
                if (now - v.road_wait_start_h) >= threshold_h and not v.local_stall_reported:
                    self.local_stall_events += 1
                    self.max_local_stall_min = max(self.max_local_stall_min, (now - v.road_wait_start_h) * 60.0)
                    v.local_stall_reported = True
            elif not v.waiting_for_route:
                v.local_stall_reported = False

        # Build a wait-for graph from each waiting vehicle to the owner of the
        # resource/node required by its next planned edge; a directed cycle is a
        # structural deadlock candidate, unlike a single long transient wait.
        wait_for = {}
        for vid in stuck_ids:
            v = self.vehicles[vid]
            if not v.planned_edge_ids:
                continue
            e = self.edge_by_id.get(v.planned_edge_ids[0])
            if e is None:
                continue
            owners = set()
            for key in (e.resource, f"node:{e.v}"):
                owner = self.occupied_resources.get(key)
                if owner is not None and owner != vid and owner in stuck_ids:
                    owners.add(owner)
            if owners:
                wait_for[vid] = owners
        cycle = False
        visiting, visited = set(), set()
        def dfs(node):
            nonlocal cycle
            if node in visiting:
                cycle = True
                return
            if node in visited or cycle:
                return
            visiting.add(node)
            for nxt in wait_for.get(node, ()):
                dfs(nxt)
            visiting.remove(node)
            visited.add(node)
        for node in wait_for:
            dfs(node)
        if cycle:
            if not self.wait_for_cycle_active:
                self.wait_for_cycle_events += 1
            self.wait_for_cycle_active = True
            if not self.deadlock_active:
                self.deadlock_events += 1
                self.deadlock_active = True
                self.deadlock_started_h = now
                if self.first_deadlock_h is None:
                    self.first_deadlock_h = now
        else:
            self.wait_for_cycle_active = False
            if self.deadlock_active and self.deadlock_started_h is not None:
                self.deadlock_total_min += max(0.0, now - self.deadlock_started_h) * 60.0
                self.deadlock_active = False
                self.deadlock_started_h = None
            all_busy_stuck = bool(busy_ids) and busy_ids.issubset(stuck_ids)
            if all_busy_stuck and (now - self.last_progress_h) >= threshold_h:
                if not self.global_stall_active:
                    self.global_stall_events += 1
                    self.global_stall_active = True
                    self.global_stall_started_h = now
            elif self.global_stall_active and self.global_stall_started_h is not None:
                self.global_stall_total_min += max(0.0, now - self.global_stall_started_h) * 60.0
                self.global_stall_active = False
                self.global_stall_started_h = None

    def _begin_road_wait(self, vehicle: Vehicle, now: float) -> None:
        key = self._blocking_key(vehicle)
        if not vehicle.waiting_for_route:
            vehicle.waiting_for_route = True
            vehicle.road_wait_start_h = now
            vehicle.wait_blocker = key
            vehicle.wait_seg_start_h = now
        elif key != vehicle.wait_blocker:
            self._close_wait_segment(vehicle, now)
            vehicle.wait_blocker = key
            vehicle.wait_seg_start_h = now
        self.waiting_vehicle_ids.add(vehicle.vehicle_id)
        node_res = f"node:{vehicle.pos}"
        owner = self.occupied_resources.get(node_res)
        # A stopped vehicle on a node/block retains that location until it can move.
        if owner is None or owner == vehicle.vehicle_id:
            self.occupied_resources[node_res] = vehicle.vehicle_id
        self.max_stuck_vehicles = max(self.max_stuck_vehicles, len(self.waiting_vehicle_ids))

    def _end_road_wait(self, vehicle: Vehicle, now: float, final: bool = False) -> None:
        self._close_wait_segment(vehicle, self.sim_hours if final else now)
        start = vehicle.road_wait_start_h
        if start is not None and start >= self.warmup_hours:
            end = self.sim_hours if final else now
            duration_min = max(0.0, end - start) * 60.0
            self.road_wait_total_min += duration_min
            self.road_wait_events_min.append(duration_min)
        vehicle.road_wait_start_h = None
        vehicle.waiting_for_route = False
        vehicle.local_stall_reported = False
        self.waiting_vehicle_ids.discard(vehicle.vehicle_id)

    @staticmethod
    def _bypass_key(edge: Edge) -> str:
        return f"{edge.floor}:{edge.lane}"

    @staticmethod
    def _bypass_entry_direction(edge: Edge) -> Optional[str]:
        if edge.kind != "curve":
            return None
        if "ENTRY_CURVE" in edge.edge_id and not edge.edge_id.endswith("_REVERSE"):
            return "FORWARD"
        if "EXIT_CURVE_REVERSE" in edge.edge_id:
            return "REVERSE"
        return None

    def _bypass_locked_keys(self, vehicle_id: int) -> Set[str]:
        """Return bypass lanes currently held in the opposite direction to this vehicle."""
        return {
            key for key, direction in self.bypass_direction.items()
            if direction is not None and vehicle_id not in self.bypass_active[key]
            and self.bypass_active[key]
        }

    def _bypass_locked_resources(self, vehicle_id: int) -> Set[str]:
        blocked = set()
        for key in self._bypass_locked_keys(vehicle_id):
            floor, lane = key.split(":", 1)
            blocked.update(e.resource for e in self.g.edges if e.floor == floor and e.lane == lane
                           and e.kind in ("track", "curve"))
        return blocked

    def _bypass_direction_conflict(self, edge: Edge, vehicle_id: int) -> Tuple[bool, Optional[str]]:
        """Identify a true opposite-direction interlock conflict (not ordinary block occupancy)."""
        entry_dir = self._bypass_entry_direction(edge)
        if entry_dir:
            key = self._bypass_key(edge)
            active_dir = self.bypass_direction[key]
            return active_dir not in (None, entry_dir), key
        if edge.kind == "switch" and "S3_CROSSOVER" in edge.resource:
            source_lane = "BYPASS_L1" if edge.u.endswith("_L1") else "BYPASS_L2"
            target_lane = "BYPASS_L1" if edge.v.endswith("_L1") else "BYPASS_L2"
            source_key = f"{edge.floor}:{source_lane}"
            target_key = f"{edge.floor}:{target_lane}"
            if source_key in self.vehicles[vehicle_id].bypass_lanes_held:
                source_dir = self.bypass_direction[source_key]
                target_dir = self.bypass_direction[target_key]
                if target_dir not in (None, source_dir) and vehicle_id not in self.bypass_active[target_key]:
                    return True, target_key
        if edge.lane.startswith("BYPASS_") and edge.kind in ("track", "curve"):
            key = self._bypass_key(edge)
            if vehicle_id in self.bypass_active[key]:
                active_dir = self.bypass_direction[key]
                edge_dir = "REVERSE" if edge.edge_id.endswith("_REVERSE") else "FORWARD"
                if active_dir is not None and edge_dir != active_dir:
                    return True, key
        return False, None

    def _estimated_bypass_release_wait_min(self, keys: Set[str], now: float) -> float:
        """Estimate when all opposing vehicles will clear the requested bypass lane(s).

        A missing release event is treated conservatively as an unknown/unbounded wait;
        this favours a safe detour when one exists instead of assuming a blocked vehicle
        will clear by an arbitrary time.
        """
        release_deadlines = []
        for key in keys:
            active_ids = self.bypass_active.get(key, set())
            for active_id in active_ids:
                scheduled = [event[0] for event in self.events
                             if event[3] == "RELEASE_BYPASS_LOCK"
                             and event[4] == (key, active_id) and event[0] >= now - 1e-12]
                if not scheduled:
                    return math.inf
                release_deadlines.append(min(scheduled))
        if not release_deadlines:
            return 0.0
        return max(0.0, (max(release_deadlines) - now) * 60.0)

    def _bypass_wrong_direction_edges(self, vehicle_id: int) -> Set[str]:
        """Block only the wrong-way arcs on lanes already occupied by this vehicle.

        The shared physical block resource cannot distinguish directions, so a
        per-edge exclusion is needed to let Dijkstra find a legal exit from S3.
        """
        blocked: Set[str] = set()
        for key, active_ids in self.bypass_active.items():
            if vehicle_id not in active_ids:
                continue
            floor, lane = key.split(":", 1)
            direction = self.bypass_direction[key]
            for edge in self.g.edges:
                if edge.floor == floor and edge.lane == lane and edge.kind in ("track", "curve"):
                    edge_direction = "REVERSE" if edge.edge_id.endswith("_REVERSE") else "FORWARD"
                    if edge_direction != direction:
                        blocked.add(edge.edge_id)
        for edge in self.g.edges:
            if edge.kind == "switch" and "S3_CROSSOVER" in edge.resource:
                source_lane = "BYPASS_L1" if edge.u.endswith("_L1") else "BYPASS_L2"
                target_lane = "BYPASS_L1" if edge.v.endswith("_L1") else "BYPASS_L2"
                source_key = f"{edge.floor}:{source_lane}"
                target_key = f"{edge.floor}:{target_lane}"
                if vehicle_id in self.bypass_active[source_key]:
                    source_dir = self.bypass_direction[source_key]
                    target_dir = self.bypass_direction[target_key]
                    if target_dir not in (None, source_dir) and vehicle_id not in self.bypass_active[target_key]:
                        blocked.add(edge.edge_id)
        return blocked

    def _release_bypass_lane(self, key: str, vehicle_id: int) -> None:
        self.bypass_active[key].discard(vehicle_id)
        if not self.bypass_active[key]:
            self.bypass_direction[key] = None
        if vehicle_id in self.vehicles:
            self.vehicles[vehicle_id].bypass_lanes_held.discard(key)

    def _finish_bypass_wait(self, vehicle: Vehicle, now: float) -> None:
        started = vehicle.bypass_wait_start_h
        if started is None:
            return
        if now > max(started, self.warmup_hours):
            self.bypass_wait_total_min += (now - max(started, self.warmup_hours)) * 60.0
        vehicle.bypass_wait_start_h = None

    def _start_bypass_wait(self, vehicle: Vehicle, now: float) -> None:
        if vehicle.bypass_wait_start_h is not None:
            return
        vehicle.bypass_wait_start_h = now
        self.bypass_wait_events += 1
        self.push_event(now + BYPASS_MAX_WAIT_MIN / 60.0, 1, "BYPASS_WAIT_RETRY",
                        (vehicle.vehicle_id, now))

    def _edge_available(self, edge: Edge, vehicle_id: int) -> bool:
        resource_owner = self.occupied_resources.get(edge.resource)
        node_owner = self.occupied_resources.get(f"node:{edge.v}")
        entry_dir = self._bypass_entry_direction(edge)
        lane_ok = True
        if edge.lane.startswith("BYPASS_") and edge.kind in ("track", "curve"):
            key = self._bypass_key(edge)
            active_dir = self.bypass_direction[key]
            if vehicle_id in self.bypass_active[key] and active_dir is not None:
                edge_dir = "REVERSE" if edge.edge_id.endswith("_REVERSE") else "FORWARD"
                lane_ok = edge_dir == active_dir
        if entry_dir:
            key = self._bypass_key(edge)
            active_dir = self.bypass_direction[key]
            lane_ok = active_dir in (None, entry_dir)
        if edge.kind == "switch" and "S3_CROSSOVER" in edge.resource:
            source_lane = "BYPASS_L1" if edge.u.endswith("_L1") else "BYPASS_L2"
            target_lane = "BYPASS_L1" if edge.v.endswith("_L1") else "BYPASS_L2"
            source_key = f"{edge.floor}:{source_lane}"
            target_key = f"{edge.floor}:{target_lane}"
            if source_key in self.vehicles[vehicle_id].bypass_lanes_held:
                source_dir = self.bypass_direction[source_key]
                target_dir = self.bypass_direction[target_key]
                lane_ok = lane_ok and (target_dir in (None, source_dir) or vehicle_id in self.bypass_active[target_key])
        return (lane_ok and (resource_owner is None or resource_owner == vehicle_id)
                and (node_owner is None or node_owner == vehicle_id))

    def _nearest_free_congestion_bay(self, vehicle: Vehicle, unavailable_resources: Optional[Set[str]] = None) -> Optional[str]:
        """Find the nearest free siding on the vehicle's current level.

        This is a congestion holding bay, not a lift booking. It lets a vehicle
        release a station node when both the requested L1 station and its paired
        L2 staging node are occupied, avoiding a circular wait across two lanes.
        """
        pos = vehicle.pos
        if pos == "W" or pos == "X0" or pos.startswith("G_"):
            level = "G"
        elif pos == "X1" or pos.startswith("F1_"):
            level = "F1"
        else:
            level = "F2"
        bays = [f"{level}_WAIT_{i}" for i in range(self.wait_bays)]
        candidates = [b for b in bays
                      if b != pos and self.occupied_resources.get(f"node:{b}") in (None, vehicle.vehicle_id)]
        if not candidates:
            return None
        unavailable_resources = unavailable_resources or {
            r for r, owner in self.occupied_resources.items() if not r.startswith("node:")
        }
        blocked_nodes = self.blocked_nodes() - {pos}
        dist, pn, pe = dijkstra(self.g, pos, unavailable_resources, blocked_nodes)
        options = [(dist[b], b) for b in candidates if math.isfinite(dist.get(b, math.inf))]
        return min(options, key=lambda x: (x[0], x[1]))[1] if options else None

    def path_now(self, source: str, target: str):
        unavailable = {r for r, owner in self.occupied_resources.items()
                       if not r.startswith("node:")}
        dist, pn, pe = dijkstra(self.g, source, unavailable, self.blocked_nodes())
        nodes, edges = reconstruct_path(source, target, dist, pn, pe)
        return dist.get(target, math.inf), nodes, edges

    def _estimate_vehicle_to_pickup(self, vehicle: Vehicle, task: Task) -> float:
        target = self.station_nodes[task.origin]
        seconds, nodes, edges = self.T.get((vehicle.pos, target), (math.inf, [], []))
        if not math.isfinite(seconds):
            return math.inf
        # Include the empty lift's travel to the departure landing when the route
        # needs the lift. This is an estimate for vehicle assignment, not a reservation.
        for edge in edges:
            if edge.kind == "lift":
                origin_level = self._lift_level_for_node(edge.u)
                seconds += self._lift_empty_time_s(self.lift_level, origin_level)
                break
        return seconds

    def _choose_nearest_vehicle(self, task: Task, candidate_ids: List[int]) -> Optional[int]:
        if not candidate_ids:
            return None
        return min(candidate_ids, key=lambda vid: (self._estimate_vehicle_to_pickup(self.vehicles[vid], task), vid))

    def _mark_reroute_if_needed(self, vehicle: Vehicle, target: str, live_nodes: List[str]) -> None:
        if not live_nodes:
            return
        base = self.T.get((vehicle.pos, target), (math.inf, [], []))[1]
        if base and live_nodes != base:
            key = (vehicle.batch_id, vehicle.event_index)
            if key not in self._reroute_counted_keys:
                self._reroute_counted_keys.add(key)
                self.rerouted_legs += 1

    def _vehicle_carries_cargo(self, vehicle: Vehicle) -> bool:
        """Return True when completed pickup events exceed completed deliveries.

        event_index points to the next service event, so only the completed prefix
        represents the vehicle's current physical load. This avoids treating an
        empty vehicle travelling to its pickup as a loaded routine vehicle.
        """
        completed = vehicle.event_plan[:vehicle.event_index]
        picked = sum(1 for kind, _idx, _node in completed if kind == "P")
        delivered = sum(1 for kind, _idx, _node in completed if kind == "D")
        return picked > delivered

    def _lift_request_priority_key(self, vehicle_id: int, now: float) -> Tuple[float, float, int]:
        """Global single-cabin queue key: urgent, loaded routine, then empty reposition.

        Routine aging progressively improves a routine request's score. The score is
        bounded below by LIFT_ROUTINE_PRIORITY_FLOOR, so it cannot outrank urgent
        blood transport. Requests in the same effective priority are FCFS, with
        vehicle ID as a deterministic final tie-breaker.
        """
        vehicle = self.vehicles[vehicle_id]
        request_h = vehicle.lift_request_time_h if vehicle.lift_request_time_h is not None else now
        waited_min = max(0.0, (now - request_h) * 60.0)

        if any(task.priority == "URGENT" for task in vehicle.batch):
            score = LIFT_PRIORITY_URGENT
        elif vehicle.batch:
            base_score = (LIFT_PRIORITY_ROUTINE_LOADED if self._vehicle_carries_cargo(vehicle)
                          else LIFT_PRIORITY_ROUTINE_EMPTY)
            aging_bonus = waited_min * LIFT_ROUTINE_AGING_RATE_PER_MIN
            score = max(LIFT_ROUTINE_PRIORITY_FLOOR, base_score - aging_bonus)
        else:
            # A vehicle without an active task is an empty reposition, not a
            # routine cargo movement. It remains behind task-carrying vehicles.
            score = LIFT_PRIORITY_EMPTY_REPOSITION

        return (score, request_h, vehicle_id)

    def _has_higher_priority_lift_waiter(self, vehicle_id: int, now: float) -> bool:
        """Whether another safely parked lift requester outranks this vehicle."""
        candidate_key = self._lift_request_priority_key(vehicle_id, now)
        for other_id, other in self.vehicles.items():
            if other_id == vehicle_id or not other.waiting_for_lift:
                continue
            if other.lift_request_time_h is None:
                continue
            if self._lift_request_priority_key(other_id, now) < candidate_key:
                return True
        return False

    def try_move_vehicle(self, vehicle_id: int, now: float) -> None:
        vehicle = self.vehicles[vehicle_id]
        if not vehicle.busy or vehicle.current_target is None:
            return
        # Do not schedule duplicate service events while this vehicle is stopped
        # at a pickup/delivery node awaiting its load/unload event.
        if vehicle.node_service_in_progress:
            return
        # Do not schedule a second movement for a vehicle already in transit or
        # waiting for the lift to reposition to its origin landing.
        if vehicle.current_edge_id is not None:
            return
        # A vehicle diverted into a bay keeps its real task target but temporarily
        # routes to that bay. Once parked, it waits there (not at W or a lift landing)
        # until the single lift token becomes available.
        if vehicle.waiting_for_lift:
            owner = self.occupied_resources.get("resource:lift")
            if owner is not None and owner != vehicle_id:
                self._begin_road_wait(vehicle, now)
                return
            # Keep the original request timestamp while the vehicle remains in
            # its bay; priority + aging + FIFO arbitration uses it for the shared lift.
        target = vehicle.routing_to_bay or vehicle.current_target
        booking_at_landing = self.lift_booking_by_vehicle.get(vehicle_id)
        forced_lift_exit_edge = None
        booked_lift_source_approach = False
        if booking_at_landing is not None and vehicle.pos == booking_at_landing.get("dest_dock"):
            forced_lift_exit_edge = self.edge_by_id[booking_at_landing["dest_exit_edge"]]
            # A booked vehicle must clear its destination landing first. Do not let
            # station staging/congestion logic divert it before the reserved exit.
            target = forced_lift_exit_edge.v
        elif booking_at_landing is not None and vehicle.pos != booking_at_landing.get("source_dock"):
            # Once the cabin/landing envelope is booked, the vehicle must reach its
            # reserved source landing and board before considering destination
            # station staging. This prevents a booked cabin being held by a target
            # station that is temporarily occupied.
            target = booking_at_landing["source_dock"]
            booked_lift_source_approach = True
        if vehicle.returning_to_park and vehicle.parking_node is not None and vehicle.pos == vehicle.parking_node:
            self._finish_parking(vehicle_id, now)
            return

        # If the requested L1 station is occupied, first approach its paired L2
        # station node. If that staging node is occupied as well, divert to a free
        # safe siding on the same level. This releases the source node and prevents
        # a three-vehicle circular wait across L1/L2 station positions.
        if (vehicle.routing_to_bay is None and forced_lift_exit_edge is None
                and booking_at_landing is None):
            if vehicle.routing_to_congestion_bay is not None:
                destination_owner = self.occupied_resources.get(f"node:{vehicle.current_target}")
                if destination_owner in (None, vehicle_id):
                    vehicle.routing_to_congestion_bay = None
                    vehicle.routing_to_station_staging = None
                    target = vehicle.current_target
                elif vehicle.pos == vehicle.routing_to_congestion_bay:
                    self._begin_road_wait(vehicle, now)
                    return
                else:
                    target = vehicle.routing_to_congestion_bay
            elif vehicle.routing_to_station_staging is not None:
                staging = vehicle.routing_to_station_staging
                destination_owner = self.occupied_resources.get(f"node:{vehicle.current_target}")
                staging_owner = self.occupied_resources.get(f"node:{staging}")
                if destination_owner in (None, vehicle_id):
                    vehicle.routing_to_station_staging = None
                    target = vehicle.current_target
                elif staging_owner not in (None, vehicle_id):
                    bay = self._nearest_free_congestion_bay(vehicle)
                    if bay is None:
                        self._begin_road_wait(vehicle, now)
                        return
                    vehicle.routing_to_congestion_bay = bay
                    vehicle.routing_to_station_staging = None
                    target = bay
                elif vehicle.pos == staging:
                    # Delivery/pickup may be completed at the paired L2 station node;
                    # do not force a crossover back to L1 merely for service.
                    kind, task_idx, _ = vehicle.event_plan[vehicle.event_index]
                    vehicle.event_plan[vehicle.event_index] = (kind, task_idx, staging)
                    vehicle.current_target = staging
                    vehicle.routing_to_station_staging = None
                    target = staging
                else:
                    target = staging
            else:
                destination = vehicle.current_target
                destination_owner = self.occupied_resources.get(f"node:{destination}")
                if (destination_owner is not None and destination_owner != vehicle_id
                        and (destination.startswith("F1_L1_") or destination.startswith("F2_L1_"))):
                    staging = destination.replace("_L1_", "_L2_")
                    if staging in self.g.adj and self.occupied_resources.get(f"node:{staging}") in (None, vehicle_id):
                        vehicle.routing_to_station_staging = staging
                        target = staging
                    else:
                        bay = self._nearest_free_congestion_bay(vehicle)
                        if bay is None:
                            self._begin_road_wait(vehicle, now)
                            return
                        vehicle.routing_to_congestion_bay = bay
                        target = bay

        # Reached a designated safe holding bay: keep the task target unchanged and
        # remain parked until lift access is available.
        if vehicle.routing_to_bay is not None and vehicle.pos == vehicle.routing_to_bay:
            vehicle.routing_to_bay = None
            vehicle.waiting_for_lift = True
            vehicle.lift_request_dest_level = self._route_level_for_node(vehicle.current_target)
            if vehicle.lift_request_time_h is None:
                vehicle.lift_request_time_h = now
            self._begin_road_wait(vehicle, now)
            return

        # Reached a pickup/delivery node: claim it for the duration of node service.
        if vehicle.pos == target:
            node_res = f"node:{target}"
            owner = self.occupied_resources.get(node_res)
            if owner is not None and owner != vehicle_id:
                self._begin_road_wait(vehicle, now)
                return
            self._end_road_wait(vehicle, now)
            self.occupied_resources[node_res] = vehicle_id
            vehicle.node_service_in_progress = True
            kind, task_idx, _ = vehicle.event_plan[vehicle.event_index]
            task = vehicle.batch[task_idx]
            duration_min = T_LOAD_MIN if kind == "P" else T_UNLOAD_MIN
            self.push_event(now + duration_min / 60.0, 1, "NODE_SERVICE_DONE",
                            (vehicle_id, target, kind, task_idx, task.task_id))
            return

        # If the current node is claimed by another stopped vehicle, wait without
        # attempting to pass through an occupied location.
        source_node_res = f"node:{vehicle.pos}"
        source_owner = self.occupied_resources.get(source_node_res)
        if source_owner is not None and source_owner != vehicle_id:
            self._begin_road_wait(vehicle, now)
            return

        # If a lift-bound vehicle is already waiting on this level, invalidate a
        # non-lift route before it can newly enter the shared WAIT bay/landing.
        # The vehicle already inside the connector is allowed to clear it safely.
        current_level_for_priority = ("G" if vehicle.pos == "W" or vehicle.pos.startswith("G_") or vehicle.pos == "X0"
                                      else ("F1" if vehicle.pos.startswith("F1_") or vehicle.pos == "X1" else "F2"))
        lift_waiter_for_priority = any(
            other_id != vehicle_id and other.waiting_for_lift
            and (other.lift_request_dest_level == current_level_for_priority
                 or (current_level_for_priority == "F1" and (other.pos.startswith("F1_") or other.pos == "X1"))
                 or (current_level_for_priority == "F2" and (other.pos.startswith("F2_") or other.pos == "X2"))
                 or (current_level_for_priority == "G" and (other.pos.startswith("G_") or other.pos in ("W", "X0"))))
            for other_id, other in self.vehicles.items()
        )
        target_is_same_floor_for_priority = (
            (current_level_for_priority == "F1" and vehicle.current_target.startswith("F1_"))
            or (current_level_for_priority == "F2" and vehicle.current_target.startswith("F2_"))
            or (current_level_for_priority == "G" and vehicle.current_target in ("W",) + tuple(f"G_PARK_{i}" for i in range(PARK_SLOT_COUNT)))
        )
        if lift_waiter_for_priority and target_is_same_floor_for_priority and vehicle.planned_edge_ids:
            next_edge = self.edge_by_id[vehicle.planned_edge_ids[0]]
            if next_edge.v == ("X1" if current_level_for_priority == "F1" else ("X2" if current_level_for_priority == "F2" else "X0")) or "_WAIT_" in next_edge.v:
                vehicle.planned_edge_ids.clear()

        edge = forced_lift_exit_edge
        if edge is not None:
            vehicle.planned_edge_ids = [edge.edge_id]
        elif vehicle.planned_edge_ids:
            candidate = self.edge_by_id[vehicle.planned_edge_ids[0]]
            if candidate.u == vehicle.pos and self._edge_available(candidate, vehicle_id):
                edge = candidate
            else:
                vehicle.planned_edge_ids.clear()

        if edge is None:
            unavailable_resources = {r for r, owner in self.occupied_resources.items()
                                     if not r.startswith("node:")} | vehicle.avoid_resources
            # Keep opposing-locked bypass lanes in the first Dijkstra pass so its
            # path/time can be compared against an alternative rather than silently
            # treating the lock as a hard route deletion.
            blocked_nodes = self.blocked_nodes() - {vehicle.pos}
            # Conditional priority: a vehicle already queued to use the lift owns
            # precedence over other traffic through its shared bay/landing connector.
            # Other, non-conflicting track regions remain active.
            current_level = ("G" if vehicle.pos == "W" or vehicle.pos.startswith("G_") or vehicle.pos == "X0"
                             else ("F1" if vehicle.pos.startswith("F1_") or vehicle.pos == "X1" else "F2"))
            lift_waiter_exists = any(
                other_id != vehicle_id and other.waiting_for_lift
                and (other.lift_request_dest_level == current_level
                     or (current_level == "F1" and (other.pos.startswith("F1_") or other.pos == "X1"))
                     or (current_level == "F2" and (other.pos.startswith("F2_") or other.pos == "X2"))
                     or (current_level == "G" and (other.pos.startswith("G_") or other.pos in ("W", "X0"))))
                for other_id, other in self.vehicles.items()
            )
            same_floor_target = ((current_level == "F1" and vehicle.current_target.startswith("F1_"))
                                 or (current_level == "F2" and vehicle.current_target.startswith("F2_"))
                                 or (current_level == "G" and vehicle.current_target in ("W",) + tuple(f"G_PARK_{i}" for i in range(PARK_SLOT_COUNT))))
            lift_priority_nodes = set()
            if lift_waiter_exists and same_floor_target:
                dock = {"G": "X0", "F1": "X1", "F2": "X2"}[current_level]
                blocked_nodes.add(dock)
                blocked_nodes.update(f"{current_level}_WAIT_{i}" for i in range(self.wait_bays))
                lift_priority_nodes = {dock} | {f"{current_level}_WAIT_{i}" for i in range(self.wait_bays)}
            base_s, base_nodes, base_edges = self.T.get((vehicle.pos, target), (math.inf, [], []))
            base_clear = bool(base_edges) and all(
                e.resource not in unavailable_resources
                and e.v not in blocked_nodes
                and self._edge_available(e, vehicle_id)
                for e in base_edges
            )
            if base_clear:
                live_nodes, live_edges = base_nodes, list(base_edges)
            else:
                # First calculate the best currently unblocked route while preserving
                # the direction of any bypass lane this vehicle already occupies.
                wait_edge_ids = self._bypass_wrong_direction_edges(vehicle_id)
                dist_wait, pn_wait, pe_wait = dijkstra(
                    self.g, vehicle.pos, unavailable_resources, blocked_nodes, wait_edge_ids)
                wait_nodes, wait_edges = reconstruct_path(
                    vehicle.pos, target, dist_wait, pn_wait, pe_wait)
                live_nodes, live_edges = wait_nodes, wait_edges

                # At the dedicated wait threshold, compare continuing through the
                # locked bypass (travel + predicted release wait) against a legal
                # Dijkstra detour that excludes only the conflicting bypass lane(s).
                if (vehicle.bypass_wait_start_h is not None
                        and (now - vehicle.bypass_wait_start_h) * 60.0 >= BYPASS_MAX_WAIT_MIN):
                    locked_keys = self._bypass_locked_keys(vehicle_id)
                    locked_resources = self._bypass_locked_resources(vehicle_id)
                    detour_unavailable = unavailable_resources | locked_resources
                    dist_detour, pn_detour, pe_detour = dijkstra(
                        self.g, vehicle.pos, detour_unavailable, blocked_nodes, wait_edge_ids)
                    detour_nodes, detour_edges = reconstruct_path(
                        vehicle.pos, target, dist_detour, pn_detour, pe_detour)

                    used_locked_keys = set()
                    for route_edge in wait_edges:
                        if route_edge.lane.startswith("BYPASS_") and route_edge.kind in ("track", "curve"):
                            key = self._bypass_key(route_edge)
                            if key in locked_keys:
                                used_locked_keys.add(key)
                        elif route_edge.kind == "switch" and "S3_CROSSOVER" in route_edge.resource:
                            target_lane = "BYPASS_L1" if route_edge.v.endswith("_L1") else "BYPASS_L2"
                            key = f"{route_edge.floor}:{target_lane}"
                            if key in locked_keys:
                                used_locked_keys.add(key)

                    wait_s = dist_wait.get(target, math.inf)
                    detour_s = dist_detour.get(target, math.inf)
                    predicted_wait_min = self._estimated_bypass_release_wait_min(used_locked_keys, now)
                    wait_total_s = wait_s + predicted_wait_min * 60.0
                    if detour_edges and detour_s + 1e-9 < wait_total_s:
                        live_nodes, live_edges = detour_nodes, detour_edges
                        self.bypass_reroutes += 1
                        self._finish_bypass_wait(vehicle, now)
                    elif wait_edges:
                        # Waiting wins on total expected time; retain the intended
                        # path and retry when a release event fires or at the next
                        # threshold interval. An empty detour is never forced.
                        live_nodes, live_edges = wait_nodes, wait_edges

                if not live_edges:
                    # If occupied nodes cut every complete path, route toward the
                    # goal ignoring node reservations but still excluding occupied
                    # blocks/switches/lift. The vehicle advances to the nearest safe
                    # predecessor of an occupied node, then waits there while keeping
                    # that block reserved. This avoids station-to-station wait cycles.
                    dist2, pn2, pe2 = dijkstra(
                        self.g, vehicle.pos, unavailable_resources, lift_priority_nodes, wait_edge_ids)
                    live_nodes, live_edges = reconstruct_path(vehicle.pos, target, dist2, pn2, pe2)
            if not live_edges:
                # If the shared lift token is held by another vehicle, do not stop
                # at a pharmacy/ward node and block service traffic. Divert to a free
                # waiting bay on the current level; a vehicle already in a bay simply
                # waits there. Six bays per level leave spare capacity for c<=5.
                lift_owner = self.occupied_resources.get("resource:lift")
                if lift_owner is not None and lift_owner != vehicle_id:
                    level = ("G" if vehicle.pos == "W" or vehicle.pos.startswith("G_") or vehicle.pos == "X0"
                             else ("F1" if vehicle.pos.startswith("F1_") or vehicle.pos == "X1" else "F2"))
                    target_level = self._route_level_for_node(vehicle.current_target)
                    if target_level == level:
                        self._begin_road_wait(vehicle, now)
                        return
                    bays = [f"{level}_WAIT_{i}" for i in range(self.wait_bays)]
                    if vehicle.pos in bays:
                        vehicle.waiting_for_lift = True
                        self._begin_road_wait(vehicle, now)
                        return
                    bay_candidates = [b for b in bays
                                      if self.occupied_resources.get(f"node:{b}") in (None, vehicle_id)]
                    dist_bay, pn_bay, pe_bay = dijkstra(
                        self.g, vehicle.pos, unavailable_resources, blocked_nodes)
                    options = []
                    for bay in bay_candidates:
                        if math.isfinite(dist_bay.get(bay, math.inf)):
                            ns, es = reconstruct_path(vehicle.pos, bay, dist_bay, pn_bay, pe_bay)
                            if es or bay == vehicle.pos:
                                options.append((dist_bay[bay], bay, ns, es))
                    if options:
                        _, bay, live_nodes, live_edges = min(options, key=lambda item: (item[0], item[1]))
                        if bay == vehicle.pos:
                            vehicle.waiting_for_lift = True
                            self._begin_road_wait(vehicle, now)
                            return
                        vehicle.routing_to_bay = bay
                        vehicle.routing_to_station_staging = None
                        target = bay
                if not live_edges:
                    self._begin_road_wait(vehicle, now)
                    return
            if vehicle.routing_to_bay is None:
                self._mark_reroute_if_needed(vehicle, target, live_nodes)
            vehicle.planned_edge_ids = [e.edge_id for e in live_edges]
            edge = self.edge_by_id[vehicle.planned_edge_ids[0]]

        # If the next move is from a safe bay into a landing immediately followed
        # by a lift edge, reserve the single lift and both landings before the car
        # leaves the bay. If the lift is elsewhere, reposition it while the car
        # remains safely parked in that bay.
        if (edge.v in {"X0", "X1", "X2"}
                and len(vehicle.planned_edge_ids) >= 2
                and self.edge_by_id[vehicle.planned_edge_ids[1]].kind == "lift"
                and ("_WAIT_" in vehicle.pos)):
            lift_edge = self.edge_by_id[vehicle.planned_edge_ids[1]]
            vehicle.waiting_for_lift = True
            vehicle.lift_request_dest_level = self._lift_level_for_node(lift_edge.v)
            if vehicle.lift_request_time_h is None:
                vehicle.lift_request_time_h = now
            # The cabin is a non-preemptive shared resource. A higher-priority
            # request already parked in WAIT gets the next available trip; once a
            # booking owns resource:lift, later arrivals cannot interrupt it.
            booking = self.lift_booking_by_vehicle.get(vehicle_id)
            if booking is None and self._has_higher_priority_lift_waiter(vehicle_id, now):
                self._begin_road_wait(vehicle, now)
                return
            lift_owner = self.occupied_resources.get("resource:lift")
            if lift_owner is not None and lift_owner != vehicle_id:
                self._begin_road_wait(vehicle, now)
                return
            if booking is None:
                source_dock, dest_dock = lift_edge.u, lift_edge.v

                # Reserve the entire lift exit envelope before committing the call:
                # the destination landing, its exit connector, and the first clear
                # node beyond that connector. Otherwise the arriving vehicle can
                # own the cabin yet be unable to leave the landing, recreating the
                # dock-lock deadlock from the earlier implementation.
                dest_exit_candidates = [
                    e for e in self.g.adj.get(dest_dock, [])
                    if e.kind == "switch" and e.v not in {"X0", "X1", "X2"}
                ]
                if len(dest_exit_candidates) != 1:
                    raise RuntimeError(
                        f"Expected exactly one non-lift exit connector from {dest_dock}, "
                        f"found {[e.edge_id for e in dest_exit_candidates]}"
                    )
                dest_exit_edge = dest_exit_candidates[0]
                source_node_owner = self.occupied_resources.get(f"node:{source_dock}")
                dest_node_owner = self.occupied_resources.get(f"node:{dest_dock}")
                exit_resource_owner = self.occupied_resources.get(dest_exit_edge.resource)
                exit_node_owner = self.occupied_resources.get(f"node:{dest_exit_edge.v}")
                if any(owner is not None and owner != vehicle_id for owner in (
                    source_node_owner, dest_node_owner, exit_resource_owner, exit_node_owner
                )):
                    # The vehicle stays in its safe bay and does not monopolize the
                    # single cabin while the landing's exit route is unavailable.
                    self._begin_road_wait(vehicle, now)
                    return

                self.occupied_resources["resource:lift"] = vehicle_id
                self.occupied_resources[f"node:{source_dock}"] = vehicle_id
                self.occupied_resources[f"node:{dest_dock}"] = vehicle_id
                self.occupied_resources[dest_exit_edge.resource] = vehicle_id
                self.occupied_resources[f"node:{dest_exit_edge.v}"] = vehicle_id
                source_level = self._lift_level_for_node(source_dock)
                dest_level = self._lift_level_for_node(dest_dock)
                empty_s = self._lift_empty_time_s(self.lift_level, source_level)
                booking = {"source_dock": source_dock, "dest_dock": dest_dock,
                           "dest_exit_edge": dest_exit_edge.edge_id,
                           "dest_exit_resource": dest_exit_edge.resource,
                           "dest_exit_node": dest_exit_edge.v,
                           "source_level": source_level, "dest_level": dest_level,
                           "ready": empty_s <= 1e-9}
                self.lift_booking_by_vehicle[vehicle_id] = booking
                if empty_s > 1e-9:
                    self.lift_empty_travel_min += empty_s / 60.0
                    self.lift_empty_moves += 1
                    self._begin_road_wait(vehicle, now)
                    self.push_event(now + empty_s / 3600.0, 1, "LIFT_EMPTY_READY", vehicle_id)
                    return
                self.lift_level = source_level
            elif not booking["ready"]:
                self._begin_road_wait(vehicle, now)
                return

        if not self._edge_available(edge, vehicle_id):
            # Opposing bypass flow is held at the approach node. After the dedicated
            # wait threshold, Dijkstra excludes that entire lane and seeks a safe detour.
            direction_conflict, _ = self._bypass_direction_conflict(edge, vehicle_id)
            if direction_conflict:
                self._start_bypass_wait(vehicle, now)
            # Retain the planned movement while waiting; a wake-up after resource
            # release can retry it without losing the reservation intent.
            if self._yield_head_on_swap(vehicle, edge, now):
                return
            self._begin_road_wait(vehicle, now)
            return

        # If a loaded vehicle has just arrived at its reserved destination landing,
        # keep the lift token until the vehicle's tail clears the landing exit path.
        # The priority-3 token release occurs after the priority-2 exit-block release.
        booking = self.lift_booking_by_vehicle.get(vehicle_id)
        if (booking is not None and vehicle.pos == booking["dest_dock"]
                and edge.kind != "lift" and self.occupied_resources.get("resource:lift") == vehicle_id):
            exit_h = edge.travel_s / 3600.0
            if edge.kind in TIMED_RELEASE_KINDS:
                exit_h += vehicle_clearance_s() / 3600.0
            self.push_event(now + exit_h, 3, "RELEASE_RESOURCE", ("resource:lift", vehicle_id))
            del self.lift_booking_by_vehicle[vehicle_id]

        # Reserve the edge and its destination node atomically. This prevents two
        # vehicles from targeting the same node at the same time. The source node is
        # released after the vehicle physically departs; for a lift call, it stays
        # occupied while the elevator travels empty to the requested landing.
        if vehicle.bypass_wait_start_h is not None:
            self._finish_bypass_wait(vehicle, now)
        entry_dir = self._bypass_entry_direction(edge)
        if entry_dir:
            key = self._bypass_key(edge)
            if self.bypass_direction[key] is None:
                self.bypass_direction[key] = entry_dir
            if self.bypass_direction[key] != entry_dir:
                raise RuntimeError(f"Opposing bypass entry escaped interlock: {key} {entry_dir}")
            self.bypass_active[key].add(vehicle_id)
            vehicle.bypass_lanes_held.add(key)
            vehicle.bypass_wait_start_h = None

        crossover_release_key = None
        if edge.kind == "switch" and "S3_CROSSOVER" in edge.resource:
            source_lane = "BYPASS_L1" if edge.u.endswith("_L1") else "BYPASS_L2"
            target_lane = "BYPASS_L1" if edge.v.endswith("_L1") else "BYPASS_L2"
            source_key = f"{edge.floor}:{source_lane}"
            target_key = f"{edge.floor}:{target_lane}"
            if source_key in vehicle.bypass_lanes_held:
                source_dir = self.bypass_direction[source_key]
                if self.bypass_direction[target_key] not in (None, source_dir):
                    self._begin_road_wait(vehicle, now)
                    return
                self.bypass_direction[target_key] = source_dir
                self.bypass_active[target_key].add(vehicle_id)
                vehicle.bypass_lanes_held.add(target_key)
                vehicle.bypass_wait_start_h = None
                crossover_release_key = source_key

        self.occupied_resources[edge.resource] = vehicle_id
        self.occupied_resources[f"node:{edge.v}"] = vehicle_id
        vehicle.current_edge_id = edge.edge_id
        # Keep the selected edge at the head until MOVE_ARRIVE removes it.
        if not vehicle.planned_edge_ids or vehicle.planned_edge_ids[0] != edge.edge_id:
            vehicle.planned_edge_ids = [edge.edge_id]
        self._end_road_wait(vehicle, now)

        if edge.kind == "lift":
            booking = self.lift_booking_by_vehicle.get(vehicle_id)
            if (booking is None or not booking["ready"]
                    or booking["source_dock"] != edge.u or booking["dest_dock"] != edge.v):
                raise RuntimeError(f"Vehicle {vehicle_id} entered lift edge without a valid pre-booking: {edge.edge_id}")
            # The cabin was brought to the boarding floor while the vehicle waited
            # in its bay. Now the vehicle leaves the source landing and rides loaded.
            if self.occupied_resources.get(source_node_res) == vehicle_id:
                del self.occupied_resources[source_node_res]
            self.lift_level = booking["source_level"]
            vehicle.waiting_for_lift = False
            vehicle.lift_request_time_h = None
            vehicle.lift_request_dest_level = None
            self._schedule_loaded_lift_trip(vehicle_id, edge, now)
            return

        # Ordinary track/switch/crossrail edge: depart immediately after reservation.
        if self.occupied_resources.get(source_node_res) == vehicle_id:
            del self.occupied_resources[source_node_res]
        move_h = edge.travel_s / 3600.0
        self.push_event(now + move_h, 1, "MOVE_ARRIVE", (vehicle_id, edge.edge_id))
        clear_h = vehicle_clearance_s() / 3600.0
        if edge.kind in TIMED_RELEASE_KINDS:
            self.push_event(now + move_h + clear_h, 2, "RELEASE_RESOURCE", (edge.resource, vehicle_id))
        # A bypass directional token is released only after the vehicle's tail
        # clears the physical exit curve or the S3-to-WAIT turnout.
        if crossover_release_key is not None:
            self.push_event(now + move_h + clear_h, 2, "RELEASE_BYPASS_LOCK", (crossover_release_key, vehicle_id))
        if ((edge.kind == "curve" and (("EXIT_CURVE" in edge.edge_id and not edge.edge_id.endswith("_REVERSE"))
                                         or "ENTRY_CURVE_REVERSE" in edge.edge_id))
                or (edge.kind == "switch" and "S3_TO_WAIT" in edge.edge_id)):
            # A vehicle may briefly hold both lane tokens while its tail clears S3.
            # On leaving the bypass, release every token it still owns, not an
            # arbitrary member of a set (which would make runs hash-order dependent).
            for key in sorted(vehicle.bypass_lanes_held):
                self.push_event(now + move_h + clear_h, 2, "RELEASE_BYPASS_LOCK", (key, vehicle_id))

    def _schedule_loaded_lift_trip(self, vehicle_id: int, edge: Edge, now: float) -> None:
        move_h = edge.travel_s / 3600.0
        # Keep resource:lift and the destination node booked until the vehicle
        # departs the landing and its tail clears the exit connector.
        self.push_event(now + move_h, 1, "MOVE_ARRIVE", (vehicle_id, edge.edge_id))

    def wake_waiting_vehicles(self, now: float) -> None:
        # Lift requests are considered first in global priority order. Other road
        # waiters retain deterministic vehicle-ID order after the lift queue.
        waiting = list(self.waiting_vehicle_ids)
        waiting.sort(key=lambda vid: (
            (0, *self._lift_request_priority_key(vid, now))
            if self.vehicles[vid].waiting_for_lift else (1, 0.0, 0.0, vid)
        ))
        for vehicle_id in waiting:
            v = self.vehicles[vehicle_id]
            self.try_move_vehicle(vehicle_id, now)

    def _choose_lane_neutral_station_node(self, source: str, target: str) -> str:
        """Choose the cheaper L1/L2 station node; neither lane is mandatory for service."""
        if "_L1_" not in target:
            return target
        paired = target.replace("_L1_", "_L2_")
        if paired not in self.g.adj:
            return target
        d1 = self.T.get((source, target), (math.inf, [], []))[0]
        d2 = self.T.get((source, paired), (math.inf, [], []))[0]
        return paired if d2 < d1 else target

    def _create_event_plan(self, vehicle: Vehicle, tasks: List[Task]) -> BatchPlan:
        graph_tasks = tuple(Task(t.task_id, t.arrival_h, self.station_nodes[t.origin],
                                 self.station_nodes[t.destination], t.task_type, t.priority) for t in tasks)
        return best_batch_plan(self.T, vehicle.pos, graph_tasks)

    def start_batch(self, vehicle_id: int, tasks: List[Task], now: float) -> None:
        vehicle = self.vehicles[vehicle_id]
        node_res = f"node:{vehicle.pos}"
        node_owner = self.occupied_resources.get(node_res)
        if node_owner not in (None, vehicle_id):
            raise RuntimeError(f"Vehicle {vehicle_id} cannot start setup at occupied node {vehicle.pos} (owner {node_owner}).")
        self.occupied_resources[node_res] = vehicle_id
        plan = self._create_event_plan(vehicle, tasks)
        if not plan.events or not math.isfinite(plan.travel_s_static):
            raise RuntimeError(f"No feasible route for batch {[(t.origin, t.destination) for t in tasks]} from {vehicle.pos}")
        vehicle.busy = True
        vehicle.batch = tasks
        vehicle.event_plan = [(k, i, n) for k, i, n in plan.events]
        vehicle.event_index = 0
        first_kind, first_idx, first_node = vehicle.event_plan[0]
        first_node = self._choose_lane_neutral_station_node(vehicle.pos, first_node)
        vehicle.event_plan[0] = (first_kind, first_idx, first_node)
        vehicle.current_target = first_node
        vehicle.planned_edge_ids.clear()
        vehicle.leg_visited_nodes = {vehicle.pos}
        vehicle.batch_id = next(self.batch_counter)
        vehicle.waiting_for_route = False
        vehicle.road_wait_start_h = None
        vehicle.routing_to_bay = None
        vehicle.routing_to_station_staging = None
        vehicle.routing_to_congestion_bay = None
        vehicle.bypass_wait_start_h = None
        vehicle.bypass_lanes_held.clear()
        vehicle.waiting_for_lift = False
        vehicle.lift_request_time_h = None
        vehicle.lift_request_dest_level = None
        vehicle.returning_to_park = False
        vehicle.parking_node = None
        self.busy_count += 1
        if now >= self.warmup_hours:
            self.batch_sizes.append(len(tasks))
        for task in tasks:
            if task.arrival_h >= self.warmup_hours:
                wait = (now - task.arrival_h) * 60.0
                if task.priority == "URGENT":
                    self.waiting_u.append(wait)
                else:
                    self.waiting_r.append(wait)
        if tasks[0].priority == "URGENT" and self.urgent_setup_min is not None:
            setup_min = self.urgent_setup_min
        else:
            setup_min = self.t_fixed_min
        self.push_event(now + setup_min / 60.0, 1, "BATCH_SETUP_DONE", vehicle_id)

    def try_dispatch(self, now: float) -> None:
        """Urgent work dispatches immediately; routine waits to fill K or its hold expires.

        Eligible vehicle is the one with the least estimated travel time to the first
        pickup. In dedicated mode, vehicle 0 is reserved exclusively for urgent work.
        """
        while self.free_vehicle_ids:
            dispatched = False
            if self.q_u:
                if self.dedicated_urgent_vehicle:
                    urgent_candidates = [vid for vid in self.free_vehicle_ids if vid == 0]
                else:
                    urgent_candidates = list(self.free_vehicle_ids)
                if urgent_candidates:
                    task = self.q_u.popleft()
                    vid = self._choose_nearest_vehicle(task, urgent_candidates)
                    self.free_vehicle_ids.remove(vid)
                    self.start_batch(vid, [task], now)
                    dispatched = True
            if dispatched:
                continue

            routine_candidates = [vid for vid in self.free_vehicle_ids
                                  if not (self.dedicated_urgent_vehicle and vid == 0)]
            if not routine_candidates:
                break
            eligible = []
            for task_type, queue in self.q_r.items():
                if not queue:
                    continue
                head = queue[0]
                full = len(queue) >= K_FIXED
                expired = now - head.arrival_h >= self.max_wait_h - 1e-12
                if full or expired:
                    eligible.append((head.arrival_h, head.task_id, task_type))
            if not eligible:
                break
            # Among eligible types use oldest-head FCFS; an underfilled queue of
            # another type cannot head-of-line block a full/expired queue.
            _, _, selected_type = min(eligible)
            type_queue = self.q_r[selected_type]
            batch = [type_queue.popleft() for _ in range(min(K_FIXED, len(type_queue)))]
            self._ensure_routine_timeout(selected_type, now)
            if not batch:
                break
            vid = self._choose_nearest_vehicle(batch[0], routine_candidates)
            self.free_vehicle_ids.remove(vid)
            self.start_batch(vid, batch, now)

    def _finish_parking(self, vehicle_id: int, now: float) -> None:
        vehicle = self.vehicles[vehicle_id]
        park_node = vehicle.parking_node or f"G_PARK_{vehicle_id}"
        if vehicle.pos != park_node:
            raise RuntimeError(f"Vehicle {vehicle_id} reached parking completion at {vehicle.pos}, expected {park_node}.")
        owner = self.occupied_resources.get(f"node:{park_node}")
        if owner not in (None, vehicle_id):
            raise RuntimeError(f"Dedicated parking node {park_node} is occupied by vehicle {owner}.")
        self.occupied_resources[f"node:{park_node}"] = vehicle_id
        self.busy_count = max(0, self.busy_count - 1)
        vehicle.busy = False
        vehicle.returning_to_park = False
        vehicle.parking_node = None
        vehicle.current_target = None
        vehicle.current_edge_id = None
        vehicle.planned_edge_ids.clear()
        vehicle.event_plan.clear()
        vehicle.event_index = 0
        vehicle.batch = []
        vehicle.batch_id = -1
        vehicle.node_service_in_progress = False
        vehicle.waiting_for_route = False
        vehicle.road_wait_start_h = None
        vehicle.routing_to_bay = None
        vehicle.routing_to_station_staging = None
        vehicle.routing_to_congestion_bay = None
        vehicle.bypass_wait_start_h = None
        vehicle.bypass_lanes_held.clear()
        vehicle.waiting_for_lift = False
        vehicle.lift_request_time_h = None
        vehicle.lift_request_dest_level = None
        self.waiting_vehicle_ids.discard(vehicle_id)
        if vehicle_id not in self.free_vehicle_ids:
            self.free_vehicle_ids.append(vehicle_id)
            self.free_vehicle_ids.sort()
        self._note_progress(now)
        self.try_dispatch(now)

    def batch_complete(self, vehicle_id: int, now: float) -> None:
        """Finish the batch, then park in a dedicated slot on the floor where it ended."""
        vehicle = self.vehicles[vehicle_id]
        vehicle.batch = []
        vehicle.event_plan = []
        vehicle.event_index = 0
        vehicle.current_edge_id = None
        vehicle.planned_edge_ids.clear()
        vehicle.leg_visited_nodes.clear()
        vehicle.batch_id = -1
        vehicle.node_service_in_progress = False
        vehicle.waiting_for_route = False
        vehicle.road_wait_start_h = None
        vehicle.routing_to_bay = None
        vehicle.routing_to_station_staging = None
        vehicle.routing_to_congestion_bay = None
        vehicle.bypass_wait_start_h = None
        vehicle.bypass_lanes_held.clear()
        vehicle.waiting_for_lift = False
        vehicle.lift_request_time_h = None
        vehicle.returning_to_park = True
        if vehicle.pos.startswith("F1_") or vehicle.pos.startswith("S3_F1"):
            level = "F1"
        elif vehicle.pos.startswith("F2_") or vehicle.pos.startswith("S3_F2"):
            level = "F2"
        else:
            level = "G"
        vehicle.parking_node = f"{level}_PARK_{vehicle_id}" if level in ("F1", "F2") else f"G_PARK_{vehicle_id}"
        vehicle.current_target = vehicle.parking_node
        # Park on the floor where the batch ended; no forced return to W.
        self.try_move_vehicle(vehicle_id, now)

    def on_move_arrive(self, now: float, payload) -> None:
        vehicle_id, edge_id = payload
        vehicle = self.vehicles[vehicle_id]
        # Defensive stale-event guard: only the currently scheduled edge may move
        # this vehicle's state forward.
        if vehicle.current_edge_id != edge_id:
            return
        edge = self.edge_by_id[edge_id]
        old_pos = vehicle.pos
        vehicle.avoid_resources.clear()
        vehicle.pos = edge.v
        vehicle.current_edge_id = None
        if edge.kind == "lift":
            self.lift_level = self._lift_level_for_node(edge.v)
            source_node_res = f"node:{old_pos}"
            if self.occupied_resources.get(source_node_res) == vehicle_id:
                del self.occupied_resources[source_node_res]
        if vehicle.planned_edge_ids and vehicle.planned_edge_ids[0] == edge_id:
            vehicle.planned_edge_ids.pop(0)
        vehicle.leg_visited_nodes.add(vehicle.pos)
        if vehicle.pos == vehicle.current_target:
            vehicle.planned_edge_ids.clear()
        self._note_progress(now)
        self.try_move_vehicle(vehicle_id, now)
        self.wake_waiting_vehicles(now)

    def on_lift_empty_ready(self, now: float, payload) -> None:
        vehicle_id = int(payload)
        booking = self.lift_booking_by_vehicle.get(vehicle_id)
        if booking is None:
            return
        self.lift_level = booking["source_level"]
        booking["ready"] = True
        # The vehicle stays in its safe bay until it can move onto the reserved
        # single landing; do not place it on the landing during empty reposition.
        self.try_move_vehicle(vehicle_id, now)

    def on_node_service_done(self, now: float, payload) -> None:
        vehicle_id, node, kind, task_idx, task_id = payload
        vehicle = self.vehicles[vehicle_id]
        vehicle.node_service_in_progress = False
        node_res = f"node:{node}"
        if self.occupied_resources.get(node_res) == vehicle_id:
            # Keep the node claimed until the vehicle physically departs or parks.
            pass
        task = vehicle.batch[task_idx]
        if kind == "D":
            self.delivered_all += 1
            if now >= self.warmup_hours:
                self.delivered_obs += 1
        if kind == "D" and task.arrival_h >= self.warmup_hours:
            response = (now - task.arrival_h) * 60.0
            if task.priority == "URGENT":
                self.response_u.append(response)
                self.completed_u_obs += 1
            else:
                self.response_r.append(response)
                self.completed_r_obs += 1
        vehicle.event_index += 1
        self._note_progress(now)
        if vehicle.event_index >= len(vehicle.event_plan):
            self.batch_complete(vehicle_id, now)
        else:
            next_kind, next_idx, next_node = vehicle.event_plan[vehicle.event_index]
            next_node = self._choose_lane_neutral_station_node(vehicle.pos, next_node)
            vehicle.event_plan[vehicle.event_index] = (next_kind, next_idx, next_node)
            vehicle.current_target = next_node
            vehicle.planned_edge_ids.clear()
            vehicle.leg_visited_nodes = {vehicle.pos}
            self.try_move_vehicle(vehicle_id, now)
        self.wake_waiting_vehicles(now)

    def on_arrival(self, now: float, kind: str) -> None:
        task_id = next(self.task_id_counter)
        self.arrived_all += 1
        if kind == "ARRIVAL_U":
            task = sample_urgent_task(self.rng_u_dest, task_id, now)
            self.q_u.append(task)
            if now >= self.warmup_hours:
                self.arrived_u_obs += 1
            self.schedule_next_arrival(self.alpha * LAMBDA_PEAK_SYS, now, "ARRIVAL_U")
        else:
            task = sample_routine_task(self.rng_r_dest, task_id, now)
            self.q_r[task.task_type].append(task)
            if now >= self.warmup_hours:
                self.arrived_r_obs += 1
            self._ensure_routine_timeout(task.task_type, now)
            self.schedule_next_arrival(LAMBDA_PEAK_SYS, now, "ARRIVAL_R")
        self.max_queue = max(self.max_queue, len(self.q_u) + self.routine_queue_len())
        self.try_dispatch(now)

    def on_routine_timeout(self, now: float, payload) -> None:
        if not isinstance(payload, tuple) or len(payload) != 2:
            return  # stale events from older versions are harmless
        task_type, task_id = payload
        if self.routine_timeout_scheduled.get(task_type) != task_id:
            return  # obsolete timer for a head that has already left the queue
        self.routine_timeout_scheduled[task_type] = None
        queue = self.q_r[task_type]
        if queue and queue[0].task_id == task_id and len(queue) < K_FIXED:
            self.try_dispatch(now)
        for qtype in self.q_r:
            self._ensure_routine_timeout(qtype, now)

    # ---- v4.9 time-resolved diagnostics --------------------------------------
    def _category_sizes(self) -> Dict[str, int]:
        if getattr(self, "_cat_sizes", None) is None:
            keys = {e.resource for e in self.g.edges} | {f"node:{n}" for n in self.g.adj}
            sizes = {c: 0 for c in RESOURCE_CATEGORIES}
            for k in keys:
                sizes[self.classify_resource(k)] += 1
            self._cat_sizes = {c: max(1, n) for c, n in sizes.items()}
        return self._cat_sizes

    def _leaked_resources(self) -> Set[str]:
        """Edge-type resources held by a vehicle with no pending timed release and no live use."""
        pending = {tuple(ev[4]) for ev in self.events
                   if ev[3] == "RELEASE_RESOURCE" and isinstance(ev[4], tuple)}
        legit = set()
        for vid, v in self.vehicles.items():
            if v.current_edge_id is not None:
                legit.add((self.edge_by_id[v.current_edge_id].resource, vid))
        for vid, b in self.lift_booking_by_vehicle.items():
            legit.add(("resource:lift", vid))
            legit.add((b["dest_exit_resource"], vid))
        leaked = set()
        for res, owner in self.occupied_resources.items():
            if res.startswith("node:"):
                continue
            if (res, owner) in pending or (res, owner) in legit:
                continue
            leaked.add(res)
        return leaked

    def _take_snapshot(self, t: float) -> None:
        dt = max(1e-12, t - self._prev_snap_t)
        sizes = self._category_sizes()
        cum = dict(self.blocker_closed_all_min)
        for v in self.vehicles.values():
            if v.wait_seg_start_h is not None and v.wait_blocker is not None:
                cum[v.wait_blocker] = cum.get(v.wait_blocker, 0.0) + max(0.0, t - v.wait_seg_start_h) * 60.0
        diff = {k: x - self._prev_cum_blocker.get(k, 0.0) for k, x in cum.items()}
        diff = {k: x for k, x in diff.items() if x > 1e-9}
        blocked_by_cat = {c: 0.0 for c in RESOURCE_CATEGORIES}
        for k, x in diff.items():
            if k.startswith("unattributed"):
                continue
            blocked_by_cat[self.classify_resource(k)] += x
        top_key, top_val = (max(diff.items(), key=lambda kv: kv[1]) if diff else ("", 0.0))
        self._prev_cum_blocker = cum
        leaked_now = self._leaked_resources()
        self.leaked_resources_seen |= (leaked_now & self._prev_leaked)
        self._prev_leaked = leaked_now
        delivered_prev = getattr(self, "_prev_delivered", 0)
        arrived_prev = getattr(self, "_prev_arrived", 0)
        row = {
            "time_h": t,
            "is_warmup": int(t < self.warmup_hours),
            "busy_vehicles": self.busy_count,
            "rho_instant": self.busy_count / max(1, self.c),
            "queue_total": len(self.q_u) + self.routine_queue_len(),
            "queue_urgent": len(self.q_u),
            "vehicles_waiting_for_route": len(self.waiting_vehicle_ids),
            "vehicles_waiting_for_lift": sum(1 for v in self.vehicles.values() if v.waiting_for_lift),
            "wait_nodes_occupied": sum(1 for key in self.occupied_resources
                                       if key.startswith("node:") and "_WAIT_" in key),
            "lift_token_busy": int("resource:lift" in self.occupied_resources),
            "arrived_cum": self.arrived_all,
            "delivered_cum": self.delivered_all,
            "arrivals_per_h": (self.arrived_all - arrived_prev) / dt,
            "throughput_per_h": (self.delivered_all - delivered_prev) / dt,
            "tasks_in_system": self.arrived_all - self.delivered_all,
            "blocked_vehicle_min": sum(diff.values()),
            "top_blocker": top_key,
            "top_blocker_min": top_val,
            "leaked_resources": len(self.leaked_resources_seen),
        }
        for c in RESOURCE_CATEGORIES:
            occ = (self.cat_busy_area_all[c] - self._prev_cat_area[c]) / dt
            row[f"util_{c}"] = min(1.0, occ / sizes[c])
            row[f"blocked_min_{c}"] = blocked_by_cat[c]
            self._prev_cat_area[c] = self.cat_busy_area_all[c]
        self._prev_snap_t = t
        self._prev_delivered = self.delivered_all
        self._prev_arrived = self.arrived_all
        self._snap_compact.append((t, row["queue_total"], row["vehicles_waiting_for_route"],
                                   top_key, top_val, row["is_warmup"]))
        if self.keep_snapshots:
            self.metric_snapshots.append(row)

    def run(self) -> dict:
        self._snap_compact = []
        self.initialize()
        while self.events:
            t, _, _, kind, payload = heapq.heappop(self.events)
            if t > self.sim_hours:
                break
            self.update_areas(t)
            if kind in ("ARRIVAL_R", "ARRIVAL_U"):
                self.on_arrival(t, kind)
            elif kind == "MOVE_ARRIVE":
                self.on_move_arrive(t, payload)
            elif kind == "LIFT_EMPTY_READY":
                self.on_lift_empty_ready(t, payload)
            elif kind == "RELEASE_RESOURCE":
                resource, vehicle_id = payload
                if self.occupied_resources.get(resource) == vehicle_id:
                    del self.occupied_resources[resource]
                self.wake_waiting_vehicles(t)
            elif kind == "RELEASE_BYPASS_LOCK":
                key, vehicle_id = payload
                self._release_bypass_lane(key, vehicle_id)
                self.wake_waiting_vehicles(t)
            elif kind == "BYPASS_WAIT_RETRY":
                vehicle_id, wait_started_h = payload
                vehicle = self.vehicles[vehicle_id]
                if (vehicle.busy and vehicle.current_edge_id is None
                        and vehicle.bypass_wait_start_h == wait_started_h):
                    self.try_move_vehicle(vehicle_id, t)
                    if (vehicle.busy and vehicle.current_edge_id is None
                            and vehicle.bypass_wait_start_h == wait_started_h):
                        self.push_event(t + BYPASS_MAX_WAIT_MIN / 60.0, 1,
                                        "BYPASS_WAIT_RETRY", (vehicle_id, wait_started_h))
            elif kind == "NODE_SERVICE_DONE":
                self.on_node_service_done(t, payload)
            elif kind == "BATCH_SETUP_DONE":
                self.try_move_vehicle(payload, t)
            elif kind == "ROUTINE_TIMEOUT":
                self.on_routine_timeout(t, payload)
            elif kind == "QUEUE_SNAPSHOT":
                if t >= self.warmup_hours:
                    self.queue_snapshots.append((t, len(self.q_u) + self.routine_queue_len()))
                next_t = t + 1.0
                if next_t <= self.sim_hours + 1e-12:
                    self.push_event(next_t, 4, "QUEUE_SNAPSHOT", None)
            elif kind == "METRIC_SNAPSHOT":
                self._take_snapshot(t)
                next_t = t + self.snapshot_h
                if next_t <= self.sim_hours + 1e-12:
                    self.push_event(next_t, 5, "METRIC_SNAPSHOT", None)
            self._check_deadlock(t)

        self.update_areas(self.sim_hours)
        for vehicle in self.vehicles.values():
            if vehicle.road_wait_start_h is not None:
                self._end_road_wait(vehicle, self.sim_hours, final=True)
        if self.deadlock_active and self.deadlock_started_h is not None:
            self.deadlock_total_min += max(0.0, self.sim_hours - self.deadlock_started_h) * 60.0
        if self.global_stall_active and self.global_stall_started_h is not None:
            self.global_stall_total_min += max(0.0, self.sim_hours - self.global_stall_started_h) * 60.0

        mean_u_wait = statistics.mean(self.waiting_u) if self.waiting_u else math.nan
        mean_r_wait = statistics.mean(self.waiting_r) if self.waiting_r else math.nan
        mean_u_resp = statistics.mean(self.response_u) if self.response_u else math.nan
        mean_r_resp = statistics.mean(self.response_r) if self.response_r else math.nan
        p95_u_resp = percentile(self.response_u, 95.0)
        p95_r_resp = percentile(self.response_r, 95.0)
        p95_u_wait = percentile(self.waiting_u, 95.0)
        p95_road_wait = percentile(self.road_wait_events_min, 95.0)
        p_u_successes = sum(x <= URGENT_SLA_MIN for x in self.waiting_u)
        # Uncompleted urgent jobs at horizon are SLA failures; this denominator is arrivals.
        p_u = p_u_successes / self.arrived_u_obs if self.arrived_u_obs else math.nan
        duration = max(1e-12, self.sim_hours - self.warmup_hours)
        rho = self.busy_area / (self.c * duration)
        # Least-squares slope of queued tasks over post-warm-up hourly snapshots.
        if len(self.queue_snapshots) >= 2:
            xs = [x for x, _ in self.queue_snapshots]
            ys = [y for _, y in self.queue_snapshots]
            xbar = statistics.mean(xs); ybar = statistics.mean(ys)
            denom = sum((x - xbar) ** 2 for x in xs)
            queue_slope = sum((x - xbar) * (y - ybar) for x, y in zip(xs, ys)) / denom if denom else math.nan
        else:
            queue_slope = math.nan
        episodes = detect_congestion_episodes(self._snap_compact, self.c, self.warmup_hours, self.sim_hours)
        for vehicle in self.vehicles.values():
            self._finish_bypass_wait(vehicle, self.sim_hours)
        unserved_u = max(0, self.arrived_u_obs - self.completed_u_obs)
        unserved_r = max(0, self.arrived_r_obs - self.completed_r_obs)
        return {
            "alpha": self.alpha, "K": K_FIXED, "vehicles": self.c,
            "seed": self.seed,
            "rho": rho,
            "W_urgent_queue_mean_min": mean_u_wait,
            "W_urgent_queue_p95_min": p95_u_wait,
            "W_routine_queue_mean_min": mean_r_wait,
            "P_urgent_queue_le_5": p_u,
            "W_urgent_response_mean_min": mean_u_resp,
            "P95_urgent_response_min": p95_u_resp,
            "W_routine_response_mean_min": mean_r_resp,
            "P95_routine_response_min": p95_r_resp,
            "road_wait_mean_min": statistics.mean(self.road_wait_events_min) if self.road_wait_events_min else 0.0,
            "road_wait_p95_min": p95_road_wait,
            "road_wait_total_min": self.road_wait_total_min,
            "lift_empty_travel_min": self.lift_empty_travel_min,
            "lift_empty_moves": self.lift_empty_moves,
            "n_urgent_arrivals_obs": self.arrived_u_obs,
            "n_routine_arrivals_obs": self.arrived_r_obs,
            "n_urgent_completed_obs": self.completed_u_obs,
            "n_routine_completed_obs": self.completed_r_obs,
            "unserved_urgent_tasks": unserved_u,
            "unserved_routine_tasks": unserved_r,
            "unserved_tasks_total": unserved_u + unserved_r,
            "n_urgent_wait_obs": len(self.waiting_u),
            "n_routine_wait_obs": len(self.waiting_r),
            "n_urgent_response_obs": len(self.response_u),
            "n_routine_response_obs": len(self.response_r),
            "avg_batch_size": statistics.mean(self.batch_sizes) if self.batch_sizes else math.nan,
            "queue_backlog_slope_tasks_per_h": queue_slope,
            "end_queue_urgent": len(self.q_u),
            "end_queue_routine": self.routine_queue_len(),
            "end_queue_total": len(self.q_u) + self.routine_queue_len(),
            "max_queue": self.max_queue,
            "stuck_vehicle_count_max": self.max_stuck_vehicles,
            "deadlock_events": self.deadlock_events,
            "local_stall_events": self.local_stall_events,
            "wait_for_cycle_events": self.wait_for_cycle_events,
            "max_local_stall_min": self.max_local_stall_min,
            "deadlock_total_min": self.deadlock_total_min,
            "global_stall_events": self.global_stall_events,
            "global_stall_total_min": self.global_stall_total_min,
            "rerouted_legs": self.rerouted_legs,
            "bypass_wait_events": self.bypass_wait_events,
            "bypass_wait_total_min": self.bypass_wait_total_min,
            "bypass_reroutes": self.bypass_reroutes,
            "n_completed_total": self.completed_u_obs + self.completed_r_obs,
            "n_arrivals_total": self.arrived_u_obs + self.arrived_r_obs,
            "global_stall_active_at_horizon": int(self.global_stall_active),
            "metric_snapshots": self.metric_snapshots,
            "resource_utilization": {
                resource: min(1.0, area / duration)
                for resource, area in self.resource_busy_area_h.items()
            },
            "wait_bays": self.wait_bays,
            "first_deadlock_h": self.first_deadlock_h if self.first_deadlock_h is not None else "",
            "head_on_swaps_resolved": self.head_on_swaps_resolved,
            "resource_leaks": len(self.leaked_resources_seen | (self._leaked_resources() & self._prev_leaked)),
            "leaked_resource_examples": ";".join(sorted(self.leaked_resources_seen | (self._leaked_resources() & self._prev_leaked))[:6]),
            "throughput_obs_per_h": self.delivered_obs / duration,
            "episodes": episodes,
            "n_congestion_episodes": len(episodes),
            "congestion_total_min": sum(e["duration_min"] for e in episodes),
            "congestion_unrecovered": sum(1 for e in episodes if not e["recovered"]),
            "congestion_max_episode_min": max([e["duration_min"] for e in episodes], default=0.0),
            "congestion_fraction": (sum(e["duration_min"] for e in episodes) / 60.0) / duration,
            "blocker_wait_min": dict(self.blocker_wait_min),
            "blocker_wait_events": dict(self.blocker_wait_events),
            "res_util_obs": {k: min(1.0, a / duration) for k, a in self.res_busy_area_obs_h.items()},
        }
# =============================================================================
# Parallel replication runner (common random numbers across alpha and c)
# =============================================================================
_WORKER_GRAPH = None
_WORKER_STATION_NODES = None
_WORKER_T = None


def _init_worker(g, station_nodes, T, scale_factor: float = 1.0):
    global _WORKER_GRAPH, _WORKER_STATION_NODES, _WORKER_T, SCALE_FACTOR, VEHICLE_CLEARANCE_S
    _WORKER_GRAPH = g
    _WORKER_STATION_NODES = station_nodes
    _WORKER_T = T
    _WORKER_GRAPH_CACHE.clear()
    _WORKER_GRAPH_CACHE[sum(1 for n in g.adj if n.startswith("G_WAIT_"))] = (g, station_nodes, T)
    SCALE_FACTOR = scale_factor
    VEHICLE_CLEARANCE_S = vehicle_clearance_s()


_WORKER_GRAPH_CACHE: Dict[int, tuple] = {}


def _graph_for_bays(bays: Optional[int]):
    """Graph/T per waiting-bay count, built lazily once per process."""
    if bays is None:
        return _WORKER_GRAPH, _WORKER_STATION_NODES, _WORKER_T
    if bays not in _WORKER_GRAPH_CACHE:
        gg, sn = build_graph(bays)
        _WORKER_GRAPH_CACHE[bays] = (gg, sn, all_pairs(gg))
    return _WORKER_GRAPH_CACHE[bays]


def _run_one_job(job: tuple) -> dict:
    (alpha, c, replication, seed, sim_hours, warmup_hours, max_wait_min,
     dedicated_urgent_vehicle, urgent_setup_min, t_fixed_min, deadlock_threshold_min, policy_label) = job[:12]
    wait_bays = job[12] if len(job) > 12 else None
    keep_snapshots = job[13] if len(job) > 13 else True
    snapshot_h = job[14] if len(job) > 14 else SNAPSHOT_H
    if _WORKER_GRAPH is None:
        raise RuntimeError("Worker graph has not been initialized")
    jg, jsn, jT = _graph_for_bays(wait_bays)
    sim = NetworkDES(
        jg, jsn, jT,
        alpha=alpha, vehicles=c, seed=seed, sim_hours=sim_hours,
        warmup_hours=warmup_hours, max_wait_min=max_wait_min,
        dedicated_urgent_vehicle=dedicated_urgent_vehicle,
        urgent_setup_min=urgent_setup_min, t_fixed_min=t_fixed_min,
        deadlock_threshold_min=deadlock_threshold_min,
    )
    sim.keep_snapshots = keep_snapshots
    sim.snapshot_h = snapshot_h
    row = sim.run()
    row.update({
        "replication": replication,
        "seed": seed,
        "max_wait_min": max_wait_min,
        "dedicated_urgent_vehicle": dedicated_urgent_vehicle,
        "urgent_setup_min": urgent_setup_min if urgent_setup_min is not None else "same_as_T_FIXED",
        "t_fixed_min": t_fixed_min,
        "policy_label": policy_label,
    })
    return row


def run_jobs(jobs: List[tuple], g: DirectedGraph, station_nodes: dict,
             T: dict, workers: int = 0, progress_label: str = "replications") -> List[dict]:
    """Run deterministic replications sequentially or in parallel processes."""
    _init_worker(g, station_nodes, T, SCALE_FACTOR)
    if workers <= 0:
        workers = max(1, os.cpu_count() or 1)
    workers = max(1, min(workers, len(jobs) or 1))
    results: List[dict] = []
    if workers == 1:
        for i, job in enumerate(jobs, 1):
            results.append(_run_one_job(job))
            if i == len(jobs) or i % max(1, len(jobs) // 20) == 0:
                print(f"Completed {progress_label}: {i}/{len(jobs)}")
    else:
        with ProcessPoolExecutor(
            max_workers=workers,
            initializer=_init_worker,
            initargs=(g, station_nodes, T, SCALE_FACTOR),
        ) as executor:
            for i, row in enumerate(executor.map(_run_one_job, jobs, chunksize=1), 1):
                results.append(row)
                if i == len(jobs) or i % max(1, len(jobs) // 20) == 0:
                    print(f"Completed {progress_label}: {i}/{len(jobs)}")
    return results


def _metric_ci(rows: List[dict], name: str) -> Tuple[float, float, float]:
    values = [float(r[name]) for r in rows if name in r and math.isfinite(float(r[name]))]
    return ci_mean(values, len(values))


def _aggregate_group(rows: List[dict], keys: dict) -> dict:
    row = dict(keys)
    row["n_reps"] = len(rows)
    metrics = [
        "rho", "P_urgent_queue_le_5", "W_urgent_queue_mean_min",
        "W_urgent_queue_p95_min", "W_routine_queue_mean_min",
        "W_urgent_response_mean_min", "P95_urgent_response_min",
        "W_routine_response_mean_min", "P95_routine_response_min",
        "road_wait_mean_min", "road_wait_p95_min", "road_wait_total_min",
        "lift_empty_travel_min", "unserved_urgent_tasks", "unserved_routine_tasks",
        "unserved_tasks_total", "stuck_vehicle_count_max", "deadlock_events",
        "deadlock_total_min", "rerouted_legs", "avg_batch_size",
        "queue_backlog_slope_tasks_per_h", "end_queue_total",
        "local_stall_events", "wait_for_cycle_events", "max_local_stall_min",
        "global_stall_events", "global_stall_total_min",
    ]
    for metric in metrics:
        mean, low, high = _metric_ci(rows, metric)
        row[f"{metric}_mean"] = mean
        row[f"{metric}_lower95"] = low
        row[f"{metric}_upper95"] = high
    row["mean_lift_empty_moves"] = statistics.mean([r["lift_empty_moves"] for r in rows])
    row["mean_urgent_arrivals_obs"] = statistics.mean([r["n_urgent_arrivals_obs"] for r in rows])
    row["mean_urgent_completed_obs"] = statistics.mean([r["n_urgent_completed_obs"] for r in rows])
    row["mean_routine_arrivals_obs"] = statistics.mean([r["n_routine_arrivals_obs"] for r in rows])
    row["mean_routine_completed_obs"] = statistics.mean([r["n_routine_completed_obs"] for r in rows])
    return row


def system_integrity_ok(rows: List[dict]) -> bool:
    """True only if EVERY replication has no deadlock, no global stall and no resource leak."""
    return all(int(r.get("deadlock_events", 0)) == 0
               and int(r.get("global_stall_events", 0)) == 0
               and int(r.get("resource_leaks", 0)) == 0
               for r in rows)


def integrity_breakdown(rows: List[dict]) -> dict:
    """Number of replications violating each integrity criterion (for the summary CSVs)."""
    return {
        "integrity_deadlock_reps": sum(1 for r in rows if int(r.get("deadlock_events", 0)) > 0),
        "integrity_global_stall_reps": sum(1 for r in rows if int(r.get("global_stall_events", 0)) > 0),
        "integrity_resource_leak_reps": sum(1 for r in rows if int(r.get("resource_leaks", 0)) > 0),
    }


def write_des_outputs(rep_rows: List[dict], outdir: Path) -> None:
    if not rep_rows:
        return
    nested = ("metric_snapshots", "resource_utilization", "episodes", "blocker_wait_min",
              "blocker_wait_events", "res_util_obs")
    fields = [k for k in rep_rows[0].keys() if k not in nested]
    with (outdir / "network_des_replications.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=fields); w.writeheader()
        w.writerows({k: r.get(k) for k in fields} for r in rep_rows)

    metric_rows = []
    resource_rows = []
    for r in rep_rows:
        for snap in r.get("metric_snapshots", []):
            metric_rows.append({
                "alpha": r["alpha"], "vehicles": r["vehicles"],
                "replication": r["replication"], "seed": r["seed"], **snap
            })
        for resource, utilization in r.get("resource_utilization", {}).items():
            resource_rows.append({
                "alpha": r["alpha"], "vehicles": r["vehicles"],
                "replication": r["replication"], "seed": r["seed"],
                "resource": resource, "utilization": utilization
            })
    if metric_rows:
        with (outdir / "network_des_metric_timeseries.csv").open("w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=list(metric_rows[0].keys()))
            w.writeheader(); w.writerows(metric_rows)
    if resource_rows:
        with (outdir / "network_des_resource_utilization.csv").open("w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=list(resource_rows[0].keys()))
            w.writeheader(); w.writerows(resource_rows)

    summary = []
    for alpha in ALPHAS:
        for c in C_CANDIDATES:
            rows = [r for r in rep_rows if r["alpha"] == alpha and r["vehicles"] == c]
            if not rows:
                continue
            agg = _aggregate_group(rows, {"alpha": alpha, "K": K_FIXED, "vehicles": c})
            rho_hi = agg["rho_upper95"]
            p_lo = agg["P_urgent_queue_le_5_lower95"]
            pass_load = math.isfinite(rho_hi) and rho_hi <= RHO_TARGET
            pass_sla = (alpha == 0.0) or (math.isfinite(p_lo) and p_lo >= P_URGENT_TARGET)
            pass_integrity = system_integrity_ok(rows)
            pass_backlog = math.isfinite(agg["queue_backlog_slope_tasks_per_h_upper95"]) and agg["queue_backlog_slope_tasks_per_h_upper95"] <= BACKLOG_SLOPE_TOLERANCE
            agg["pass_load"] = pass_load
            agg["pass_urgent_sla"] = pass_sla
            agg["pass_system_integrity"] = pass_integrity
            agg.update(integrity_breakdown(rows))
            agg["pass_backlog_stable"] = pass_backlog
            agg["hard_pass"] = pass_load and pass_sla and pass_integrity and pass_backlog
            summary.append(agg)
    with (outdir / "network_des_summary.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0].keys())); w.writeheader(); w.writerows(summary)

    decision_rows = []
    for c in C_CANDIDATES:
        rows = [r for r in summary if r["vehicles"] == c]
        pass_all = (len(rows) == len(ALPHAS) and all(r["hard_pass"] for r in rows))
        failed = [str(r["alpha"]) for r in rows if not r["hard_pass"]]
        decision_rows.append({
            "K": K_FIXED, "vehicles": c,
            "pass_every_alpha": pass_all,
            "alphas_tested": ";".join(str(a) for a in ALPHAS),
            "failed_alphas": ";".join(failed),
            "deadlock_free_all_replications": all(
                int(r["deadlock_events"]) == 0 for r in rep_rows
                if r["vehicles"] == c
            ),
            "system_integrity_all_replications": system_integrity_ok(
                [r for r in rep_rows if r["vehicles"] == c]
            ),
            "interpretation": ("PASS under tested assumptions" if pass_all else "FAIL / insufficient evidence under at least one alpha, or a deadlock / global stall / resource leak observed; inspect CI, integrity counts and unserved tasks"),
        })
    with (outdir / "network_des_decision.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(decision_rows[0].keys())); w.writeheader(); w.writerows(decision_rows)


def run_policy_sweep(g: DirectedGraph, station_nodes: dict, T: dict, outdir: Path,
                     reps: int, sim_hours: float, warmup_hours: float,
                     workers: int, deadlock_threshold_min: float = DEADLOCK_THRESHOLD_MIN) -> None:
    """Targeted policy sensitivity at alpha=0.20 and c=4; not the final fleet run."""
    holds = (0.0, 2.0, 4.0, 6.0, 10.0)
    dedicated_options = (False, True)
    urgent_setup_modes = (None, 2.0)  # None = same as T_FIXED; 2.0 = urgent-specific 2-minute setup
    t_fixed_values = (5.0, 10.0, 15.0)
    alpha = 0.20
    c = 4
    jobs = []
    variant_id = 0
    for hold in holds:
        for dedicated in dedicated_options:
            for urgent_setup in urgent_setup_modes:
                for t_fixed in t_fixed_values:
                    variant_id += 1
                    label = (f"hold{hold:g}_dedicated{int(dedicated)}_"
                             f"urgentsetup{'same' if urgent_setup is None else '2'}_Tfixed{t_fixed:g}")
                    for rep in range(reps):
                        # Common seeds across all variants for paired comparisons.
                        seed = BASE_SEED + rep
                        jobs.append((alpha, c, rep + 1, seed, sim_hours, warmup_hours,
                                     hold, dedicated, urgent_setup, t_fixed, deadlock_threshold_min, label))
    rows = run_jobs(jobs, g, station_nodes, T, workers, "policy-sweep")
    with (outdir / "policy_sweep_replications.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    summary = []
    group_fields = ["max_wait_min", "dedicated_urgent_vehicle", "urgent_setup_min", "t_fixed_min", "policy_label"]
    grouped = {}
    for row in rows:
        key = tuple(row[k] for k in group_fields)
        grouped.setdefault(key, []).append(row)
    for key, group in grouped.items():
        keys = dict(zip(group_fields, key))
        agg = _aggregate_group(group, keys)
        agg["alpha"] = alpha; agg["K"] = K_FIXED; agg["vehicles"] = c
        agg["pass_load"] = math.isfinite(agg["rho_upper95"]) and agg["rho_upper95"] <= RHO_TARGET
        p_lo = agg["P_urgent_queue_le_5_lower95"]
        agg["pass_urgent_sla"] = math.isfinite(p_lo) and p_lo >= P_URGENT_TARGET
        agg["pass_system_integrity"] = system_integrity_ok(group)
        agg.update(integrity_breakdown(group))
        agg["pass_backlog_stable"] = math.isfinite(agg["queue_backlog_slope_tasks_per_h_upper95"]) and agg["queue_backlog_slope_tasks_per_h_upper95"] <= BACKLOG_SLOPE_TOLERANCE
        agg["hard_pass"] = agg["pass_load"] and agg["pass_urgent_sla"] and agg["pass_system_integrity"] and agg["pass_backlog_stable"]
        summary.append(agg)
    with (outdir / "policy_sweep_summary.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0].keys())); w.writeheader(); w.writerows(summary)
    print(f"Policy sweep complete: {len(holds)} holds × {len(dedicated_options)} dedicated settings × "
          f"{len(urgent_setup_modes)} urgent setup modes × {len(t_fixed_values)} T_FIXED values = {len(summary)} variants.")
    print("Policy sweep is a stress-test at alpha=0.20, c=4; use the selected policy in a separate full fleet run.")






# v4.7 topology-output functions for the directed lift-access corridor.
def write_lift_access_shortcut_tests(g: DirectedGraph, station_nodes: dict,
                                     T: dict, outdir: Path) -> None:
    """Validate that the central bypass is independent of the elevator WAIT siding."""
    rows = []
    for floor, origin, destination in (("F1", "A", "D"), ("F2", "E", "H")):
        sec, nodes, edges = T[(station_nodes[origin], station_nodes[destination])]
        has_bypass = any(e.lane in ("BYPASS_L1", "BYPASS_L2") for e in edges)
        has_wait = any("_WAIT_" in n or n.endswith("_WAIT") for n in nodes)
        has_landing = ("X1" if floor == "F1" else "X2") in nodes
        has_lift = any(e.kind == "lift" for e in edges)
        rows.append({
            "floor": floor, "origin": origin, "destination": destination,
            "baseline_path": compress_path(nodes),
            "travel_time_min": round(sec / 60.0, 6),
            "uses_central_bypass": has_bypass,
            "uses_wait_branch": has_wait,
            "uses_same_floor_landing": has_landing,
            "uses_vertical_lift": has_lift,
            "valid_route": has_bypass and not has_wait and not has_landing and not has_lift,
            "note": "Clockwise-only mainline; two-way bypass arcs are protected by independent per-floor/per-lane directional locks; WAIT and X1/X2 are separate."
        })
    # Confirm that the S3 waiting spur is reachable from either bypass lane.
    for floor in ("F1", "F2"):
        s3_wait = f"S3_{floor}_WAIT"
        dock = "X1" if floor == "F1" else "X2"
        for lane in ("L1", "L2"):
            s3_lane = f"S3_{floor}_{lane}"
            d, prev, pe = dijkstra(g, s3_lane)
            path_nodes, path_edges = reconstruct_path(s3_lane, dock, d, prev, pe)
            has_bay = any(n.startswith(f"{floor}_WAIT_") for n in path_nodes)
            rows.append({
                "floor": floor, "origin": s3_lane, "destination": dock,
                "baseline_path": compress_path(path_nodes),
                "travel_time_min": round(d[dock] / 60.0, 6),
                "uses_central_bypass": False,
                "uses_wait_branch": has_bay,
                "uses_same_floor_landing": dock in path_nodes,
                "uses_vertical_lift": any(e.kind == "lift" for e in path_edges),
                "valid_route": has_bay and dock in path_nodes and not any(e.kind == "lift" for e in path_edges),
                "note": f"S3 {lane} turnout to third WAIT siding, then one physical {dock} landing."
            })
    with (outdir / "lift_access_shortcut_tests.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)



def write_topology_design_outputs(g: DirectedGraph, station_nodes: dict, outdir: Path) -> None:
    """Export station map, lane switches, same-floor lift-access corridor and parking slots."""
    station_layout = [
        ("A", "F1", "upper-left", "F1_L1_A"), ("B", "F1", "upper-right", "F1_L1_B"),
        ("C", "F1", "lower-right", "F1_L1_C"), ("D", "F1", "lower-left", "F1_L1_D"),
        ("E", "F2", "upper-left", "F2_L1_E"), ("F", "F2", "upper-right", "F2_L1_F"),
        ("G", "F2", "lower-right", "F2_L1_G"), ("H", "F2", "lower-left", "F2_L1_H"),
        ("W", "GROUND", "pharmacy/loading point", "W"),
    ]
    with (outdir / "station_layout_mapping.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f); w.writerow(["logical_node", "floor", "relative_position", "graph_node"]); w.writerows(station_layout)
    switches=[]; mid_y=HEIGHT_MM/2.0
    for floor in ("F1","F2"):
        for sid,side,y in (("S1","left",mid_y-LANE_SWITCH_OFFSET_FROM_MID_MM),("S2","right",mid_y+LANE_SWITCH_OFFSET_FROM_MID_MM)):
            switches.append({"floor":floor,"switch_id":sid,"side":side,"position_on_straight_y_mm":round(y,3),
                             "connects":"L1 <-> L2","directions":"bidirectional","resource_id":f"switch:{floor}:{'S1_LEFT_STRAIGHT' if sid=='S1' else 'S2_RIGHT_STRAIGHT'}",
                             "path_length_mm_assumed":SWITCH_PATH_LENGTH_MM,"actuation_delay_s_assumed":SWITCH_DELAY_S})
        switches.append({"floor":floor,"switch_id":"S3","side":"central bypass midpoint","position_on_straight_y_mm":"",
                         "connects":"BYPASS_L1 <-> BYPASS_L2; either lane -> WAIT_SPUR",
                         "directions":"bidirectional crossover; one-way turnout to WAIT",
                         "resource_id":f"switch:{floor}:S3_CROSSOVER / S3_TO_WAIT",
                         "path_length_mm_assumed":SWITCH_PATH_LENGTH_MM,"actuation_delay_s_assumed":SWITCH_DELAY_S})
    with (outdir / "lane_switch_positions.csv").open("w",newline="",encoding="utf-8-sig") as f:
        w=csv.DictWriter(f,fieldnames=list(switches[0].keys()));w.writeheader();w.writerows(switches)
    corridor=[]
    for floor in ("F1","F2"):
        dock="X1" if floor=="F1" else "X2"
        for i in range(WAIT_BAY_COUNT):
            corridor.append({"floor":floor,"route":f"JR_{floor} -> {floor}_WAIT_{i} -> {dock} -> JL_{floor}",
                             "entry_edge":f"WAIT_{floor}_BAY_{i}_ENTRY","bay_to_landing_edge":f"WAIT_{floor}_{i}_TO_LANDING",
                             "landing_exit_edge":f"LANDING_{floor}_EXIT","same_floor_shortcut":True,
                             "vertical_lift_edge_used":False,"shared_conflict_points":f"{floor}_WAIT_{i};{dock}",
                             "priority_rule":"lift-bound request has conditional priority at the shared bay/landing; non-conflicting track continues"})
    with (outdir / "same_floor_lift_access_corridor.csv").open("w",newline="",encoding="utf-8-sig") as f:
        w=csv.DictWriter(f,fieldnames=list(corridor[0].keys()));w.writeheader();w.writerows(corridor)
    parking=[]
    for floor in ("GROUND", "F1", "F2"):
        for i in range(PARK_SLOT_COUNT):
            node = f"G_PARK_{i}" if floor == "GROUND" else f"{floor}_PARK_{i}"
            parking.append({"vehicle_id":i,"floor":floor,"parking_node":node,
                            "inbound_edge":f"PARK_{floor}_IN_{i}","outbound_edge":f"PARK_{floor}_OUT_{i}","exclusive":True})
    with (outdir / "dedicated_vehicle_parking.csv").open("w",newline="",encoding="utf-8-sig") as f:
        w=csv.DictWriter(f,fieldnames=list(parking[0].keys()));w.writeheader();w.writerows(parking)


def main():
    global SCALE_FACTOR, VEHICLE_CLEARANCE_S, T_FIXED_MIN, MAX_ROUTINE_HOLD_MIN, BYPASS_MAX_WAIT_MIN
    parser = argparse.ArgumentParser(description="Two-loop monorail Dijkstra + K=4 Network-DES v4.9 two-way bypass and separate WAIT siding")
    parser.add_argument("--output-dir", default="monorail_network_des_k4_outputs_v4")
    parser.add_argument("--scale-factor", type=float, default=SCALE_FACTOR,
                        help="1=prototype-size geometry; 100 scales all graph lengths; speed remains as set unless calibrated")
    parser.add_argument("--reps", type=int, default=5, help="replications per alpha/c (default preliminary run)")
    parser.add_argument("--sim-hours", type=float, default=500.0, help="simulation horizon per replication")
    parser.add_argument("--warmup-hours", type=float, default=50.0, help="warm-up hours per replication")
    parser.add_argument("--full", action="store_true", help="official run: 15 reps, 3000 h, warm-up 300 h")
    parser.add_argument("--quick", action="store_true", help="smoke test: 2 reps, 60 h, warm-up 6 h")
    parser.add_argument("--policy-sweep", action="store_true", help="run hold/dedicated-urgent/setup/T_FIXED sensitivity at alpha=0.20,c=4")
    parser.add_argument("--validate", action="store_true", help="preflight: 8 paired seeds × 100 h; fail on deadlock, global stall, resource leak, zero completions, or invalid rho")
    parser.add_argument("--workers", type=int, default=2, help="parallel processes (default 2; set 1 for serial)")
    parser.add_argument("--max-wait-min", type=float, default=MAX_ROUTINE_HOLD_MIN,
                        help="routine hold limit for the main fleet run")
    parser.add_argument("--urgent-setup-min", type=float, default=None,
                        help="optional urgent-specific setup time; omit to use T_FIXED")
    parser.add_argument("--t-fixed-min", type=float, default=T_FIXED_MIN,
                        help="fixed setup/service time per batch in minutes")
    parser.add_argument("--deadlock-threshold-min", type=float, default=DEADLOCK_THRESHOLD_MIN,
                        help="local stall / global deadlock observation threshold in minutes")
    parser.add_argument("--bypass-max-wait-min", type=float, default=BYPASS_MAX_WAIT_MIN,
                        help="opposing-flow bypass wait before cost-aware Dijkstra detour comparison")
    parser.add_argument("--sweep-reps", type=int, default=3, help="replications per policy-sweep variant")
    parser.add_argument("--sweep-hours", type=float, default=300.0, help="policy-sweep horizon per replication")
    parser.add_argument("--sweep-warmup-hours", type=float, default=30.0, help="policy-sweep warm-up horizon")
    args = parser.parse_args()

    if args.scale_factor <= 0:
        parser.error("--scale-factor must be > 0")
    SCALE_FACTOR = args.scale_factor
    T_FIXED_MIN = args.t_fixed_min
    MAX_ROUTINE_HOLD_MIN = args.max_wait_min
    BYPASS_MAX_WAIT_MIN = max(0.1, args.bypass_max_wait_min)
    VEHICLE_CLEARANCE_S = vehicle_clearance_s()
    reps, sim_hours, warmup_hours = args.reps, args.sim_hours, args.warmup_hours
    if args.full:
        reps, sim_hours, warmup_hours = 15, 3000.0, 300.0
    if args.quick:
        reps, sim_hours, warmup_hours = 2, 60.0, 6.0
    # Metadata must describe the actual selected run mode, not the parser defaults.
    if args.validate:
        metadata_reps, metadata_hours, metadata_warmup = 8, 100.0, 10.0
        metadata_replication_label = "replications_per_alpha_fleet_pair"
    elif args.policy_sweep:
        metadata_reps = args.sweep_reps
        metadata_hours = args.sweep_hours
        metadata_warmup = args.sweep_warmup_hours
        metadata_replication_label = "replications_per_policy_variant"
    else:
        metadata_reps, metadata_hours, metadata_warmup = reps, sim_hours, warmup_hours
        metadata_replication_label = "replications_per_alpha_fleet_pair"

    root_outdir = Path(args.output_dir)
    mode_dir = "preflight" if args.validate else ("policy_sweep" if args.policy_sweep else "main_grid")
    outdir = root_outdir / mode_dir
    outdir.mkdir(parents=True, exist_ok=True)
    g, station_nodes = build_graph()
    invalid_edges = [e.edge_id for e in g.edges
                     if (not math.isfinite(e.length_mm) or e.length_mm <= 0
                         or not math.isfinite(e.travel_s) or e.travel_s <= 0)]
    if invalid_edges:
        raise RuntimeError(f"Graph validation failed: invalid edge lengths/travel times: {invalid_edges[:20]}")
    T = all_pairs(g)
    logical_nodes = list("ABCDEFGH") + ["W"]
    unreachable = [(u, v) for u in logical_nodes for v in logical_nodes
                   if not math.isfinite(T[(station_nodes[u], station_nodes[v])][0])]
    if unreachable:
        raise RuntimeError(f"Graph has unreachable logical OD pairs: {unreachable[:12]}")
    write_static_outputs(g, T, station_nodes, outdir)
    write_topology_design_outputs(g, station_nodes, outdir)
    write_lift_access_shortcut_tests(g, station_nodes, T, outdir)
    with (outdir / "runtime_run_config.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f); w.writerow(["parameter", "value", "interpretation"])
        w.writerows([
            ("RUN_MODE", "preflight-validation" if args.validate else ("policy-sweep" if args.policy_sweep else ("full" if args.full else ("quick" if args.quick else "custom"))), "which experiment was executed"),
            ("SCALE_FACTOR", SCALE_FACTOR, "scale factor applied to track/lift/vehicle clearance lengths"),
            ("VEHICLE_SPEED_M_MIN", VEHICLE_SPEED_M_MIN, "prototype speed; not automatically scaled to a hospital vehicle"),
            ("K_FIXED", K_FIXED, "four compartments from Cargo Box design"),
            ("C_CANDIDATES", ";".join(map(str, C_CANDIDATES)), "fleet counts compared"),
            ("ALPHAS", ";".join(map(str, ALPHAS)), "urgent-demand scenarios for main run"),
            ("T_FIXED_MIN", T_FIXED_MIN, "fixed batch setup/service assumption for main run"),
            ("MAX_ROUTINE_HOLD_MIN", MAX_ROUTINE_HOLD_MIN, "routine dispatch holding limit"),
            ("BYPASS_MAX_WAIT_MIN", BYPASS_MAX_WAIT_MIN, "wait threshold; after it Dijkstra compares (bypass travel + predicted release wait) against a safe detour"),
            ("LIFT_QUEUE_POLICY", "urgent > routine_loaded > routine_empty_pickup > no_task_empty", "global single-cabin queue; FIFO within equal effective score; active bookings are non-preemptive"),
            ("LIFT_PRIORITY_URGENT", LIFT_PRIORITY_URGENT, "urgent blood tasks H->A/B/C; absolute highest queue priority"),
            ("LIFT_PRIORITY_ROUTINE_LOADED", LIFT_PRIORITY_ROUTINE_LOADED, "routine vehicle with cargo already onboard; lower score is served earlier"),
            ("LIFT_PRIORITY_ROUTINE_EMPTY", LIFT_PRIORITY_ROUTINE_EMPTY, "routine vehicle empty and travelling to pickup, including W"),
            ("LIFT_PRIORITY_EMPTY_REPOSITION", LIFT_PRIORITY_EMPTY_REPOSITION, "vehicle with no active task; lowest lift queue priority"),
            ("LIFT_ROUTINE_AGING_RATE_PER_MIN", LIFT_ROUTINE_AGING_RATE_PER_MIN, "routine effective priority score reduction per minute waiting at lift queue"),
            ("LIFT_ROUTINE_PRIORITY_FLOOR", LIFT_ROUTINE_PRIORITY_FLOOR, "routine aging lower bound; routine never outranks urgent blood"),
            ("URGENT_SETUP_MIN", args.urgent_setup_min if args.urgent_setup_min is not None else "same_as_T_FIXED", "urgent-specific setup override, if provided"),
            ("DEADLOCK_THRESHOLD_MIN", args.deadlock_threshold_min, "threshold for reporting local/global stalls; structural deadlock requires a wait-for cycle"),
            ("REPLICATIONS", metadata_reps, metadata_replication_label),
            ("SIM_HOURS", metadata_hours, "simulation horizon per replication for selected run mode"),
            ("WARMUP_HOURS", metadata_warmup, "warm-up per replication for selected run mode"),
            ("WORKERS", max(1, args.workers), "process workers; default capped at 2"),
            ("BASE_SEED", BASE_SEED, "same replication seed reused across alpha/c; separate RNG streams are paired"),
            ("WAIT_BAY_COUNT_PER_LEVEL", WAIT_BAY_COUNT, "safe waiting bays per level; one physical lift landing per level"),
            ("WAIT_BAY_CONNECTOR_MM", WAIT_BAY_CONNECTOR_MM, "provisional turnout length on the WAIT siding; confirm in CAD"),
            ("VEHICLE_OVERHANG_TOTAL_MM", VEHICLE_OVERHANG_TOTAL_MM, "currently 0 placeholder; cargo-box length is not the full vehicle envelope"),
            ("MAX_BLOCK_LENGTH_MM", MAX_BLOCK_LENGTH_MM, "resource discretization derived from provisional vehicle envelope plus safety gap"),
            ("CENTRAL_BYPASS_LENGTH_L1_MM", HEIGHT_MM - 2.0 * OUTER_RADIUS_MM, "from current outer tangent coordinates y=280..1720"),
            ("CENTRAL_BYPASS_LENGTH_L2_MM", HEIGHT_MM - 2.0 * INNER_RADIUS_MM, "from current inner tangent coordinates y=200..1800; confirm in CAD"),
            ("CENTRAL_BYPASS_TURN_MM", CENTRAL_BYPASS_TURN_MM, "provisional curved entry/exit connector path; confirm in CAD"),
            ("CENTRAL_BYPASS_POLICY", "two-way per-lane bypass; clockwise-only perimeter", "L1/L2 bypasses have independent direction locks; S3 crossovers preserve travel direction and WAIT is a separate siding"),
            ("LANE_CHANGE_POLICY", "S1/S2 side crossovers plus S3 central crossover per floor", "S1 and S2 connect perimeter L1/L2; S3 connects central bypass lanes and branches to WAIT"),
            ("IDLE_PARKING_POLICY", "one dedicated parking slot per vehicle per floor", "vehicles park on the floor where the batch ended; W-side parking is used only for ground-floor completion"),
            ("BATCH_QUEUE_POLICY", "separate DRUG and SPECIMEN FIFO queues", "dispatch any type when it reaches K or its oldest task reaches hold limit; an underfilled other type cannot block it"),
            ("URGENT_KPI_POLICY", "queue-wait SLA and end-to-end response are separate", "end-to-end response includes setup, travel and delivery service; P95 reported without assuming a clinical threshold"),
            ("BACKLOG_STABILITY_POLICY", "report post-warm-up queue slope and unfinished tasks", f"hard pass requires upper 95% CI of queue slope <= {BACKLOG_SLOPE_TOLERANCE:g} tasks/hour"),
            ("DEADLOCK_DIAGNOSTIC_POLICY", "wait-for resource cycle is structural deadlock", "local and global stalls are reported separately and are not automatically labeled deadlock"),
            ("LIFT_RESERVATION_POLICY", "reserve_lift_source_destination_and_destination_exit_connector_node", "before the vehicle leaves a safe bay, reserve the lift token, source/destination landings, and destination exit connector plus the first clear node"),
        ])
    print("TWO-LOOP MONORAIL — Dijkstra + Network-DES K=4 v4.9 (priority lift queue, two-way bypass interlocks, clockwise mainline, S3/WAIT siding)")
    print(f"Graph nodes={len(g.adj)}; directed edges={len(g.edges)}; logical unreachable pairs={len(unreachable)}")
    print(f"Footprint={WIDTH_MM:g} x {HEIGHT_MM:g} mm; outer R={OUTER_RADIUS_MM:g} mm; lane offset={LANE_OFFSET_MM:g} mm; inner R={INNER_RADIUS_MM:g} mm")
    print(f"Central bypass straight: L1={HEIGHT_MM - 2.0 * OUTER_RADIUS_MM:g} mm; L2={HEIGHT_MM - 2.0 * INNER_RADIUS_MM:g} mm (from current tangent coordinates); connector={CENTRAL_BYPASS_TURN_MM:g} mm (CAD provisional)")
    print(f"Prototype speed={VEHICLE_SPEED_M_MIN:g} m/min; scale factor={SCALE_FACTOR:g}; K fixed={K_FIXED}; test fleet c={C_CANDIDATES}")
    print(f"Vehicle envelope={VEHICLE_ENVELOPE_LENGTH_MM:g} mm (provisional); tail-clear time={VEHICLE_CLEARANCE_S:.2f} s; max block discretization={MAX_BLOCK_LENGTH_MM:g} mm")
    print(f"CPU workers={max(1, args.workers)}")

    if args.validate:
        validation_reps = 8
        validation_hours = 100.0
        validation_warmup = 10.0
        validation_jobs = []
        for alpha in ALPHAS:
            for c in C_CANDIDATES:
                for rep in range(validation_reps):
                    validation_jobs.append((
                        alpha, c, rep + 1, BASE_SEED + rep, validation_hours,
                        validation_warmup, args.max_wait_min, False,
                        args.urgent_setup_min, args.t_fixed_min,
                        args.deadlock_threshold_min, "preflight"
                    ))
        print(
            f"Preflight: {len(validation_jobs)} replications; "
            f"{validation_hours:g} h each; common seeds across alpha/c."
        )
        validation_rows = run_jobs(
            validation_jobs, g, station_nodes, T, args.workers, "preflight"
        )
        validation_rows.sort(
            key=lambda r: (r["alpha"], r["vehicles"], r["replication"])
        )
        write_des_outputs(validation_rows, outdir)
        failures = []
        for r in validation_rows:
            reasons = []
            if int(r.get("deadlock_events", 0)) > 0:
                reasons.append("deadlock")
            if int(r.get("global_stall_events", 0)) > 0 or int(r.get("global_stall_active_at_horizon", 0)) > 0:
                reasons.append("global_stall")
            if int(r.get("n_completed_total", 0)) <= 0:
                reasons.append("zero_completed")
            if int(r.get("resource_leaks", 0)) > 0:
                reasons.append("resource_leak:" + str(r.get("leaked_resource_examples", ""))[:60])
            if not math.isfinite(float(r.get("rho", math.nan))):
                reasons.append("rho_not_finite")
            if reasons:
                failures.append({
                    "alpha": r["alpha"], "vehicles": r["vehicles"],
                    "replication": r["replication"], "reasons": ";".join(reasons),
                    "global_stall_events": r.get("global_stall_events", 0),
                    "completed": r.get("n_completed_total", 0), "rho": r.get("rho"),
                    "resource_leaks": r.get("resource_leaks", 0)
                })
        if failures:
            example = failures[:12]
            raise RuntimeError(
                f"Preflight FAILED: {len(failures)}/{len(validation_rows)} replications failed "
                f"(deadlock/global stall/resource leak/zero completion/invalid rho). Examples: {example}"
            )
        print(
            f"Preflight PASSED: {len(validation_rows)} replications; "
            "zero deadlocks, zero global stalls, zero resource leaks, positive completions, finite rho."
        )
        print(f"Preflight outputs saved to: {outdir.resolve()}")
        return

    if args.policy_sweep:
        run_policy_sweep(g, station_nodes, T, outdir, args.sweep_reps,
                         args.sweep_hours, args.sweep_warmup_hours, args.workers,
                         args.deadlock_threshold_min)
        print(f"Outputs saved to: {outdir.resolve()}")
        return

    print("Example shortest routes (static/no occupied blocks):")
    for o, d in [("W", "A"), ("W", "B"), ("W", "C"), ("W", "D"), ("W", "E"), ("W", "F"),
                 ("A", "B"), ("B", "A"), ("C", "D"), ("D", "C"),
                 ("E", "F"), ("F", "E"), ("G", "H"), ("H", "G"),
                 ("A", "G"), ("H", "C")]:
        sec, nodes, edges = T[(station_nodes[o], station_nodes[d])]
        dist_mm = sum(e.length_mm for e in edges)
        print(f"  {o}->{d}: {sec/60:.3f} min; distance={dist_mm/1000:.3f} scaled-m; {compress_path(nodes)}")

    jobs = []
    total = len(ALPHAS) * len(C_CANDIDATES) * reps
    for alpha in ALPHAS:
        for c in C_CANDIDATES:
            for rep in range(reps):
                # Exactly paired by replication across alpha and vehicle counts.
                seed = BASE_SEED + rep
                jobs.append((alpha, c, rep + 1, seed, sim_hours, warmup_hours,
                             args.max_wait_min, False, args.urgent_setup_min,
                             args.t_fixed_min, args.deadlock_threshold_min, "main"))
    print(f"Running {total} network-DES replications, K={K_FIXED}, c={C_CANDIDATES}, alpha={ALPHAS} ...")
    rep_rows = run_jobs(jobs, g, station_nodes, T, args.workers, "main-DES")
    # Sort by alpha/c/replication for reproducible, easy-to-read CSV output.
    rep_rows.sort(key=lambda r: (r["alpha"], r["vehicles"], r["replication"]))
    write_des_outputs(rep_rows, outdir)
    print(f"Outputs saved to: {outdir.resolve()}")
    print("KPI note: queue-wait SLA is reported separately; urgent response mean/P95 includes setup, travel, and delivery service.")
    print("Unserved tasks include all post-warm-up arrivals not delivered by the simulation horizon.")
    print("Vehicle/route conclusion remains conditional on the provisional vehicle envelope, switches, lift, and speed calibration.")


if __name__ == "__main__":
    main()
