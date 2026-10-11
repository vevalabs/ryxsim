import math

import numpy as np
import pytest

from ryxsim.config import MAIN
from ryxsim.roads.crossings import CROSSING_CLEARANCE, check_crossings, find_crossings
from ryxsim.roads.crosssection import build_lane_sections, build_superelevation
from ryxsim.roads.geometry import Line, ReferenceLine
from ryxsim.roads.junctions import spread_bearings
from ryxsim.roads.model import Poly3Profile, Road

CHECK = "road crossings: clearance shortfall [m]"


def _straight(rid, x, y, hdg, z, start_node, end_node, length=200.0):
    ref = ReferenceLine([Line(0.0, x, y, hdg, length)])
    elev = Poly3Profile([(0.0, z, 0.0, 0.0, 0.0)])
    sections, _ = build_lane_sections(ref, elev, MAIN)
    return Road(rid, f"main_{rid}", MAIN, ref, elev, build_superelevation(ref, MAIN), sections,
                start_node=start_node, end_node=end_node)


def test_roads_crossing_outside_a_junction_need_vertical_clearance():
    flat = [_straight(1, 0, 100, 0.0, 50.0, 1, 2), _straight(2, 100, 0, math.pi / 2, 50.0, 3, 4)]
    [c] = find_crossings(flat, {})
    assert c.separation == pytest.approx(0.0, abs=1e-6) and c.lift_a == pytest.approx(CROSSING_CLEARANCE)
    assert check_crossings(flat, [])[CHECK]["failed"] == 1

    bridged = [flat[0], _straight(2, 100, 0, math.pi / 2, 50.0 + CROSSING_CLEARANCE + 0.1, 3, 4)]
    res = check_crossings(bridged, [])[CHECK]
    assert (res["checked"], res["failed"]) == (1, 0)


def test_roads_meeting_at_their_shared_node_do_not_cross():
    # both end at node 9 at (100, 100): the overlap there belongs to the junction
    roads = [_straight(1, 0, 100, 0.0, 50.0, 1, 9, 100.0), _straight(2, 100, 0, math.pi / 2, 50.0, 3, 9, 100.0)]
    assert find_crossings(roads, {9: (100.0, 100.0)}) == []


@pytest.mark.parametrize("bearings", [[92.9, -112.7, 77.4, 104.5], [0, 10], [170, -170], [0, 1, 2, 3],
                                      [179, -179, 178], [0, 120, 240]])
def test_spread_bearings_keeps_their_order_and_the_minimum_gap(bearings):
    b = [math.radians(v) for v in bearings]
    out = spread_bearings(b, math.radians(55))
    d = min(math.radians(55), 2 * math.pi / len(b) * 0.95)
    gaps = np.diff(sorted(out) + [min(out) + 2 * math.pi])
    assert gaps.min() >= d - 1e-9
    before, after = list(np.argsort(b)), list(np.argsort(out))
    k = after.index(before[0])
    assert after[k:] + after[:k] == before                             # same order around the node


@pytest.mark.slow
def test_crossing_roads_are_grade_separated(tmp_path):
    from ryxsim.config import Config
    from ryxsim.roads.pipeline import generate

    # seed 15: one crossing the routing could not avoid, separated in the design stage
    rep = generate(Config().updated(seed=15, export_previews=False, export_chrono=False), str(tmp_path),
                   log=lambda *a: None)
    res = rep["semantic"][CHECK]
    assert res["checked"] >= 1 and res["failed"] == 0
