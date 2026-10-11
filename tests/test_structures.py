from types import SimpleNamespace

import numpy as np

from ryxsim.config import MAIN, DesignConfig
from ryxsim.roads.conform import BRIDGE_FILL, keep_structure_budget
from ryxsim.roads.geometry import Line, ReferenceLine
from ryxsim.roads.model import Poly3Profile, Road


def flat_road(rid, ground):
    """1 km road at z = 0 over ground heights `ground(s)` sampled every 5 m."""
    r = Road(rid, f"r{rid}", MAIN, ReferenceLine([Line(0.0, 0.0, 100.0 * rid, 0.0, 1000.0)]),
             Poly3Profile([(0.0, 0.0, 0.0, 0.0, 0.0)]))
    s = np.arange(0.0, 1000.0 + 1e-6, 5.0)
    return r, SimpleNamespace(ground_s=s, ground_z=ground(s))


def test_structure_budget_keeps_the_most_needed_and_cuts_bridges_back_to_water():
    valley = lambda s: np.where((s > 100) & (s < 300), -2 * BRIDGE_FILL, 0.0)      # 200 m, fill 18 m
    hill = lambda s: np.where((s > 500) & (s < 700), 30.0, 0.0)                   # 200 m, cut 30 m
    low = lambda s: np.where((s > 100) & (s < 400), -1.2 * BRIDGE_FILL, 0.0)      # 300 m with a river in it
    (a, pa), (b, pb), (c, pc) = flat_road(1, lambda s: valley(s) + hill(s)), flat_road(2, hill), flat_road(3, low)
    a.bridges, a.tunnels = [(100.0, 300.0)], [(500.0, 700.0)]
    b.tunnels = [(500.0, 700.0)]
    c.bridges = [(100.0, 400.0)]
    required = {1: [], 2: [], 3: [(240.0, 260.0)]}                                # the river under road 3
    cfg = SimpleNamespace(design=DesignConfig(structure_budget=0.15))
    # budget 450 m: road 1's valley bridge (need 2.0) and a tunnel (need 1.36) fit; the other tunnel and
    # road 3's low viaduct (need 1.2, 280 m beyond the river) do not
    keep_structure_budget([a, b, c], {1: pa, 2: pb, 3: pc}, required, cfg)
    assert a.bridges == [(100.0, 300.0)] and a.tunnels == [(500.0, 700.0)]
    assert b.tunnels == []
    assert c.bridges == [(240.0, 260.0)]                                          # cut back to the river


def test_a_road_on_gentle_ground_has_two_lanes_each_way_over_its_whole_length():
    from ryxsim.config import SECONDARY
    from ryxsim.roads.crosssection import build_lane_sections, dual_road

    ref = ReferenceLine([Line(0.0, 0.0, 0.0, 0.0, 1500.0)])
    gentle, steep = (lambda v: (lambda x, y: np.full_like(x, v)))(0.03), (lambda x, y: np.full_like(x, 0.12))
    assert dual_road(ref, gentle, MAIN) and not dual_road(ref, steep, MAIN) and not dual_road(ref, gentle, SECONDARY)

    # a steady 6 % climb would get a climbing lane; a 2-2 road has none and no tapers, up to its ends
    elev = Poly3Profile([(0.0, 0.0, 0.06, 0.0, 0.0)])
    secs, info = build_lane_sections(ref, elev, MAIN, True)
    assert info["dual"] == [(0.0, 1500.0)] and info["climbing_right"] == info["climbing_left"] == []
    driving = lambda sec, side: [ln for ln in getattr(sec, side) if ln.type == "driving"]
    for sec in secs:
        for side in ("left", "right"):
            assert [ln.role for ln in driving(sec, side)] == ["driving", "dual"]
            assert all(abs(float(ln.width(0.0)) - MAIN.lane_width) < 1e-9 for ln in driving(sec, side))
    secs, info = build_lane_sections(ref, elev, MAIN, False)
    assert info["climbing_right"] and info["dual"] == []


def test_lane_layout_leaves_no_short_stretch():
    from ryxsim.roads.crosssection import MIN_LAYOUT_RUN, lane_layout

    def kinds(lay):
        return [(round(b - a), f"{1 + left}-{1 + right}") for a, b, left, right in lay]

    # climbing lanes on opposite sides 10 m apart switch directly (the gap joins the longer one); extra lanes
    # keep MIN_LAYOUT_RUN off the road ends
    assert kinds(lane_layout(2000.0, [(800.0, 1250.0)], [(1260.0, 1900.0)])) == \
        [(800, "1-1"), (460, "1-2"), (440, "2-1"), (300, "1-1")]
    # a scrap of climbing lane left by the end clearance goes, rather than handing its stretch to the other side
    assert kinds(lane_layout(2000.0, [(90.0, 380.0)], [(380.0, 1000.0)])) == \
        [(380, "1-1"), (620, "2-1"), (1000, "1-1")]
    assert kinds(lane_layout(700.0, [], [(90.0, 375.0)])) == [(700, "1-1")]
    # a short gap between two 2-2 stretches is closed; a long one stays
    two = lambda gap: [(90.0, 700.0), (700.0 + gap, 2100.0)]
    assert kinds(lane_layout(2200.0, two(150.0), two(150.0))) == [(300, "1-1"), (1600, "2-2"), (300, "1-1")]
    assert len(lane_layout(2200.0, two(350.0), two(350.0))) == 5
    lay = lane_layout(3000.0, [(100.0, 900.0), (1000.0, 1100.0)], [(850.0, 1400.0), (1450.0, 2900.0)])
    assert all(b - a >= MIN_LAYOUT_RUN for a, b, *_ in lay)
