import math

import numpy as np
from scipy.special import fresnel

from ryxsim.roads.alignment import fit_alignment
from ryxsim.config import MAIN, SECONDARY
from ryxsim.roads.crosssection import build_superelevation, roll_angle
from ryxsim.roads.geometry import Arc, Spiral, hermite_param_poly3


def test_spiral_matches_fresnel():
    L, R = 80.0, 200.0
    A = math.sqrt(R * L)
    S, C = fresnel(L / (A * math.sqrt(math.pi)))
    x_ref, y_ref = A * math.sqrt(math.pi) * C, A * math.sqrt(math.pi) * S
    x, y, h = Spiral(0, 0, 0, 0, L, 0.0, 1 / R).end
    assert abs(x - x_ref) < 1e-9 and abs(y - y_ref) < 1e-9
    assert abs(h - L / (2 * R)) < 1e-12


def test_arc_closes_circle():
    R = 50.0
    x, y, h = Arc(0, 0, 0, 0, 2 * math.pi * R, 1 / R).end
    assert math.hypot(x, y) < 1e-9


def test_hermite_endpoints_and_headings():
    g = hermite_param_poly3(0, (0, 0), 0.0, (20, 15), math.pi / 2)
    x, y, h = g.end
    assert math.hypot(x - 20, y - 15) < 1e-9
    assert abs(((h - math.pi / 2) + math.pi) % (2 * math.pi) - math.pi) < 1e-9


def test_fitted_alignment_is_g1_g2_and_hits_end():
    t = np.linspace(0, 1, 200)
    pts = np.stack([800 * t, 250 * np.sin(3 * t)], 1)
    al = fit_alignment(pts, SECONDARY)
    g = al.ref.geoms
    for a, b in zip(g[:-1], g[1:]):
        xe, ye, he = a.end
        assert math.hypot(xe - b.x, ye - b.y) < 1e-9
        assert abs(he - b.hdg) < 1e-9
        assert abs(a.k_end - b.k_start) < 1e-9
    xe, ye, _ = g[-1].end
    assert math.hypot(xe - pts[-1, 0], ye - pts[-1, 1]) < 1e-3


def test_superelevation_sign_convention():
    # left curve (k > 0): road must fall to the left, i.e. negative roll in OpenDRIVE
    assert roll_angle(1 / 300, MAIN) < 0 < roll_angle(-1 / 300, MAIN)
