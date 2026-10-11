import numpy as np

from ryxsim.config import MAIN
from ryxsim.roads.geometry import Line, ReferenceLine
from ryxsim.roads.profile import design_profile
from ryxsim.terraform import Terrain


def _terrain():
    n = 401
    x = np.arange(n) * 5.0
    X, Y = np.meshgrid(x, x)
    h = 300 + 60 * np.sin(X / 300.0) + 0.12 * X       # steeper than the main-road limit
    return Terrain(h=h, cell=5.0, water=np.zeros_like(h, bool), cover=np.zeros_like(h, np.int8))


def test_profile_respects_grade_and_is_c1():
    T = _terrain()
    ref = ReferenceLine([Line(0, 50, 1000, 0.0, 1800)])
    z0 = float(T.height(50, 1000))
    pr = design_profile(ref, T, MAIN, z0, None, True, False)
    s = np.linspace(0, ref.length, 3000)
    g = pr.profile.deriv(s)
    assert np.max(np.abs(g)) <= MAIN.g_max + 1e-6
    assert abs(pr.profile.eval(0.0) - z0) < 1e-9
    assert np.max(np.abs(g[:5])) <= 0.025 + 1e-9                  # junction plateau
    recs = pr.profile.records
    for a, b in zip(recs[:-1], recs[1:]):
        ds = b[0] - a[0]
        za = a[1] + a[2] * ds + a[3] * ds ** 2 + a[4] * ds ** 3
        ga = a[2] + 2 * a[3] * ds + 3 * a[4] * ds ** 2
        assert abs(za - b[1]) < 1e-6 and abs(ga - b[2]) < 1e-9
