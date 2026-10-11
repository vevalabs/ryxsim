"""Gradient noise for terrain generators: 2-D Perlin, fBm and ridged multifractal."""
from __future__ import annotations

import numpy as np


class Perlin:
    def __init__(self, rng: np.random.Generator):
        p = rng.permutation(256)
        self.perm = np.concatenate([p, p]).astype(np.int64)
        ang = np.arange(8) * (np.pi / 4)
        self.grad = np.stack([np.cos(ang), np.sin(ang)], 1)

    def __call__(self, x, y):
        xi = np.floor(x).astype(np.int64)
        yi = np.floor(y).astype(np.int64)
        xf, yf = x - xi, y - yi
        xi &= 255
        yi &= 255
        P, G = self.perm, self.grad

        def dot(ix, iy, dx, dy):
            g = G[P[P[ix] + iy] & 7]
            return g[..., 0] * dx + g[..., 1] * dy

        def fade(t):
            return t * t * t * (t * (t * 6 - 15) + 10)

        u, v = fade(xf), fade(yf)
        n00 = dot(xi, yi, xf, yf)
        n10 = dot((xi + 1) & 255, yi, xf - 1, yf)
        n01 = dot(xi, (yi + 1) & 255, xf, yf - 1)
        n11 = dot((xi + 1) & 255, (yi + 1) & 255, xf - 1, yf - 1)
        nx0 = n00 + u * (n10 - n00)
        nx1 = n01 + u * (n11 - n01)
        return nx0 + v * (nx1 - nx0)


def fbm(noise, x, y, octaves=6, lacunarity=2.0, gain=0.5):
    amp, freq, tot, norm = 1.0, 1.0, 0.0, 0.0
    for o in range(octaves):
        tot = tot + amp * noise(x * freq + 17.3 * o, y * freq - 9.1 * o)
        norm += amp
        amp *= gain
        freq *= lacunarity
    return tot / norm


def ridged(noise, x, y, octaves=6, lacunarity=2.0, gain=0.5):
    amp, freq, tot, norm, weight = 1.0, 1.0, 0.0, 0.0, 1.0
    for o in range(octaves):
        n = 1.0 - np.abs(noise(x * freq + 3.7 * o, y * freq + 5.3 * o) * 1.4)
        n = n * n * weight
        weight = np.clip(n * 1.5, 0, 1)
        tot = tot + amp * n
        norm += amp
        amp *= gain
        freq *= lacunarity
    return tot / norm
