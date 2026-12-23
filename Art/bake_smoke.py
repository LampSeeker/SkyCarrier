"""Simulates one explosion as a fluid and bakes it into an 8x8 flipbook with six-way lighting. Needs numpy only, about 3 minutes.

Art/Smoke_P.png: light arriving from the right, from above and from the camera in RGB, opacity in A.
Art/Smoke_N.png: light arriving from the left, from below and from behind in RGB, heat in A.
The material mixes the six by the real direction of the sun, so the smoke is shaded without being a volume.
"""
import struct
import sys
import zlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

N, FRAMES, STEPS = 128, 64, 2
F = np.float32
rng = np.random.default_rng(7)
pool = ThreadPoolExecutor(6)
axis = (np.arange(N, dtype=F) + 0.5) / N * 2 - 1
X, Y, Z = np.meshgrid(axis, axis, axis, indexing="ij")
grid = np.meshgrid(*[np.arange(N, dtype=F)] * 3, indexing="ij")
k = np.meshgrid(np.fft.fftfreq(N), np.fft.fftfreq(N), np.fft.rfftfreq(N), indexing="ij")
k = [q.astype(F) for q in k]
k2 = sum(q * q for q in k)
k2[0, 0, 0] = 1


def noise(scale, power):
    """Smooth random field with standard deviation 1; `scale` is the size of its largest lumps in cells."""
    f = np.fft.rfftn(rng.standard_normal((N, N, N)).astype(F))
    r = np.sqrt(k2) * scale
    out = np.fft.irfftn(f * np.where(r > 1, r, 1) ** -power * (r > 0.3), s=(N, N, N), axes=(0, 1, 2)).astype(F)
    return out / out.std()


def sample(field, p):
    i = [np.clip(q, 0, N - 1.001) for q in p]
    a = [q.astype(np.int32) for q in i]
    t = [q - b for q, b in zip(i, a)]
    flat, base = field.ravel(), (a[0] * N + a[1]) * N + a[2]
    x0 = flat[base] * (1 - t[2]) + flat[base + 1] * t[2]
    x1 = flat[base + N] * (1 - t[2]) + flat[base + N + 1] * t[2]
    y0 = flat[base + N * N] * (1 - t[2]) + flat[base + N * N + 1] * t[2]
    y1 = flat[base + N * N + N] * (1 - t[2]) + flat[base + N * N + N + 1] * t[2]
    return (x0 * (1 - t[1]) + x1 * t[1]) * (1 - t[0]) + (y0 * (1 - t[1]) + y1 * t[1]) * t[0]


def advect(fields, vel):
    """MacCormack: carries the fields along and gives back most of the detail that plain advection blurs."""
    back = [g - v for g, v in zip(grid, vel)]
    ahead = [g + v for g, v in zip(grid, vel)]

    def one(f):
        g = sample(f, back)
        fixed = g + 0.5 * (f - sample(g, ahead))
        near = 0.35 * np.abs(g) + 0.02  # keeps the correction from overshooting
        return np.clip(fixed, g - near, g + near)
    return list(pool.map(one, fields))


def project(vel, source):
    """Leaves only as much divergence as the source asks for."""
    f = list(pool.map(np.fft.rfftn, vel))
    want = np.fft.rfftn(source) / (2j * np.pi)
    div = (sum(q * g for q, g in zip(k, f)) - want) / k2
    div[0, 0, 0] = 0
    return list(pool.map(lambda i: np.fft.irfftn(f[i] - k[i] * div, s=(N, N, N), axes=(0, 1, 2)).astype(F), range(3)))


def curl_push(vel, strength):
    """Vorticity confinement, keeps the billows rolling."""
    d = lambda f, a: (np.roll(f, -1, a) - np.roll(f, 1, a)) * 0.5
    u, v, w = vel
    c = [d(w, 1) - d(v, 2), d(u, 2) - d(w, 0), d(v, 0) - d(u, 1)]
    m = np.sqrt(sum(q * q for q in c))
    g = [d(m, a) for a in range(3)]
    s = np.sqrt(sum(q * q for q in g)) + 1e-5
    g = [q / s for q in g]
    return [u + strength * (g[1] * c[2] - g[2] * c[1]), v + strength * (g[2] * c[0] - g[0] * c[2]), w + strength * (g[0] * c[1] - g[1] * c[0])]


def crisp(f, amount):
    """Gives back the edges that being carried along wears off."""
    around = sum(np.roll(f, d, a) for a in range(3) for d in (-1, 1)) / 6
    return f + np.clip(amount * (f - around), -0.06 * f, 0.06 * f)


def picture(density, heat):
    """Orthographic view along -Y (the camera sits at +Y), 6 light directions, coverage and heat."""
    absorb = 0.13
    def reach(a, forward):
        q = density if forward else np.flip(density, a)
        s = np.cumsum(q, a) - q * 0.5
        s = np.exp(-absorb * 0.75 * (s if forward else np.flip(s, a)))
        return 0.88 * s + 0.12 * s ** 0.25  # a little light scatters further in
    # reach(a, False) is light arriving from the + end of the axis
    lights = [reach(0, False), reach(2, False), reach(1, False), reach(0, True), reach(2, True), reach(1, True)]
    q = np.flip(density, 1)
    seen = np.exp(-absorb * (np.cumsum(q, 1) - q))
    part = np.flip(seen * (1 - np.exp(-absorb * q)), 1)
    alpha = part.sum(1)
    lit = [(l * part).sum(1) / np.maximum(alpha, 1e-4) for l in lights]
    hot = (np.clip(heat, 0, 1) ** 1.5 * part).sum(1) / np.maximum(alpha, 1e-4)
    return [np.flipud(q.T) for q in (*lit, alpha, hot)]  # rows run downwards


def png(path, rgba):
    h, w, _ = rgba.shape
    raw = np.concatenate([np.zeros((h, 1), np.uint8), rgba.reshape(h, -1)], 1).tobytes()
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


lumps, fine = noise(26, 2.6), noise(9, 2.2)
r = np.sqrt(X * X + Y * Y + Z * Z) + 1e-4
ball = np.clip((0.29 + 0.065 * lumps + 0.025 * fine - r) / 0.05, 0, 1)
density, heat = ball * (1.5 + 0.35 * fine), ball * 1.25
gust = [noise(30, 2.4) for _ in range(3)]
vel = [q / r * ball * (1.9 + 1.2 * lumps) + 0.7 * ball * g for q, g in zip((X, Y, Z), gust)]
sheets = [np.zeros((8 * N, 8 * N, 4), np.uint8) for _ in range(2)]
edge = np.clip((1 - np.maximum(np.abs(X[:, 0, :]), np.abs(Z[:, 0, :]))) / 0.12, 0, 1)
edge = np.flipud((edge * edge * (3 - 2 * edge)).T)
for frame in range(FRAMES):
    out = picture(density, heat)
    out[6] = out[6] * edge
    row, col = divmod(frame, 8)
    for sheet, channels in zip(sheets, ((0, 1, 2, 6), (3, 4, 5, 7))):
        sheet[row * N:(row + 1) * N, col * N:(col + 1) * N] = np.stack([np.clip(out[c], 0, 1) * 255 + 0.5 for c in channels], -1).astype(np.uint8)
    t = frame / FRAMES
    for _ in range(STEPS if frame < 24 else 1):
        source = ball * 0 + np.clip(heat, 0, 1) * 0.075 * np.exp(-t * 9)  # burning gas expands
        vel = curl_push(vel, 0.5 if frame < 24 else 0.2)
        vel[2] += 0.012 * heat
        vel = project(vel, source)
        density, heat, *vel = advect([density, heat, *vel], vel)
        vel = [v * (0.99 if frame < 20 else 0.955) for v in vel]
        heat = np.maximum(heat * 0.965 - 0.006, 0)
        density = np.maximum(crisp(density, 0.2 if frame < 24 else 0.05) * (0.996 if frame < 24 else 0.985) - 0.002, 0)
    if frame % 8 == 0:
        print(frame, "mass %.0f speed %.2f heat %.2f" % (density.sum(), max(np.abs(v).max() for v in vel), heat.max()), flush=True)
here = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent
png(here / "Smoke_P.png", sheets[0])
png(here / "Smoke_N.png", sheets[1])
