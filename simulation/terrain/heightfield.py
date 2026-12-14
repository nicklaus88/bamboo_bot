"""Deterministic heightfield: low-amplitude undulation + optional aisle tire ruts, sampled on a regular grid.

Grid: vertices at integer multiples of grid.resolution_m in the grove frame (x across rows, y along rows,
z up). Snapping to a global lattice means the same seed gives the same height at the same (x, y) whatever
the extent, so enlarging the margin never changes the ground under the grove.

Undulation: per octave, a sum of `waves_per_octave` random plane waves (random direction, phase and
jittered wavelength), scaled so the octave's standard deviation is rms_m. Smooth, isotropic, evaluable
anywhere, no lattice artifacts.

Determinism: octave k draws from SeedSequence(seed, spawn_key=(STREAM, 0, k)) in the order
(directions, wavelengths, phases); rut k draws from SeedSequence(seed, spawn_key=(STREAM, 1, k)) in the
order (depth wavelength, depth phase, wander wavelength, wander phase). STREAM keeps terrain draws
independent of the grove's streams for the same seed. Adding an octave or a rut never changes the others.

Heights are stored as float32, exactly as written to USD, and HeightfieldGround interpolates those.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .config import TerrainConfig

STREAM = 7  # spawn_key prefix for all terrain draws (grove uses 0 and 1)


@dataclass
class Rut:
    x_center_m: float  # nominal centerline x
    depth_m: float
    half_width_m: float
    depth_variation: float
    depth_wavelength_m: float
    depth_phase: float
    wander_m: float
    wander_wavelength_m: float
    wander_phase: float

    def center_x(self, y):
        return self.x_center_m + self.wander_m * np.sin(2 * np.pi * y / self.wander_wavelength_m + self.wander_phase)

    def dz(self, x, y):
        d = np.abs(x - self.center_x(y))
        depth = self.depth_m * (1.0 + self.depth_variation * np.sin(2 * np.pi * y / self.depth_wavelength_m + self.depth_phase))
        prof = np.where(d < self.half_width_m, 0.5 * (1.0 + np.cos(np.pi * np.minimum(d / self.half_width_m, 1.0))), 0.0)
        return -depth * prof

    def as_dict(self) -> dict:
        return {k: float(v) for k, v in self.__dict__.items()}


@dataclass
class Heightfield:
    seed: int
    resolution_m: float
    ix0: int  # x of vertex column 0 = ix0 * resolution
    iy0: int
    z: np.ndarray  # (ny, nx) float32, row j = y index, column i = x index
    ruts: list[Rut] = field(default_factory=list)

    @property
    def shape(self) -> tuple[int, int]:
        return self.z.shape

    @property
    def xs(self) -> np.ndarray:
        return (self.ix0 + np.arange(self.z.shape[1])) * self.resolution_m

    @property
    def ys(self) -> np.ndarray:
        return (self.iy0 + np.arange(self.z.shape[0])) * self.resolution_m

    @property
    def extent(self) -> tuple[float, float, float, float]:
        xs, ys = self.xs, self.ys
        return float(xs[0]), float(xs[-1]), float(ys[0]), float(ys[-1])

    @property
    def triangle_count(self) -> int:
        ny, nx = self.z.shape
        return 2 * (nx - 1) * (ny - 1)

    def ground(self, method: str = "triangle") -> "HeightfieldGround":
        return HeightfieldGround(self.xs, self.ys, self.z, method)


def snap_extent(extent, res: float) -> tuple[int, int, int, int]:
    """Lattice indices (ix0, ix1, iy0, iy1) of the smallest grid-aligned box containing extent."""
    x0, x1, y0, y1 = extent
    eps = 1e-9
    return (int(np.floor(x0 / res + eps)), int(np.ceil(x1 / res - eps)),
            int(np.floor(y0 / res + eps)), int(np.ceil(y1 / res - eps)))


def build_heightfield(cfg: TerrainConfig, seed: int, extent, aisles_x: list[float]) -> Heightfield:
    res = cfg.grid.resolution_m
    ix0, ix1, iy0, iy1 = snap_extent(extent, res)
    nx, ny = ix1 - ix0 + 1, iy1 - iy0 + 1
    tris = 2 * (nx - 1) * (ny - 1)
    if tris > cfg.grid.max_triangles:
        raise ValueError(f"{tris:,} triangles exceeds grid.max_triangles ({cfg.grid.max_triangles:,}); "
                         "raise resolution_m or shrink the extent")
    x = (ix0 + np.arange(nx)) * res
    y = (iy0 + np.arange(ny)) * res
    X, Y = np.meshgrid(x, y)  # (ny, nx)

    z = np.full(X.shape, cfg.base_height_m, dtype=float)
    z += undulation(cfg, seed, X, Y)
    ruts = make_ruts(cfg, seed, aisles_x)
    if ruts:
        z += np.minimum.reduce([r.dz(X, Y) for r in ruts])  # overlapping ruts do not stack
    return Heightfield(seed, res, ix0, iy0, z.astype(np.float32), ruts)


def undulation(cfg: TerrainConfig, seed: int, X, Y) -> np.ndarray:
    u = cfg.undulation
    out = np.zeros(np.shape(X))
    K = u.waves_per_octave
    for k, o in enumerate(u.octaves):
        rng = np.random.default_rng(np.random.SeedSequence(seed, spawn_key=(STREAM, 0, k)))
        theta = rng.uniform(0.0, 2 * np.pi, K)
        lam = o.wavelength_m * rng.uniform(1.0 - u.wavelength_jitter, 1.0 + u.wavelength_jitter, K)
        phase = rng.uniform(0.0, 2 * np.pi, K)
        amp = o.rms_m * np.sqrt(2.0 / K)  # each cos has variance 1/2 -> octave std = rms_m
        for th, lm, ph in zip(theta, lam, phase):
            out += amp * np.cos(2 * np.pi / lm * (np.cos(th) * X + np.sin(th) * Y) + ph)
    return out


def make_ruts(cfg: TerrainConfig, seed: int, aisles_x: list[float]) -> list[Rut]:
    r = cfg.ruts
    if not r.enabled:
        return []
    out = []
    for a, xa in enumerate(aisles_x):
        for s, side in enumerate((-1.0, 1.0)):
            rng = np.random.default_rng(np.random.SeedSequence(seed, spawn_key=(STREAM, 1, 2 * a + s)))
            dl = float(r.depth_variation_wavelength_m.sample(rng))
            dp = float(rng.uniform(0.0, 2 * np.pi))
            wl = float(r.wander_wavelength_m.sample(rng))
            wp = float(rng.uniform(0.0, 2 * np.pi))
            out.append(Rut(xa + side * 0.5 * r.track_width_m, r.depth_m, r.half_width_m, r.depth_variation,
                           dl, dp, r.wander_m, wl, wp))
    return out


class HeightfieldGround:
    """Ground-height hook (x, y) -> z with the same signature as bamboo_grove.layout.FlatGround.

    Interpolates the stored float32 vertex heights (exactly the mesh's z values):
      method="triangle" (default): piecewise-linear on the mesh's own triangles (diagonal from vertex
        (i, j) to (i+1, j+1)); identical to the rendered and PhysX collision surface.
      method="bilinear": bilinear in each grid cell; equal to the mesh at vertices and along cell edges,
        differs inside a cell by at most |z00 + z11 - z10 - z01| / 4 (sub-mm for the default config).
    Accepts scalars (returns float) or arrays (returns ndarray). Points outside the grid raise ValueError.
    """

    def __init__(self, xs, ys, z, method: str = "triangle", tol: float = 1e-6):
        if method not in ("triangle", "bilinear"):
            raise ValueError("method must be triangle or bilinear")
        self.xs = np.asarray(xs, dtype=float)
        self.ys = np.asarray(ys, dtype=float)
        self.z = np.asarray(z, dtype=np.float32).astype(float)
        self.method = method
        self.tol = tol
        self.x0, self.y0 = self.xs[0], self.ys[0]
        self.dx = (self.xs[-1] - self.xs[0]) / (len(self.xs) - 1)
        self.dy = (self.ys[-1] - self.ys[0]) / (len(self.ys) - 1)

    @classmethod
    def from_usd(cls, path, method: str = "triangle") -> "HeightfieldGround":
        """Rebuild from a written ground.usd (reads /Ground/Mesh points and the grid shape attribute)."""
        from pxr import Usd

        stage = Usd.Stage.Open(str(path))
        root = stage.GetPrimAtPath("/Ground")
        nx, ny = root.GetAttribute("terrain:grid_shape").Get()
        pts = np.asarray(stage.GetPrimAtPath("/Ground/Mesh").GetAttribute("points").Get(), dtype=np.float32)
        pts = pts.reshape(ny, nx, 3)
        res = root.GetAttribute("terrain:grid_resolution_m").Get()
        ix0, iy0 = root.GetAttribute("terrain:grid_origin_index").Get()
        return cls((ix0 + np.arange(nx)) * res, (iy0 + np.arange(ny)) * res, pts[:, :, 2], method)

    def __call__(self, x, y):
        scalar = np.ndim(x) == 0 and np.ndim(y) == 0
        x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
        if (np.any(x < self.xs[0] - self.tol) or np.any(x > self.xs[-1] + self.tol)
                or np.any(y < self.ys[0] - self.tol) or np.any(y > self.ys[-1] + self.tol)):
            raise ValueError(f"point outside terrain extent x[{self.xs[0]}, {self.xs[-1]}] y[{self.ys[0]}, {self.ys[-1]}]")
        fx = np.clip((x - self.x0) / self.dx, 0.0, len(self.xs) - 1)
        fy = np.clip((y - self.y0) / self.dy, 0.0, len(self.ys) - 1)
        i = np.minimum(np.floor(fx).astype(int), len(self.xs) - 2)
        j = np.minimum(np.floor(fy).astype(int), len(self.ys) - 2)
        u, v = fx - i, fy - j
        z00, z10 = self.z[j, i], self.z[j, i + 1]
        z01, z11 = self.z[j + 1, i], self.z[j + 1, i + 1]
        if self.method == "bilinear":
            out = (z00 * (1 - u) * (1 - v) + z10 * u * (1 - v) + z01 * (1 - u) * v + z11 * u * v)
        else:
            lower = u >= v  # triangle (00, 10, 11); else (00, 11, 01)
            out = np.where(lower, z00 + u * (z10 - z00) + v * (z11 - z10), z00 + v * (z01 - z00) + u * (z11 - z01))
        return float(out) if scalar else out
