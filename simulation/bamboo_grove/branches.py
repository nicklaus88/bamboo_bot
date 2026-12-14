"""Low branches (v1 foliage scope): sparse thin branch stubs at culm nodes inside the sensor band.

Render / lidar geometry only (never colliders). Each branch is a short drooping tapered tube
that starts on the culm axis at a node and leaves the culm at `angle_from_culm_deg` to its
tangent. Successive branching nodes alternate sides (as bamboo branch complements do), with
jitter; several branches at one node spread around that side.

Centerline: q(t) = start + t*L*dir - droop*L*t^2 * z_hat, t in [0, 1]. The curve lies in the
plane spanned by dir and z_hat, so a constant binormal gives twist-free frames.

Clearance: each branch is checked (as a capsule chain) against every *other* culm of the clump
with the clump's min gap, and must keep its tip above the ground clearance. A clashing branch is
shortened by `shrink_factor` up to `shrink_attempts` times, then dropped. Branch-branch crossings
are not checked (real twigs interleave).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .config import BranchConfig
from .culm import CulmSpec
from .mesh import MeshData

Z = np.array([0.0, 0.0, 1.0])


@dataclass
class Branch:
    node_index: int
    node_s: float
    start: np.ndarray  # (3,) world position on the culm axis at the node
    direction: np.ndarray  # (3,) unit initial direction
    length: float
    base_diameter: float
    tip_diameter: float
    droop: float  # tip drop as a fraction of length
    adjustment: str = "none"

    def point(self, t):
        t = np.asarray(t, dtype=float)
        return self.start + (t * self.length)[..., None] * self.direction - (self.droop * self.length * t**2)[..., None] * Z

    def tangent(self, t):
        t = np.asarray(t, dtype=float)
        v = self.direction - (2 * self.droop * t)[..., None] * Z
        return v / np.linalg.norm(v, axis=-1, keepdims=True)

    def ground_truth(self) -> dict:
        return {
            "node_index": self.node_index,
            "node_s": self.node_s,
            "start": self.start.tolist(),
            "direction": self.direction.tolist(),
            "tip": self.point(1.0).tolist(),
            "length": self.length,
            "base_diameter": self.base_diameter,
            "tip_diameter": self.tip_diameter,
            "droop": self.droop,
            "adjustment": self.adjustment,
        }


def add_branches(culms: list[CulmSpec], index, offset: int, bc: BranchConfig, gap: float, rng: np.random.Generator) -> None:
    """Sample branches for every non-stump culm (in list order) and store them on `culm.branches`.

    `index` is a clump.ChainIndex of the final culm chains of the whole grove; culms[i] is entry offset + i.
    """
    from .clump import _clear, chain_box  # local import: clump imports this module

    for i, c in enumerate(culms):
        # Per-culm draws happen even for stumps so the stream doesn't depend on the stump coin.
        min_h = float(bc.min_height_m.sample(rng))
        side = float(rng.uniform(0.0, 360.0))
        c.branches = []
        if c.is_stump:
            continue
        self_id = offset + i
        z0 = c.base_position[2]
        heights = c.point(c.node_s)[:, 2] - z0 if c.node_s.size else np.empty(0)
        for k, (sn, h) in enumerate(zip(c.node_s, heights)):
            if h > bc.max_height_m:
                break
            # Draws for every node in the band, even ones without branches.
            has = rng.random() < bc.node_probability
            count = int(rng.integers(bc.count_min, bc.count_max + 1))
            side = (side + 180.0 + float(bc.side_jitter_deg.sample(rng))) % 360.0
            if h < min_h or not has:
                for _ in range(count):  # keep the stream fixed per branch slot
                    _draw_branch(bc, rng)
                continue
            N, B, T = (a[0] for a in c.frames(np.array([sn])))
            start = c.point(sn)
            for _ in range(count):
                ang, spread, length, d0, droop = _draw_branch(bc, rng)
                az = np.radians(side + spread)
                el = np.radians(ang)
                direction = np.cos(el) * T + np.sin(el) * (np.cos(az) * N + np.sin(az) * B)
                br = Branch(k, float(sn), start.copy(), direction, length, d0, d0 * bc.tip_diameter_fraction, droop)
                for attempt in range(bc.shrink_attempts + 1):
                    if _branch_ok(br, index, self_id, gap, z0, bc, _clear, chain_box):
                        if attempt:
                            br.adjustment = f"shortened:{attempt}"
                        c.branches.append(br)
                        break
                    br.length *= bc.shrink_factor


def _draw_branch(bc: BranchConfig, rng):
    """Fixed draw order per branch slot."""
    return (
        float(bc.angle_from_culm_deg.sample(rng)),
        float(bc.spread_deg.sample(rng)),
        float(bc.length_m.sample(rng)),
        float(bc.base_diameter_m.sample(rng)),
        float(bc.droop_fraction.sample(rng)),
    )


def _branch_ok(br: Branch, index, self_id, gap, z0, bc: BranchConfig, clear_fn, box_fn) -> bool:
    if br.point(1.0)[2] - z0 < bc.min_tip_height_m:
        return False
    t = np.linspace(0.0, 1.0, 4)
    p = br.point(t)
    chain = (p[:-1], p[1:], np.full(3, br.base_diameter / 2))
    return clear_fn(chain, index.near(box_fn(chain), gap, exclude=self_id), gap)


def build_branch_mesh(c: CulmSpec, bc: BranchConfig) -> MeshData | None:
    """All branches of one culm as one mesh, points relative to the culm base. None if no branches."""
    if not getattr(c, "branches", None):
        return None
    n, nr = bc.mesh_sides, bc.mesh_rings
    ang = 2 * np.pi * np.arange(n) / n
    t = np.linspace(0.0, 1.0, nr)
    pts, counts, idx = [], [], []
    off = 0
    for br in c.branches:
        b = np.cross(br.direction, Z)
        b /= np.linalg.norm(b)
        T = br.tangent(t)
        Nv = np.cross(b, T)
        Nv /= np.linalg.norm(Nv, axis=-1, keepdims=True)
        r = 0.5 * (br.base_diameter + t * (br.tip_diameter - br.base_diameter))
        ctr = br.point(t) - c.base_position
        ring = ctr[:, None, :] + r[:, None, None] * (np.cos(ang)[None, :, None] * Nv[:, None, :] + np.sin(ang)[None, :, None] * b[None, None, :])
        pts.append(ring.reshape(-1, 3))
        for k in range(nr - 1):
            a0, a1 = off + k * n, off + (k + 1) * n
            for j in range(n):
                j1 = (j + 1) % n
                counts.append(4)
                idx += [a0 + j, a0 + j1, a1 + j1, a1 + j]
        c0 = off + nr * n
        pts.append(np.stack([ctr[0], ctr[-1]]))
        for j in range(n):  # base cap (inside the culm), tip cap
            counts += [3, 3]
            idx += [c0, off + (j + 1) % n, off + j]
            idx += [c0 + 1, off + (nr - 1) * n + j, off + (nr - 1) * n + (j + 1) % n]
        off = c0 + 2
    return MeshData(
        points=np.concatenate(pts).astype(np.float32),
        face_vertex_counts=np.asarray(counts, dtype=np.int32),
        face_vertex_indices=np.asarray(idx, dtype=np.int32),
    )
