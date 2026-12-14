"""Build a whole grove: layout sites -> clumps (sampled independently) -> global leans -> branches.

Determinism: layout rng = SeedSequence(seed, spawn_key=(0,)); each clump's rng =
SeedSequence(seed, spawn_key=(1, row, col)), so a clump's own draws depend only on (seed, row, col).
Leans and branches also depend on neighbors (clearance), which is intended.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .clump import ClumpSpec, assign_leans, grow_branches, sample_clump
from .config import Config
from .layout import ClumpSite, FlatGround, make_layout


@dataclass
class GroveSpec:
    seed: int
    sites: list[ClumpSite]
    clumps: list[ClumpSpec]  # one per present site, same order as present sites


def build_grove(cfg: Config, seed: int, rows: int | None = None, ground=None) -> GroveSpec:
    if cfg.layout is None:
        raise ValueError("config has no layout section")
    ground = ground or FlatGround(0.0)
    layout = make_layout(cfg.layout, rows)
    sites = layout.sites(np.random.default_rng(np.random.SeedSequence(seed, spawn_key=(0,))))
    if rows is not None:
        sites = [s for s in sites if s.row < rows]

    clumps = []
    for s in sites:
        if not s.present:
            continue
        rng = np.random.default_rng(np.random.SeedSequence(seed, spawn_key=(1, s.row, s.col)))
        cl = sample_clump(cfg, rng, s.xy, s.clump_id, ground)
        cl.extra.update(s.ground_truth())
        clumps.append(cl)

    check_base_separation(clumps, cfg.clump.min_gap_m)
    index = assign_leans(clumps, cfg)
    grow_branches(clumps, index, cfg)
    return GroveSpec(seed, sites, clumps)


def check_base_separation(clumps: list[ClumpSpec], gap: float) -> None:
    """Culm bases of different clumps must keep the min gap (then upright culms are clear grove-wide)."""
    xy, rc, owner = [], [], []
    for k, cl in enumerate(clumps):
        for c in cl.culms:
            xy.append(c.base_position[:2])
            rc.append(0.5 * c.base_diameter * (1.0 + c.node_ring_amplitude))
            owner.append(k)
    if not xy:
        return
    xy, rc, owner = np.asarray(xy), np.asarray(rc), np.asarray(owner)
    d = np.linalg.norm(xy[:, None] - xy[None], axis=-1)
    bad = (owner[:, None] != owner[None]) & (d < rc[:, None] + rc[None] + gap)
    if bad.any():
        i, j = np.argwhere(bad)[0]
        raise ValueError(
            f"culm bases of {clumps[owner[i]].clump_id} and {clumps[owner[j]].clump_id} are closer than "
            f"min_gap_m: spacing too tight for the footprint radius + jitter/waviness in the config"
        )
