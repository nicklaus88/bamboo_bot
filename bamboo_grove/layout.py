"""Planting layout: where clumps go. "Generated grid" and "loaded from file" are interchangeable sources.

Grove frame: Z up, rows run along +Y; row r sits at x = r * between_row_spacing. Along a row, clump c
sits at y = sum of c in-row gaps, each gap drawn from the in_row_spacing distribution. The origin is
the planting point of row 0, column 0. The row heading and lat/lon/alt only map this frame to the world (metadata); geometry never depends on them.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
from pathlib import Path
from typing import Protocol

import numpy as np

from .config import LayoutConfig


@dataclass
class ClumpSite:
    row: int
    col: int
    ideal_xy: np.ndarray  # (2,) planting point (sampled in-row gaps) before jitter/waviness
    xy: np.ndarray  # (2,) actual clump center
    present: bool = True
    extra: dict = field(default_factory=dict)

    @property
    def clump_id(self) -> str:
        return f"Clump_r{self.row:02d}_c{self.col:02d}"

    def ground_truth(self) -> dict:
        return {
            "row": self.row,
            "col": self.col,
            "ideal_xy": self.ideal_xy.tolist(),
            "site_xy": self.xy.tolist(),
            "present": self.present,
            **self.extra,
        }


class LayoutSource(Protocol):
    def sites(self, rng: np.random.Generator) -> list[ClumpSite]: ...


class FlatGround:
    """Ground-height hook (x, y) -> z. Terrain work can supply any callable with this signature."""

    def __init__(self, z: float = 0.0):
        self.z = float(z)

    def __call__(self, x: float, y: float) -> float:
        return self.z


@dataclass
class GridLayout:
    cfg: LayoutConfig
    rows: int | None = None  # override cfg.rows (e.g. generate one row first)

    def sites(self, rng: np.random.Generator) -> list[ClumpSite]:
        c = self.cfg
        n_rows = c.rows if self.rows is None else self.rows
        out = []
        for r in range(n_rows):
            # Per-row waviness draws come first, then per-site draws in column order (fixed draw order).
            amp = float(c.waviness_amplitude_m.sample(rng))
            phase = float(np.radians(c.waviness_phase_deg.sample(rng)))
            gaps = np.atleast_1d(c.in_row_spacing_m.sample(rng, c.cols - 1)) if c.cols > 1 else np.empty(0)
            ys = np.concatenate([[0.0], np.cumsum(gaps)])
            for col in range(c.cols):
                ideal = np.array([r * c.between_row_spacing_m, ys[col]])
                sd, cap = np.asarray(c.jitter_sd_m), np.asarray(c.jitter_max_m)
                jit = np.clip(rng.normal(0.0, 1.0, 2) * sd, -cap, cap)  # (across x, along y)
                missing = rng.random() < c.missing_rate  # always drawn
                wave = amp * np.sin(2 * np.pi * ideal[1] / c.waviness_wavelength_m + phase)
                xy = ideal + jit + np.array([wave, 0.0])
                out.append(
                    ClumpSite(
                        r, col, ideal, xy, not missing,
                        {"jitter_xy": jit.tolist(), "waviness_x": float(wave), "row_waviness_amplitude": amp,
                         "gap_before_m": float(gaps[col - 1]) if col else None},
                    )
                )
        return out


@dataclass
class CsvLayout:
    """Surveyed clump positions. CSV columns: row,col,x,y[,present] (grove frame, meters).
    ideal_xy = xy (no imperfections are added to measured positions)."""

    path: str | Path

    def sites(self, rng: np.random.Generator) -> list[ClumpSite]:
        out = []
        with open(self.path, newline="") as f:
            for rec in csv.DictReader(f):
                xy = np.array([float(rec["x"]), float(rec["y"])])
                present = str(rec.get("present", "1")).strip().lower() not in ("0", "false", "no")
                out.append(ClumpSite(int(rec["row"]), int(rec["col"]), xy.copy(), xy, present, {"source": "csv"}))
        out.sort(key=lambda s: (s.row, s.col))
        return out


def make_layout(cfg: LayoutConfig, rows: int | None = None) -> LayoutSource:
    if cfg.source == "csv":
        return CsvLayout(cfg.csv_path)
    return GridLayout(cfg, rows)
