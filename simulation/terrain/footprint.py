"""Grove footprint -> terrain extent, and aisle positions, from the grove config's layout section.

Only `layout` (and `clump.footprint_radius_m.max`) of the grove YAML is read, as raw YAML, so the terrain
does not depend on the rest of the grove config. Grove frame: rows run along +Y, row r at
x = r * between_row_spacing_m, clump c of a row at y = sum of c in-row gaps (>= 0).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from bamboo_grove.distributions import parse_dist


@dataclass(frozen=True)
class GroveFootprint:
    rows: int
    cols: int
    between_row_spacing_m: float
    max_in_row_gap_m: float
    reach_x_m: float  # max |clump base offset| from the ideal row line, across (jitter + waviness + clump radius)
    reach_y_m: float  # same, along the row (jitter + clump radius)

    @property
    def planting_extent(self) -> tuple[float, float, float, float]:
        """Bounding box of every possible ideal planting point: (cols - 1) gaps, each at most the max gap."""
        return (0.0, (self.rows - 1) * self.between_row_spacing_m, 0.0, (self.cols - 1) * self.max_in_row_gap_m)

    @property
    def extent(self) -> tuple[float, float, float, float]:
        """Bounding box of every possible culm base (planting extent + reach)."""
        x0, x1, y0, y1 = self.planting_extent
        return (x0 - self.reach_x_m, x1 + self.reach_x_m, y0 - self.reach_y_m, y1 + self.reach_y_m)

    def aisle_x(self, include_outer: bool) -> list[float]:
        """Aisle centerlines, midway between rows (plus one spacing outside the first/last row)."""
        r0, r1 = (-1, self.rows) if include_outer else (0, self.rows - 1)
        return [(r + 0.5) * self.between_row_spacing_m for r in range(r0, r1)]


def load_grove_footprint(path: str | Path) -> GroveFootprint:
    raw = yaml.safe_load(Path(path).read_text())
    lay = raw["layout"]
    if lay.get("source", "grid") != "grid":
        raise ValueError("grove layout source is not 'grid'; give footprint.extent_m explicitly")
    g = lay["grid"]
    j = lay["jitter"]
    wave_max = parse_dist(lay["waviness"]["amplitude_m"], "layout.waviness.amplitude_m").bounds()[1]
    radius_max = float(raw["clump"]["footprint_radius_m"]["max"])
    gap_max = parse_dist(g["in_row_spacing_m"], "layout.grid.in_row_spacing_m").bounds()[1]
    if not np.isfinite(gap_max) or not np.isfinite(wave_max):
        raise ValueError("grove in-row spacing / waviness distributions must be bounded to derive an extent")
    return GroveFootprint(
        rows=int(g["rows"]),
        cols=int(g["cols"]),
        between_row_spacing_m=float(g["between_row_spacing_m"]),
        max_in_row_gap_m=float(gap_max),
        reach_x_m=float(j["across_max_m"]) + float(wave_max) + radius_max,
        reach_y_m=float(j["along_max_m"]) + radius_max,
    )
