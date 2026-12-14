"""Resolve the extent and aisles from the config (+ grove footprint), then build the heightfield."""

from __future__ import annotations

from .config import TerrainConfig
from .footprint import GroveFootprint, load_grove_footprint
from .heightfield import Heightfield, build_heightfield


def resolve(cfg: TerrainConfig, extent=None) -> tuple[tuple, list[float], GroveFootprint | None]:
    """(extent, aisle centerlines x, grove footprint or None). Priority for extent: argument, then
    footprint.extent_m, then grove footprint + margin. Explicit extents get no margin."""
    fp = load_grove_footprint(cfg.footprint.grove_config) if cfg.footprint.grove_config is not None else None
    if extent is None:
        extent = cfg.footprint.extent_m
    if extent is None:
        m = cfg.footprint.margin_m
        x0, x1, y0, y1 = fp.extent
        extent = (x0 - m, x1 + m, y0 - m, y1 + m)
    extent = tuple(float(v) for v in extent)
    if cfg.ruts.aisles_x_m is not None:
        aisles = list(cfg.ruts.aisles_x_m)
    elif fp is not None:
        aisles = fp.aisle_x(cfg.ruts.include_outer_aisles)
    else:
        aisles = []
    return extent, aisles, fp


def build_terrain(cfg: TerrainConfig, seed: int, extent=None) -> tuple[Heightfield, dict]:
    ext, aisles, fp = resolve(cfg, extent)
    hf = build_heightfield(cfg, seed, ext, aisles)
    info = {"requested_extent": list(ext), "aisles_x_m": aisles}
    if fp is not None:
        info["grove_planting_extent"] = list(fp.planting_extent)
        info["grove_base_extent"] = list(fp.extent)
    return hf, info
