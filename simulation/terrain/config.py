"""Load and validate the terrain config (YAML) into typed objects. Every number lives in the YAML."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

from bamboo_grove.distributions import Dist, parse_dist

SCHEMA_VERSION = 1


@dataclass(frozen=True)
class FootprintConfig:
    grove_config: Path | None  # resolved path; its layout section sets the default extent
    margin_m: float
    extent_m: tuple[float, float, float, float] | None  # explicit (x_min, x_max, y_min, y_max), margin not added


@dataclass(frozen=True)
class GridConfig:
    resolution_m: float
    max_triangles: int


@dataclass(frozen=True)
class Octave:
    wavelength_m: float
    rms_m: float


@dataclass(frozen=True)
class UndulationConfig:
    waves_per_octave: int
    wavelength_jitter: float
    octaves: tuple[Octave, ...]


@dataclass(frozen=True)
class RutConfig:
    enabled: bool
    aisles_x_m: tuple[float, ...] | None  # None = midway between grove rows
    include_outer_aisles: bool
    track_width_m: float
    depth_m: float
    half_width_m: float
    depth_variation: float
    depth_variation_wavelength_m: Dist
    wander_m: float
    wander_wavelength_m: Dist


@dataclass(frozen=True)
class MaterialConfig:
    diffuse_rgb: tuple[float, float, float]
    roughness: float
    uv_tile_m: float
    static_friction: float
    dynamic_friction: float
    restitution: float


@dataclass(frozen=True)
class TerrainConfig:
    raw: dict  # exactly what was loaded, for embedding in the asset
    footprint: FootprintConfig
    grid: GridConfig
    base_height_m: float
    undulation: UndulationConfig
    ruts: RutConfig
    material: MaterialConfig
    semantic_class: str


def load_config(path: str | Path) -> TerrainConfig:
    path = Path(path)
    return parse_config(yaml.safe_load(path.read_text()), base_dir=path.parent)


def parse_config(raw: dict, base_dir: str | Path = ".") -> TerrainConfig:
    if raw.get("schema_version") != SCHEMA_VERSION:
        raise ValueError(f"schema_version must be {SCHEMA_VERSION}")
    cfg = TerrainConfig(
        raw=raw,
        footprint=_parse_footprint(_req(raw, "footprint", ""), Path(base_dir)),
        grid=_parse_grid(_req(raw, "grid", "")),
        base_height_m=float(_req(raw, "base_height_m", "")),
        undulation=_parse_undulation(_req(raw, "undulation", "")),
        ruts=_parse_ruts(_req(raw, "ruts", "")),
        material=_parse_material(_req(raw, "material", "")),
        semantic_class=str(_req(raw, "semantic_class", "")),
    )
    res = cfg.grid.resolution_m
    for o in cfg.undulation.octaves:
        if o.wavelength_m * (1.0 - cfg.undulation.wavelength_jitter) < 4.0 * res - 1e-9:
            raise ValueError(f"undulation octave {o.wavelength_m} m is shorter than 4 grid cells; it would alias")
    if cfg.ruts.enabled and cfg.ruts.half_width_m < 1.5 * res - 1e-9:
        raise ValueError("ruts.half_width_m must be >= 1.5 * grid.resolution_m to be resolved by the mesh")
    if cfg.footprint.extent_m is None and cfg.footprint.grove_config is None:
        raise ValueError("footprint needs grove_config or extent_m")
    return cfg


def _req(d: dict, key: str, where: str):
    if key not in d:
        raise ValueError(f"missing required key {where}{key}")
    return d[key]


def _parse_footprint(f: dict, base_dir: Path) -> FootprintConfig:
    w = "footprint."
    gc = f.get("grove_config")
    ext = f.get("extent_m")
    if ext is not None:
        ext = tuple(float(v) for v in ext)
        if len(ext) != 4 or ext[0] >= ext[1] or ext[2] >= ext[3]:
            raise ValueError("footprint.extent_m must be [x_min, x_max, y_min, y_max] with min < max")
    cfg = FootprintConfig(
        grove_config=None if gc is None else (base_dir / gc),
        margin_m=float(_req(f, "margin_m", w)),
        extent_m=ext,
    )
    if cfg.margin_m < 0:
        raise ValueError("footprint.margin_m must be >= 0")
    return cfg


def _parse_grid(g: dict) -> GridConfig:
    cfg = GridConfig(resolution_m=float(_req(g, "resolution_m", "grid.")),
                     max_triangles=int(_req(g, "max_triangles", "grid.")))
    if cfg.resolution_m <= 0 or cfg.max_triangles <= 0:
        raise ValueError("grid.resolution_m and grid.max_triangles must be > 0")
    return cfg


def _parse_undulation(u: dict) -> UndulationConfig:
    w = "undulation."
    octs = tuple(Octave(float(o["wavelength_m"]), float(o["rms_m"])) for o in _req(u, "octaves", w))
    cfg = UndulationConfig(
        waves_per_octave=int(_req(u, "waves_per_octave", w)),
        wavelength_jitter=float(_req(u, "wavelength_jitter", w)),
        octaves=octs,
    )
    if cfg.waves_per_octave < 1 or not 0.0 <= cfg.wavelength_jitter < 1.0:
        raise ValueError("undulation needs waves_per_octave >= 1 and wavelength_jitter in [0, 1)")
    if any(o.wavelength_m <= 0 or o.rms_m < 0 for o in octs):
        raise ValueError("undulation octaves need wavelength_m > 0 and rms_m >= 0")
    return cfg


def _parse_ruts(r: dict) -> RutConfig:
    w = "ruts."
    ax = r.get("aisles_x_m")
    cfg = RutConfig(
        enabled=bool(_req(r, "enabled", w)),
        aisles_x_m=None if ax is None else tuple(float(v) for v in ax),
        include_outer_aisles=bool(_req(r, "include_outer_aisles", w)),
        track_width_m=float(_req(r, "track_width_m", w)),
        depth_m=float(_req(r, "depth_m", w)),
        half_width_m=float(_req(r, "half_width_m", w)),
        depth_variation=float(_req(r, "depth_variation", w)),
        depth_variation_wavelength_m=parse_dist(_req(r, "depth_variation_wavelength_m", w), w + "depth_variation_wavelength_m"),
        wander_m=float(_req(r, "wander_m", w)),
        wander_wavelength_m=parse_dist(_req(r, "wander_wavelength_m", w), w + "wander_wavelength_m"),
    )
    if cfg.depth_m < 0 or cfg.half_width_m <= 0 or cfg.track_width_m <= 0 or cfg.wander_m < 0:
        raise ValueError("ruts: depth_m, wander_m >= 0 and half_width_m, track_width_m > 0")
    if not 0.0 <= cfg.depth_variation < 1.0:
        raise ValueError("ruts.depth_variation must be in [0, 1) so ruts never turn into ridges")
    if cfg.depth_variation_wavelength_m.bounds()[0] <= 0 or cfg.wander_wavelength_m.bounds()[0] <= 0:
        raise ValueError("ruts wavelengths must be > 0")
    return cfg


def _parse_material(m: dict) -> MaterialConfig:
    w = "material."
    rgb = tuple(float(v) for v in _req(m, "diffuse_rgb", w))
    if len(rgb) != 3:
        raise ValueError("material.diffuse_rgb must have 3 values")
    return MaterialConfig(
        diffuse_rgb=rgb,
        roughness=float(_req(m, "roughness", w)),
        uv_tile_m=float(_req(m, "uv_tile_m", w)),
        static_friction=float(_req(m, "static_friction", w)),
        dynamic_friction=float(_req(m, "dynamic_friction", w)),
        restitution=float(_req(m, "restitution", w)),
    )
