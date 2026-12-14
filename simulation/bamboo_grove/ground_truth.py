"""Ground truth: one source of records for the USD attributes and the sidecar files.

All positions are in the grove frame (Z up, meters, rows along +Y; see layout.py). The USD writer
and the JSON/CSV writers both consume the dicts built here, so they cannot disagree.
"""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

GENERATOR_VERSION = "0.3.0"

FRAME_DOC = (
    "grove frame: Z up, meters, rows along +Y; origin = planting point of row 0 col 0; "
    "+Y points at row_heading_deg (true bearing, clockwise from north)"
)

SEMANTIC_CULM = "culm"
SEMANTIC_CLUMP = "clump"
SEMANTIC_BRANCH = "foliage"


def collision_capsule(c, max_height_m: float) -> dict:
    """One straight capsule per culm covering s in [0, min(max_height, top)], along the culm's base
    direction (its tangent at the ground). The bowed centerline drifts from this axis by
    bow/L * s^2: ~1-2 cm at 1 m (robot height), more near 3 m. Radius = base radius incl. node-ring
    bulge (conservative: taper never increases)."""
    h = float(min(max_height_m, c.top_s))
    p0 = c.base_position
    axis = c.lean_dir
    p1 = p0 + h * axis
    length = h
    return {
        "radius": float(0.5 * c.base_diameter * (1.0 + c.node_ring_amplitude)),
        "length": length,  # cylinder part, base point to top point; hemispherical caps extend beyond
        "start": p0.tolist(),
        "end": p1.tolist(),
        "axis": axis.tolist(),
    }


def culm_record(c, clump, index: int, collision_height: float) -> dict:
    gt = c.ground_truth()
    branches = gt.pop("branches")
    nodes_with_branches = sorted({b["node_index"] for b in branches})
    return {
        "culm_id": f"{clump.clump_id}/Culm_{index:03d}",
        "clump_id": clump.clump_id,
        "index": index,
        "semantic_class": SEMANTIC_CULM,
        **gt,
        "branch_count": len(branches),
        "branch_start_node": nodes_with_branches[0] if nodes_with_branches else None,
        "branches": branches,
        "collision": collision_capsule(c, collision_height),
    }


def clump_record(clump, collision_height: float) -> dict:
    gt = clump.ground_truth()
    return {
        **gt,
        "semantic_class": SEMANTIC_CLUMP,
        "culms": [culm_record(c, clump, i, collision_height) for i, c in enumerate(clump.culms)],
    }


def grove_record(grove, cfg, collision_height: float) -> dict:
    lay = cfg.layout
    return {
        "generator_version": GENERATOR_VERSION,
        "seed": grove.seed,
        "frame": FRAME_DOC,
        "georef": {"lat_deg": lay.lat_deg, "lon_deg": lay.lon_deg, "alt_m": lay.alt_m},
        "row_heading_deg": lay.row_heading_deg,
        "semantic_classes": {"culm": SEMANTIC_CULM, "clump": SEMANTIC_CLUMP, "branches": SEMANTIC_BRANCH},
        "config": cfg.raw,
        "sites": [s.ground_truth() for s in grove.sites],
        "clumps": [clump_record(cl, collision_height) for cl in grove.clumps],
    }


def _jsonable(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, np.generic):
        return o.item()
    raise TypeError(f"not JSON serializable: {type(o)}")


def write_json(record: dict, path: str | Path) -> None:
    Path(path).write_text(json.dumps(record, indent=1, default=_jsonable) + "\n")


CSV_COLUMNS = [
    "culm_id", "clump_id", "row", "col", "is_stump",
    "base_x", "base_y", "base_z", "base_diameter", "length", "height",
    "tip_x", "tip_y", "tip_z", "lean_deg", "lean_azimuth_deg", "lean_vx", "lean_vy", "lean_vz",
    "bow_fraction", "node_count", "cut_height", "cut_diameter", "branch_count", "lean_adjustment",
]


def write_culms_csv(record: dict, path: str | Path) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(CSV_COLUMNS)
        for cl in record["clumps"]:
            for c in cl["culms"]:
                b, t, v = c["base_position"], c["tip_position"], c["lean_vector"]
                w.writerow([
                    c["culm_id"], c["clump_id"], cl.get("row"), cl.get("col"), int(c["is_stump"]),
                    *(f"{x:.4f}" for x in b), f"{c['base_diameter']:.4f}", f"{c['length']:.4f}", f"{c['height']:.4f}",
                    *(f"{x:.4f}" for x in t), f"{c['lean_deg']:.3f}", f"{c['lean_azimuth_deg']:.3f}",
                    *(f"{x:.5f}" for x in v), f"{c['bow_fraction']:.4f}", len(c["node_s"]),
                    "" if c["cut_height"] is None else f"{c['cut_height']:.4f}",
                    "" if c["cut_diameter"] is None else f"{c['cut_diameter']:.4f}",
                    c["branch_count"], c["lean_adjustment"],
                ])
