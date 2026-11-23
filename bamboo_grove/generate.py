"""Generate a bamboo grove USD from a config and a seed.

    python -m bamboo_grove.generate --config configs/grove_default.yaml --seed 42 --out out/grove.usd
    python -m bamboo_grove.generate --config configs/grove_default.yaml --seed 42 --rows 1 --out out/row.usd

Hierarchy: /Grove/Clumps/Clump_rRR_cCC (translated to the clump center) /Culm_NNN (translated to the
culm base, relative to the clump) /{Mesh, Branches}. Root carries seed, config, generator version,
georeference and row heading. Stage: Z up, meters.

This step writes preview-level per-culm content (geometry + ground truth as JSON). The full `bamboo:`
attribute set, semantics labels, collision capsules and the sidecar come with usd_writer.py.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom

from .branches import build_branch_mesh
from .config import load_config
from .grove import GroveSpec, build_grove
from .mesh import build_culm_mesh
from .preview_clump import BRANCH_COLOR, CULM_COLOR, STUMP_COLOR
from .preview_culm import write_culm, write_mesh

GENERATOR_VERSION = "0.2.0"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--out", required=True, help=".usd/.usdc (binary) or .usda (text)")
    ap.add_argument("--rows", type=int, default=None, help="generate only the first N rows (default: config)")
    ap.add_argument("--png", default=None, help="also render a layout preview PNG here")
    args = ap.parse_args(argv)

    cfg = load_config(args.config)
    t0 = time.perf_counter()
    grove = build_grove(cfg, args.seed, rows=args.rows)
    t1 = time.perf_counter()
    tris = write_grove(grove, cfg, args.out)
    t2 = time.perf_counter()

    print_stats(grove, tris)
    print(f"build {t1 - t0:.1f} s, write {t2 - t1:.1f} s -> {args.out}")
    if args.png:
        from .render_grove import render_grove

        render_grove(grove, cfg, args.png)
        print(f"rendered {args.png} ({time.perf_counter() - t2:.1f} s)")


def write_grove(grove: GroveSpec, cfg, out: str) -> int:
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(out)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Grove")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind("assembly")
    lay = cfg.layout
    rp = root.GetPrim()
    for name, typ, val in (
        ("bamboo:seed", Sdf.ValueTypeNames.Int, grove.seed),
        ("bamboo:generator_version", Sdf.ValueTypeNames.String, GENERATOR_VERSION),
        ("bamboo:config_json", Sdf.ValueTypeNames.String, json.dumps(cfg.raw, sort_keys=True)),
        ("bamboo:georef_lat_deg", Sdf.ValueTypeNames.Double, lay.lat_deg),
        ("bamboo:georef_lon_deg", Sdf.ValueTypeNames.Double, lay.lon_deg),
        ("bamboo:georef_alt_m", Sdf.ValueTypeNames.Double, lay.alt_m),
        ("bamboo:row_heading_deg", Sdf.ValueTypeNames.Double, lay.row_heading_deg),
        ("bamboo:frame", Sdf.ValueTypeNames.String,
         "grove frame: Z up, meters, rows along +Y; origin = ideal grid point row 0 col 0; "
         "+Y points at row_heading_deg (true bearing)"),
        ("bamboo:sites_json", Sdf.ValueTypeNames.String, json.dumps([s.ground_truth() for s in grove.sites])),
    ):
        rp.CreateAttribute(name, typ).Set(val)

    UsdGeom.Scope.Define(stage, "/Grove/Clumps")
    tris = 0
    for cl in grove.clumps:
        cpath = f"/Grove/Clumps/{cl.clump_id}"
        cx = UsdGeom.Xform.Define(stage, cpath)
        cx.AddTranslateOp().Set(Gf.Vec3d(*cl.center))
        cx.GetPrim().CreateAttribute("bamboo:gt_json", Sdf.ValueTypeNames.String).Set(json.dumps(cl.ground_truth()))
        for i, c in enumerate(cl.culms):
            mesh = build_culm_mesh(c, cfg.mesh)
            tris += mesh.triangle_count
            xf = write_culm(stage, f"{cpath}/Culm_{i:03d}", c, mesh, STUMP_COLOR if c.is_stump else CULM_COLOR,
                            translate=c.base_position - cl.center)
            bm = build_branch_mesh(c, cfg.branches) if cfg.branches is not None else None
            if bm is not None:
                tris += bm.triangle_count
                write_mesh(stage, xf.GetPath().AppendChild("Branches"), bm, BRANCH_COLOR)
    stage.GetRootLayer().Save()
    return tris


def print_stats(grove: GroveSpec, tris: int) -> None:
    culms = [c for cl in grove.clumps for c in cl.culms]
    live = [c for c in culms if not c.is_stump]
    nb = sum(len(c.branches) for c in culms)
    print(f"sites {len(grove.sites)} ({sum(not s.present for s in grove.sites)} missing), clumps {len(grove.clumps)}, "
          f"culms {len(live)} + stumps {len(culms) - len(live)}, branches {nb}, triangles {tris:,}")
    # Lean adjustments split by which way the culm faces: along the row (toward in-row neighbors) or the aisle.
    for label, sel in (("all", lambda a: True), ("facing in-row", lambda a: abs(np.sin(np.radians(a))) > np.sqrt(0.5)),
                       ("facing aisle", lambda a: abs(np.sin(np.radians(a))) <= np.sqrt(0.5))):
        group = [c for c in live if sel(c.lean_azimuth_deg)]
        if not group:
            continue
        adj = [c.extra["lean_adjustment"].split(":")[0] for c in group]
        print(f"  {label:14s} n={len(group):4d}  none {adj.count('none') / len(adj):5.1%}  "
              f"redrawn {adj.count('redrawn') / len(adj):5.1%}  straightened {adj.count('straightened') / len(adj):5.1%}  "
              f"mean lean {np.mean([c.lean_deg for c in group]):4.1f} deg")
    jit = np.array([s.extra.get("jitter_xy", [0, 0]) for s in grove.sites])
    wav = np.array([s.extra.get("waviness_x", 0.0) for s in grove.sites])
    print(f"  site jitter max {np.abs(jit).max():.3f} m, waviness max {np.abs(wav).max():.3f} m")


if __name__ == "__main__":
    main()
