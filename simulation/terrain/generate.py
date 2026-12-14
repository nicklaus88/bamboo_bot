"""Generate the ground (sand heightfield) USD from a config and a seed.

    cd simulation
    python -m terrain.generate --config configs/terrain_default.yaml --seed 42 --out out/ground.usd [--png out/ground.png]
    python -m terrain.generate ... --extent -10 30 -10 90     # explicit x_min x_max y_min y_max (no margin added)

Writes a single /Ground prim (defaultPrim): heightfield mesh with static triangle-mesh collision, a placeholder
sand material and semantic class "ground". Stage: Z up, meters, grove frame. No lights, no physics scene.
"""

from __future__ import annotations

import argparse
import time

import numpy as np

from .build import build_terrain
from .config import load_config
from .usd_writer import write_ground


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--out", required=True, help=".usd/.usdc (binary) or .usda (text)")
    ap.add_argument("--extent", type=float, nargs=4, metavar=("XMIN", "XMAX", "YMIN", "YMAX"), default=None,
                    help="explicit extent in the grove frame (overrides the config; no margin added)")
    ap.add_argument("--png", default=None, help="also render a height-map preview PNG here")
    args = ap.parse_args(argv)

    cfg = load_config(args.config)
    t0 = time.perf_counter()
    hf, info = build_terrain(cfg, args.seed, args.extent)
    t1 = time.perf_counter()
    res = write_ground(hf, cfg, args.out, extra=info)
    t2 = time.perf_counter()

    ny, nx = hf.shape
    x0, x1, y0, y1 = hf.extent
    dz = hf.z.astype(float) - cfg.base_height_m
    print(f"extent x[{x0:.2f}, {x1:.2f}] y[{y0:.2f}, {y1:.2f}] m ({x1 - x0:.1f} x {y1 - y0:.1f} m), "
          f"grid {nx} x {ny} @ {hf.resolution_m} m, {res['triangles']:,} triangles")
    print(f"height rel. base: min {dz.min() * 100:.1f} cm, max {dz.max() * 100:.1f} cm, std {dz.std() * 100:.1f} cm; "
          f"{len(hf.ruts)} ruts in {len(info['aisles_x_m'])} aisles")
    print(f"build {t1 - t0:.2f} s, write {t2 - t1:.2f} s -> {args.out} ({res['bytes'] / 1e6:.1f} MB)")
    if args.png:
        from .preview import render_heightmap

        render_heightmap(hf, cfg, info, args.png)
        print(f"rendered {args.png} ({time.perf_counter() - t2:.1f} s)")
    return hf, res


if __name__ == "__main__":
    main()
