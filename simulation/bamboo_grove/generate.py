"""Generate a bamboo grove USD from a config and a seed.

    python -m bamboo_grove.generate --config configs/grove_default.yaml --seed 42 --out out/grove.usd
    python -m bamboo_grove.generate --config configs/grove_default.yaml --seed 42 --rows 1 --out out/row.usd

Hierarchy: /Grove/Clumps/Clump_rRR_cCC (translated to the clump center) /Culm_NNN (translated to the
culm base, relative to the clump) /{Mesh, Branches}. Root carries seed, config, generator version,
georeference and row heading. Stage: Z up, meters.

Writes <out> plus <stem>_ground_truth.json and <stem>_culms.csv next to it (see usd_writer.py).
"""

from __future__ import annotations

import argparse
import time

import numpy as np

from .config import load_config
from .grove import GroveSpec, build_grove
from .usd_writer import write_grove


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
    res = write_grove(grove, cfg, args.out)
    t2 = time.perf_counter()

    print_stats(grove, res["triangles"])
    print(f"build {t1 - t0:.1f} s, write {t2 - t1:.1f} s -> {args.out}, {res['json']}, {res['csv']} "
          f"({res['capsules']} collision capsules)")
    if args.png:
        from .render_grove import render_grove

        render_grove(grove, cfg, args.png)
        print(f"rendered {args.png} ({time.perf_counter() - t2:.1f} s)")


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
