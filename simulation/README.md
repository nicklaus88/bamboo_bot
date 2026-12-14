# Simulation: procedural bamboo grove for Isaac Sim

This folder holds the procedural *Dendrocalamus asper* grove generator. It writes `grove.usd` plus ground-truth sidecar files. The grove is the fixed reference environment for tuning the Husky's navigation in Isaac Sim 6.2.

- Spec: [`docs/culm_generator_brief.md`](docs/culm_generator_brief.md)
- Design decisions and progress: [`docs/progress_2026-11-18.md`](docs/progress_2026-11-18.md), [`docs/progress_2026-11-23.md`](docs/progress_2026-11-23.md), [`docs/progress_2026-12-13.md`](docs/progress_2026-12-13.md) (field-photo comparison, clump config refit)

## Layout
```
simulation/
  bamboo_grove/     generator package (culm, clump, layout, grove, USD writer, ground truth, preview/render tools)
  terrain/          sandy ground heightfield (USD mesh + PhysX collision + height(x, y) hook); see docs/terrain_progress_2026-12-13.md
  configs/          grove_default.yaml, terrain_default.yaml: every parameter; guesses tagged # ASSUMPTION:
  tests/unit/       pytest unit tests
  docs/             spec and progress logs
  environment.yml   conda env `bamboo` (Isaac Sim 6.2, aarch64)
  out/              generated output (gitignored)
```

## Setup
```bash
cd simulation
conda env create -f environment.yml   # once
conda activate bamboo
```

## Run
Run all commands from inside `simulation/`.
```bash
# full grove + ground truth (out/grove_ground_truth.json, out/grove_culms.csv)
python -m bamboo_grove.generate --config configs/grove_default.yaml --seed 42 --out out/grove.usd

# first row only, with a PNG preview
python -m bamboo_grove.generate --config configs/grove_default.yaml --seed 42 --rows 1 --out out/row.usd --png out/row.png

# single clump / single culms (dev previews)
python -m bamboo_grove.preview_clump --config configs/grove_default.yaml --seed 1 --out out/clump.usda
python -m bamboo_grove.preview_culm  --config configs/grove_default.yaml --seed 1 --count 6 --out out/culms.usda

# ground (separate asset, same frame as the grove; reference both at the origin)
python -m terrain.generate --config configs/terrain_default.yaml --seed 42 --out out/ground.usd --png out/ground.png

# tests
python -m pytest tests/unit
```

If ROS 2 is sourced in your shell, pytest fails to load ROS's `launch_testing` plugin (`No module named 'lark'`). Run the tests with ROS kept off the path: `PYTHONPATH= python -m pytest tests/unit`.

To view the output in Isaac Sim, run `export LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 && isaacsim`, then File → Open. Add a light only in the viewer or in a test scene, never in the grove asset.
