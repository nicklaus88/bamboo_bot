# Terrain v0: progress 2026-12-13

A procedural sand ground asset, built separately from the grove and composed with it (brief §2, §8).
It uses the grove's toolchain: plain `pxr` (usd-core) + numpy + pyyaml, without booting Kit.

```bash
cd simulation
python -m terrain.generate --config configs/terrain_default.yaml --seed 42 --out out/ground.usd --png out/ground.png
python -m terrain.generate ... --extent -10 30 -10 90   # explicit x_min x_max y_min y_max, no margin added
```

Default output (seed 42): extent x[-12.0, 30.4] × y[-11.4, 88.0] m (42.4 × 99.4 m), grid 213 × 498 at 0.2 m,
**210,728 triangles, 3.4 MB**. Build takes 0.11 s and the write takes 0.03 s (about 1.3 s for the whole CLI, including Python startup).
Height relative to base runs from −8.6 to +7.9 cm, std 2.4 cm.

## Asset structure

```
/Ground                 Xform, defaultPrim, kind=component, terrain:* attrs
  /Ground/Looks/Sand    UsdPreviewSurface (placeholder sand) + UsdPhysics.MaterialAPI (friction)
  /Ground/Mesh          triangle mesh, label class=ground, CollisionAPI + MeshCollisionAPI(approximation=none)
```
Root attributes: `terrain:seed`, `generator_version`, `config_json`, `extent` (x_min, x_max, y_min, y_max),
`height_range`, `grid_resolution_m`, `grid_shape`, `grid_origin_index`, `frame`, `ruts_json`,
`requested_extent`, `aisles_x_m`, `grove_planting_extent`, `grove_base_extent`.
Nothing is authored outside `/Ground`: no lights, no PhysicsScene, no rigid body. Stage is Z-up, in meters.

## Decisions and reasons

- **Same frame as the grove.** Rows run along +Y, and row r sits at x = r·S. `/Ground` and `/Grove` line up when both are referenced at the origin, so no transforms need to be kept in sync.
- **Default extent from the grove YAML.** The extent covers every *possible* clump base, plus a margin:
  - x: [0, (rows−1)·S], widened by the across jitter cap, the waviness amplitude max and the clump radius max
  - y: [0, (cols−1)·max gap], widened by the along jitter cap and the clump radius max
  - both: plus `margin_m` = 10 m

  It uses (cols−1) gaps, because that is the true worst case for the last clump. The brief's "max gap × clumps" would add one more gap, which the reach terms and margin already exceed. Only `layout.*` and `clump.footprint_radius_m.max` are read, as raw YAML, so edits to the rest of the grove config can't break terrain. Explicit extents come from `footprint.extent_m` or `--extent`.
- **Grid lattice snapped to multiples of the resolution, and noise evaluated in world coordinates.** The same seed gives the same height at the same (x, y) whatever the extent. Enlarging the margin never shifts the ground under the grove (tested).
- **Resolution 0.2 m, about 210k triangles.**
  - It resolves the 0.6 m wide ruts (3+ samples) and undulation down to a 1.2 m wavelength. The config refuses octaves shorter than 4 cells and ruts narrower than 1.5 cells.
  - The ground stays under 10 % of the grove's few-million-triangle budget.
  - 0.1 m would cost about 840k triangles for detail that nothing needs yet.
  - `grid.max_triangles` (400k) guards against accidental blow-ups.
- **Undulation is a sum of random plane waves per octave.** Each wave has a random direction, a random phase, and a wavelength jittered by ±25 %. Each octave is normalized so its std equals `rms_m`. It is smooth, isotropic, has no lattice artifacts, can be evaluated anywhere, and is about 20 lines of numpy. Four octaves (25 / 8 / 2.5 / 1.2 m) give about 2.7 cm total std.
- **Ruts.**
  - Two per aisle (±track/2), with a cosine cross-profile.
  - Depth varies along y (±40 %), and the centerline wanders (±15 cm).
  - Overlapping ruts take the minimum instead of stacking. Ruts only cut down.
  - Aisles sit midway between rows, plus the two outer aisles.
- **RNG.** Like the grove, it uses a numpy Generator from a SeedSequence, with fixed draw order.
  - Octave k uses `SeedSequence(seed, spawn_key=(7, 0, k))`.
  - Rut k uses `(7, 1, k)`.
  - Prefix 7 keeps terrain streams independent of the grove's streams (0 and 1) for the same seed.
  - Adding an octave or a rut never changes the others.
  - Repeated runs give byte-identical USD (tested; the CLI output's SHA-256 was identical across runs).
- **Explicit triangles.** Each cell is (00, 10, 11) + (00, 11, 01), counter-clockwise from +Z, with `orientation = rightHanded`. Authoring quads would leave the diagonal up to each consumer (renderer, PhysX), so the surface would be ambiguous.
- **Mesh attributes.** Per-vertex normals are authored from central differences (smooth shading, all pointing +Z). The mesh also has `subdivisionScheme none`, `doubleSided false`, `primvars:st` = xy / 1 m for a future tiling texture, and displayColor.
- **Collision: `MeshCollisionAPI.approximation = none`, a static triangle mesh.**
  - Static triangle meshes are supported by CPU PhysX, and collision with them is exact: collision, render and `height()` are the same surface. Lidar, wheels and placement therefore agree.
  - Rejected: `convexHull` and `boundingCube`, because they fill the terrain into a slab.
  - Rejected: `convexDecomposition`, because it is expensive to cook, approximate, and pointless for a static object.
  - Rejected: `meshSimplification`, because it moves vertices away from what `height()` reports.
  - Rejected: `sdf`, because it targets GPU and dynamic bodies.
  - PhysX's native HeightField shape isn't reachable through UsdPhysics.
  - One 210k-triangle mesh with the BVH midphase should cook in about 1 s or less. This is **not yet verified in Isaac.**
- **Physics material on the sand Material.** UsdPhysics.MaterialAPI sets friction 0.6 / 0.5, restitution 0. Without it, PhysX defaults apply to the Husky's wheels. The all-purpose binding covers the physics purpose.
- **Height callable `HeightfieldGround`.** It has the same signature as `FlatGround`: scalars in give a float out, and arrays are also accepted. It interpolates the stored float32 vertex heights, which are exactly the mesh's z values.
  - Default `method="triangle"`: piecewise-linear over the mesh's own triangles, so it is identical to the render and collision surface.
  - `method="bilinear"`, as requested in the task, is also available. It equals the mesh at vertices and along cell edges, and differs inside cells by at most |z00+z11−z10−z01|/4: **0.97 mm max** for seed 42 (at the rut edges).
  - Triangle is the default because "exactly what the mesh contains" is only true for it. **Open question**, see below.
  - Points outside the grid raise `ValueError` instead of extrapolating silently.
  - `HeightfieldGround.from_usd(path)` rebuilds it from a written `ground.usd` (tested equal).

## Assumptions (all tagged `# ASSUMPTION:` in configs/terrain_default.yaml)

- 10 m margin for headland and outer aisles
- no relief below about 1 m wavelength is needed
- about 2.7 cm std undulation for "very flat" Florida sand
- that ruts exist at all (none are clearly visible in the photos)
- outer aisles are trafficked
- 1.4 m track width, 3 cm depth, 0.6 m width, ±40 % depth variation, ±15 cm wander
- sand colour (0.62, 0.57, 0.48) linear, roughness 0.95
- friction 0.6 / 0.5 for tire on dry sand (rigid-contact PhysX can't model sinkage or slip anyway)

## How a scene should reference it

Reference or sublayer both assets at the scene origin. Each has a single default prim, so a reference needs no prim path:

```python
ground = stage.DefinePrim("/World/Ground"); ground.GetReferences().AddReference("out/ground.usd")
grove  = stage.DefinePrim("/World/Grove");  grove.GetReferences().AddReference("out/grove.usd")
```

The scene owns the PhysicsScene, lights, sky and robot. A regenerated ground (new seed or extent) drops in unchanged. Read `/Ground.terrain:extent` if the scene needs the bounds, for example for spawn checks.

## How to place the grove on it later

`build_grove(cfg, seed, rows, ground=...)` already takes any `(x, y) -> z`:

```python
from terrain.config import load_config as load_terrain
from terrain.build import build_terrain
from terrain.heightfield import HeightfieldGround

hf, _ = build_terrain(load_terrain("configs/terrain_default.yaml"), seed=42)
ground = hf.ground()                                  # or HeightfieldGround.from_usd("out/ground.usd")
grove = build_grove(grove_cfg, 42, ground=ground)     # verified: rows=1 builds, clump centers z in [-4.2, 2.8] cm
```

The terrain and grove seeds are independent. Pick them together in the scene config. The grove's `mesh.base_embed_m` (5 cm) hides the gap between a culm base and the local slope. A grove CLI flag (`--ground out/ground.usd`) is deliberately **not** wired in, per this task.

## Later

- leaf litter and culm-sheath clutter: instanced scatter on `height()`, render only, maybe a lidar-only class
- drip-irrigation lines along the rows (black tube following the ground) + emitter stakes
- plant-sign posts at row ends / clumps (small static colliders)
- grass patches in the aisles (scatter + material masks)
- realistic sand material: texture via `primvars:st`, albedo from the field photos
- **verify in Isaac Sim 6.2:**
  - the asset opens
  - the `ground` label is visible to annotators
  - CPU PhysX cooks the 210k-triangle mesh in acceptable time
  - Husky wheels rest on the surface at the `height()` z, and the RTX lidar hits it
  - whether splitting into tiles helps culling or cook time
- replace the assumed relief with a GPS/lidar survey (load a DEM onto the same lattice)
