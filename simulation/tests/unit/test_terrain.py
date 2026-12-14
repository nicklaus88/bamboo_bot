"""Terrain: determinism, extent vs grove footprint, height callable vs mesh, clean asset, collision/semantics."""

import hashlib
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from pxr import Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade

from terrain.build import build_terrain, resolve
from terrain.config import load_config
from terrain.footprint import load_grove_footprint
from terrain.heightfield import HeightfieldGround
from terrain.usd_writer import write_ground

CONFIGS = Path(__file__).parents[2] / "configs"
CFG = load_config(CONFIGS / "terrain_default.yaml")
# Small explicit extent keeps the tests fast; one aisle crosses it (x = S/2).
SMALL_EXTENT = (-2.0, 8.0, -1.0, 9.0)


@pytest.fixture(scope="module")
def written(tmp_path_factory):
    out = tmp_path_factory.mktemp("ground") / "g.usd"
    hf, info = build_terrain(CFG, 11, SMALL_EXTENT)
    res = write_ground(hf, CFG, out, extra=info)
    return out, hf, res


def _sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def test_deterministic(written, tmp_path):
    out, hf, _ = written
    hf2, info2 = build_terrain(CFG, 11, SMALL_EXTENT)
    assert np.array_equal(hf.z, hf2.z)
    write_ground(hf2, CFG, tmp_path / "g.usd", extra=info2)
    assert _sha(out) == _sha(tmp_path / "g.usd")
    hf3, _ = build_terrain(CFG, 12, SMALL_EXTENT)
    assert not np.array_equal(hf.z, hf3.z)


def test_heights_independent_of_extent():
    """Grid is snapped to a global lattice, so the same (x, y) gets the same height for any extent."""
    a, _ = build_terrain(CFG, 11, SMALL_EXTENT)
    b, _ = build_terrain(CFG, 11, (-4.0, 6.0, 2.0, 12.0))
    ga, gb = a.ground(), b.ground()
    xs, ys = np.meshgrid(np.arange(-2.0, 6.0, 0.37), np.arange(2.0, 9.0, 0.41))
    assert np.allclose(ga(xs, ys), gb(xs, ys), atol=1e-7)


def test_default_extent_covers_grove_footprint():
    fp = load_grove_footprint(CFG.footprint.grove_config)
    ext, aisles, _ = resolve(CFG)
    gx0, gx1, gy0, gy1 = fp.extent
    m = CFG.footprint.margin_m
    assert ext[0] <= gx0 - m and ext[1] >= gx1 + m and ext[2] <= gy0 - m and ext[3] >= gy1 + m
    # clump-base extent itself covers every planting point plus reach
    px0, px1, py0, py1 = fp.planting_extent
    assert px1 == pytest.approx((fp.rows - 1) * fp.between_row_spacing_m)
    assert gx0 < px0 and gx1 > px1 and gy0 < py0 and gy1 > py1
    # aisles midway between rows (+ outer aisles), all inside the extent
    S = fp.between_row_spacing_m
    assert aisles == pytest.approx([(r + 0.5) * S for r in range(-1, fp.rows)])
    assert all(ext[0] < a < ext[1] for a in aisles)
    # the actual grid (snapped outward) contains the requested extent
    hf_ext = _grid_extent(CFG, ext)
    assert hf_ext[0] <= ext[0] and hf_ext[1] >= ext[1] and hf_ext[2] <= ext[2] and hf_ext[3] >= ext[3]


def _grid_extent(cfg, ext):
    from terrain.heightfield import snap_extent

    r = cfg.grid.resolution_m
    i0, i1, j0, j1 = snap_extent(ext, r)
    return i0 * r, i1 * r, j0 * r, j1 * r


def test_explicit_extent_in_config():
    cfg = replace(CFG, footprint=replace(CFG.footprint, extent_m=(0.0, 3.0, 0.0, 2.0)))
    hf, _ = build_terrain(cfg, 1)
    assert hf.extent == pytest.approx((0.0, 3.0, 0.0, 2.0))


def test_height_callable_matches_mesh(written):
    out, hf, _ = written
    stage = Usd.Stage.Open(str(out))
    pts = np.asarray(UsdGeom.Mesh(stage.GetPrimAtPath("/Ground/Mesh")).GetPointsAttr().Get(), dtype=float)
    for method in ("triangle", "bilinear"):
        g = hf.ground(method)
        # exact at every vertex
        assert np.allclose(g(pts[:, 0], pts[:, 1]), pts[:, 2], atol=1e-6)
        # scalar call returns a float (FlatGround signature)
        assert isinstance(g(float(pts[5, 0]), float(pts[5, 1])), float)
    # between vertices: midpoint of a cell edge is the mean of its two vertices (both methods)
    ny, nx = hf.shape
    P = pts.reshape(ny, nx, 3)
    e = 0.5 * (P[3, 4] + P[3, 5])
    for method in ("triangle", "bilinear"):
        assert hf.ground(method)(e[0], e[1]) == pytest.approx(e[2], abs=1e-6)
    # inside a cell, "triangle" lies exactly on the mesh triangle: check against barycentric on random points
    rng = np.random.default_rng(0)
    g = hf.ground("triangle")
    for _ in range(200):
        i, j = rng.integers(0, nx - 1), rng.integers(0, ny - 1)
        u, v = rng.random(2)
        a, b, c = (P[j, i], P[j, i + 1], P[j + 1, i + 1]) if u >= v else (P[j, i], P[j + 1, i + 1], P[j + 1, i])
        # plane through a, b, c evaluated at the query point
        q = P[j, i, :2] + np.array([u, v]) * hf.resolution_m
        n = np.cross(b - a, c - a)
        z = a[2] - (n[0] * (q[0] - a[0]) + n[1] * (q[1] - a[1])) / n[2]
        assert g(q[0], q[1]) == pytest.approx(z, abs=1e-5)
    # bilinear stays within the cell's vertex range and near the triangle surface
    xs = rng.uniform(hf.extent[0], hf.extent[1], 500)
    ys = rng.uniform(hf.extent[2], hf.extent[3], 500)
    assert np.max(np.abs(hf.ground("bilinear")(xs, ys) - g(xs, ys))) < 2e-3
    # rebuild from the USD file gives the same callable
    g2 = HeightfieldGround.from_usd(out)
    assert np.allclose(g2(xs, ys), g(xs, ys), atol=1e-7)
    with pytest.raises(ValueError):
        g(hf.extent[1] + 1.0, 0.0)


def test_mesh_winding_and_normals(written):
    out, hf, res = written
    stage = Usd.Stage.Open(str(out))  # keep a reference: the prim dies with the stage
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/Ground/Mesh"))
    pts = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
    idx = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    assert set(mesh.GetFaceVertexCountsAttr().Get()) == {3}
    assert len(idx) == res["triangles"] == hf.triangle_count
    fn = np.cross(pts[idx[:, 1]] - pts[idx[:, 0]], pts[idx[:, 2]] - pts[idx[:, 0]])
    assert np.all(fn[:, 2] > 0)  # CCW from +Z with rightHanded orientation -> faces point up
    assert mesh.GetOrientationAttr().Get() == UsdGeom.Tokens.rightHanded
    nrm = np.asarray(mesh.GetNormalsAttr().Get())
    assert len(nrm) == len(pts) and np.all(nrm[:, 2] > 0.9)
    assert mesh.GetSubdivisionSchemeAttr().Get() == UsdGeom.Tokens.none


def test_only_ground_authored(written):
    out, _, _ = written
    stage = Usd.Stage.Open(str(out))
    assert stage.GetDefaultPrim().GetPath() == "/Ground"
    assert UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1.0
    assert [p.GetName() for p in stage.GetPseudoRoot().GetChildren()] == ["Ground"]
    layer = stage.GetRootLayer()
    assert [str(p.path) for p in layer.rootPrims] == ["/Ground"]
    for prim in stage.Traverse():
        assert prim.GetTypeName() not in ("PhysicsScene", "DistantLight", "DomeLight", "SphereLight", "RectLight")
        assert not prim.HasAPI(UsdPhysics.RigidBodyAPI)
    root = stage.GetPrimAtPath("/Ground")
    assert Usd.ModelAPI(root).GetKind() == "component"
    assert root.GetAttribute("terrain:seed").Get() == 11
    assert root.GetAttribute("terrain:generator_version").Get()
    assert "undulation" in root.GetAttribute("terrain:config_json").Get()
    assert tuple(root.GetAttribute("terrain:extent").Get()) == pytest.approx(SMALL_EXTENT)


def test_collision_semantics_material(written):
    out, _, _ = written
    stage = Usd.Stage.Open(str(out))
    mp = stage.GetPrimAtPath("/Ground/Mesh")
    assert mp.HasAPI(UsdPhysics.CollisionAPI) and mp.HasAPI(UsdPhysics.MeshCollisionAPI)
    assert UsdPhysics.MeshCollisionAPI(mp).GetApproximationAttr().Get() == UsdPhysics.Tokens.none
    assert list(UsdSemantics.LabelsAPI(mp, "class").GetLabelsAttr().Get()) == ["ground"]
    mat = UsdShade.MaterialBindingAPI(mp).GetDirectBinding().GetMaterial()
    assert mat and str(mat.GetPath()).startswith("/Ground/")
    assert mat.GetPrim().HasAPI(UsdPhysics.MaterialAPI)


def test_ruts_lie_in_aisles():
    hf, info = build_terrain(CFG, 3, SMALL_EXTENT)
    aisle = 0.5 * load_grove_footprint(CFG.footprint.grove_config).between_row_spacing_m
    assert info["aisles_x_m"][1] == pytest.approx(aisle)
    no_ruts = replace(CFG, ruts=replace(CFG.ruts, enabled=False))
    hf0, _ = build_terrain(no_ruts, 3, SMALL_EXTENT)
    diff = hf.z.astype(float) - hf0.z.astype(float)
    assert diff.max() <= 1e-6  # ruts only cut down
    assert diff.min() < -0.5 * CFG.ruts.depth_m * (1 - CFG.ruts.depth_variation)
    cols = np.where(diff.min(axis=0) < -1e-4)[0]
    xs = hf.xs[cols]
    reach = 0.5 * CFG.ruts.track_width_m + CFG.ruts.wander_m + CFG.ruts.half_width_m
    assert np.all(np.abs(xs - aisle) <= reach + 1e-9)
