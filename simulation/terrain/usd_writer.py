"""Write the ground asset (USD).

    /Ground                 Xform, defaultPrim, kind=component; root terrain: attrs
      /Ground/Looks/Sand    placeholder UsdPreviewSurface + UsdPhysics.MaterialAPI (sand friction)
      /Ground/Mesh          heightfield triangle mesh, label class=ground, CollisionAPI +
                            MeshCollisionAPI(approximation=none -> exact static triangle mesh)

Nothing outside /Ground: no lights, physics scene, or other ground. Static collider (no rigid body).
Mesh: vertex (i, j) has index j * nx + i (i along x, j along y); each cell is two explicit triangles
(00, 10, 11) and (00, 11, 01), counter-clockwise seen from +Z (USD rightHanded -> normals point up).
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade, Vt

from . import GENERATOR_VERSION
from .heightfield import Heightfield

T = Sdf.ValueTypeNames
FRAME_DOC = ("grove frame: meters, Z up; +Y along the rows, row r at x = r * between_row_spacing_m, "
             "origin = ideal planting point of row 0, column 0 (same frame as /Grove)")


def mesh_arrays(hf: Heightfield, uv_tile_m: float):
    """points (N,3) f32, faceVertexCounts, faceVertexIndices, normals (N,3) f32, st (N,2) f32."""
    ny, nx = hf.shape
    X, Y = np.meshgrid(hf.xs, hf.ys)
    pts = np.stack([X, Y, hf.z.astype(float)], axis=-1).reshape(-1, 3).astype(np.float32)

    idx = np.arange(nx * ny).reshape(ny, nx)
    v00, v10 = idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel()
    v01, v11 = idx[1:, :-1].ravel(), idx[1:, 1:].ravel()
    tris = np.stack([np.stack([v00, v10, v11], 1), np.stack([v00, v11, v01], 1)], 1).reshape(-1, 3)
    counts = np.full(len(tris), 3, dtype=np.int32)

    dzdy, dzdx = np.gradient(hf.z.astype(float), hf.resolution_m, hf.resolution_m)
    n = np.stack([-dzdx, -dzdy, np.ones_like(dzdx)], axis=-1).reshape(-1, 3)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    st = (pts[:, :2].astype(float) / uv_tile_m).astype(np.float32)
    return pts, counts, tris.ravel().astype(np.int32), n.astype(np.float32), st


def write_ground(hf: Heightfield, cfg, out: str | Path, extra: dict | None = None) -> dict:
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    root = UsdGeom.Xform.Define(stage, "/Ground")
    rp = root.GetPrim()
    stage.SetDefaultPrim(rp)
    Usd.ModelAPI(rp).SetKind("component")
    rp.SetAssetInfoByKey("name", "bamboo_terrain")
    rp.SetAssetInfoByKey("version", GENERATOR_VERSION)
    ny, nx = hf.shape
    zmin, zmax = float(hf.z.min()), float(hf.z.max())
    x0, x1, y0, y1 = hf.extent
    attrs = {
        "terrain:seed": (T.Int, hf.seed),
        "terrain:generator_version": (T.String, GENERATOR_VERSION),
        "terrain:config_json": (T.String, json.dumps(cfg.raw, sort_keys=True)),
        "terrain:extent": (T.Double4, Gf.Vec4d(x0, x1, y0, y1)),  # x_min, x_max, y_min, y_max
        "terrain:height_range": (T.Double2, Gf.Vec2d(zmin, zmax)),
        "terrain:grid_resolution_m": (T.Double, hf.resolution_m),
        "terrain:grid_shape": (T.Int2, Gf.Vec2i(nx, ny)),
        "terrain:grid_origin_index": (T.Int2, Gf.Vec2i(hf.ix0, hf.iy0)),
        "terrain:frame": (T.String, FRAME_DOC),
        "terrain:ruts_json": (T.String, json.dumps([r.as_dict() for r in hf.ruts])),
    }
    for k, v in (extra or {}).items():
        attrs[f"terrain:{k}"] = (T.String, json.dumps(v))
    for name, (typ, val) in attrs.items():
        rp.CreateAttribute(name, typ).Set(val)

    UsdGeom.Scope.Define(stage, "/Ground/Looks")
    mat = _material(stage, "/Ground/Looks/Sand", cfg.material)

    pts, counts, indices, normals, st = mesh_arrays(hf, cfg.material.uv_tile_m)
    m = UsdGeom.Mesh.Define(stage, "/Ground/Mesh")
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts))
    m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(counts))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices))
    m.CreateOrientationAttr(UsdGeom.Tokens.rightHanded)
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateDoubleSidedAttr(False)
    m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals))
    m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    m.CreateExtentAttr([Gf.Vec3f(*pts.min(0).tolist()), Gf.Vec3f(*pts.max(0).tolist())])
    m.CreateDisplayColorAttr([Gf.Vec3f(*cfg.material.diffuse_rgb)])
    UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", T.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
        Vt.Vec2fArray.FromNumpy(st))

    mp = m.GetPrim()
    UsdShade.MaterialBindingAPI.Apply(mp).Bind(mat)  # all-purpose binding: render + physics material
    lab = UsdSemantics.LabelsAPI.Apply(mp, "class")
    lab.CreateLabelsAttr().Set(Vt.TokenArray([cfg.semantic_class]))
    UsdPhysics.CollisionAPI.Apply(mp)
    # Exact triangle mesh: PhysX supports it for static colliders on CPU; collision = render = height().
    UsdPhysics.MeshCollisionAPI.Apply(mp).CreateApproximationAttr(UsdPhysics.Tokens.none)

    stage.GetRootLayer().Save()
    return {"triangles": len(counts), "vertices": len(pts), "bytes": out.stat().st_size, "height_range": (zmin, zmax)}


def _material(stage, path: str, mc) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", T.Color3f).Set(Gf.Vec3f(*mc.diffuse_rgb))
    sh.CreateInput("roughness", T.Float).Set(mc.roughness)
    sh.CreateInput("metallic", T.Float).Set(0.0)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr(mc.static_friction)
    pm.CreateDynamicFrictionAttr(mc.dynamic_friction)
    pm.CreateRestitutionAttr(mc.restitution)
    return mat
