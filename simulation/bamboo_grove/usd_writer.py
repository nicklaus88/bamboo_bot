"""Write the grove asset (USD) and its ground-truth sidecar.

    /Grove                              Xform, defaultPrim, kind=assembly; root bamboo: attrs
      /Grove/Looks/{Culm,Stump,Branch}  placeholder UsdPreviewSurface materials
      /Grove/Clumps                     Scope
        /Clump_rRR_cCC                  Xform at the clump center, kind=group, label class=clump
          /Culm_NNN                     Xform at the culm base (relative), kind=component, bamboo: attrs
            /Mesh                       visual mesh, label class=culm
            /Branches                   visual mesh of all branches, label class=foliage (if any)
            /Collision                  Xform (position + orientation of the capsule)
              /Capsule                  UsdGeom.Capsule, CollisionAPI, purpose=guide (not rendered)

Nothing outside /Grove: no lights, ground, physics scene. Static colliders (no rigid bodies).
Every bamboo: position attribute is in the grove frame (same numbers as the JSON sidecar).
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade, Vt

from .branches import build_branch_mesh
from .ground_truth import FRAME_DOC, SEMANTIC_BRANCH, grove_record, write_culms_csv, write_json
from .mesh import build_culm_mesh
from .preview_culm import write_mesh

T = Sdf.ValueTypeNames
CULM_RGB = (0.55, 0.62, 0.45)
STUMP_RGB = (0.45, 0.35, 0.22)
BRANCH_RGB = (0.48, 0.52, 0.30)


def sidecar_paths(out: str | Path) -> tuple[Path, Path]:
    p = Path(out)
    return p.with_name(p.stem + "_ground_truth.json"), p.with_name(p.stem + "_culms.csv")


def write_grove(grove, cfg, out: str | Path) -> dict:
    """Write USD + sidecars. Returns stats."""
    if cfg.collision is None:
        raise ValueError("config needs a collision section to write the grove asset")
    record = grove_record(grove, cfg, cfg.collision.max_height_m)

    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Grove")
    rp = root.GetPrim()
    stage.SetDefaultPrim(rp)
    Usd.ModelAPI(rp).SetKind("assembly")
    rp.SetAssetInfoByKey("name", "bamboo_grove")
    rp.SetAssetInfoByKey("version", record["generator_version"])
    _attrs(rp, {
        "bamboo:seed": (T.Int, record["seed"]),
        "bamboo:generator_version": (T.String, record["generator_version"]),
        "bamboo:config_json": (T.String, json.dumps(record["config"], sort_keys=True)),
        "bamboo:georef_lat_deg": (T.Double, record["georef"]["lat_deg"]),
        "bamboo:georef_lon_deg": (T.Double, record["georef"]["lon_deg"]),
        "bamboo:georef_alt_m": (T.Double, record["georef"]["alt_m"]),
        "bamboo:row_heading_deg": (T.Double, record["row_heading_deg"]),
        "bamboo:frame": (T.String, FRAME_DOC),
        "bamboo:sites_json": (T.String, json.dumps(record["sites"])),
    })

    UsdGeom.Scope.Define(stage, "/Grove/Looks")
    mats = {
        "culm": _material(stage, "/Grove/Looks/Culm", CULM_RGB),
        "stump": _material(stage, "/Grove/Looks/Stump", STUMP_RGB),
        "branch": _material(stage, "/Grove/Looks/Branch", BRANCH_RGB),
    }

    UsdGeom.Scope.Define(stage, "/Grove/Clumps")
    tris = n_caps = 0
    for cl, crec in zip(grove.clumps, record["clumps"]):
        cpath = Sdf.Path(f"/Grove/Clumps/{cl.clump_id}")
        cx = UsdGeom.Xform.Define(stage, cpath)
        cx.AddTranslateOp().Set(Gf.Vec3d(*cl.center))
        Usd.ModelAPI(cx.GetPrim()).SetKind("group")
        _label(cx.GetPrim(), crec["semantic_class"])
        _attrs(cx.GetPrim(), _clump_attrs(crec))

        for i, (c, rec) in enumerate(zip(cl.culms, crec["culms"])):
            xf = UsdGeom.Xform.Define(stage, cpath.AppendChild(f"Culm_{i:03d}"))
            xf.AddTranslateOp().Set(Gf.Vec3d(*(c.base_position - cl.center)))
            Usd.ModelAPI(xf.GetPrim()).SetKind("component")
            _attrs(xf.GetPrim(), _culm_attrs(rec))

            mesh = build_culm_mesh(c, cfg.mesh)
            tris += mesh.triangle_count
            m = write_mesh(stage, xf.GetPath().AppendChild("Mesh"), mesh, STUMP_RGB if c.is_stump else CULM_RGB)
            _bind(m.GetPrim(), mats["stump" if c.is_stump else "culm"])
            _label(m.GetPrim(), rec["semantic_class"])

            bm = build_branch_mesh(c, cfg.branches) if cfg.branches is not None else None
            if bm is not None:
                tris += bm.triangle_count
                b = write_mesh(stage, xf.GetPath().AppendChild("Branches"), bm, BRANCH_RGB)
                _bind(b.GetPrim(), mats["branch"])
                _label(b.GetPrim(), SEMANTIC_BRANCH)
                _attrs(b.GetPrim(), _branch_attrs(rec["branches"]))

            _capsule(stage, xf.GetPath().AppendChild("Collision"), rec["collision"], c.base_position)
            n_caps += 1

    stage.GetRootLayer().Save()
    js, cs = sidecar_paths(out)
    write_json(record, js)
    write_culms_csv(record, cs)
    return {"triangles": tris, "capsules": n_caps, "json": str(js), "csv": str(cs), "record": record}


# ---- helpers -------------------------------------------------------------
def _attrs(prim, items: dict) -> None:
    for name, (typ, val) in items.items():
        if val is None:
            continue
        prim.CreateAttribute(name, typ).Set(val)


def _label(prim, cls: str) -> None:
    api = UsdSemantics.LabelsAPI.Apply(prim, "class")
    api.CreateLabelsAttr().Set(Vt.TokenArray([cls]))


def _material(stage, path: str, rgb) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def _bind(prim, mat) -> None:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def _capsule(stage, path, cap: dict, base_position) -> None:
    """Collision Xform at the capsule center (culm-local), rotated so the capsule's Z axis follows the chord."""
    start = np.asarray(cap["start"]) - base_position
    end = np.asarray(cap["end"]) - base_position
    center = 0.5 * (start + end)
    rot = Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*cap["axis"]))
    xf = UsdGeom.Xform.Define(stage, path)
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(rot.GetQuat()))
    c = UsdGeom.Capsule.Define(stage, path.AppendChild("Capsule"))
    c.CreateAxisAttr(UsdGeom.Tokens.z)
    c.CreateRadiusAttr(cap["radius"])
    c.CreateHeightAttr(cap["length"])
    r, h = cap["radius"], cap["length"]
    c.CreateExtentAttr([Gf.Vec3f(-r, -r, -h / 2 - r), Gf.Vec3f(r, r, h / 2 + r)])
    c.CreatePurposeAttr(UsdGeom.Tokens.guide)  # never rendered (camera or RTX lidar)
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())


def _v3(x):
    return None if x is None else Gf.Vec3d(*x)


def _clump_attrs(c: dict) -> dict:
    return {
        "bamboo:clump_id": (T.String, c["clump_id"]),
        "bamboo:row": (T.Int, c.get("row")),
        "bamboo:col": (T.Int, c.get("col")),
        "bamboo:center": (T.Double3, _v3(c["center"])),
        "bamboo:site_ideal_xy": (T.Double2, Gf.Vec2d(*c["ideal_xy"]) if "ideal_xy" in c else None),
        "bamboo:site_jitter_xy": (T.Double2, Gf.Vec2d(*c["jitter_xy"]) if "jitter_xy" in c else None),
        "bamboo:site_waviness_x": (T.Double, c.get("waviness_x")),
        "bamboo:footprint_radius_nominal": (T.Double, c["footprint_radius_nominal"]),
        "bamboo:footprint_radius_achieved": (T.Double, c["footprint_radius_achieved"]),
        "bamboo:footprint_radius_occupied": (T.Double, c["footprint_radius_occupied"]),
        "bamboo:culm_count": (T.Int, c["culm_count"]),
        "bamboo:stump_count": (T.Int, c["stump_count"]),
    }


def _culm_attrs(c: dict) -> dict:
    return {
        "bamboo:culm_id": (T.String, c["culm_id"]),
        "bamboo:clump_id": (T.String, c["clump_id"]),
        "bamboo:is_stump": (T.Bool, c["is_stump"]),
        "bamboo:base_position": (T.Double3, _v3(c["base_position"])),
        "bamboo:base_diameter": (T.Double, c["base_diameter"]),
        "bamboo:length": (T.Double, c["length"]),
        "bamboo:uncut_length": (T.Double, c["uncut_length"]),
        "bamboo:height": (T.Double, c["height"]),
        "bamboo:tip_position": (T.Double3, _v3(c["tip_position"])),
        "bamboo:lean_deg": (T.Double, c["lean_deg"]),
        "bamboo:lean_azimuth_deg": (T.Double, c["lean_azimuth_deg"]),
        "bamboo:lean_vector": (T.Double3, _v3(c["lean_vector"])),
        "bamboo:lean_adjustment": (T.String, c["lean_adjustment"]),
        "bamboo:bow_fraction": (T.Double, c["bow_fraction"]),
        "bamboo:taper_profile": (T.Double2Array, Vt.Vec2dArray([Gf.Vec2d(*p) for p in c["taper_profile"]])),
        "bamboo:node_s": (T.DoubleArray, Vt.DoubleArray(c["node_s"])),
        "bamboo:node_heights": (T.DoubleArray, Vt.DoubleArray(c["node_heights"])),
        "bamboo:node_diameters": (T.DoubleArray, Vt.DoubleArray(c["node_diameters"])),
        "bamboo:node_ring_amplitude": (T.Double, c["node_ring_amplitude"]),
        "bamboo:internode_max_length": (T.Double, c["internode_max_length"]),
        "bamboo:wall_thickness_base": (T.Double, c["wall_thickness_base"]),
        "bamboo:wall_thickness_top": (T.Double, c["wall_thickness_top"]),
        "bamboo:cut_s": (T.Double, c["cut_s"]),
        "bamboo:cut_height": (T.Double, c["cut_height"]),
        "bamboo:cut_position": (T.Double3, _v3(c["cut_position"])),
        "bamboo:cut_diameter": (T.Double, c["cut_diameter"]),
        "bamboo:branch_count": (T.Int, c["branch_count"]),
        # Foliage hook: index into node_s of the lowest branching node (-1 = none).
        "bamboo:branch_start_node": (T.Int, -1 if c["branch_start_node"] is None else c["branch_start_node"]),
        "bamboo:collision_radius": (T.Double, c["collision"]["radius"]),
        "bamboo:collision_length": (T.Double, c["collision"]["length"]),
    }


def _branch_attrs(branches: list) -> dict:
    return {
        "bamboo:branch_node_index": (T.IntArray, Vt.IntArray([b["node_index"] for b in branches])),
        "bamboo:branch_start": (T.Double3Array, Vt.Vec3dArray([Gf.Vec3d(*b["start"]) for b in branches])),
        "bamboo:branch_direction": (T.Double3Array, Vt.Vec3dArray([Gf.Vec3d(*b["direction"]) for b in branches])),
        "bamboo:branch_tip": (T.Double3Array, Vt.Vec3dArray([Gf.Vec3d(*b["tip"]) for b in branches])),
        "bamboo:branch_length": (T.DoubleArray, Vt.DoubleArray([b["length"] for b in branches])),
        "bamboo:branch_base_diameter": (T.DoubleArray, Vt.DoubleArray([b["base_diameter"] for b in branches])),
        "bamboo:branch_tip_diameter": (T.DoubleArray, Vt.DoubleArray([b["tip_diameter"] for b in branches])),
        "bamboo:branch_droop": (T.DoubleArray, Vt.DoubleArray([b["droop"] for b in branches])),
    }
