"""USD writer: hierarchy, semantics, colliders, materials, USD <-> JSON agreement, determinism."""

import csv
import hashlib
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from pxr import Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade

from bamboo_grove.config import load_config
from bamboo_grove.grove import build_grove
from bamboo_grove.usd_writer import sidecar_paths, write_grove

CFG = load_config(Path(__file__).parents[2] / "configs" / "grove_default.yaml")
SMALL = replace(CFG, layout=replace(CFG.layout, cols=2))


@pytest.fixture(scope="module")
def written(tmp_path_factory):
    out = tmp_path_factory.mktemp("grove") / "g.usd"
    res = write_grove(build_grove(SMALL, 7, rows=1), SMALL, out)
    return out, res


def _label(prim):
    return list(UsdSemantics.LabelsAPI(prim, "class").GetLabelsAttr().Get())


def test_stage_and_hierarchy(written):
    out, res = written
    stage = Usd.Stage.Open(str(out))
    assert stage.GetDefaultPrim().GetPath() == "/Grove"
    assert UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1.0
    assert [p.GetName() for p in stage.GetPseudoRoot().GetChildren()] == ["Grove"]
    assert stage.GetPrimAtPath("/Grove").GetAttribute("bamboo:seed").Get() == 7
    clumps = stage.GetPrimAtPath("/Grove/Clumps").GetChildren()
    assert [c.GetName() for c in clumps] == ["Clump_r00_c00", "Clump_r00_c01"]
    assert all(_label(c) == ["clump"] for c in clumps)


def test_culms_labels_colliders_materials(written):
    out, res = written
    stage = Usd.Stage.Open(str(out))
    rec = res["record"]
    n = 0
    for cl in rec["clumps"]:
        for c in cl["culms"]:
            n += 1
            prim = stage.GetPrimAtPath(f"/Grove/Clumps/{c['culm_id']}")
            assert prim.GetAttribute("bamboo:base_diameter").Get() == c["base_diameter"]
            assert list(prim.GetAttribute("bamboo:node_heights").Get()) == c["node_heights"]
            mesh = prim.GetChild("Mesh")
            assert _label(mesh) == ["culm"]
            assert UsdShade.MaterialBindingAPI(mesh).GetDirectBinding().GetMaterial()
            br = prim.GetChild("Branches")
            assert br.IsValid() == (c["branch_count"] > 0)
            if br.IsValid():
                assert _label(br) == ["foliage"]
            cap = UsdGeom.Capsule(prim.GetPrimAtPath("Collision/Capsule"))
            assert cap.GetPrim().HasAPI(UsdPhysics.CollisionAPI)
            assert cap.GetPurposeAttr().Get() == UsdGeom.Tokens.guide
            # capsule ends in world space match the ground truth
            m = UsdGeom.XformCache().GetLocalToWorldTransform(cap.GetPrim())
            h = cap.GetHeightAttr().Get()
            assert np.allclose(m.Transform((0, 0, -h / 2)), c["collision"]["start"], atol=1e-6)
            assert np.allclose(m.Transform((0, 0, h / 2)), c["collision"]["end"], atol=1e-6)
    assert n == res["capsules"]


def test_sidecars(written):
    out, res = written
    js, cs = sidecar_paths(out)
    rec = json.loads(js.read_text())
    assert rec["seed"] == 7 and len(rec["clumps"]) == 2
    rows = list(csv.DictReader(cs.open()))
    assert len(rows) == sum(len(cl["culms"]) for cl in rec["clumps"])
    assert rows[0]["culm_id"] == rec["clumps"][0]["culms"][0]["culm_id"]


def test_deterministic(written, tmp_path):
    out, _ = written
    out2 = tmp_path / "g.usd"
    write_grove(build_grove(SMALL, 7, rows=1), SMALL, out2)
    h = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
    assert h(out) == h(out2)
    assert h(sidecar_paths(out)[0]) == h(sidecar_paths(out2)[0])
