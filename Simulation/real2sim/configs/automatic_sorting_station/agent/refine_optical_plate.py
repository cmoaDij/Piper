"""Revise the dual-Piper workstation for the specified metric optical plate."""

import argparse
import json
import os
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from build_station import make_guide
from build_v4_station import seat_robot_base


CONFIG = Path(__file__).resolve().parents[1] / "observed_station.json"
SESSIONS = CONFIG.parents[2] / "sessions/automatic_sorting_station"
SOURCE = SESSIONS / "dual_piper_revision_03/automatic_sorting_station.usda"
OUTPUT = SESSIONS / "dual_piper_revision_04/automatic_sorting_station.usda"
EVIDENCE = SESSIONS / "cad_revision_06/v4_scene_evidence.json"
ROOT = "/World/Workstation"
PLATE = ROOT + "/PerforatedPlate"
ARMS = (ROOT + "/Robot", ROOT + "/RobotOpposite")


def raise_transform(stage, path, rise):
    prim = UsdGeom.Xform.Define(stage, path).GetPrim() if path.endswith("/Markers") else stage.GetPrimAtPath(path)
    transform = UsdGeom.Xformable(prim)
    matrix = transform.GetLocalTransformation()
    matrix.SetTranslateOnly(matrix.ExtractTranslation() + Gf.Vec3d(0, 0, rise))
    transform.MakeMatrixXform().Set(matrix)


def build(source, output):
    layer = Sdf.Layer.CreateNew(str(output))
    layer.subLayerPaths = [os.path.relpath(source, output.parent)]
    stage = Usd.Stage.Open(layer)
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(30.0)

    board = json.loads(CONFIG.read_text())["board"]
    thickness = 0.013
    rise = thickness - board["thickness_m"]
    worktop_z = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(PLATE)).ExtractTranslation()[2]
    profile = {**board, "pitch_m": 0.025, "hole_diameter_m": 0.006, "guide_thickness_m": thickness}
    plate = make_guide(stage, PLATE, profile, rows=board["rows"], columns=board["columns"], segments_per_edge=6)
    plate.SetCustomDataByKey("nominalHoleThread", "M6")
    plate.SetCustomDataByKey("holePitchM", profile["pitch_m"])
    plate.SetCustomDataByKey("nominalHoleDiameterM", profile["hole_diameter_m"])
    stage.GetPrimAtPath(ROOT).SetCustomDataByKey("opticalPlateHeightOffsetM", rise)

    # The rack-to-base calibration is maintained by raising the main arm on its adapter.
    for path in (
        ROOT + "/RackFrame", ROOT + "/Rack_A", ROOT + "/Rack_B", ROOT + "/Markers",
        ROOT + "/BarcodeScanner", ROOT + "/OppositeRobotMount", "/World/Tubes", *ARMS,
    ):
        raise_transform(stage, path, rise)
    cache = UsdGeom.XformCache()
    for path in ARMS:
        base = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))
        joint = UsdPhysics.FixedJoint.Get(stage, path + "/root_joint")
        joint.GetLocalPos0Attr().Set(Gf.Vec3f(*base.ExtractTranslation()))
    base = np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(ARMS[0]))).T
    seat_robot_base(stage, base, worktop_z, {"Black": UsdShade.Material.Get(stage, "/World/Materials/Black")})
    layer.Save()

    evidence = json.loads(EVIDENCE.read_text())
    evidence["world_from_base"] = base.tolist()
    evidence["world_from_rack"] = np.asarray(
        cache.GetLocalToWorldTransform(stage.GetPrimAtPath(ROOT + "/RackFrame"))
    ).T.tolist()
    evidence["optical_plate"] = {
        "source_scene": str(source),
        "thread_designation": "M6",
        "pitch_m": profile["pitch_m"],
        "nominal_diameter_m": profile["hole_diameter_m"],
        "thickness_m": thickness,
        "surface_z_m": worktop_z + thickness,
        "rows": board["rows"],
        "columns": board["columns"],
    }
    output.with_name(EVIDENCE.name).write_text(json.dumps(evidence, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=SOURCE)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    for path in (output, output.with_name(EVIDENCE.name)):
        if path.exists():
            raise FileExistsError(path)
    build(args.scene.resolve(strict=True), output)
    print(output)


if __name__ == "__main__":
    main()
