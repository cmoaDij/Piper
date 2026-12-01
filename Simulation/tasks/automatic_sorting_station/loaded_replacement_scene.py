"""Give the replacement box its own physical hinge and a full set of rigid vials."""

import argparse
import json
import os
from pathlib import Path

import cv2
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from cooperative_scene import BOX, DOCK_SEAT_Z, HINGE_DAMPING, INITIAL_LID_ANGLE_DEG, LID, ROOT, body, matrix, set_local
from run import scene_evidence_path
from station_geometry import apply, transform
from vision import ROWS
from white_table import check_box_center, cuboid, material


def copy_component(stage, path, reference):
    part = stage.OverridePrim(path)
    part.GetReferences().AddInternalReference(reference)
    part.SetActive(True)
    return part


def add_tag(stage, parent, number, side, parent_from_tag, white, ink):
    path = parent + f"/D435Tag_{number}"
    UsdGeom.Xform.Define(stage, path)
    set_local(stage, path, parent_from_tag)
    width = side * 8.0 / 6.0
    cuboid(stage, path + "/Paper", (0.0, 0.0, -.00008), (width, width, .00016), white)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    pattern = cv2.aruco.generateImageMarker(dictionary, number, 6)
    unit = side / 6
    for row, col in np.argwhere(pattern == 0):
        center = (float(col - 2.5) * unit, float(2.5 - row) * unit, .000015)
        cuboid(stage, f"{path}/Ink_{row}_{col}", center, (unit, unit, .00003), ink)
    return {"number": number, "side_m": side, "object_from_tag": parent_from_tag.tolist()}


def box_tags(stage, params, green, green_lid):
    white = material(stage, "StationTagWhite", (.9, .9, .9), .8)
    ink = material(stage, "StationTagInk", (.004, .004, .004), .8)
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    side_attitude = np.column_stack(([0., -1., 0.], [0., 0., 1.], [-1., 0., 0.]))
    front_attitude = np.column_stack(([0., 1., 0.], [0., 0., 1.], [1., 0., 0.]))
    result = {}
    for index, (name, payload, cover) in enumerate((("YellowBox", BOX, LID), ("GreenBox", green, green_lid))):
        surface = stage.GetPrimAtPath(payload + "/Shell/Surface")
        shell = bounds.ComputeRelativeBound(surface, stage.GetPrimAtPath(payload)).ComputeAlignedRange()
        body_mount = transform(side_attitude, [shell.GetMin()[0] - .00025, .0625, -.022])
        front_mount = transform(front_attitude, [shell.GetMax()[0] + .00025, .0625, -.022])
        cover_surface = stage.GetPrimAtPath(cover + "/CAD/Surface")
        cover_range = bounds.ComputeRelativeBound(cover_surface, stage.GetPrimAtPath(cover)).ComputeAlignedRange()
        outside = transform(np.eye(3), [.0625, .0625, cover_range.GetMax()[2] + .0003])
        inside = transform(np.diag([1., -1., -1.]), [.0625, .0625, cover_range.GetMax()[2] - .004])
        first = 18 + 3 * index
        body_tags = [add_tag(stage, payload, first, .022, body_mount, white, ink),
                     add_tag(stage, payload, 25 + index, .022, front_mount, white, ink)]
        if name == "GreenBox":
            # In the keyed green orientation the grippers approach the body Y faces.
            # Their opposed contact points leave the center of each wall visible to its wrist.
            vertical = np.array([0., 0., 1.])
            for number, sign, wall in ((27, -1., shell.GetMin()[1]), (28, 1., shell.GetMax()[1])):
                normal = np.array([0., sign, 0.])
                axes = np.column_stack((np.cross(vertical, normal), vertical, normal))
                mount = transform(axes, [.0625, wall + sign * .00025, -.022])
                body_tags.append(add_tag(stage, payload, number, .022, mount, white, ink))
        result[name] = {
            "body_tags": body_tags,
            "lid_tags": [add_tag(stage, cover, first + 1, .032, outside, white, ink),
                         add_tag(stage, cover, first + 2, .026, inside, white, ink)],
            "docked_rim": {"xy_min_m": list(shell.GetMin())[:2], "xy_max_m": list(shell.GetMax())[:2],
                           "z_m": shell.GetMax()[2], "hue": [16, 39] if name == "YellowBox" else [39, 88]},
        }
    dock_pose = transform(np.eye(3), [.325, -.050, .7802 + params.get("optical_plate_height_offset_m", 0.0)])
    dock = add_tag(stage, "/World", 24, .045, dock_pose, white, ink)
    dock["object_from_tag"] = np.eye(4).tolist()
    return {"boxes": result, "empty_dock_tag": dock, "world_from_empty_dock_tag": dock_pose.tolist()}


def physical_replacement(source, output, *, open_source=False, table_goal=None):
    """Derive a new scene from the original cooperative trial and its calibrated station geometry."""
    params = json.loads(source.with_name("model_parameters.json").read_text())
    seed = Path(params["source_scene"])
    evidence_path = scene_evidence_path(seed)
    evidence = json.loads(evidence_path.read_text())
    rack = evidence["geometry"]["rack"]
    table_config = params["white_table"]
    if table_goal is not None:
        check_box_center(table_goal, table_config["green_box_center_xy_m"], table=table_config)
        table_config["yellow_goal_center_xy_m"] = list(table_goal)
    output.parent.mkdir(parents=True, exist_ok=False)

    layer = Sdf.Layer.CreateNew(str(output))
    layer.subLayerPaths = [os.path.relpath(source, output.parent)]
    stage = Usd.Stage.Open(layer)
    if open_source:
        path = ROOT + "/Rack_A/Lid"
        seed_stage = Usd.Stage.Open(str(seed))
        frame = UsdGeom.Xformable(seed_stage.GetPrimAtPath(path)).GetLocalTransformation()
        set_local(stage, path, np.asarray(frame).T)
        params["idle_red_cover_initial_state"] = "open V4 source pose"
    green = params["white_table"]["green_box"]
    original_lid = green + "/ClosedLid"
    green_lid = green + "Lid"
    green_hinge = green + "Hinge"
    world_from_green = matrix(stage, green)
    current_old_pose = matrix(stage, BOX)
    world_from_old = np.asarray(params.get("dock_box_frame_world", current_old_pose))
    world_from_start_lid = matrix(stage, original_lid)
    table = stage.GetPrimAtPath(green).GetParent().GetPath()
    green_from_lid = np.linalg.inv(world_from_green) @ world_from_start_lid
    green_body = UsdPhysics.MassAPI(stage.GetPrimAtPath(BOX))
    lid_mass = UsdPhysics.MassAPI(stage.GetPrimAtPath(LID))
    body(stage, green, green_body.GetMassAttr().Get(), tuple(green_body.GetCenterOfMassAttr().Get()))
    for name in ("SlotFloor", "Dividers"):
        copy_component(stage, f"{green}/{name}", f"{BOX}/{name}")

    UsdGeom.Xform.Define(stage, green_lid)
    table_from_world = np.linalg.inv(matrix(stage, table))
    set_local(stage, green_lid, table_from_world @ world_from_start_lid)
    for name in ("CAD", "HandlingCollisions"):
        copy_component(stage, f"{green_lid}/{name}", f"{original_lid}/{name}")
    body(stage, green_lid, lid_mass.GetMassAttr().Get(), tuple(lid_mass.GetCenterOfMassAttr().Get()))
    stage.GetPrimAtPath(original_lid).SetActive(False)
    label = green + "/LidPrint"
    if stage.GetPrimAtPath(label):
        artwork = matrix(stage, label)
        copy_component(stage, green_lid + "/LidPrint", label)
        set_local(stage, green_lid + "/LidPrint", np.linalg.inv(world_from_start_lid) @ artwork)
        stage.GetPrimAtPath(label).SetActive(False)

    old_from_world = np.linalg.inv(world_from_old)
    pivot_local = apply(old_from_world, np.asarray(params["world_hinge_pivot_m"]))
    hinge_axis_local = old_from_world[:3, :3] @ np.array([1.0, 0.0, 0.0])
    # The V4 hinge lies along the body Y axis. The closed-reference coordinate is zero.
    if not np.allclose(hinge_axis_local, [0, 1, 0], atol=1e-4):
        raise ValueError("The loaded replacement requires the V4 box hinge axis.")
    hinge = UsdPhysics.RevoluteJoint.Define(stage, green_hinge)
    hinge.CreateBody0Rel().SetTargets([green])
    hinge.CreateBody1Rel().SetTargets([green_lid])
    hinge.CreateLocalPos0Attr(Gf.Vec3f(*pivot_local))
    hinge.CreateLocalPos1Attr(Gf.Vec3f(*apply(np.linalg.inv(green_from_lid), pivot_local)))
    rel_quat = Gf.Rotation(Gf.Vec3d(1., 0., 0.), Gf.Vec3d(*hinge_axis_local)).GetQuat()
    local_axis = Gf.Quatf(rel_quat.GetReal(), Gf.Vec3f(rel_quat.GetImaginary()))
    hinge.CreateLocalRot0Attr(local_axis)
    hinge.CreateLocalRot1Attr(local_axis)
    hinge.CreateAxisAttr("X")
    hinge.CreateLowerLimitAttr(-INITIAL_LID_ANGLE_DEG)
    hinge.CreateUpperLimitAttr(0.0)
    hinge.CreateCollisionEnabledAttr(False)
    drive = UsdPhysics.DriveAPI.Apply(hinge.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(0.0)
    drive.CreateDampingAttr(HINGE_DAMPING)
    drive.CreateMaxForceAttr(.04)
    drive.CreateTargetVelocityAttr(0.0)

    original_vial = "/World/Tubes/Rack_B_R01_C01"
    mass = UsdPhysics.MassAPI(stage.GetPrimAtPath(original_vial)).GetMassAttr().Get()
    original_root = apply(np.linalg.inv(current_old_pose), matrix(stage, original_vial)[:3, 3])
    occupancy = []
    for row, letter in enumerate(ROWS):
        for column in range(10):
            path = f"/World/Tubes/Green_R{row + 1:02d}_C{column + 1:02d}"
            replica = copy_component(stage, path, original_vial)
            occluded_label = replica.GetChild("QRCode")
            if occluded_label:
                occluded_label.SetActive(False)
            replica.GetRelationship("tube:initialSlot").SetTargets([])
            replica.GetAttribute("tube:qrPayload").Block()
            origin = original_root + [row * rack["pitch_m"], column * rack["pitch_m"], 0.]
            pose = transform(np.eye(3), apply(world_from_green, origin))
            set_local(stage, path, pose)
            occupancy.append(f"{letter}{column + 1}")

    tags = box_tags(stage, params, green, green_lid)
    dock_center = np.array([.325, -.050, DOCK_SEAT_Z + params.get("optical_plate_height_offset_m", 0.)])
    table_z = table_config["table_top_z_m"]
    start_green_center = np.r_[table_config["green_box_center_xy_m"], table_z]
    old_goal = np.r_[table_config["yellow_goal_center_xy_m"], table_z]
    old_table = world_from_old.copy()
    old_table[:3, 3] += old_goal - dock_center
    new_dock = world_from_green.copy()
    new_dock[:3, 3] += dock_center - start_green_center
    tags["boxes"]["YellowBox"].update(
        body_from_closed_lid=(old_from_world @ np.asarray(params["world_from_closed_lid"])).tolist(),
        opening_axis_body=(-hinge_axis_local).tolist(),
        support_poses={"Dock_B": world_from_old.tolist(), "WhiteTable": old_table.tolist()},
    )
    tags["boxes"]["GreenBox"].update(
        body_from_closed_lid=green_from_lid.tolist(),
        opening_axis_body=(-hinge_axis_local).tolist(),
        support_poses={"Dock_B": new_dock.tolist(), "WhiteTable": world_from_green.tolist()},
    )
    grid = transform(np.eye(3), [rack["clear_width_m"] / 2, rack["clear_width_m"] / 2, 0.])
    for record in tags["boxes"].values():
        record.update(body_from_slot_grid=grid.tolist(), pitch_m=rack["pitch_m"], seated_top_m=rack["tube_top_m"])
    layer.Save()
    params.update(
        green_lid=green_lid,
        green_hinge=green_hinge,
        green_body_from_closed_lid=green_from_lid.tolist(),
        green_opening_axis_body=(-hinge_axis_local).tolist(),
        green_hinge_pivot_body_m=pivot_local.tolist(),
        green_vial_slots=occupancy,
        green_loaded_mass_kg=float(green_body.GetMassAttr().Get() + lid_mass.GetMassAttr().Get() + len(occupancy) * mass),
        d435_box_tags=tags,
    )
    output.with_name("model_parameters.json").write_text(json.dumps(params, indent=2) + "\n")
    output.with_name("v4_scene_evidence.json").write_text(json.dumps(evidence, indent=2) + "\n")
    return params


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True, help="An existing open cooperative trial with a white table.")
    parser.add_argument("--output", type=Path, required=True, help="USD path inside a new output directory.")
    parser.add_argument("--open-source", action="store_true", help="Restore the source rack's V4 lid for vial access.")
    parser.add_argument("--table-goal", type=float, nargs=2, metavar=("X", "Y"),
                        help="Calibrate the alternate white-table support target in world meters.")
    args = parser.parse_args()
    physical_replacement(args.scene.resolve(strict=True), args.output.resolve(),
                         open_source=args.open_source, table_goal=args.table_goal)


if __name__ == "__main__":
    main()
