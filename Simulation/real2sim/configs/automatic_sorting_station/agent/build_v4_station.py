"""Assemble the measured V4 workstation and the supplied STEP equipment."""

import argparse
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdUtils

from build_observed_station import (
    aim_camera, build_cameras, build_qr_label, build_scanner, build_table, build_vial, color_materials,
    cuboid, fine_contact, pose_robot_links, set_translation, texture_color,
)
from build_station import add_collision, bind, make_guide, material, mesh, new_stage, slot_path
from fit_station_photos import solve_cameras
from station_qr import label_atlas, vial_payload
from v4_reference import (
    ARM, CONFIG, OPENCV_FROM_USD_CAMERA, RACK_FRAME, ROOT, ROW_NAMES, SDK_FLANGE, WRIST,
    exact_rotation, homogeneous, marker_corners, observe_v4, slots_in_rack,
)


DOCK_AXES = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]])
BOX_AXES = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
WORLD_FROM_RACK_AXES = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])


def usd_matrix(transform):
    return Gf.Matrix4d(*(float(value) for value in np.asarray(transform).T.ravel()))


def set_pose(xformable, transform):
    xformable.AddTransformOp().Set(usd_matrix(transform))


def cad_part(stage, path, layer, child, transform, look, approximation):
    frame = UsdGeom.Xform.Define(stage, path)
    set_pose(frame, transform)
    surface = stage.OverridePrim(path + "/Surface")
    surface.GetReferences().AddReference(f"./cad/{layer}.usdc", f"/{layer}/{child}")
    if not surface.IsA(UsdGeom.Mesh):
        raise ValueError(f"Could not compose the {layer} STEP mesh")
    bind(surface, look)
    add_collision(surface, approximation)
    return surface


def add_vial_rim(path):
    stage = Usd.Stage.Open(str(path))
    cap = UsdGeom.Mesh.Get(stage, "/Vial/Cap")
    vertices = np.array(cap.GetPointsAttr().Get())
    high = float(vertices[:, 2].max())
    radius = float(np.max(np.linalg.norm(vertices[:, :2], axis=1)))
    angles = np.arange(48) * math.tau / 48.
    ring = [(radius * factor * math.cos(angle), radius * factor * math.sin(angle), high + .00003)
            for factor in (.81, .87) for angle in angles]
    faces = [(i, i+48, (i+1)%48+48, (i+1)%48) for i in range(48)]
    rim = UsdGeom.Mesh.Define(stage, "/Vial/Rim")
    rim.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    rim.CreatePointsAttr(ring)
    rim.CreateFaceVertexCountsAttr([4] * len(faces))
    rim.CreateFaceVertexIndicesAttr([i for face in faces for i in face])
    rim.CreateExtentAttr([tuple(map(min, zip(*ring))), tuple(map(max, zip(*ring)))])
    bind(rim.GetPrim(), material(stage, "VialRim", (.70, .37, .30), roughness=.45, scope="/Vial/Materials"))
    stage.Save()


def build_rack(stage, name, box_number, transform, rack, assembly, vial, look, labels, bitmap, floor):
    path = f"{ROOT}/{name}"
    frame = UsdGeom.Xform.Define(stage, path)
    set_pose(frame, transform)
    for attr, value in (("rows", 10), ("columns", 10), ("boxNumber", box_number)):
        frame.GetPrim().CreateAttribute(f"tubeRack:{attr}", Sdf.ValueTypeNames.Int).Set(value)
    for attr, value in (("pitchM", rack["pitch_m"]), ("clearWidthM", rack["clear_width_m"]), ("floorZLocalM", floor)):
        frame.GetPrim().CreateAttribute(f"tubeRack:{attr}", Sdf.ValueTypeNames.Double).Set(value)
    color = (.62, .035, .027) if box_number == 1 else (.85, .68, .012)
    body = material(stage, name, color, roughness=.55, friction=.40)
    width = rack["nominal_size_m"]
    center = width / 2.
    dock = homogeneous(DOCK_AXES, [center, center-.095, assembly["rack_dock_pocket_floor_rack_z_m"]])
    cad_part(stage, path + "/Dock", "RackDock", "Surface", dock, look["Dock"], "none")
    shell = homogeneous(BOX_AXES, [center, center, 0.])
    cad_part(stage, path + "/Shell", "TubeBox", "Body", shell, body, "none")
    lid_surface = cad_part(stage, path + "/Lid/CAD", "TubeBox", "Lid", shell, body, "none")
    lid = UsdGeom.Xform.Define(stage, path + "/Lid")
    hinge_x = center - .0665
    theta = assembly["lid_slope_degrees"] - 180.
    pivot = Gf.Vec3d(hinge_x, center, 0.)
    rotation = Gf.Rotation(Gf.Vec3d(0., 1., 0.), theta)
    closed_points = np.array(UsdGeom.Mesh(lid_surface).GetPointsAttr().Get()) @ BOX_AXES.T + shell[:3, 3]
    opened = [rotation.TransformDir(Gf.Vec3d(*point) - pivot) + pivot for point in closed_points]
    # The lid includes a deep skirt. Rest it behind the box so the first slot row has clear vertical access.
    back = -.001 - max(point[0] for point in opened)
    rise = -.0006 - min(point[2] for point in opened)
    lid.AddTranslateOp(opSuffix="Hinge").Set(pivot + Gf.Vec3d(back, 0., rise))
    lid.AddRotateYOp().Set(theta)
    lid.AddTranslateOp(opSuffix="ClosedOffset").Set(-pivot)
    cuboid(stage, path + "/Lid/Liner", (center, center, -.00023), (.125, .125, .0004), look["Paper"], collision=False)

    pad_thickness = .0026
    cuboid(stage, path + "/SlotFloor", (center, center, floor-pad_thickness/2.),
           (width, width, pad_thickness), look["Paper"])
    pitch = rack["pitch_m"]
    strip = pitch - rack["clear_width_m"]
    for index in range(1, 10):
        axis = index * pitch - strip / 2.
        fine_contact(cuboid(stage, f"{path}/Dividers/X_{index:02d}", (axis, center, floor/2.),
                            (strip, width, -floor), look["Divider"]))
        fine_contact(cuboid(stage, f"{path}/Dividers/Y_{index:02d}", (center, axis, (floor-.00005)/2.),
                            (width, strip, -floor-.00005), look["Divider"]))

    centers = slots_in_rack(rack, 1)
    UsdGeom.Xform.Define(stage, path + "/Slots")
    for row, row_bitmap in enumerate(bitmap, 1):
        for col, occupied in enumerate(row_bitmap, 1):
            x, y, _ = centers[row-1, col-1]
            slot_name = slot_path(path, row, col)
            slot = UsdGeom.Xform.Define(stage, slot_name)
            set_translation(slot.GetPrim(), (x, y, 0.))
            for attr, value in (("row", row), ("column", col), ("box", box_number)):
                slot.GetPrim().CreateAttribute(f"tubeSlot:{attr}", Sdf.ValueTypeNames.Int).Set(value)
            slot.GetPrim().CreateAttribute("tubeSlot:id", Sdf.ValueTypeNames.String).Set(f"{ROW_NAMES[row-1]}{col}")
            slot.GetPrim().CreateAttribute("tubeSlot:floorZLocalM", Sdf.ValueTypeNames.Double).Set(floor)
            if occupied == "1":
                tube = UsdGeom.Xform.Define(stage, f"/World/Tubes/{name}_R{row:02d}_C{col:02d}").GetPrim()
                tube.GetReferences().AddReference("./vial.usdc")
                set_translation(tube, (transform @ [x, y, floor+.00009, 1.])[:3])
                UsdPhysics.RigidBodyAPI.Apply(tube)
                UsdPhysics.MassAPI.Apply(tube).CreateMassAttr(vial["mass_kg"])
                tube.CreateRelationship("tube:initialSlot").SetTargets([slot_name])
                payload = vial_payload(name, row, col)
                tube.CreateAttribute("tube:qrPayload", Sdf.ValueTypeNames.String).Set(payload)
                build_qr_label(stage, tube, vial, labels[payload], look["VialLabel"])


def build_marker(stage, marker_id, world_from_rack, rack, assembly, board_z, look):
    x, y = rack["markers"][str(marker_id)]
    z = rack["marker_z_m"]
    path = f"{ROOT}/Markers/Marker_{marker_id:02d}"
    frame = UsdGeom.Xform.Define(stage, path)
    pose = world_from_rack @ homogeneous(WORLD_FROM_RACK_AXES.T, [x, y, z])
    set_pose(frame, pose)
    marker = frame.GetPrim()
    marker.CreateAttribute("aruco:id", Sdf.ValueTypeNames.Int).Set(marker_id)
    marker.CreateAttribute("aruco:sideM", Sdf.ValueTypeNames.Double).Set(rack["marker_side_m"])
    marker.CreateAttribute("aruco:cornersInRackM", Sdf.ValueTypeNames.Point3dArray).Set(
        [Gf.Vec3d(*point) for point in marker_corners(rack)[marker_id]])
    top = assembly["marker_holder_top_rack_z_m"] - z
    axes = WORLD_FROM_RACK_AXES @ DOCK_AXES
    cad_part(stage, path + "/Holder", "MarkerHolder", "Surface", homogeneous(axes, [-.04, 0., top]),
             look["WhitePlastic"], "none")
    pocket_z = top - .003
    tile_height = -pocket_z - .00012
    cuboid(stage, path + "/PrintInsert", (0., 0., pocket_z+tile_height/2.), (.069, .069, tile_height), look["WhitePlastic"])
    rise = float(pose[2, 3] + top - .01 - board_z)
    if rise > .0002:
        cuboid(stage, path + "/Spacer", (0., 0., board_z-pose[2, 3]+rise/2.), (.077, .117, rise), look["Dock"])
    image = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), marker_id, 6)
    if marker_id == 4:
        image = image[::-1, ::-1]
    unit = rack["marker_side_m"] / 6.
    for row, col in np.argwhere(image == 0):
        cuboid(stage, f"{path}/Ink_{row}_{col}", ((float(col)-2.5)*unit, (2.5-float(row))*unit, -.00006),
               (unit, unit, .00012), look["Ink"], collision=False)


def seat_robot_base(stage, world_from_base, table_z, look):
    # The CAD bases belong to the rack boxes. This adapter closes the assumed worktop-to-base stack.
    x, y, z = world_from_base[:3, 3]
    normal = world_from_base[:3, 2]
    corners = [(x+sx*.110, y-.008+sy*.060) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    top_z = [z - (normal[0]*(px-x) + normal[1]*(py-y))/normal[2] for px, py in corners]
    if min(top_z) <= table_z:
        raise ValueError("The V4 base has insufficient height for the worktop adapter")
    points = [(px, py, table_z) for px, py in corners] + [(px, py, tz) for (px, py), tz in zip(corners, top_z)]
    faces = [(3, 2, 1, 0), (4, 5, 6, 7)] + [(i, (i+1)%4, (i+1)%4+4, i+4) for i in range(4)]
    bind(mesh(stage, ROOT + "/RobotMount/Adapter", points, faces, "none"), look["Black"])


def attach_wrist(stage, camera, assembly, d435, look):
    flange_from_cv = exact_rotation(camera["sdk_flange_from_color_optical"])
    fixed_cv = UsdGeom.Xform.Define(stage, SDK_FLANGE + "/WristColorOptical")
    set_pose(fixed_cv, flange_from_cv)
    color_lens = d435["optical_centers_m"]["OpticalView"]
    # CAD axes are right/forward/up. OpenCV uses right/down/forward.
    housing_from_cv = homogeneous(BOX_AXES, color_lens)
    flange_from_housing = flange_from_cv @ np.linalg.inv(housing_from_cv)
    frame = UsdGeom.Xform.Define(stage, WRIST)
    set_pose(frame, flange_from_housing)
    housing = UsdGeom.Xform.Define(stage, WRIST + "/D435").GetPrim()
    housing.GetReferences().AddReference("./d435.usdc")
    housing.SetCustomDataByKey("cameraModel", "RealSense D435")
    housing_collider = cuboid(stage, WRIST + "/HousingCollision", (0., 0., 0.), d435["size_m"], look["Black"])
    UsdGeom.Imageable(housing_collider).MakeInvisible()

    # Align the bracket's machined camera plate with the back of the D435 CAD housing.
    forward = np.array(assembly["bracket_camera_face_normal_in_step"])
    forward /= np.linalg.norm(forward)
    right = np.array([1., 0., .00494])
    right -= forward * np.dot(right, forward)
    right /= np.linalg.norm(right)
    orientation = np.stack((right, forward, np.cross(right, forward)))
    center = np.array(assembly["bracket_camera_face_point_in_step_m"])
    center[0] = assembly["bracket_camera_center_x_in_step_m"]
    at_back = np.array([0., -d435["size_m"][1]/2., 0.])
    mount = homogeneous(orientation, at_back - orientation @ center)
    cad_part(stage, WRIST + "/Bracket", "CameraBracket", "Surface", mount, look["Black"], "convexDecomposition")

    width, height = camera["image_wh"]
    (fx, _, cx), (_, fy, cy), _ = camera["intrinsics_px"]
    ap_x = 36.
    focal = fx * ap_x / width
    ap_y = focal * height / fy
    rgb = UsdGeom.Camera.Define(stage, WRIST + "/OpticalView")
    set_pose(rgb, housing_from_cv @ OPENCV_FROM_USD_CAMERA)
    rgb.CreateHorizontalApertureAttr(ap_x)
    rgb.CreateVerticalApertureAttr(ap_y)
    rgb.CreateHorizontalApertureOffsetAttr((width/2.-cx)*ap_x/width)
    rgb.CreateVerticalApertureOffsetAttr((cy-height/2.)*ap_y/height)
    rgb.CreateFocalLengthAttr(focal)
    rgb.CreateClippingRangeAttr(Gf.Vec2f(.008, 3.))
    rgb.GetPrim().CreateAttribute("sensor:fps", Sdf.ValueTypeNames.Int).Set(camera["fps"])
    depth = d435["optical_centers_m"]["DepthView"]
    depth_focal = 18. / math.tan(math.radians(87./2.))
    aim_camera(stage, WRIST + "/DepthView", depth, (depth[0], depth[1]+1., depth[2]), focal=depth_focal,
               aperture=(36., 2.*depth_focal*math.tan(math.radians(58./2.))), clip=(.28, 3.))


def build_robot(stage, world_from_base, config, d435, cad, look, table_z):
    spec = config["robot"]
    assembly = config["assembly"]
    seat_robot_base(stage, world_from_base, table_z, look)
    robot = UsdGeom.Xform.Define(stage, ARM)
    root = robot.GetPrim()
    root.GetReferences().AddReference("./piper_x.usdc")
    root.SetCustomDataByKey("robotModel", "AgileX Piper-X")
    robot.ClearXformOpOrder()
    set_pose(robot, world_from_base)
    base = usd_matrix(world_from_base)
    home = {f"joint{i}": math.degrees(q) for i, q in enumerate(spec["survey_seed_rad"], 1)}
    opening = spec["initial_gripper_command_m"]
    home["gripper"] = opening
    mimic = {"gripper_joint1": opening/2., "gripper_joint2": -opening/2.}
    limits = {f"joint{i}": [math.degrees(lo), math.degrees(hi)] for i, (lo, hi) in enumerate(spec["joint_limits_rad"], 1)}
    joint_prims = {}
    for prim in Usd.PrimRange(root):
        name = prim.GetName()
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            prim.AddAppliedSchema("PhysxRigidBodyAPI")
            prim.CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool, custom=False).Set(True)
        if not prim.IsA(UsdPhysics.Joint):
            continue
        joint_prims[name] = prim
        if name == "root_joint":
            joint = UsdPhysics.Joint(prim)
            quat = base.ExtractRotationQuat()
            joint.CreateLocalPos0Attr(Gf.Vec3f(*base.ExtractTranslation()))
            joint.CreateLocalRot0Attr(Gf.Quatf(float(quat.GetReal()), Gf.Vec3f(*quat.GetImaginary())))
        if name in limits:
            joint = UsdPhysics.RevoluteJoint(prim)
            joint.GetLowerLimitAttr().Set(limits[name][0])
            joint.GetUpperLimitAttr().Set(limits[name][1])
        if name in home or name in mimic:
            kind = "angular" if name in limits else "linear"
            prim.AddAppliedSchema(f"PhysicsJointStateAPI:{kind}")
            position = home[name] if name in home else mimic[name]
            prim.CreateAttribute(f"state:{kind}:physics:position", Sdf.ValueTypeNames.Float, custom=False).Set(position)
        if name in home:
            drive = UsdPhysics.DriveAPI.Apply(prim, kind)
            drive.CreateTargetPositionAttr(position)
            drive.CreateStiffnessAttr(480. if kind == "angular" else 1200.)
            drive.CreateDampingAttr(25. if kind == "angular" else 75.)
            drive.CreateMaxForceAttr(100. if kind == "angular" else 30.)
    maximum = spec["max_gripper_command_m"]
    for name, lo, hi in (("gripper", 0., maximum), ("gripper_joint1", 0., maximum/2.),
                         ("gripper_joint2", -maximum/2., 0.)):
        joint = UsdPhysics.PrismaticJoint(joint_prims[name])
        joint.GetLowerLimitAttr().Set(lo)
        joint.GetUpperLimitAttr().Set(hi)
    pose_robot_links(stage, root, {**home, **mimic})
    flange = UsdGeom.Xform.Define(stage, SDK_FLANGE)
    set_translation(flange.GetPrim(), (0., 0., spec["sdk_flange_offset_m"]))
    tcp = UsdGeom.Xform.Define(stage, SDK_FLANGE + "/TCP")
    set_translation(tcp.GetPrim(), (0., 0., spec["tcp_offset_m"]))
    attach_wrist(stage, config["d435"], assembly, d435, look)

    bounds = np.asarray(cad["parts"]["Finger"]["source_bounds_mm"])/1000.
    finger_to_flange = (UsdPhysics.Joint(joint_prims["gripper_base_joint"]).GetLocalPos0Attr().Get()[2]
                        + UsdPhysics.Joint(joint_prims["gripper_joint1"]).GetLocalPos0Attr().Get()[2])
    contact_y = spec["sdk_flange_offset_m"] + spec["tcp_offset_m"] - float(finger_to_flange)
    tip = assembly["finger_tip_y_in_step_m"]
    finger_pose = homogeneous(np.diag([-1., -1., 1.]), [bounds[:, 0].mean(), contact_y+tip, -bounds[0, 2]])
    finger = material(stage, "CADFinger", (.018, .022, .025), roughness=.62, friction=.43)
    for index in (1, 2):
        path = f"{ARM}/gripper_link{index}"
        link = stage.GetPrimAtPath(path)
        for name in ("visuals", "collisions"):
            child = link.GetChild(name)
            if child:
                child.SetActive(False)
        cad_part(stage, path + "/FingerCAD", "Finger", "Surface", finger_pose, finger, "convexDecomposition")


def build_scene(folder, previous, cad_dir, inputs, config):
    old_config = json.loads(CONFIG.with_name("observed_station.json").read_text())
    fixtures = deepcopy(old_config)
    fixtures["table"]["xy_bounds_m"][2] = config["assembly"]["table_front_y_m"]
    vial = fixtures["vial"]
    rack = config["rack"]
    slot_floor = rack["tube_top_m"] - vial["body_height_m"] - vial["cap_height_m"]
    if not vial["cap_diameter_m"] < rack["clear_width_m"] or slot_floor <= -.048:
        raise ValueError("The vial dimensions do not fit the V4 slot and CAD box")
    source_photo = inputs / "v4/images/03_wrist_observation.png"
    source_guide = inputs / "v4/simulation_scene_reference.md"
    observation = observe_v4(source_photo, config)
    if tuple(sum(row.count("1") for row in bitmap) for bitmap in observation["occupancy"].values()) != (62, 53):
        raise ValueError("The V4 source frame does not reproduce its documented 62 and 53 occupied slots")
    shutil.copytree(cad_dir, folder / "cad")
    cad = json.loads((cad_dir / "step_provenance.json").read_text())
    for name in ("d435.usdc", "D435-LICENSE.txt", "d435_provenance.json", "piper_x.usdc",
                 "Piper-X-LICENSE.txt", "piper_x_provenance.json"):
        shutil.copyfile(previous / name, folder / name)
    d435 = json.loads((folder / "d435_provenance.json").read_text())
    build_vial(folder / "vial.usdc", vial)
    add_vial_rim(folder / "vial.usdc")

    scene_file = folder / "automatic_sorting_station.usda"
    stage = new_stage(scene_file, "/World")
    stage.GetDefaultPrim().SetCustomDataByKey("measurementCase", config["measurement_case"])
    stage.SetTimeCodesPerSecond(30.)
    physics = UsdPhysics.Scene.Define(stage, "/World/Physics")
    physics.CreateGravityDirectionAttr(Gf.Vec3f(0., 0., -1.))
    physics.CreateGravityMagnitudeAttr(9.81)
    prim = physics.GetPrim()
    prim.AddAppliedSchema("PhysxSceneAPI")
    for key, attr_type, value in (("timeStepsPerSecond", Sdf.ValueTypeNames.Int, 240),
                                  ("enableGPUDynamics", Sdf.ValueTypeNames.Bool, False),
                                  ("enableCCD", Sdf.ValueTypeNames.Bool, True)):
        prim.CreateAttribute(f"physxScene:{key}", attr_type, custom=False).Set(value)
    stage.DefinePrim(ROOT, "Xform")
    stage.DefinePrim("/World/Tubes", "Xform")
    look = color_materials(stage)
    old_calibration = json.loads((inputs / "review/camera_calibration.json").read_text())
    photos = inputs / "photos"
    build_table(stage, fixtures, look, folder, photos, old_calibration)
    table_z = fixtures["table"]["surface_z_m"]
    board = fixtures["board"]
    board_z = table_z + board["thickness_m"]
    plate = make_guide(stage, ROOT + "/PerforatedPlate", {**board, "guide_thickness_m": board["thickness_m"]},
                       rows=board["rows"], columns=board["columns"], segments_per_edge=3)
    set_translation(plate, (*board["center_xy_m"], table_z))
    bind(plate, look["Board"])
    left_x, left_y = rack["markers"]["4"]
    rack_z = board_z - config["assembly"]["rack_dock_pocket_floor_rack_z_m"] + .01
    world_from_rack = homogeneous(WORLD_FROM_RACK_AXES, [-left_y, left_x, rack_z])
    world_from_base = world_from_rack @ np.linalg.inv(exact_rotation(config["base_from_rack"]))
    set_pose(UsdGeom.Xform.Define(stage, RACK_FRAME), world_from_rack)

    bitmaps = observation["occupancy"]
    labels = label_atlas({name: {"occupancy": bitmap} for name, bitmap in bitmaps.items()}, folder / "textures/vial_qr.png")
    look["VialLabel"] = material(stage, "VialLabel", (.8, .8, .8), roughness=.83)
    texture_color(stage, look["VialLabel"], "./textures/vial_qr.png", "clamp")
    for number, name in ((1, "Rack_A"), (2, "Rack_B")):
        offset = (number-1) * rack["offset_between_boxes_m"]
        transform = world_from_rack @ homogeneous(np.eye(3), [0., offset, 0.])
        build_rack(stage, name, number, transform, rack, config["assembly"], vial, look, labels, bitmaps[name], slot_floor)
    for marker_id in (4, 3):
        build_marker(stage, marker_id, world_from_rack, rack, config["assembly"], board_z, look)
    build_scanner(stage, fixtures, board_z, look)
    build_robot(stage, world_from_base, config, d435, cad, look, table_z)

    exterior = solve_cameras(sorted(photos.glob("view_*.jpg")), rack["marker_side_m"])
    build_cameras(stage, exterior, rack_z+rack["marker_z_m"])
    overview = UsdGeom.Camera.Get(stage, "/World/Cameras/Overview")
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(1.48, -1.19, 1.90), Gf.Vec3d(.36, .02, .88), Gf.Vec3d(0, 0, 1))
    overview.GetOrderedXformOps()[0].Set(view.GetInverse())
    overview.GetFocalLengthAttr().Set(33.)
    fill = UsdLux.RectLight.Define(stage, "/World/Lighting/WorkbenchFill")
    fill.CreateIntensityAttr(540.)
    fill.CreateWidthAttr(.65)
    fill.CreateHeightAttr(.58)
    fill.AddTranslateOp().Set(Gf.Vec3d(.25, -.02, 1.62))
    stage.Save()
    if not UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(scene_file)), str(folder / "automatic_sorting_station.usdz")):
        raise RuntimeError("Could not package the measured station")
    evidence = {"measurement_case": config["measurement_case"], "source_guide_sha256": hashlib.sha256(source_guide.read_bytes()).hexdigest(),
                "geometry": config, "observation": observation, "world_from_rack": world_from_rack.tolist(),
                "world_from_base": world_from_base.tolist(), "slot_floor_rack_z_m": slot_floor,
                "f6_center_in_base_m": (np.asarray(config["base_from_rack"]) @ [*slots_in_rack(rack, 2)[5, 5], 1.])[:3].tolist()}
    (folder / "v4_scene_evidence.json").write_text(json.dumps(evidence, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--previous", type=Path, required=True)
    parser.add_argument("--cad", type=Path, required=True)
    parser.add_argument("--references", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists():
        raise FileExistsError(f"Use a fresh revision directory: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".v4-build-", dir=output.parent) as scratch:
        assembly = Path(scratch) / "scene"
        assembly.mkdir()
        build_scene(assembly, args.previous.resolve(), args.cad.resolve(), args.references.resolve(), json.loads(args.config.read_text()))
        assembly.rename(output)
    print(output / "automatic_sorting_station.usdz")


if __name__ == "__main__":
    main()
