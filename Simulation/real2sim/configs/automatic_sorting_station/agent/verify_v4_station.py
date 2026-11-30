"""Verify the V4 CAD assembly, optics, and mechanical behavior in Isaac Sim."""

import argparse
import hashlib
import json
from pathlib import Path
import traceback

import numpy as np

from v4_reference import ARM, MARKER_IDS, OPENCV_FROM_USD_CAMERA, RACK_FRAME, ROOT, SDK_FLANGE, WRIST
from v4_reference import marker_corners, observed_markers, project, slots_in_rack


def world_pose(stage, path, cache=None):
    cache = cache if cache is not None else UsdGeom.XformCache()
    return np.array(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T


def rms_2d(left, right):
    return float(np.sqrt(np.mean(np.sum((left-right)**2, axis=-1))))


def step(world, count):
    for _ in range(count):
        world.step(render=False)


def verify_geometry(stage, cfg):
    rack = cfg["rack"]
    b_r = np.linalg.inv(world_pose(stage, ARM)) @ world_pose(stage, RACK_FRAME)
    if not np.allclose(b_r, cfg["base_from_rack"], atol=2e-8, rtol=0):
        raise RuntimeError("The stage base-to-rack transform differs from the V4 reference")
    f_c = np.linalg.inv(world_pose(stage, SDK_FLANGE)) @ world_pose(stage, SDK_FLANGE + "/WristColorOptical")
    if not np.allclose(f_c, cfg["d435"]["sdk_flange_from_color_optical"], atol=2e-8, rtol=0):
        raise RuntimeError("The D435 hand-eye transform differs from the V4 reference")
    b_f = np.linalg.inv(world_pose(stage, ARM)) @ world_pose(stage, SDK_FLANGE)
    reference = cfg["robot"]
    flange_error = float(np.linalg.norm(b_f[:3, 3] - reference["survey_sdk_flange_xyz_m"]))
    tcp = np.linalg.inv(world_pose(stage, SDK_FLANGE)) @ world_pose(stage, SDK_FLANGE + "/TCP")
    if flange_error > .00002 or not np.allclose(tcp[:3, 3], [0., 0., reference["tcp_offset_m"]], atol=1e-9):
        raise RuntimeError(f"The survey seed or TCP transform differs from V4. Flange error {flange_error} m")
    t_w_r = world_pose(stage, RACK_FRAME)
    r_w = np.linalg.inv(t_w_r)
    groups = {"CameraBracket": [WRIST+"/Bracket/Surface"],
              "Finger": [ARM+f"/gripper_link{i}/FingerCAD/Surface" for i in (1, 2)],
              "MarkerHolder": [ROOT+f"/Markers/Marker_{i:02d}/Holder/Surface" for i in MARKER_IDS],
              "RackDock": [ROOT+f"/Rack_{i}/Dock/Surface" for i in ("A", "B")],
              "TubeBox": [ROOT+f"/Rack_{i}/{part}/Surface" for i in ("A", "B") for part in ("Shell", "Lid/CAD")]}
    for paths in groups.values():
        for path in paths:
            prim = stage.GetPrimAtPath(path)
            if not prim.IsA(UsdGeom.Mesh) or not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
                raise RuntimeError(f"Missing CAD visual or collision mesh at {path}")
    for name, number in (("Rack_A", 1), ("Rack_B", 2)):
        parent = stage.GetPrimAtPath(f"{ROOT}/{name}/Slots")
        measured = np.zeros((10, 10, 3))
        identifiers = set()
        children = parent.GetChildren()
        for slot in children:
            row = slot.GetAttribute("tubeSlot:row").Get()
            col = slot.GetAttribute("tubeSlot:column").Get()
            identifiers.add(slot.GetAttribute("tubeSlot:id").Get())
            measured[row-1, col-1] = (r_w @ world_pose(stage, slot.GetPath()))[:3, 3]
        if len(children) != 100 or len(identifiers) != 100 or not np.allclose(measured, slots_in_rack(rack, number), atol=1e-8):
            raise RuntimeError(f"Wrong V4 slot map for {name}")
    for marker_id, points in marker_corners(rack).items():
        path = f"{ROOT}/Markers/Marker_{marker_id:02d}"
        center = (r_w @ world_pose(stage, path))[:3, 3]
        if not np.allclose(center, points.mean(axis=0), atol=1e-8):
            raise RuntimeError(f"Wrong placement of marker {marker_id}")
    for removed in ("DeskBoom", "RearSupplies"):
        if stage.GetPrimAtPath(f"{ROOT}/{removed}"):
            raise RuntimeError(f"Unexpected backdrop geometry {removed}")
    f6 = (b_r @ [*slots_in_rack(rack, 2)[5, 5], 1.])[:3]
    return {"step_parts": {key: len(paths) for key, paths in groups.items()}, "slot_count": 200,
            "box_offset_m": rack["offset_between_boxes_m"], "slot_pitch_m": rack["pitch_m"],
            "slot_clear_width_m": rack["clear_width_m"], "marker_side_m": rack["marker_side_m"],
            "sdk_flange_survey_position_error_m": flange_error, "f6_in_robot_base_m": f6.tolist()}


def verify_wells(stage, query):
    output = {}
    for name in ("Rack_A", "Rack_B"):
        root = f"{ROOT}/{name}"
        seats = {}
        first = stage.GetPrimAtPath(root + "/Slots").GetChildren()
        cache = UsdGeom.XformCache()
        for slot in first:
            row = slot.GetAttribute("tubeSlot:row").Get()
            col = slot.GetAttribute("tubeSlot:column").Get()
            seats[row, col] = world_pose(stage, slot.GetPath(), cache)[:3, 3]
        dz = float(stage.GetPrimAtPath(root).GetAttribute("tubeRack:floorZLocalM").Get())

        def nearest(point):
            hits = []

            def collect(hit):
                if str(hit.collision).startswith(root + "/"):
                    hits.append((float(hit.distance), str(hit.collision), float(hit.position[2])))
                return True

            start = (float(point[0]), float(point[1]), float(point[2]+.14))
            query.raycast_all(start, (0., 0., -1.), .21, collect)
            return min(hits) if hits else (None, "", None)

        dividers = 0
        for (r, c), center in seats.items():
            _, collider, z = nearest(center)
            if collider != root + "/SlotFloor" or abs(z - (center[2]+dz)) > .0001:
                raise RuntimeError(f"Closed or misplaced well {name} {r},{c} at {collider}")
            for neighbor in ((r+1, c), (r, c+1)):
                if neighbor in seats:
                    _, divider, _ = nearest((center+seats[neighbor])*.5)
                    if not divider.startswith(root + "/Dividers/"):
                        raise RuntimeError(f"Missing divider in {name} between {(r, c)} and {neighbor}: {divider}")
                    dividers += 1
        output[name] = {"open_wells": len(seats), "dividers_checked": dividers}
    return output


def verify_vials(world, vials, evidence):
    stage = world.stage
    bitmap = evidence["observation"]["occupancy"]
    expected = {f"/World/Tubes/{rack}_R{row:02d}_C{col:02d}" for rack, rows in bitmap.items()
                for row, items in enumerate(rows, 1) for col, value in enumerate(items, 1) if value == "1"}
    if set(vials.prim_paths) != expected:
        raise RuntimeError("The staged vials differ from the 200-well V4 occupancy map")
    paths = [stage.GetPrimAtPath(p).GetRelationship("tube:initialSlot").GetTargets()[0] for p in vials.prim_paths]
    cache = UsdGeom.XformCache()
    floors = np.array([world_pose(stage, p, cache)[:3, 3] for p in paths])
    floors[:, 2] += evidence["slot_floor_rack_z_m"]
    groups = {name: [i for i, path in enumerate(paths) if str(path).startswith(f"{ROOT}/{name}/Slots/")]
              for name in bitmap}
    releases = np.array([i for items in groups.values() for i in (items[0], items[-1])], dtype=np.int32)
    target = floors[releases].copy()
    target[:, 2] += .055
    vials.set_world_poses(positions=target, orientations=np.tile([1., 0., 0., 0.], (4, 1)), indices=releases)
    vials.set_velocities(np.zeros((4, 6)), indices=releases)
    step(world, 480)
    position, rotation = vials.get_world_poses()
    speed = np.linalg.norm(vials.get_velocities()[:, :3], axis=1)
    errors = position - floors
    xy = np.linalg.norm(errors[:, :2], axis=1)
    z = np.abs(errors[:, 2])
    tilt = np.degrees(np.arccos(np.clip(1. - 2.*np.sum(rotation[:, 1:3]**2, axis=1), -1., 1.)))
    if not (np.isfinite(position).all() and (xy < .002).all() and (z < .0009).all() and
            (tilt < 6.).all() and (speed < .008).all()):
        worst = int(np.argmax(z))
        raise RuntimeError(f"Vial seating failed at {paths[worst]}. Max xy {xy.max()} z {z.max()} "
                           f"tilt {tilt.max()} speed {speed.max()}")
    return {"loaded_by_rack": {key: len(indices) for key, indices in groups.items()},
            "released_vials": [str(paths[i]) for i in releases], "max_xy_error_m": float(xy.max()),
            "max_height_error_m": float(z.max()), "max_tilt_deg": float(tilt.max()), "max_speed_m_s": float(speed.max())}


def finger_gap(stage):
    cache = UsdGeom.XformCache()
    direction = world_pose(stage, ARM+"/gripper_link1", cache)[:3, 2]
    coordinates = []
    for i in (1, 2):
        path = ARM + f"/gripper_link{i}/FingerCAD/Surface"
        points = np.array(UsdGeom.Mesh.Get(stage, path).GetPointsAttr().Get())
        transform = world_pose(stage, path, cache)
        tips = points[points[:, 1] < -.051]
        coordinates.append((tips @ transform[:3, :3].T + transform[:3, 3]) @ direction)
    return float(coordinates[0].min() - coordinates[1].max())


def verify_robot(world, robot, cfg):
    names = list(robot.dof_names)
    arm_names = [f"joint{i}" for i in range(1, 7)]
    arm = np.array([names.index(n) for n in arm_names], dtype=np.int32)
    grip = np.array([names.index(n) for n in ("gripper", "gripper_joint1", "gripper_joint2")], dtype=np.int32)
    home = np.array(cfg["robot"]["survey_seed_rad"])
    before = robot.get_joint_positions()[0, arm].copy()
    base = world_pose(world.stage, ARM+"/base_link")[:3, 3]
    target = home + np.deg2rad([4., 3., -4., -3., -3., 4.])
    limits = robot.get_dof_limits()[0, arm]
    if (target < limits[:, 0]).any() or (target > limits[:, 1]).any():
        raise RuntimeError("The six-axis probe target exceeds a V4 joint limit")
    robot.set_joint_position_targets(target[None], joint_indices=arm)
    step(world, 288)
    actual = robot.get_joint_positions()[0, arm].copy()
    robot.set_joint_position_targets(home[None], joint_indices=arm)
    step(world, 288)
    returned = robot.get_joint_positions()[0, arm].copy()
    startup = float(np.rad2deg(abs(before-home)).max())
    error = float(np.rad2deg(abs(actual-target)).max())
    return_error = float(np.rad2deg(abs(returned-home)).max())
    drift = float(np.linalg.norm(base-world_pose(world.stage, ARM+"/base_link")[:3, 3]))
    if startup >= 1.7 or max(error, return_error) >= 1.4 or drift >= .0005 or not (abs(actual-before) > np.deg2rad(1.)).all():
        raise RuntimeError(f"Piper-X drive probe failed. Initial {startup}, moved {error}, return {return_error}, base drift {drift}")
    initial = robot.get_joint_positions()[0, grip].copy()
    initial_gap = finger_gap(world.stage)
    opening = float(initial[0]) + .024
    robot.set_joint_position_targets(np.array([[opening]]), joint_indices=grip[:1])
    step(world, 240)
    measured = robot.get_joint_positions()[0, grip].copy()
    open_gap = finger_gap(world.stage)
    robot.set_joint_position_targets(initial[None, :1], joint_indices=grip[:1])
    step(world, 240)
    grip_return = float(abs(robot.get_joint_positions()[0, grip]-initial).max())
    if abs(open_gap-initial_gap-.024) > .001 or abs(measured-opening*np.array([1., .5, -.5])).max() >= .001 or grip_return >= .001:
        raise RuntimeError(f"CAD fingers failed the opening check. Initial gap {initial_gap}, open gap {open_gap}")
    return {"six_axes": arm_names, "initial_error_deg": startup, "probe_error_deg": error, "return_error_deg": return_error,
            "base_drift_m": drift, "finger_initial_gap_m": initial_gap, "finger_open_gap_m": open_gap,
            "gripper_return_error_m": grip_return}


def capture(world, path, size, channel):
    import omni.replicator.core as rep

    product = rep.create.render_product(path, tuple(size))
    annotator = rep.AnnotatorRegistry.get_annotator(channel)
    annotator.attach([product.path])
    try:
        for _ in range(28):
            world.render()
        frame = annotator.get_data()
        if not isinstance(frame, np.ndarray) or frame.shape[:2] != tuple(size[::-1]):
            raise RuntimeError(f"No usable {channel} frame from {path}")
        return frame.copy()
    finally:
        annotator.detach([product.path])
        product.destroy()


def verify_views(world, cfg, source, reference, output):
    from PIL import Image, ImageDraw

    external_views = ["Overview", "Overhead", "view_04"]
    if world.stage.GetPrimAtPath("/World/Cameras/ScannerDetail"):
        external_views.append("ScannerDetail")
    for name in external_views:
        rgb = capture(world, f"/World/Cameras/{name}", (1200, 900), "rgb")[..., :3]
        Image.fromarray(rgb).save(output / (name.lower()+".png"))
    camera = cfg["d435"]
    path = WRIST + "/OpticalView"
    rgb = capture(world, path, camera["image_wh"], "rgb")[..., :3]
    wrist = Image.fromarray(rgb)
    wrist.save(output / "d435_rgb.png")
    real = Image.open(source).convert("RGB")
    panel = Image.new("RGB", (2*real.width, real.height+30), (245, 245, 245))
    panel.paste(real, (0, 30))
    panel.paste(wrist, (real.width, 30))
    draw = ImageDraw.Draw(panel)
    draw.text((10, 8), "V4 observation 1", fill=(30, 30, 30))
    draw.text((real.width+10, 8), "Isaac Sim D435 at the survey pose", fill=(30, 30, 30))
    panel.save(output / "wrist_comparison.jpg", quality=95)

    found = observed_markers(rgb)
    uv = np.concatenate([found[marker_id] for marker_id in MARKER_IDS])
    known = np.concatenate([reference["markers_px"][str(marker_id)] for marker_id in MARKER_IDS])
    world_from_cv = world_pose(world.stage, path) @ OPENCV_FROM_USD_CAMERA
    camera_from_rack = np.linalg.inv(world_from_cv) @ world_pose(world.stage, RACK_FRAME)
    projected = project(np.concatenate(list(marker_corners(cfg["rack"]).values())), camera_from_rack, camera["intrinsics_px"])
    analytic_error = rms_2d(uv, projected)
    photo_error = rms_2d(uv, known)
    if analytic_error > 2.5 or photo_error > 3.5:
        raise RuntimeError(f"Rendered D435 marker alignment failed. Intrinsics RMS {analytic_error:.3f} px, reference RMS {photo_error:.3f} px")

    depth = capture(world, WRIST+"/DepthView", (848, 480), "distance_to_image_plane").reshape(480, 848)
    valid = np.isfinite(depth) & (depth >= .28) & (depth <= 3.)
    if valid.mean() <= .05 or float(np.ptp(depth[valid])) <= .05:
        raise RuntimeError("The V4 D435 depth channel did not capture the workstation")
    image = np.zeros_like(depth, dtype=np.uint8)
    image[valid] = np.clip(250.-170.*(depth[valid]-.28), 24., 250.).astype(np.uint8)
    Image.fromarray(image).save(output / "d435_depth.png")
    return {"image_wh": camera["image_wh"], "marker_rms_to_projection_px": analytic_error,
            "marker_rms_to_recorded_image_px": photo_error, "ideal_depth_valid_fraction": float(valid.mean()),
            "ideal_depth_range_m": [float(depth[valid].min()), float(depth[valid].max())]}


def main():
    global UsdGeom, UsdPhysics
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--source-image", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    scene = args.scene.resolve(strict=True)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    evidence = json.loads(scene.with_name("v4_scene_evidence.json").read_text())
    cfg = evidence["geometry"]
    if hashlib.sha256(args.source_image.read_bytes()).hexdigest() != evidence["observation"]["image_sha256"]:
        raise ValueError("The image differs from the one used to assemble this scene")

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "multi_gpu": False, "active_gpu": 0, "physics_gpu": 0,
                         "renderer": "RaytracedLighting"})
    report = {"scene": str(scene), "source_sha256": hashlib.sha256(scene.read_bytes()).hexdigest(),
              "measurement_case": cfg["measurement_case"], "backend": "Isaac Sim 5.1, PhysX CPU and RTX", "ok": False}
    world = None
    try:
        from isaacsim.core.api import World
        from isaacsim.core.prims import Articulation, RigidPrim
        from isaacsim.core.utils.stage import open_stage
        from omni.physx import get_physx_scene_query_interface
        from pxr import UsdGeom, UsdPhysics

        if not open_stage(str(scene)):
            raise RuntimeError("Could not open the packaged V4 scene")
        world = World(physics_dt=1/240, rendering_dt=1/30, stage_units_in_meters=1, physics_prim_path="/World/Physics",
                      set_defaults=False, backend="numpy", device="cpu")
        report["geometry"] = verify_geometry(world.stage, cfg)
        print("V4_GEOMETRY_OK", flush=True)
        vials = world.scene.add(RigidPrim(prim_paths_expr="/World/Tubes/Rack_.*", name="vials"))
        robot = world.scene.add(Articulation(prim_paths_expr=ARM, name="piper_x", reset_xform_properties=False))
        world.reset()
        step(world, 240)
        report["robot"] = verify_robot(world, robot, cfg)
        print("V4_ROBOT_OK", flush=True)
        report["d435"] = verify_views(world, cfg, args.source_image, evidence["observation"], output)
        print("V4_D435_OK", report["d435"], flush=True)
        report["wells"] = verify_wells(world.stage, get_physx_scene_query_interface())
        report["vials"] = verify_vials(world, vials, evidence)
        print("V4_WELLS_AND_DROP_OK", flush=True)
        report["ok"] = True
        print("V4_STATION_OK", flush=True)
    except Exception as error:
        report["error"] = str(error)
        print(f"V4_STATION_ERROR {error}", flush=True)
        traceback.print_exc()
        raise
    finally:
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        if world is not None:
            world.stop()
        app.close()


if __name__ == "__main__":
    main()
