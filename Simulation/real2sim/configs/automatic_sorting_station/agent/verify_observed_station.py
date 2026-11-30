"""Run the photo-aligned workstation in headless Isaac Sim 5.1."""
# ruff: noqa: E402 -- Kit must start before runtime imports.

import argparse
import hashlib
import json
from pathlib import Path


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--scene", type=Path, required=True)
parser.add_argument("--output", type=Path, required=True)
parser.add_argument("--physics-only", action="store_true")
args = parser.parse_args()
scene_file = args.scene.resolve(strict=True)
args.output.mkdir(parents=True, exist_ok=False)

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "multi_gpu": False, "active_gpu": 0, "physics_gpu": 0,
                     "renderer": "RaytracedLighting"})

import numpy as np
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation, RigidPrim
from isaacsim.core.utils.stage import open_stage
from isaacsim.core.version import get_version
from omni.physx import get_physx_scene_query_interface
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from station_qr import SCANNER_CAMERA


ROOT = "/World/Workstation"
ARM = ROOT + "/Robot"
WRIST = ARM + "/gripper_base/WristCamera"


def translation(cache, prim):
    return np.array(cache.GetLocalToWorldTransform(prim).ExtractTranslation(), dtype=np.float64)


def step(world, count):
    for _ in range(count):
        world.step(render=False)


def verify_layout(stage):
    cache = UsdGeom.XformCache()
    groups = ("Rack_A", "Rack_B", "Markers/Marker_03", "Markers/Marker_04", "BarcodeScanner", "RobotMount/Plate")
    objects = {name: stage.GetPrimAtPath(f"{ROOT}/{name}") for name in groups}
    rack_y = [float(translation(cache, objects[f"Rack_{name}"])[1]) for name in ("A", "B")]
    marker_y = [float(translation(cache, objects[f"Markers/Marker_{name}"])[1]) for name in ("03", "04")]
    axis = Gf.Vec3d(1., 0., 0.)
    worktop = stage.GetPrimAtPath(ROOT + "/Table/Worktop")
    table_x = cache.GetLocalToWorldTransform(worktop).TransformDir(axis).GetNormalized()
    angles = {}
    for name, prim in objects.items():
        local_x = cache.GetLocalToWorldTransform(prim).TransformDir(axis).GetNormalized()
        cosine = abs(Gf.Dot(table_x, local_x))
        angles[name] = float(np.degrees(np.arccos(np.clip(cosine, 0., 1.))))
    if max(abs(rack_y[0] - rack_y[1]), abs(marker_y[0] - marker_y[1])) > .000001 or max(angles.values()) > .001:
        raise RuntimeError("The racks and accessory mounts are not aligned with the worktop axes")
    for removed in ("DeskBoom", "RearSupplies"):
        if stage.GetPrimAtPath(f"{ROOT}/{removed}"):
            raise RuntimeError(f"Unexpected backdrop geometry: {removed}")
    tubes = stage.GetPrimAtPath("/World/Tubes").GetChildren()
    codes = {vial.GetAttribute("tube:qrPayload").Get() for vial in tubes if vial.GetChild("QRCode").IsA(UsdGeom.Mesh)}
    if None in codes or len(codes) != len(tubes) or not stage.GetPrimAtPath(SCANNER_CAMERA).IsA(UsdGeom.Camera):
        raise RuntimeError("The scanner camera or unique vial labels are missing")

    housing = stage.GetPrimAtPath(WRIST + "/D435")
    if not housing or housing.GetCustomDataByKey("cameraModel") != "RealSense D435":
        raise RuntimeError("The D435 CAD housing is missing")
    meshes = [prim for prim in Usd.PrimRange(housing) if prim.IsA(UsdGeom.Mesh)]
    to_housing = cache.GetLocalToWorldTransform(housing).GetInverse()
    bounds = Gf.Range3d()
    for part in meshes:
        low, high = UsdGeom.Mesh(part).GetExtentAttr().Get()
        to_local = cache.GetLocalToWorldTransform(part) * to_housing
        part_bbox = Gf.BBox3d(Gf.Range3d(Gf.Vec3d(low), Gf.Vec3d(high)), to_local)
        bounds.UnionWith(part_bbox.ComputeAlignedRange())
    dimensions = tuple(bounds.GetSize())
    if not meshes or not np.allclose(dimensions, (.09, .02505, .025), atol=.0005, rtol=0):
        raise RuntimeError(f"Unexpected D435 geometry: {dimensions}")
    return {"rack_y_m": rack_y, "marker_y_m": marker_y, "angle_to_worktop_axes_deg": angles,
            "removed_groups": ["DeskBoom", "RearSupplies"], "unique_qr_labels": len(codes),
            "d435": {"cad_mesh_count": len(meshes), "housing_size_m": dimensions}}


def verify_wells(stage, name, query):
    root = f"{ROOT}/{name}"
    cache = UsdGeom.XformCache()
    slots = stage.GetPrimAtPath(root + "/Slots").GetChildren()
    centers = {(p.GetAttribute("tubeSlot:row").Get(), p.GetAttribute("tubeSlot:column").Get()):
               translation(cache, p) for p in slots}
    if len(slots) != 100 or set(centers) != {(r, c) for r in range(1, 11) for c in range(1, 11)}:
        raise RuntimeError(f"Invalid 10-by-10 grid in {name}")
    z = float(centers[(1, 1)][2] + .075)

    def nearest(xy):
        hits = []
        def collect(hit):
            if str(hit.collision).startswith(root + "/"):
                hits.append((float(hit.distance), str(hit.collision), float(hit.position[2])))
            return True
        query.raycast_all((float(xy[0]), float(xy[1]), z), (0., 0., -1.), .08, collect)
        return min(hits) if hits else (None, "", None)

    separator_count = 0
    for (r, c), center in centers.items():
        _, collider, height = nearest(center)
        if collider != root + "/Base" or abs(height - center[2]) > .0001:
            raise RuntimeError(f"Blocked or missing well {name} R{r:02d}_C{c:02d}: {collider}")
        for neighbor in ((r + 1, c), (r, c + 1)):
            if neighbor in centers:
                _, collider, _ = nearest((center + centers[neighbor]) * .5)
                if not collider.startswith(root + "/Dividers/"):
                    raise RuntimeError(f"Missing separator in {name} between {(r, c)} and {neighbor}")
                separator_count += 1
    return {"rows": 10, "columns": 10, "open_wells": len(centers), "dividers_checked": separator_count}


def verify_vials(world, vials):
    stage = world.stage
    cache = UsdGeom.XformCache()
    slot_paths = [stage.GetPrimAtPath(p).GetRelationship("tube:initialSlot").GetTargets()[0] for p in vials.prim_paths]
    seat = np.stack([translation(cache, stage.GetPrimAtPath(path)) for path in slot_paths])
    counts = {rack: [i for i, path in enumerate(slot_paths) if str(path).startswith(f"{ROOT}/{rack}/Slots/")]
              for rack in ("Rack_A", "Rack_B")}
    if min(len(items) for items in counts.values()) < 2 or sum(map(len, counts.values())) != len(seat):
        raise RuntimeError("Both occupied rack patterns must be loaded")
    indices = np.array([j for values in counts.values() for j in (values[0], values[-1])], dtype=np.int32)
    release = seat[indices].copy()
    release[:, 2] += .055
    orientation = np.tile([1., 0., 0., 0.], (len(indices), 1))
    vials.set_world_poses(positions=release, orientations=orientation, indices=indices)
    vials.set_velocities(np.zeros((len(indices), 6)), indices=indices)
    step(world, 480)
    pos, quat = vials.get_world_poses()
    vel = vials.get_velocities()
    xy = np.linalg.norm(pos[:, :2] - seat[:, :2], axis=1)
    dz = abs(pos[:, 2] - seat[:, 2])
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * np.sum(quat[:, 1:3]**2, axis=1), -1, 1)))
    speed = np.linalg.norm(vel[:, :3], axis=1)
    passed = np.isfinite(pos).all() and (xy < .002).all() and (dz < .0009).all() and (tilt < 6.).all() and (speed < .008).all()
    return {"loaded_by_rack": {rack: len(values) for rack, values in counts.items()}, "settle_steps": 480,
            "settle_dt_s": world.get_physics_dt(),
            "released_vials": [{"slot": str(slot_paths[i]), "xy_error_m": float(xy[i]), "height_error_m": float(dz[i])} for i in indices],
            "max_xy_error_m": float(xy.max()), "max_height_error_m": float(dz.max()),
            "max_tilt_deg": float(tilt.max()), "max_speed_m_s": float(speed.max()), "passed": bool(passed)}


def verify_robot(world, robot):
    stage = world.stage
    root = stage.GetPrimAtPath(ARM)
    if root.GetCustomDataByKey("robotModel") != "AgileX Piper-X":
        raise RuntimeError("The workstation contains the wrong model identity")
    expected = [f"joint{i}" for i in range(1, 7)]
    jlist = list(robot.dof_names)
    frame = next(p for p in Usd.PrimRange(root) if p.GetName() == "base_link" and p.HasAPI(UsdPhysics.RigidBodyAPI))
    places = np.array([jlist.index(name) for name in expected], dtype=np.int32)
    joints = {p.GetName(): p for p in Usd.PrimRange(root) if p.IsA(UsdPhysics.Joint)}
    home = np.deg2rad([UsdPhysics.DriveAPI(joints[name], "angular").GetTargetPositionAttr().Get() for name in expected])
    init = robot.get_joint_positions()[0].copy()
    before = translation(UsdGeom.XformCache(), frame)
    target = home + np.deg2rad([4., 3., -4., 3., -3., 4.])
    actual = robot.get_dof_limits()[0, places]
    if (target < actual[:, 0]).any() or (target > actual[:, 1]).any():
        raise RuntimeError("The small articulation probe exceeds a URDF joint limit")
    robot.set_joint_position_targets(target[None], joint_indices=places)
    step(world, 288)
    measured = robot.get_joint_positions()[0, places].copy()
    robot.set_joint_position_targets(home[None], joint_indices=places)
    step(world, 288)
    returned = robot.get_joint_positions()[0, places].copy()
    after = translation(UsdGeom.XformCache(), frame)
    result = {"model": "AgileX Piper-X", "arm_joints": expected, "all_dofs": jlist, "fixed_base_drift_m": float(np.linalg.norm(before-after)),
              "initial_home_error_deg": float(np.rad2deg(abs(init[places]-home)).max()),
              "probe_targets_deg": np.rad2deg(target).tolist(), "probe_measured_deg": np.rad2deg(measured).tolist(),
              "probe_max_error_deg": float(np.rad2deg(abs(measured-target)).max()),
              "return_max_error_deg": float(np.rad2deg(abs(returned-home)).max())}
    result["passed"] = bool(np.isfinite(measured).all() and result["initial_home_error_deg"] < 1.7
                            and result["probe_max_error_deg"] < 1.4 and result["return_max_error_deg"] < 1.4
                            and result["fixed_base_drift_m"] < .0005 and (abs(measured-init[places]) > np.deg2rad(1.)).all())
    return result


def verify_gripper(world, robot):
    names = list(robot.dof_names)
    stations = np.array([names.index(name) for name in ("gripper", "gripper_joint1", "gripper_joint2")], dtype=np.int32)
    initial = robot.get_joint_positions()[0, stations].copy()
    target = float(initial[0]) + .024
    robot.set_joint_position_targets(np.array([[target]]), joint_indices=stations[:1])
    step(world, 240)
    measured = robot.get_joint_positions()[0, stations].copy()
    robot.set_joint_position_targets(initial[None, :1], joint_indices=stations[:1])
    step(world, 240)
    restored = robot.get_joint_positions()[0, stations].copy()
    expected = target * np.array([1., .5, -.5])
    return {"open_target_m": expected.tolist(), "open_measured_m": measured.tolist(),
            "return_max_error_m": float(np.max(abs(restored-initial))),
            "passed": bool(np.max(abs(measured-expected)) < .001 and np.max(abs(restored-initial)) < .001)}


def sensor_frame(world, camera, resolution, channel):
    import omni.replicator.core as rep

    product = rep.create.render_product(camera, resolution)
    sensor = rep.AnnotatorRegistry.get_annotator(channel)
    sensor.attach([product.path])
    try:
        for _ in range(28):
            world.render()
        data = sensor.get_data()
        if not isinstance(data, np.ndarray) or data.shape[:2] != resolution[::-1]:
            raise RuntimeError(f"No usable RTX {channel} frame from {camera}")
        return data.copy()
    finally:
        sensor.detach([product.path])
        product.destroy()


def render_views(world):
    from PIL import Image

    output = []
    for name in ("Overview", "Overhead", "RackDetail", "view_01", "view_02", "view_03", "view_04"):
        file = args.output / f"{name.lower()}.png"
        image = sensor_frame(world, f"/World/Cameras/{name}", (1200, 900), "rgb")[..., :3]
        if image.std() < 5:
            raise RuntimeError(f"No rendered content from {name}")
        Image.fromarray(image).save(file)
        output.append(file.name)
    return output


def render_d435(world):
    from PIL import Image

    color = sensor_frame(world, WRIST + "/OpticalView", (1280, 720), "rgb")[..., :3]
    depth = sensor_frame(world, WRIST + "/DepthView", (848, 480), "distance_to_image_plane").reshape(480, 848)
    valid = np.isfinite(depth) & (depth >= .28) & (depth <= 3.)
    coverage = float(valid.mean())
    if color.std() < 5 or coverage < .05 or float(np.ptp(depth[valid])) < .05:
        raise RuntimeError("The wrist D435 views are blank or do not contain usable depth")
    values = depth[valid]
    shaded = np.zeros(depth.shape, dtype=np.uint8)
    shaded[valid] = np.clip(250 - (values - .28) * 170., 24, 250).astype(np.uint8)
    Image.fromarray(color).save(args.output / "d435_rgb.png")
    Image.fromarray(shaded).save(args.output / "d435_depth.png")
    return {"rgb_image": "d435_rgb.png", "depth_image": "d435_depth.png", "depth_channel": "distance_to_image_plane",
            "valid_depth_fraction": coverage, "depth_range_m": [float(values.min()), float(values.max())]}


def main():
    report = {"scene": str(scene_file), "source_sha256": hashlib.sha256(scene_file.read_bytes()).hexdigest(),
              "isaac_sim": get_version()[0], "backend": "PhysX CPU", "ok": False}
    world = None
    try:
        if not open_stage(str(scene_file)):
            raise RuntimeError("Could not open the packaged station USD")
        world = World(physics_dt=1 / 240, rendering_dt=1 / 30, stage_units_in_meters=1,
                      physics_prim_path="/World/Physics", set_defaults=False, backend="numpy", device="cpu")
        report["layout"] = verify_layout(world.stage)
        vials = world.scene.add(RigidPrim(prim_paths_expr="/World/Tubes/Rack_.*", name="sample_vials"))
        robot = world.scene.add(Articulation(prim_paths_expr=ARM, name="piper_x"))
        world.reset()
        step(world, 240)
        report["racks"] = {name: verify_wells(world.stage, name, get_physx_scene_query_interface()) for name in ("Rack_A", "Rack_B")}
        print("OBSERVED_RACKS_OK", flush=True)
        report["vials"] = verify_vials(world, vials)
        report["arm"] = verify_robot(world, robot)
        report["gripper"] = verify_gripper(world, robot)
        print("OBSERVED_MOTION", *(report[k]["passed"] for k in ("vials", "arm", "gripper")), flush=True)
        if not args.physics_only:
            report["preview_images"] = render_views(world)
            report["d435_capture"] = render_d435(world)
        report["ok"] = all(report[k]["passed"] for k in ("vials", "arm", "gripper"))
        if not report["ok"]:
            raise RuntimeError("The seating or articulation probe failed")
        print("OBSERVED_STATION_OK", flush=True)
    except Exception as error:
        report["error"] = str(error)
        print(f"OBSERVED_STATION_ERROR {error}", flush=True)
        raise
    finally:
        (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        if world is not None:
            world.stop()
        app.close()


if __name__ == "__main__":
    main()
