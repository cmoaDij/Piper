"""Exercise both tube racks and render the workstation in headless Isaac Sim."""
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
args.scene = args.scene.resolve(strict=True)
args.output.mkdir(parents=True, exist_ok=False)

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "multi_gpu": False, "active_gpu": 0, "physics_gpu": 0,
                     "renderer": "RaytracedLighting"})

import numpy as np
from isaacsim.core.api import World
from isaacsim.core.prims import RigidPrim
from isaacsim.core.utils.stage import open_stage
from isaacsim.core.version import get_version
from omni.physx import get_physx_scene_query_interface
from pxr import UsdGeom


def translation(cache, prim):
    return np.array(cache.GetLocalToWorldTransform(prim).ExtractTranslation(), dtype=np.float64)


def first_rack_hit(query, xy, top, base, rack_path):
    origin = (float(xy[0]), float(xy[1]), float(top + 0.025))
    hits = []

    def collect(hit):
        if str(hit.collision).startswith(rack_path + "/"):
            hits.append((float(hit.distance), str(hit.collision), float(hit.position[2])))
        return True

    query.raycast_all(origin, (0., 0., -1.), float(origin[2] - base + 0.01), collect)
    return min(hits)[1:] if hits else (None, None)


def verify_rack(stage, query, rack_name):
    root = f"/World/Workstation/{rack_name}"
    cache = UsdGeom.XformCache()
    slots = stage.GetPrimAtPath(root + "/Slots").GetChildren()
    centers = {(p.GetAttribute("tubeSlot:row").Get(), p.GetAttribute("tubeSlot:column").Get()):
               translation(cache, p) for p in slots}
    if len(slots) != 100 or set(centers) != {(r, c) for r in range(1, 11) for c in range(1, 11)}:
        raise RuntimeError(f"{rack_name} has an invalid 10×10 slot grid")
    upper = UsdGeom.Mesh.Get(stage, root + "/Guide_2")
    top = translation(cache, upper.GetPrim())[2] + upper.GetExtentAttr().Get()[1][2]
    base = centers[(1, 1)][2]
    tested_separators = 0
    for (row, col), center in centers.items():
        hit, z = first_rack_hit(query, center, top, base, root)
        if hit != root + "/Base" or abs(z - base) > 0.0001:
            raise RuntimeError(f"Blocked or missing rack well {rack_name} R{row:02d}_C{col:02d}: {hit}, {z}")
        for neighbor in ((row + 1, col), (row, col + 1)):
            if neighbor in centers:
                mid = (center + centers[neighbor]) / 2
                hit, z = first_rack_hit(query, mid, top, base, root)
                if hit != root + "/Guide_2" or abs(z - top) > 0.0001:
                    raise RuntimeError(f"Missing separator in {rack_name} between {(row, col)} and {neighbor}")
                tested_separators += 1
    return {"rows": 10, "columns": 10, "open_wells": len(centers), "solid_separators": tested_separators,
            "guide_top_z_m": top, "base_z_m": base}


def verify_drops(world, tubes, rack_checks):
    stage = world.stage
    cache = UsdGeom.XformCache()
    slots = [stage.GetPrimAtPath(p).GetRelationship("tube:initialSlot").GetTargets()[0] for p in tubes.prim_paths]
    seats = np.array([translation(cache, stage.GetPrimAtPath(path)) for path in slots])
    release = seats.copy()
    release[:, 2] = [rack_checks[slot.GetParentPath().GetParentPath().name]["guide_top_z_m"] + 0.022 for slot in slots]
    orientations = np.tile(np.array([1., 0., 0., 0.]), (len(slots), 1))
    tubes.set_world_poses(positions=release, orientations=orientations)
    tubes.set_velocities(np.zeros((len(slots), 6)))
    steps = 480
    for _ in range(steps):
        world.step(render=False)
    position, orientation = tubes.get_world_poses()
    velocity = tubes.get_velocities()
    xy = np.linalg.norm(position[:, :2] - seats[:, :2], axis=1)
    depth_error = position[:, 2] - seats[:, 2]
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * np.sum(orientation[:, 1:3]**2, axis=1), -1, 1)))
    speed = np.linalg.norm(velocity[:, :3], axis=1)
    records = []
    for i, (path, slot) in enumerate(zip(tubes.prim_paths, slots, strict=True)):
        passed = bool(np.isfinite(position[i]).all() and xy[i] < 0.002 and abs(depth_error[i]) < 0.0015
                      and tilt[i] < 5 and speed[i] < 0.01 and np.linalg.norm(velocity[i, 3:]) < 0.15)
        records.append({"tube": path, "slot": str(slot), "release_xyz_m": release[i].tolist(),
                        "settled_xyz_m": position[i].tolist(), "xy_error_m": float(xy[i]),
                        "base_height_error_m": float(depth_error[i]), "tilt_degrees": float(tilt[i]),
                        "linear_speed_m_s": float(speed[i]), "passed": passed})
    return {"steps": steps, "dt_s": world.get_physics_dt(), "tubes": records}


def render_views(world, output):
    import omni.replicator.core as rep
    from PIL import Image

    files = []
    for camera, name in (("Overview", "overview.png"), ("RackDetail", "rack_detail.png"),
                         ("Overhead", "overhead.png")):
        product = rep.create.render_product(f"/World/Cameras/{camera}", (1080, 720))
        rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb.attach([product.path])
        try:
            for _ in range(32):
                world.render()
            data = rgb.get_data()
            if not isinstance(data, np.ndarray) or data.shape[:2] != (720, 1080) or data[..., :3].std() < 5:
                raise RuntimeError(f"The {camera} render is empty or uniform")
            Image.fromarray(data[..., :3]).save(output / name)
            files.append(name)
        finally:
            rgb.detach([product.path])
            product.destroy()
    return files


def main():
    version = get_version()
    report = {"scene": str(args.scene), "source_sha256": hashlib.sha256(args.scene.read_bytes()).hexdigest(),
              "isaac_sim": version[0], "backend": "PhysX CPU", "ok": False}
    world = None
    try:
        if not open_stage(str(args.scene)):
            raise RuntimeError(f"Could not open {args.scene}")
        world = World(physics_dt=1 / 240, rendering_dt=1 / 30, stage_units_in_meters=1,
                      physics_prim_path="/World/Physics", set_defaults=False, backend="numpy", device="cpu")
        tubes = world.scene.add(RigidPrim(prim_paths_expr="/World/Tubes/Tube_.*", name="sample_tubes"))
        world.reset()
        for _ in range(8):
            world.step(render=False)
        query = get_physx_scene_query_interface()
        report["racks"] = {name: verify_rack(world.stage, query, name) for name in ("Rack_A", "Rack_B")}
        print("STATION_RACKS_OK", flush=True)
        report["release_test"] = verify_drops(world, tubes, report["racks"])
        if not all(tube["passed"] for tube in report["release_test"]["tubes"]):
            raise RuntimeError("One or more test tubes missed their target well or failed to settle")
        print("STATION_CONTACT_OK", flush=True)
        if not args.physics_only:
            report["preview_images"] = render_views(world, args.output)
        report["ok"] = True
        print("STATION_CHECK_OK", flush=True)
    except Exception as error:
        report["error"] = str(error)
        raise
    finally:
        (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        if world is not None:
            world.stop()
        app.close()


if __name__ == "__main__":
    main()
