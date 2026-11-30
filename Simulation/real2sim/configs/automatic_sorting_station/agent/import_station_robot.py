"""Import the supplied AgileX arm URDF into a fixed-base Isaac Sim USD asset."""
# ruff: noqa: E402 -- Kit must start before importing the URDF extension.

import argparse
import hashlib
import json
from pathlib import Path


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--urdf", type=Path, required=True)
parser.add_argument("--output", type=Path, required=True)
args = parser.parse_args()
source = args.urdf.resolve(strict=True)
output = args.output.resolve()
output.mkdir(parents=True, exist_ok=False)

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "multi_gpu": False, "active_gpu": 0, "physics_gpu": 0})

import omni.kit.commands
from pxr import Usd, UsdPhysics

from calibrated_scene_reconstruction.robots.urdf import load, write


def main():
    robot = load(source)
    # The source ROS description includes a fixed world link. The importer creates
    # its own fixed anchor so the station can place the base on the tabletop mount.
    for joint in robot.findall("joint"):
        if joint.find("parent").get("link") == "world" and joint.get("type") == "fixed":
            robot.remove(joint)
    for link in robot.findall("link"):
        if link.get("name") == "world":
            robot.remove(link)
    meshes = sorted({Path(el.get("filename")) for el in robot.iter("mesh")})
    if not all(mesh.is_file() for mesh in meshes):
        raise FileNotFoundError("The URDF has a missing visual or collision mesh")
    resolved = output / "resolved.urdf"
    write(robot, resolved)
    _, config = omni.kit.commands.execute("URDFCreateImportConfig")
    config.merge_fixed_joints = False
    config.fix_base = True
    config.make_default_prim = True
    config.create_physics_scene = False
    config.import_inertia_tensor = True
    config.self_collision = False
    config.distance_scale = 1.0
    config.set_default_drive_type(1)
    config.convex_decomp = False
    usd = output / "robot.usd"
    omni.kit.commands.execute("URDFParseAndImportFile", urdf_path=str(resolved), import_config=config, dest_path=str(usd))
    stage = Usd.Stage.Open(str(usd))
    if not stage or not stage.GetDefaultPrim():
        raise RuntimeError("URDF import produced no default robot prim")
    prims = list(stage.Traverse())
    revolute = sorted(p.GetName() for p in prims if p.IsA(UsdPhysics.RevoluteJoint))
    if revolute != [f"joint{i}" for i in range(1, 7)] or not any(p.HasAPI(UsdPhysics.ArticulationRootAPI) for p in prims):
        raise RuntimeError("Imported robot is missing the six-axis articulation")
    report = {"source_urdf": str(source), "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
              "default_prim": str(stage.GetDefaultPrim().GetPath()), "revolute_joints": revolute,
              "source_meshes": {str(m.relative_to(source.parent.parent)): hashlib.sha256(m.read_bytes()).hexdigest() for m in meshes}}
    (output / "import_report.json").write_text(json.dumps(report, indent=2) + "\n")
    print("ROBOT_IMPORT_OK", usd, flush=True)


try:
    main()
finally:
    app.close()
