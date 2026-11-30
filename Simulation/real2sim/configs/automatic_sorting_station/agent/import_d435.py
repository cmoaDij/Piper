"""Convert the official RealSense ROS D435 mesh into a wrist camera USD asset."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Vector


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("asset_dir", type=Path, help="Directory with d435.dae, _d435.urdf.xacro and LICENSE")
    parser.add_argument("--commit", required=True, help="RealSense ROS revision containing the assets")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    folder = args.asset_dir.resolve(strict=True)
    mesh = folder / "d435.dae"

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.wm.collada_import(filepath=str(mesh), import_units=True)
    objects = sorted((obj for obj in bpy.context.scene.objects if obj.type == "MESH"), key=lambda obj: obj.name)
    if not objects or bpy.context.scene.unit_settings.scale_length != 1.:
        raise ValueError("Expected the official D435 CAD mesh in metres")

    # The upstream xacro rotates the CAD into ROS coordinates. Here +Y is
    # forward, +Z is up, and +X is to the right of the camera.
    cad_to_wrist = Matrix(((-1, 0, 0, 0), (0, 0, 1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))
    poses = [cad_to_wrist @ obj.matrix_world for obj in objects]
    bounds = [pose @ Vector(point) for obj, pose in zip(objects, poses) for point in obj.bound_box]
    low = Vector([min(point[i] for point in bounds) for i in range(3)])
    high = Vector([max(point[i] for point in bounds) for i in range(3)])
    center = (low + high) / 2.
    size = high - low
    if any(abs(actual - expected) > .0005 for actual, expected in zip(size, (.090, .02505, .025))):
        raise ValueError(f"Unexpected D435 housing dimensions in metres: {tuple(size)}")
    for part, (obj, pose) in enumerate(zip(objects, poses), 1):
        obj.parent = None
        obj.matrix_world = Matrix.Translation(-center) @ pose
        obj.name = f"CAD_Part_{part:02d}"
        obj.data.name = obj.name
    for obj in list(bpy.context.scene.objects):
        if obj.type != "MESH":
            bpy.data.objects.remove(obj, do_unlink=True)

    # Place the pinhole origins just outside the glass. The lateral offsets
    # follow the upstream nominal extrinsics in _d435.urdf.xacro.
    optical_y = high[1] - center[1] + .0008
    depth_x = -.0175 - center[0]
    optical = {"OpticalView": [depth_x - .015, optical_y, -center[2]],
               "DepthView": [depth_x, optical_y, -center[2]]}
    output = folder / "d435.usdc"
    result = bpy.ops.wm.usd_export(filepath=str(output), root_prim_path="/D435", export_textures=False,
                                  export_materials=True, generate_preview_surface=True, export_animation=False)
    if "FINISHED" not in result:
        raise RuntimeError("Could not export the D435 USD layer")

    upstream = f"https://github.com/realsenseai/realsense-ros/blob/{args.commit}"
    provenance = {
        "model": "RealSense D435",
        "source_commit": args.commit,
        "source_mesh": f"{upstream}/realsense2_description/meshes/d435.dae",
        "source_optical_frames": f"{upstream}/realsense2_description/urdf/_d435.urdf.xacro",
        "source_license": f"{upstream}/LICENSE",
        "sha256": {name: hashlib.sha256((folder / name).read_bytes()).hexdigest()
                   for name in ("d435.dae", "_d435.urdf.xacro", "LICENSE", "d435.usdc")},
        "size_m": list(size),
        "asset_axes": "+X right, +Y forward, +Z up, origin at housing centre",
        "optical_centers_m": optical,
        "cad_mesh_count": len(objects),
        "converter": f"Blender {bpy.app.version_string}",
    }
    (folder / "d435_provenance.json").write_text(json.dumps(provenance, indent=2) + "\n")
    print(output)


if __name__ == "__main__":
    main()
