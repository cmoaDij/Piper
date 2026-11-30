"""Author the reference white table and a second STEP-sized green box."""

import argparse
import os
import shutil
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
from scipy.spatial import ConvexHull

TABLE = "/World/Workstation/WhiteTransferTable"
TABLE_TOP = TABLE + "/Top"
GREEN_BOX = TABLE + "/GreenBox"
TABLE_LAYOUTS = {
    "scanner-side": ((0.715, 0.315), -90.0),
    "transfer-trial": ((0.298, 0.282), 0.0),
}
TABLE_SIZE = (0.700, 0.320, 0.014)
TABLE_HEIGHT = 0.850
GREEN_OFFSET = (0.142, -0.047)
YELLOW_GOAL_OFFSET = (-0.058, -0.067)
BENCH_TOP = "/World/Workstation/Table/Worktop"
PERFORATED_PLATE = "/World/Workstation/PerforatedPlate"


def table_axes(yaw_deg):
    angle = np.deg2rad(yaw_deg)
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.array([[cosine, -sine], [sine, cosine]])


def material(stage, name, color, roughness):
    path = f"/World/Materials/{name}"
    coating = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Finish")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    coating.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return coating


def bind(part, appearance):
    UsdShade.MaterialBindingAPI.Apply(part.GetPrim()).Bind(appearance)


def cuboid(stage, path, center, size, appearance, collision=False):
    block = UsdGeom.Cube.Define(stage, path)
    block.CreateSizeAttr(1.0)
    block.AddTranslateOp().Set(Gf.Vec3d(*center))
    block.AddScaleOp().Set(Gf.Vec3f(*size))
    bind(block, appearance)
    if collision:
        UsdPhysics.CollisionAPI.Apply(block.GetPrim())
    return block


def rounded_top(stage, finish):
    """Use the same bevel for the visible top and its convex contact hull."""
    width, depth, thickness = TABLE_SIZE
    bevel = 0.0025
    outline = []
    for x, y, quadrant in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
        center = np.array([x * (width / 2 - 0.012), y * (depth / 2 - 0.012)])
        angles = np.deg2rad(np.linspace(quadrant, quadrant + 90, 6))
        outline.extend((center, np.array([np.cos(a), np.sin(a)])) for a in angles)
    vertices = np.array(
        [
            np.r_[center + radius * direction, height]
            for height, radius in (
                (TABLE_HEIGHT - thickness, 0.012 - bevel),
                (TABLE_HEIGHT - thickness + bevel, 0.012),
                (TABLE_HEIGHT - bevel, 0.012),
                (TABLE_HEIGHT, 0.012 - bevel),
            )
            for center, direction in outline
        ]
    )
    hull = ConvexHull(vertices)
    faces = hull.simplices.copy()
    for i, (a, b, c) in enumerate(faces):
        if np.cross(vertices[b] - vertices[a], vertices[c] - vertices[a]) @ hull.equations[i, :3] < 0:
            faces[i, 1], faces[i, 2] = c, b
    top = UsdGeom.Mesh.Define(stage, TABLE_TOP)
    top.CreateSubdivisionSchemeAttr("none")
    top.CreatePointsAttr([tuple(pair) for pair in vertices])
    top.CreateFaceVertexCountsAttr([3] * len(faces))
    top.CreateFaceVertexIndicesAttr(faces.ravel().tolist())
    UsdPhysics.CollisionAPI.Apply(top.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(top.GetPrim()).CreateApproximationAttr("convexHull")
    bind(top, finish)
    return top


def add_white_table(stage, box_path, lid_path, world_from_closed_lid, closed_mass_kg, *, layout, green_center,
                    dock_seat_z):
    from cooperative_scene import body, contact_skin, matrix, usd

    center, yaw = TABLE_LAYOUTS[layout]
    axes = table_axes(yaw)
    table = UsdGeom.Xform.Define(stage, TABLE)
    table.AddTranslateOp().Set(Gf.Vec3d(*center, 0.0))
    table.AddRotateZOp().Set(yaw)
    green_xy = np.asarray(GREEN_OFFSET) if green_center is None else axes.T @ (np.asarray(green_center) - center)
    info = {
        "table_layout": layout,
        "table_top": TABLE_TOP,
        "table_center_world_m": list(center),
        "table_yaw_deg": yaw,
        "table_size_m": list(TABLE_SIZE),
        "table_top_z_m": TABLE_HEIGHT,
        "table_estimate_basis": "white-table photo perspective and the 133 mm green lid footprint",
        "green_box": GREEN_BOX,
        "green_box_center_xy_m": (center + axes @ green_xy).round(9).tolist(),
        "green_box_mass_assumption_kg": closed_mass_kg,
        "yellow_goal_center_xy_m": (center + axes @ YELLOW_GOAL_OFFSET).round(9).tolist(),
    }
    check_box_center(info["green_box_center_xy_m"], table=info)
    finish = material(stage, "WhiteTableLaminate", (0.90, 0.89, 0.85), 0.38)
    friction = UsdPhysics.MaterialAPI.Apply(finish.GetPrim())
    friction.CreateStaticFrictionAttr(0.42)
    friction.CreateDynamicFrictionAttr(0.36)
    top = rounded_top(stage, finish)
    contact_skin(top.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(top.GetPrim()).Bind(finish, materialPurpose="physics")
    timber = material(stage, "WhiteTableBirch", (0.65, 0.49, 0.30), 0.55)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    surfaces = []
    for path in (PERFORATED_PLATE, BENCH_TOP):
        bounds = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
        surfaces.append((np.asarray(bounds.GetMin())[:2], np.asarray(bounds.GetMax())))
    foot_half_size = np.abs(axes) @ np.array([0.031, 0.034]) / 2.0
    head = TABLE_HEIGHT - TABLE_SIZE[2]
    for i, offset in enumerate(((-0.307, -0.121), (-0.307, 0.121), (0.307, -0.121), (0.307, 0.121))):
        world_xy = center + axes @ offset
        for low, high in surfaces:
            if np.all(world_xy - foot_half_size >= low) and np.all(world_xy + foot_half_size <= high[:2]):
                foot = float(high[2])
                break
        else:
            raise ValueError(f"White table leg {i + 1} needs a worktop beneath its full footprint.")
        cuboid(
            stage,
            f"{TABLE}/BirchLeg_{i + 1}",
            (*offset, (head + foot) / 2.0),
            (0.031, 0.034, head - foot),
            timber,
            collision=True,
        )

    previous = matrix(stage, box_path)
    current = previous.copy()
    delta = np.r_[green_xy, TABLE_HEIGHT] - np.array([0.325, -0.050, dock_seat_z])
    current[:3, 3] += delta
    box = UsdGeom.Xform.Define(stage, GREEN_BOX)
    box.AddTransformOp().Set(usd(current))
    body(stage, GREEN_BOX, closed_mass_kg, np.array([0.0625, 0.0625, -0.010]))
    for child in ("Shell", "HandlingCollisions"):
        stage.OverridePrim(f"{GREEN_BOX}/{child}").GetReferences().AddInternalReference(f"{box_path}/{child}")
    cover_path = GREEN_BOX + "/ClosedLid"
    cover = UsdGeom.Xform.Define(stage, cover_path)
    cover.AddTransformOp().Set(usd(np.linalg.inv(previous) @ world_from_closed_lid))
    for child in ("CAD", "HandlingCollisions"):
        stage.OverridePrim(f"{cover_path}/{child}").GetReferences().AddInternalReference(f"{lid_path}/{child}")
    green = material(stage, "TableBoxGreen", (0.020, 0.38, 0.042), 0.30)
    for visible in (f"{GREEN_BOX}/Shell/Surface", f"{cover_path}/CAD/Surface"):
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(visible)).Bind(green)
    ink = material(stage, "TableBoxIndexInk", (0.27, 0.61, 0.22), 0.7)
    sticker = material(stage, "TableBoxLabel", (0.84, 0.84, 0.76), 0.6)
    decoration = UsdGeom.Xform.Define(stage, GREEN_BOX + "/LidPrint")
    decoration.AddTransformOp().Set(usd(np.linalg.inv(current)))
    lid_top = TABLE_HEIGHT + 0.0784
    for i, position in enumerate(np.linspace(-0.056, 0.056, 11)):
        cuboid(
            stage,
            f"{decoration.GetPath()}/GridX_{i}",
            (green_xy[0] + position, green_xy[1], lid_top),
            (0.00028, 0.112, 0.00022),
            ink,
        )
        cuboid(
            stage,
            f"{decoration.GetPath()}/GridY_{i}",
            (green_xy[0], green_xy[1] + position, lid_top),
            (0.112, 0.00028, 0.00022),
            ink,
        )
    cuboid(
        stage,
        f"{decoration.GetPath()}/WhiteLabel",
        (green_xy[0] + 0.033, green_xy[1] - 0.0666, lid_top - 0.014),
        (0.038, 0.00032, 0.013),
        sticker,
    )
    return info


def check_box_center(center, other=None, *, table):
    axes = table_axes(table.get("table_yaw_deg", 0.0))
    available = np.asarray(table["table_size_m"][:2]) * 0.5 - 0.072
    local = axes.T @ (np.asarray(center) - table["table_center_world_m"])
    if not np.isfinite(local).all() or np.any(np.abs(local) > available):
        raise ValueError("The box footprint does not fit inside the white table.")
    if other is not None and np.max(np.abs(axes.T @ (np.asarray(center) - other))) < 0.148:
        raise ValueError("The two boxes overlap or lack clearance on the white table.")


def park_yellow_box(stage, paths, center, dock_seat_z):
    from cooperative_scene import matrix, set_local

    delta = np.r_[center, TABLE_HEIGHT] - np.array([0.325, -0.050, dock_seat_z])
    for path in paths:
        prim = stage.GetPrimAtPath(path)
        parent_from_world = np.linalg.inv(matrix(stage, prim.GetParent().GetPath()))
        world = matrix(stage, path)
        world[:3, 3] += delta
        set_local(stage, path, parent_from_world @ world)


def add_to_vial_station(source_station, box_trial, output):
    """Copy the authored table and green box onto the dedicated vial-picking station."""
    existing = Usd.Stage.Open(str(box_trial))
    if not existing.GetPrimAtPath(TABLE):
        raise ValueError("The box trial does not contain a white table.")
    flattened = existing.Flatten()
    target = Sdf.Layer.CreateNew(str(output))
    target.subLayerPaths = [os.path.relpath(source_station, output.parent)]
    Sdf.CreatePrimInLayer(target, "/World/Workstation")
    Sdf.CreatePrimInLayer(target, "/World/Materials")
    copy_paths = [TABLE] + [
        f"/World/Materials/{name}"
        for name in ("WhiteTableLaminate", "WhiteTableBirch", "TableBoxGreen", "TableBoxIndexInk", "TableBoxLabel")
    ]
    for path in copy_paths:
        if not Sdf.CopySpec(flattened, path, target, path):
            raise ValueError(f"Could not copy the white-table component {path}.")
    target.Save()


def main():
    from run import BASE_SCENE, SCENE, scene_evidence_path

    parser = argparse.ArgumentParser(description=add_to_vial_station.__doc__)
    parser.add_argument("--box-trial", type=Path, required=True)
    parser.add_argument("--station", type=Path, default=SCENE)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    output.parent.mkdir(parents=True)
    station = args.station.resolve(strict=True)
    evidence = scene_evidence_path(station)
    if not evidence.is_file():
        evidence = BASE_SCENE.with_name(evidence.name)
    add_to_vial_station(station, args.box_trial.resolve(strict=True), output)
    shutil.copyfile(evidence, output.with_name("v4_scene_evidence.json"))
    print(output)


if __name__ == "__main__":
    main()
