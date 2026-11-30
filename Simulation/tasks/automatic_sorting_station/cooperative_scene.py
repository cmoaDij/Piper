"""Build an isolated PhysX trial for handling the loaded yellow vial box."""

import argparse
import json
import os
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
from run import SCENE
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from white_table import TABLE_LAYOUTS, add_white_table, check_box_center, park_yellow_box

ROOT = "/World/Workstation"
RACK = ROOT + "/Rack_B"
BOX = ROOT + "/MovableYellowBox"
LID = RACK + "/Lid"
HINGE = RACK + "/HandlingHinge"
ARM_PATHS = (ROOT + "/Robot", ROOT + "/RobotOpposite")
HINGE_PIVOT = np.array([0.325, 0.021, 0.837])
DOCK_SEAT_Z = 0.780
INITIAL_LID_ANGLE_DEG = 125.0
CLOSED_LID_RISE_M = 0.0264
PLASTIC_DENSITY_KG_M3 = 900.0
CONTACT_OFFSET_M = 0.00016
HINGE_DAMPING = 0.004
BODY_EXTRACT_M = 0.045
DESTINATION_DELTA_Y_M = 0.190


def matrix(stage, path):
    return np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T.copy()


def usd(matrix_array):
    return Gf.Matrix4d(*matrix_array.T.ravel().tolist())


def set_local(stage, path, transform):
    UsdGeom.Xformable(stage.GetPrimAtPath(path)).MakeMatrixXform().Set(usd(transform))


def watertight_properties(stage, path):
    mesh = UsdGeom.Mesh.Get(stage, path)
    points = np.asarray(mesh.GetPointsAttr().Get())
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape((-1, 3))
    triangles = points[indices]
    volumes = np.einsum("ij,ij->i", triangles[:, 0], np.cross(triangles[:, 1], triangles[:, 2])) / 6.0
    center = np.average(triangles.sum(axis=1) / 4.0, axis=0, weights=volumes)
    return abs(float(volumes.sum())), center


def contact_skin(prim, offset=CONTACT_OFFSET_M):
    prim.AddAppliedSchema("PhysxCollisionAPI")
    prim.CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float, custom=False).Set(offset)
    prim.CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float, custom=False).Set(0.0)


def body(stage, path, mass, center_of_mass):
    prim = stage.GetPrimAtPath(path)
    UsdPhysics.RigidBodyAPI.Apply(prim)
    api = UsdPhysics.MassAPI.Apply(prim)
    api.CreateMassAttr(mass)
    api.CreateCenterOfMassAttr(Gf.Vec3f(*center_of_mass))
    prim.AddAppliedSchema("PhysxRigidBodyAPI")
    for name, value in (("solverPositionIterationCount", 32), ("solverVelocityIterationCount", 4)):
        prim.CreateAttribute(f"physxRigidBody:{name}", Sdf.ValueTypeNames.Int, custom=False).Set(value)
    prim.CreateAttribute("physxRigidBody:enableCCD", Sdf.ValueTypeNames.Bool, custom=False).Set(True)
    for name in ("sleepThreshold", "stabilizationThreshold"):
        prim.CreateAttribute(f"physxRigidBody:{name}", Sdf.ValueTypeNames.Float, custom=False).Set(0.0)


def material_values(stage, path):
    mat = UsdShade.Material.Get(stage, path)
    api = UsdPhysics.MaterialAPI(mat.GetPrim())
    return {
        "static": float(api.GetStaticFrictionAttr().Get()),
        "dynamic": float(api.GetDynamicFrictionAttr().Get()),
    }


def hinge_frame(stage, parent, pivot):
    return np.linalg.inv(matrix(stage, parent)) @ np.r_[pivot, 1.0]


def transform_points(transform, points):
    return points @ transform[:3, :3].T + transform[:3, 3]


def shell_collisions(stage, part, surface, section_frame, cover=False):
    """Fit a plate and four hollow wall strips to the tessellated STEP envelope."""
    original = UsdGeom.Mesh.Get(stage, surface)
    original.GetPrim().RemoveAPI(UsdPhysics.MeshCollisionAPI)
    original.GetPrim().RemoveAPI(UsdPhysics.CollisionAPI)
    original.GetPrim().RemoveAppliedSchema("PhysxCollisionAPI")
    points = np.asarray(original.GetPointsAttr().Get())
    coordinates = transform_points(section_frame, points)
    local_from_section = (
        np.linalg.inv(matrix(stage, part)) @ matrix(stage, surface) @ np.linalg.inv(section_frame)
    )
    low = coordinates.min(axis=0)
    high = coordinates.max(axis=0)
    pieces = {"Plate": coordinates[:, 2] > high[2] - 0.00225 if cover else coordinates[:, 2] < low[2] + 0.00225}
    for axis, name in enumerate(("X", "Y")):
        pieces[f"{name}Low"] = coordinates[:, axis] < low[axis] + 0.00225
        pieces[f"{name}High"] = coordinates[:, axis] > high[axis] - 0.00225

    material = UsdShade.Material.Get(stage, "/World/Materials/Rack_B")
    for name, mask in pieces.items():
        vertices = np.unique(transform_points(local_from_section, coordinates[mask]).round(10), axis=0)
        hull = ConvexHull(vertices)
        triangles = hull.simplices.copy()
        for index, (a, b, c) in enumerate(triangles):
            if np.cross(vertices[b] - vertices[a], vertices[c] - vertices[a]) @ hull.equations[index, :3] < 0.0:
                triangles[index, 1], triangles[index, 2] = c, b
        collider = UsdGeom.Mesh.Define(stage, f"{part}/HandlingCollisions/{name}")
        collider.CreateSubdivisionSchemeAttr("none")
        collider.CreatePointsAttr([tuple(point) for point in vertices])
        collider.CreateFaceVertexCountsAttr([3] * len(triangles))
        collider.CreateFaceVertexIndicesAttr(triangles.ravel().tolist())
        UsdPhysics.CollisionAPI.Apply(collider.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(collider.GetPrim()).CreateApproximationAttr("convexHull")
        contact_skin(collider.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(collider.GetPrim()).Bind(material, materialPurpose="physics")
        collider.MakeInvisible()


def parameters(source, frame, pivot, initial):
    return {
        "source_scene": str(source),
        "box": BOX,
        "lid": LID,
        "hinge": HINGE,
        "world_from_closed_lid": frame.tolist(),
        "world_hinge_pivot_m": pivot.tolist(),
        "initial_open_deg": initial,
        "closed_lid_rise_mm": CLOSED_LID_RISE_M * 1000.0,
        "polymer_density_assumption_kg_m3": PLASTIC_DENSITY_KG_M3,
        "hinge_fit_basis": "open scene and CAD cover clearance over the loaded box",
        "contact_offset_per_shape_m": CONTACT_OFFSET_M,
        "passive_hinge_damping": HINGE_DAMPING,
    }


def build_scene(
    source,
    destination,
    *,
    closed=False,
    white_table=False,
    white_table_layout="scanner-side",
    green_center=None,
    yellow_park=None,
    seat_idle_cover=False,
):
    layer = Sdf.Layer.CreateNew(str(destination))
    if layer is None:
        raise ValueError(f"Cannot create {destination}.")
    layer.subLayerPaths = [os.path.relpath(source, destination.parent)]
    stage = Usd.Stage.Open(layer)
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(30.0)

    # Start with exactly the lid and the load from the frozen station.
    shell = RACK + "/Shell/Surface"
    cover = LID + "/CAD/Surface"
    shell_volume, shell_centroid = watertight_properties(stage, shell)
    lid_volume, lid_centroid = watertight_properties(stage, cover)
    mass_shell = shell_volume * PLASTIC_DENSITY_KG_M3
    mass_lid = lid_volume * PLASTIC_DENSITY_KG_M3
    parent_from_mesh = np.linalg.inv(matrix(stage, LID)) @ matrix(stage, cover)
    world_from_rack = matrix(stage, RACK)
    cap_closed = matrix(stage, shell)
    cap_closed[2, 3] += CLOSED_LID_RISE_M
    world_from_closed_lid = cap_closed @ np.linalg.inv(parent_from_mesh)
    initial = 0.0 if closed else INITIAL_LID_ANGLE_DEG
    height_offset = float(stage.GetPrimAtPath(ROOT).GetCustomDataByKey("opticalPlateHeightOffsetM") or 0.0)
    dock_seat_z = DOCK_SEAT_Z + height_offset
    pivot = HINGE_PIVOT + [0.0, 0.0, height_offset]
    rotation = Rotation.from_euler("x", -initial, degrees=True).as_matrix()
    world_rotation = np.eye(4)
    world_rotation[:3, :3] = rotation
    world_rotation[:3, 3] = pivot - rotation @ pivot
    set_local(stage, LID, np.linalg.inv(world_from_rack) @ world_rotation @ world_from_closed_lid)

    movable = UsdGeom.Xform.Define(stage, BOX)
    movable.AddTransformOp().Set(usd(world_from_rack))
    for name in ("Shell", "SlotFloor", "Dividers"):
        original = stage.GetPrimAtPath(f"{RACK}/{name}")
        copy = stage.OverridePrim(f"{BOX}/{name}")
        copy.GetReferences().AddInternalReference(original.GetPath())
        copy.SetActive(True)
        original.SetActive(False)
    insert_volume = 0.0
    moment = np.zeros(3)
    box_from_world = np.linalg.inv(matrix(stage, BOX))
    for prim in Usd.PrimRange(movable.GetPrim()):
        if prim.IsA(UsdGeom.Cube):
            transform = box_from_world @ matrix(stage, str(prim.GetPath()))
            size = UsdGeom.Cube(prim).GetSizeAttr().Get()
            volume = abs(float(np.linalg.det(transform[:3, :3]))) * size**3
            insert_volume += volume
            moment += volume * transform[:3, 3]
    mass_inserts = insert_volume * PLASTIC_DENSITY_KG_M3
    mass_body = mass_shell + mass_inserts
    shell_center = transform_points(box_from_world @ matrix(stage, BOX + "/Shell/Surface"), shell_centroid)
    center = (shell_volume * shell_center + moment) / (shell_volume + insert_volume)
    body(stage, BOX, mass_body, center)
    body(stage, LID, mass_lid, transform_points(parent_from_mesh, lid_centroid))
    shell_collisions(stage, BOX, BOX + "/Shell/Surface", matrix(stage, BOX + "/Shell/Surface"))
    shell_collisions(stage, LID, cover, cap_closed, cover=True)

    revolute = UsdPhysics.RevoluteJoint.Define(stage, HINGE)
    for index, path in enumerate((BOX, LID)):
        world_from_link = matrix(stage, path)
        q = usd(world_from_link).GetInverse().ExtractRotationQuat()
        position = Gf.Vec3f(*hinge_frame(stage, path, pivot)[:3])
        orientation = Gf.Quatf(q.GetReal(), Gf.Vec3f(*q.GetImaginary()))
        if index == 0:
            revolute.CreateBody0Rel().SetTargets([path])
            revolute.CreateLocalPos0Attr(position)
            revolute.CreateLocalRot0Attr(orientation)
        else:
            revolute.CreateBody1Rel().SetTargets([path])
            revolute.CreateLocalPos1Attr(position)
            revolute.CreateLocalRot1Attr(orientation)
    revolute.CreateAxisAttr("X")
    revolute.CreateLowerLimitAttr(initial - INITIAL_LID_ANGLE_DEG)
    revolute.CreateUpperLimitAttr(initial)
    revolute.CreateCollisionEnabledAttr(False)
    damper = UsdPhysics.DriveAPI.Apply(revolute.GetPrim(), "angular")
    damper.CreateTypeAttr("force")
    damper.CreateStiffnessAttr(0.0)
    damper.CreateDampingAttr(HINGE_DAMPING)
    damper.CreateMaxForceAttr(0.04)
    damper.CreateTargetVelocityAttr(0.0)

    stock = UsdShade.Material.Define(stage, "/World/Materials/BoxTrialStockFingers")
    stock_friction = UsdPhysics.MaterialAPI.Apply(stock.GetPrim())
    stock_friction.CreateStaticFrictionAttr(0.43)
    stock_friction.CreateDynamicFrictionAttr(0.3655)
    stock_friction.CreateRestitutionAttr(0.0)
    for arm in ARM_PATHS:
        for number in (1, 2):
            branch = stage.GetPrimAtPath(f"{arm}/gripper_link{number}")
            for collider in Usd.PrimRange(branch, Usd.TraverseInstanceProxies()):
                if not collider.HasAPI(UsdPhysics.CollisionAPI):
                    continue
                if collider.IsInstanceProxy():
                    # The duplicate stock asset binds its contact material above the instanced mesh.
                    continue
                contact_skin(collider)
            if arm.endswith("Opposite"):
                imported = branch.GetChild("collisions")
                imported.SetInstanceable(False)
                for collider in Usd.PrimRange(imported):
                    if collider.HasAPI(UsdPhysics.CollisionAPI):
                        contact_skin(collider)
                        UsdShade.MaterialBindingAPI.Apply(collider).Bind(stock, materialPurpose="physics")

    for name, eye, look, focal in (
        ("CooperativeLidDetail", (0.14, 0.20, 1.06), (0.333, 0.12, 0.930), 38.0),
        ("CooperativeGripDetail", (0.06, 0.065, 1.045), (0.325, 0.045, 0.825), 34.0),
    ):
        camera = UsdGeom.Camera.Define(stage, f"/World/Cameras/{name}")
        camera.AddTransformOp().Set(
            Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*look), Gf.Vec3d(0.0, 0.0, 1.0)).GetInverse()
        )
        camera.CreateFocalLengthAttr(focal)
        camera.CreateHorizontalApertureAttr(36.0)
        camera.CreateVerticalApertureAttr(27.0)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.015, 6.0))

    tubes = [p for p in stage.GetPrimAtPath("/World/Tubes").GetChildren() if p.GetName().startswith("Rack_B_")]
    vial_mass = sum(UsdPhysics.MassAPI(p).GetMassAttr().Get() for p in tubes)
    info = parameters(source, world_from_closed_lid, pivot, initial)
    info.update(
        loaded_vials=len(tubes),
        body_mass_kg=mass_body,
        shell_mass_kg=mass_shell,
        insert_mass_kg=mass_inserts,
        lid_mass_kg=mass_lid,
        loaded_vial_mass_kg=vial_mass,
        total_mass_kg=mass_body + mass_lid + vial_mass,
        box_material=material_values(stage, "/World/Materials/Rack_B"),
        dock_material=material_values(stage, "/World/Materials/Dock"),
        stock_finger_material=material_values(stage, str(stock.GetPath())),
        destination_delta_y_m=DESTINATION_DELTA_Y_M,
        lift_clearance_m=BODY_EXTRACT_M,
        dock_box_frame_world=world_from_rack.tolist(),
        optical_plate_height_offset_m=height_offset,
    )
    if white_table:
        table = add_white_table(
            stage,
            BOX,
            LID,
            world_from_closed_lid,
            info["total_mass_kg"],
            layout=white_table_layout,
            green_center=green_center,
            dock_seat_z=dock_seat_z,
        )
        info["white_table"] = table
        if yellow_park is not None:
            check_box_center(yellow_park, table["green_box_center_xy_m"], table=table)
            park_yellow_box(stage, [BOX, LID, *(str(p.GetPath()) for p in tubes)], yellow_park, dock_seat_z)
            table["yellow_parked_center_xy_m"] = list(yellow_park)
    if seat_idle_cover:
        idle_rack = ROOT + "/Rack_A"
        idle_lid = idle_rack + "/Lid"
        idle_mesh = idle_lid + "/CAD/Surface"
        lid_from_mesh = np.linalg.inv(matrix(stage, idle_lid)) @ matrix(stage, idle_mesh)
        fitted_mesh = matrix(stage, idle_rack + "/Shell/Surface")
        fitted_mesh[2, 3] += CLOSED_LID_RISE_M
        set_local(
            stage,
            idle_lid,
            np.linalg.inv(matrix(stage, idle_rack)) @ fitted_mesh @ np.linalg.inv(lid_from_mesh),
        )
        info["idle_red_cover_initial_state"] = "seated at fitted STEP clearance"
    layer.Save()
    (destination.parent / "model_parameters.json").write_text(json.dumps(info, indent=2) + "\n")
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=SCENE)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--closed-bench", action="store_true", help="Start at the seated angle for an isolated lift trial."
    )
    parser.add_argument(
        "--white-table", action="store_true", help="Add the white table and green box beside the scanner."
    )
    parser.add_argument(
        "--white-table-layout",
        choices=TABLE_LAYOUTS,
        help="Select the table layout. Defaults to scanner-side.",
    )
    parser.add_argument("--green-center-xy-m", type=float, nargs=2, metavar=("X", "Y"))
    parser.add_argument(
        "--park-yellow-xy-m",
        type=float,
        nargs=2,
        metavar=("X", "Y"),
        help="Start with a vacant dock and the closed yellow box on the table.",
    )
    parser.add_argument(
        "--seat-idle-cover",
        action="store_true",
        help="Prepare the idle red box with its lid already seated before a transfer.",
    )
    args = parser.parse_args()
    if (args.white_table_layout or args.green_center_xy_m or args.park_yellow_xy_m) and not args.white_table:
        parser.error("Table settings require --white-table.")
    if args.park_yellow_xy_m and not args.closed_bench:
        parser.error("The parked yellow box must be seated, using --closed-bench.")
    source = args.scene.resolve(strict=True)
    dest = args.output.resolve()
    dest.parent.mkdir(parents=True, exist_ok=True)
    for path in (dest, dest.with_name("model_parameters.json")):
        if path.exists():
            raise FileExistsError(path)
    info = build_scene(
        source,
        dest,
        closed=args.closed_bench,
        white_table=args.white_table,
        white_table_layout=args.white_table_layout or "scanner-side",
        green_center=args.green_center_xy_m,
        yellow_park=args.park_yellow_xy_m,
        seat_idle_cover=args.seat_idle_cover,
    )
    print(dest)
    print(f"Loaded box trial mass: {info['total_mass_kg']:.6f} kg")


if __name__ == "__main__":
    main()
