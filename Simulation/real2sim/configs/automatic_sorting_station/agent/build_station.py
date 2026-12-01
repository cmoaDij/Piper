"""Build the editable, metric tube-sorting workstation in OpenUSD."""

import argparse
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdUtils


STATION_DIR = Path(__file__).resolve().parents[1]
GRID = 10
CONTACT_OFFSET_M = 0.0004


def new_stage(path, root):
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, root).GetPrim())
    return stage


def add_collision(prim, approximation=None):
    UsdPhysics.CollisionAPI.Apply(prim)
    if approximation:
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(approximation)
    prim.AddAppliedSchema("PhysxCollisionAPI")
    prim.CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float, custom=False).Set(CONTACT_OFFSET_M)
    prim.CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float, custom=False).Set(0)


def box(stage, path, center, size):
    shape = UsdGeom.Cube.Define(stage, path)
    shape.CreateSizeAttr(1)
    shape.AddTranslateOp().Set(Gf.Vec3d(*center))
    shape.AddScaleOp().Set(Gf.Vec3f(*size))
    add_collision(shape.GetPrim())
    return shape.GetPrim()


def mesh(stage, path, points, faces, approximation):
    shape = UsdGeom.Mesh.Define(stage, path)
    shape.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    shape.CreatePointsAttr(points)
    shape.CreateFaceVertexCountsAttr([len(face) for face in faces])
    shape.CreateFaceVertexIndicesAttr([i for face in faces for i in face])
    shape.CreateExtentAttr([tuple(map(min, zip(*points))), tuple(map(max, zip(*points)))])
    add_collision(shape.GetPrim(), approximation)
    return shape.GetPrim()


def slot_xy(row, column, pitch):
    return ((column - (GRID + 1) / 2) * pitch, ((GRID + 1) / 2 - row) * pitch)


def slot_path(rack_path, row, column):
    return f"{rack_path}/Slots/R{row:02d}_C{column:02d}"


def rack_size(rack):
    return GRID * rack["pitch_m"] + 2 * rack["edge_margin_m"]


def validate_config(config):
    rack, tube, table = (config[name] for name in ("rack", "tube", "table"))
    if (rack["rows"], rack["columns"]) != (GRID, GRID):
        raise ValueError("Each rack must have 10 rows and 10 columns")
    for group in (rack, tube, table):
        if any(not math.isfinite(value) or value <= 0 for name, value in group.items()
               if name.endswith(("_m", "_kg")) and isinstance(value, (float, int))):
            raise ValueError("Dimensions and mass must be finite and positive")
    pitch = rack["pitch_m"]
    if not tube["outer_diameter_m"] + 2 * CONTACT_OFFSET_M < rack["hole_diameter_m"] < pitch:
        raise ValueError("Rack holes must clear the tube and leave material between the cells")
    if not 0 < 2 * tube["wall_m"] < tube["outer_diameter_m"] < tube["length_m"]:
        raise ValueError("Tube wall thickness, diameter, and length are inconsistent")
    lower, upper = rack["guide_bottoms_m"]
    thickness = rack["guide_thickness_m"]
    if not (rack["base_thickness_m"] < lower < lower + thickness < upper
            < upper + thickness < rack["base_thickness_m"] + tube["length_m"]):
        raise ValueError("Both guides must be above the base and below the seated tube top")
    if not rack["post_size_m"] <= rack["edge_margin_m"]:
        raise ValueError("Corner posts must fit within the rack's edge margin")
    if not table["top_thickness_m"] < table["surface_z_m"]:
        raise ValueError("Tabletop thickness must be below the table height")
    if set(config["racks"]) != {"Rack_A", "Rack_B"}:
        raise ValueError("The workstation requires Rack_A and Rack_B")
    half = rack_size(rack) / 2
    for placement in config["racks"].values():
        angle = math.radians(placement["yaw_degrees"])
        extent = half * (abs(math.sin(angle)) + abs(math.cos(angle)))
        x, y = placement["xy_m"]
        if not (abs(x) + extent <= table["width_m"] / 2 and abs(y) + extent <= table["depth_m"] / 2):
            raise ValueError("A rack extends beyond the tabletop")
    locations = set()
    for sample in config["sample_tubes"]:
        location = (sample["rack"], sample["row"], sample["column"])
        if (location in locations or sample["rack"] not in config["racks"]
                or not all(isinstance(i, int) and 1 <= i <= GRID for i in location[1:])
                or sample["cap"] not in tube["caps"]):
            raise ValueError(f"Invalid or duplicate tube placement {sample}")
        locations.add(location)


def make_guide(stage, path, rack, *, rows=GRID, columns=GRID, segments_per_edge=10):
    """Build a manifold solid plate with through-holes on the whole grid."""
    indices = [i * 2 / segments_per_edge - 1 for i in range(segments_per_edge)]
    perimeter = ([(s, -1) for s in indices] + [(1, s) for s in indices]
                 + [(-s, 1) for s in indices] + [(-1, -s) for s in indices])
    hole = [(x / math.hypot(x, y), y / math.hypot(x, y)) for x, y in perimeter]
    pitch = rack["pitch_m"]
    radius = rack["hole_diameter_m"] / 2
    margin = rack["edge_margin_m"]
    thickness = rack["guide_thickness_m"]
    points, faces, vertex_ids = [], [], {}

    def vertex(x, y, z):
        point = (round(x, 12), round(y, 12), z)
        if point not in vertex_ids:
            vertex_ids[point] = len(points)
            points.append(point)
        return vertex_ids[point]

    for row in range(1, rows + 1):
        for col in range(1, columns + 1):
            x = (col - (columns + 1) / 2) * pitch
            y = ((rows + 1) / 2 - row) * pitch
            outside = (row == rows, col == columns, row == 1, col == 1)
            y_min = y - pitch / 2 - margin * outside[0]
            x_max = x + pitch / 2 + margin * outside[1]
            y_max = y + pitch / 2 + margin * outside[2]
            x_min = x - pitch / 2 - margin * outside[3]
            rectangle = [(x_min + (nx + 1) / 2 * (x_max - x_min),
                          y_min + (ny + 1) / 2 * (y_max - y_min)) for nx, ny in perimeter]
            circle = [(x + radius * nx, y + radius * ny) for nx, ny in hole]
            bottom = [vertex(x, y, 0) for x, y in rectangle]
            top = [vertex(x, y, thickness) for x, y in rectangle]
            hole_bottom = [vertex(x, y, 0) for x, y in circle]
            hole_top = [vertex(x, y, thickness) for x, y in circle]
            for i in range(len(perimeter)):
                j = (i + 1) % len(perimeter)
                faces.extend(((top[i], top[j], hole_top[j], hole_top[i]),
                              (bottom[j], bottom[i], hole_bottom[i], hole_bottom[j]),
                              (hole_bottom[i], hole_top[i], hole_top[j], hole_bottom[j])))
                if outside[i // segments_per_edge]:
                    faces.append((bottom[i], bottom[j], top[j], top[i]))
    return mesh(stage, path, points, faces, "none")


def build_rack(path, rack):
    root = "/Rack"
    stage = new_stage(path, root)
    width = rack_size(rack)
    base = rack["base_thickness_m"]
    post_size = rack["post_size_m"]
    upper = rack["guide_bottoms_m"][-1]
    box(stage, root + "/Base", (0, 0, base / 2), (width, width, base))
    for i, z in enumerate(rack["guide_bottoms_m"], start=1):
        guide = make_guide(stage, f"{root}/Guide_{i}", rack)
        UsdGeom.Xformable(guide).AddTranslateOp().Set(Gf.Vec3d(0, 0, z))
    inset = (width - post_size) / 2
    for i, (x, y) in enumerate(((-inset, -inset), (-inset, inset), (inset, -inset), (inset, inset)), start=1):
        box(stage, f"{root}/Post_{i}", (x, y, (upper + base) / 2), (post_size, post_size, upper - base))
    rack_prim = stage.GetDefaultPrim()
    rack_prim.CreateAttribute("tubeRack:rows", Sdf.ValueTypeNames.Int).Set(GRID)
    rack_prim.CreateAttribute("tubeRack:columns", Sdf.ValueTypeNames.Int).Set(GRID)
    rack_prim.CreateAttribute("tubeRack:pitchMeters", Sdf.ValueTypeNames.Double).Set(rack["pitch_m"])
    rack_prim.CreateAttribute("tubeRack:holeDiameterMeters", Sdf.ValueTypeNames.Double).Set(rack["hole_diameter_m"])
    UsdGeom.Xform.Define(stage, root + "/Slots")
    for row in range(1, GRID + 1):
        for column in range(1, GRID + 1):
            x, y = slot_xy(row, column, rack["pitch_m"])
            slot = UsdGeom.Xform.Define(stage, slot_path(root, row, column))
            slot.AddTranslateOp().Set(Gf.Vec3d(x, y, base))
            slot.GetPrim().CreateAttribute("tubeSlot:row", Sdf.ValueTypeNames.Int).Set(row)
            slot.GetPrim().CreateAttribute("tubeSlot:column", Sdf.ValueTypeNames.Int).Set(column)
    stage.Save()


def material(stage, name, color, *, roughness=0.42, metallic=0., opacity=1., friction=None,
             scope="/World/Materials"):
    path = f"{scope}/{name}"
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Preview")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    for name, value in (("roughness", roughness), ("metallic", metallic), ("opacity", opacity)):
        shader.CreateInput(name, Sdf.ValueTypeNames.Float).Set(value)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    if friction is not None:
        physics = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        physics.CreateStaticFrictionAttr(friction)
        physics.CreateDynamicFrictionAttr(friction * 0.85)
        physics.CreateRestitutionAttr(0.)
    return mat


def bind(prim, mat):
    binding = UsdShade.MaterialBindingAPI.Apply(prim)
    binding.Bind(mat)
    if mat.GetPrim().HasAPI(UsdPhysics.MaterialAPI):
        binding.Bind(mat, materialPurpose="physics")


def build_table(stage, spec):
    width, depth, height = (spec[k] for k in ("width_m", "depth_m", "surface_z_m"))
    top = spec["top_thickness_m"]
    leg = min(0.045, width / 8, depth / 8)
    support_height = height - top
    inset_x, inset_y = width / 2 - leg, depth / 2 - leg
    table = "/World/Workstation/Table"
    UsdGeom.Xform.Define(stage, table)
    steel = material(stage, "TableFrame", (0.27, 0.32, 0.36), metallic=0.62)
    worktop = material(stage, "Worktop", (0.58, 0.62, 0.64), roughness=0.4, friction=0.6)
    ground = material(stage, "Floor", (0.16, 0.19, 0.22), roughness=0.78, friction=0.6)
    bind(box(stage, "/World/Floor", (0, 0, -0.04), (6., 6., 0.08)), ground)
    bind(box(stage, table + "/Worktop", (0, 0, height - top / 2), (width, depth, top)), worktop)
    for i, (x, y) in enumerate(((-inset_x, -inset_y), (-inset_x, inset_y),
                               (inset_x, -inset_y), (inset_x, inset_y)), start=1):
        bind(box(stage, f"{table}/Leg_{i}", (x, y, support_height / 2), (leg, leg, support_height)), steel)
    for side, y in (("Front", -inset_y), ("Back", inset_y)):
        bind(box(stage, f"{table}/Rail_{side}", (0, y, support_height - leg / 2),
                 (width - 3 * leg, leg, leg)), steel)
    for side, x in (("Left", -inset_x), ("Right", inset_x)):
        bind(box(stage, f"{table}/Rail_{side}", (x, 0, support_height - leg / 2),
                 (leg, depth - 3 * leg, leg)), steel)


def tube_mesh(tube):
    radius = tube["outer_diameter_m"] / 2
    inner = radius - tube["wall_m"]
    height = tube["length_m"]
    angles = [math.pi * i / 16 for i in range(1, 9)]
    profile = [(radius * math.sin(a), radius * (1 - math.cos(a))) for a in angles]
    profile += [(radius, height), (inner, height)]
    profile += [(inner * math.sin(a), radius - inner * math.cos(a)) for a in reversed(angles)]
    segments = 32
    ring = [(math.cos(i * math.tau / segments), math.sin(i * math.tau / segments)) for i in range(segments)]
    points = [(r * nx, r * ny, z) for r, z in profile for nx, ny in ring]
    points.extend(((0, 0, 0), (0, 0, tube["wall_m"])))
    faces = []
    for i in range(segments):
        j = (i + 1) % segments
        faces.append((len(points) - 2, j, i))
        for k in range(len(profile) - 1):
            base = k * segments
            faces.append((base + i, base + j, base + j + segments, base + i + segments))
        end = (len(profile) - 1) * segments
        faces.append((end + i, end + j, len(points) - 1))
    return points, faces


def build_tubes(stage, config):
    tube = config["tube"]
    geom = tube_mesh(tube)
    radius = tube["outer_diameter_m"] / 2
    cap_radius, cap_height = radius * 1.09, radius * 1.25
    body_mat = material(stage, "TubeBody", (0.54, 0.71, 0.76), roughness=0.22, opacity=0.59, friction=0.35)
    cap_mats = {name: material(stage, f"Cap_{name}", color, friction=0.42) for name, color in tube["caps"].items()}
    cache = UsdGeom.XformCache()
    for i, sample in enumerate(config["sample_tubes"], start=1):
        rack_path = f"/World/Workstation/{sample['rack']}"
        slot = slot_path(rack_path, sample["row"], sample["column"])
        seat = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(slot)).ExtractTranslation()
        path = f"/World/Tubes/Tube_{i:02d}"
        body = UsdGeom.Xform.Define(stage, path)
        body.AddTranslateOp().Set(seat + Gf.Vec3d(0, 0, 0.0002))
        prim = body.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(tube["mass_kg"])
        prim.CreateRelationship("tube:initialSlot").SetTargets([slot])
        bind(mesh(stage, path + "/Shell", *geom, "convexHull"), body_mat)
        cap = UsdGeom.Cylinder.Define(stage, path + "/Cap")
        cap.CreateAxisAttr(UsdGeom.Tokens.z)
        cap.CreateRadiusAttr(cap_radius)
        cap.CreateHeightAttr(cap_height)
        cap.CreateExtentAttr([(-cap_radius, -cap_radius, -cap_height / 2),
                              (cap_radius, cap_radius, cap_height / 2)])
        cap.AddTranslateOp().Set(Gf.Vec3d(0, 0, tube["length_m"] + cap_height / 4))
        add_collision(cap.GetPrim())
        bind(cap.GetPrim(), cap_mats[sample["cap"]])


def build_views(stage, height):
    dome = UsdLux.DomeLight.Define(stage, "/World/Lighting/Ambient")
    dome.CreateIntensityAttr(210.)
    key = UsdLux.DistantLight.Define(stage, "/World/Lighting/Key")
    key.CreateIntensityAttr(480.)
    key.CreateAngleAttr(14.)
    key.AddRotateXYZOp().Set(Gf.Vec3f(36, -32, -10))
    for name, eye, target, up, focal in (
        ("Overview", (1.35, -1.6, height + 0.84), (0, 0, height * 0.65), (0, 0, 1), 35),
        ("RackDetail", (0.51, -0.55, height + 0.46), (0, 0.025, height + 0.025), (0, 0, 1), 42),
        ("Overhead", (0, 0.025, height + 0.92), (0, 0.025, height), (0, 1, 0), 51),
    ):
        camera = UsdGeom.Camera.Define(stage, f"/World/Cameras/{name}")
        camera.CreateFocalLengthAttr(focal)
        camera.CreateHorizontalApertureAttr(36.)
        camera.CreateVerticalApertureAttr(24.)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 20.))
        view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(*up))
        camera.AddTransformOp().Set(view.GetInverse())


def build_workstation(path, config):
    stage = new_stage(path, "/World")
    stage.GetDefaultPrim().SetCustomDataByKey("sourceStatus", "Provisional dimensions awaiting reference photographs")
    scene = UsdPhysics.Scene.Define(stage, "/World/Physics")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    scene_prim = scene.GetPrim()
    scene_prim.AddAppliedSchema("PhysxSceneAPI")
    scene_prim.CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.Int, custom=False).Set(240)
    scene_prim.CreateAttribute("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool, custom=False).Set(False)
    scene_prim.CreateAttribute("physxScene:enableCCD", Sdf.ValueTypeNames.Bool, custom=False).Set(True)
    table = config["table"]
    UsdGeom.Xform.Define(stage, "/World/Workstation")
    build_table(stage, table)
    for name, placement in config["racks"].items():
        rack = UsdGeom.Xform.Define(stage, f"/World/Workstation/{name}")
        rack.GetPrim().GetReferences().AddReference("./tube_rack.usda")
        transform = UsdGeom.XformCommonAPI(rack)
        transform.SetTranslate(Gf.Vec3d(*placement["xy_m"], table["surface_z_m"]))
        transform.SetRotate(Gf.Vec3f(0, 0, placement["yaw_degrees"]))
        bind(rack.GetPrim(), material(stage, name, placement["color"], roughness=0.34, friction=0.42))
    UsdGeom.Xform.Define(stage, "/World/Tubes")
    build_tubes(stage, config)
    build_views(stage, table["surface_z_m"])
    stage.Save()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=STATION_DIR / "station.json")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    validate_config(config)
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        raise FileExistsError(f"Choose a new or empty scene output directory: {output}")
    with TemporaryDirectory(prefix=".station-build-", dir=output.parent) as scratch:
        package = Path(scratch) / "scene"
        package.mkdir()
        build_rack(package / "tube_rack.usda", config["rack"])
        scene = package / "automatic_sorting_station.usda"
        build_workstation(scene, config)
        archive = package / "automatic_sorting_station.usdz"
        if not UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(scene)), str(archive)):
            raise RuntimeError("Could not package the workstation USD and referenced rack layer")
        package.rename(output)
    print(output / scene.name)
    print(output / archive.name)


if __name__ == "__main__":
    main()
