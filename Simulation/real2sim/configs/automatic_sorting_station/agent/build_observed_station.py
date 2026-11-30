"""Build the photo-aligned sorting workstation and its portable USDZ."""

import argparse
import json
import math
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdUtils

from build_station import add_collision, bind, box, make_guide, material, mesh, new_stage, slot_path, slot_xy
from station_qr import SCANNER_CAMERA, SCANNER_PATH, label_atlas, vial_payload


ROOT = "/World/Workstation"
ARM = ROOT + "/Robot"
STATION_DIR = Path(__file__).resolve().parents[1]


def color_materials(stage):
    looks = {
        "Paper": ((0.81, 0.82, 0.78), 0.8, 0.), "Divider": ((0.69, 0.71, 0.69), 0.75, 0.),
        "WhitePlastic": ((0.84, 0.85, 0.80), 0.34, 0.), "Ink": ((0.008, 0.013, 0.025), 0.67, 0.),
        "Board": ((0.024, 0.028, 0.034), 0.68, 0.25), "Dock": ((0.020, 0.022, 0.026), 0.52, 0.),
        "Black": ((0.014, 0.018, 0.022), 0.41, 0.13), "Glass": ((0.008, 0.021, 0.026), 0.19, 0.55),
        "Metal": ((0.35, 0.37, 0.39), 0.24, 0.79), "Floor": ((0.33, 0.35, 0.36), 0.79, 0.),
        "Wall": ((0.79, 0.79, 0.76), 0.76, 0.),
    }
    return {key: material(stage, key, color, roughness=roughness, metallic=metallic, friction=0.44)
            for key, (color, roughness, metallic) in looks.items()}


def set_translation(prim, xyz):
    UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(*(float(x) for x in xyz)))


def rounded_box(stage, path, xyz, size, corner, look, *, approximation="none"):
    w, d, h = size
    corners = [(w / 2 - corner, d / 2 - corner), (-w / 2 + corner, d / 2 - corner),
               (-w / 2 + corner, -d / 2 + corner), (w / 2 - corner, -d / 2 + corner)]
    ring = []
    for i, (x, y) in enumerate(corners):
        for angle in np.linspace(i * math.pi / 2, (i + 1) * math.pi / 2, 7):
            ring.append((x + corner * math.cos(angle), y + corner * math.sin(angle)))
    n = len(ring)
    points = [(x, y, z) for z in (-h / 2, h / 2) for x, y in ring]
    faces = [list(reversed(range(n))), list(range(n, n * 2))]
    faces += [(i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n)]
    prim = mesh(stage, path, points, faces, approximation)
    set_translation(prim, xyz)
    bind(prim, look)
    return prim, points


def cuboid(stage, path, xyz, whd, look, *, collision=True):
    prim = box(stage, path, xyz, whd)
    if not collision:
        UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
    bind(prim, look)
    return prim


def cylinder(stage, path, xyz, height, radius, look, axis="Z", collision=False):
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateAxisAttr(axis)
    cyl.CreateHeightAttr(height)
    cyl.CreateRadiusAttr(radius)
    extents = [radius] * 3
    extents["XYZ".index(axis)] = height / 2
    cyl.CreateExtentAttr([[-v for v in extents], extents])
    set_translation(cyl.GetPrim(), xyz)
    if collision:
        add_collision(cyl.GetPrim())
    bind(cyl.GetPrim(), look)
    return cyl.GetPrim()


def oriented_bar(stage, path, at, end, width, depth, look):
    start, finish = Gf.Vec3d(*at), Gf.Vec3d(*end)
    segment = finish - start
    prim = cuboid(stage, path, (0, 0, 0), (width, depth, segment.GetLength()), look)
    xf = UsdGeom.XformCommonAPI(prim)
    xf.SetTranslate((start + finish) * 0.5)
    angles = Gf.Rotation(Gf.Vec3d(0, 0, 1), segment).Decompose(Gf.Vec3d(0, 0, 1), Gf.Vec3d(0, 1, 0), Gf.Vec3d(1, 0, 0))
    xf.SetRotate(Gf.Vec3f(*reversed(angles)))
    return prim


def wood_tile(photo, camera, filename):
    source = cv2.imread(str(photo))
    if source is None:
        raise ValueError(f"Missing texture reference {photo}")
    x, y = np.meshgrid(np.linspace(0.646, 0.837, 256), np.linspace(0.597, 0.172, 512))
    world = np.stack((x, y, np.full_like(x, -0.017)), axis=-1).reshape(-1, 3)
    rotation = cv2.Rodrigues(np.array(camera["rotation_world_to_camera"]))[0]
    uv = cv2.projectPoints(world, rotation, np.array(camera["translation_world_to_camera_m"]),
                           np.array(camera["intrinsics_px"]), np.array(camera["distortion"]))[0]
    patch = cv2.remap(source, uv.reshape(512, 256, 2).astype(np.float32), None, cv2.INTER_LINEAR)
    # Mirror the small unobstructed patch to make a tile with continuous edges.
    tile = np.concatenate((patch, patch[:, ::-1]), axis=1)
    tile = np.concatenate((tile, tile[::-1]), axis=0)
    if not cv2.imwrite(str(filename), tile):
        raise OSError(f"Could not write {filename}")


def texture_color(stage, mat, file, wrap):
    shader_path = mat.GetPath()
    coordinates = UsdShade.Shader.Define(stage, shader_path.AppendChild("UV"))
    coordinates.CreateIdAttr("UsdPrimvarReader_float2")
    coordinates.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
    uv = coordinates.CreateOutput("result", Sdf.ValueTypeNames.Float2)
    diffuse = UsdShade.Shader.Define(stage, shader_path.AppendChild("Texture"))
    diffuse.CreateIdAttr("UsdUVTexture")
    diffuse.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(file))
    diffuse.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    diffuse.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(uv)
    for axis in ("wrapS", "wrapT"):
        diffuse.CreateInput(axis, Sdf.ValueTypeNames.Token).Set(wrap)
    texture = diffuse.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    UsdShade.Shader.Get(stage, shader_path.AppendChild("Preview")).GetInput("diffuseColor").ConnectToSource(texture)


def build_table(stage, config, look, folder, photos, cameras):
    table = config["table"]
    xmin, xmax, ymin, ymax = table["xy_bounds_m"]
    width, depth = xmax - xmin, ymax - ymin
    x, y = (xmin + xmax) / 2, (ymin + ymax) / 2
    top, thickness = table["surface_z_m"], table["top_thickness_m"]
    directory = folder / "textures"
    directory.mkdir()
    wood_tile(photos / "view_04.jpg", cameras["views"]["view_04"], directory / "wood.jpg")
    wood = material(stage, "WorktopWood", (0.24, 0.14, 0.066), roughness=0.43, friction=0.58)
    texture_color(stage, wood, "./textures/wood.jpg", "repeat")
    path = ROOT + "/Table"
    surface, points = rounded_box(stage, path + "/Worktop", (x, y, top - thickness / 2), (width, depth, thickness), 0.032, wood)
    st = UsdGeom.PrimvarsAPI(surface).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set([(px / 0.382, py / 0.850) for px, py, _ in points])
    height = top - thickness
    for i, (lx, ly) in enumerate(((xmin + .07, ymin + .08), (xmin + .07, ymax - .08),
                                  (xmax - .07, ymin + .08), (xmax - .07, ymax - .08)), start=1):
        cuboid(stage, f"{path}/Leg_{i}", (lx, ly, height / 2), (0.04, 0.04, height), look["Black"])
    cuboid(stage, "/World/Floor", (.35, .05, -.04), (8, 8, .08), look["Floor"])
    cuboid(stage, "/World/Room/RearWall", (.3, .82, 1.32), (4.0, .08, 2.64), look["Wall"])


def fine_contact(prim):
    prim.GetAttribute("physxCollision:contactOffset").Set(0.00013)


def build_vial(path, spec):
    stage = new_stage(path, "/Vial")
    shell = material(stage, "VialBody", (.57, .64, .66), roughness=.39, friction=.32,
                     scope="/Vial/Materials")
    cap = material(stage, "Cap", (.72, .045, .032), roughness=.48, friction=.43, scope="/Vial/Materials")
    body_r, body_h = spec["body_diameter_m"] / 2, spec["body_height_m"]
    base = cylinder(stage, "/Vial/Body", (0, 0, body_h / 2), body_h, body_r, shell, collision=True)
    fine_contact(base)
    cap_h = spec["cap_height_m"]
    radius = spec["cap_diameter_m"] / 2
    n = 48
    circles = [(math.cos(i * math.tau / n), math.sin(i * math.tau / n)) for i in range(n)]
    profiles = [(body_h - .001, 1.), (body_h + cap_h * .79, 1.), (body_h + cap_h, .94),
                (body_h + cap_h, .67), (body_h + cap_h * .55, .60)]
    points = [(x * radius * r * (0.88 if j >= 3 and i % 8 < 3 else 1.),
               y * radius * r * (0.88 if j >= 3 and i % 8 < 3 else 1.), z)
              for j, (z, r) in enumerate(profiles) for i, (x, y) in enumerate(circles)]
    faces = [list(reversed(range(n))), list(range(len(points) - n, len(points)))]
    for ring in range(len(profiles) - 1):
        k = ring * n
        faces.extend((k + i, k + (i + 1) % n, k + n + (i + 1) % n, k + n + i) for i in range(n))
    crown = mesh(stage, "/Vial/Cap", points, faces, "convexHull")
    fine_contact(crown)
    bind(crown, cap)
    stage.Save()


def build_qr_label(stage, vial_prim, vial, uv, look):
    flat_x = vial["body_diameter_m"] / 2 + .00012
    z = vial["qr_label_center_z_m"]
    half = vial["qr_label_side_m"] / 2
    label = UsdGeom.Mesh.Define(stage, vial_prim.GetPath().AppendChild("QRCode"))
    label.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    label.CreatePointsAttr([(flat_x, -half, z-half), (flat_x, half, z-half),
                           (flat_x, half, z+half), (flat_x, -half, z+half)])
    label.CreateFaceVertexCountsAttr([4])
    label.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    label.CreateExtentAttr([(flat_x, -half, z-half), (flat_x, half, z+half)])
    s0, t0, s1, t1 = uv
    st = UsdGeom.PrimvarsAPI(label).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set([(s0, t0), (s1, t0), (s1, t1), (s0, t1)])
    bind(label.GetPrim(), look)


def build_rack(stage, name, item, rack, board_z, look, vial, labels):
    root = f"{ROOT}/{name}"
    holder = UsdGeom.Xform.Define(stage, root)
    position = item["xy_m"]
    base_z = board_z + rack["dock_height_m"]
    holder.AddTranslateOp().Set(Gf.Vec3d(*position, base_z))
    prim = holder.GetPrim()
    for label, value in (("rows", 10), ("columns", 10), ("markerId", item["marker_id"])):
        prim.CreateAttribute(f"tubeRack:{label}", Sdf.ValueTypeNames.Int).Set(value)
    col = material(stage, name, item["color"], roughness=.55, friction=.40)
    width, wall, height, deck = (rack[k] for k in ("width_m", "wall_m", "height_m", "base_m"))
    path = ROOT + "/Docks/" + name
    x, y = position
    rounded_box(stage, path + "/Mount", (x, y - .017, board_z + .0025), (.178, .182, .005), .005, look["Dock"])
    rounded_box(stage, path + "/Pad", (x, y, board_z + .0105), (.146, .145, .011), .008, look["Dock"])
    for i, (ax, ay) in enumerate(((-.077, -.093), (.077, -.093), (-.077, .057), (.077, .057))):
        cylinder(stage, f"{path}/Bolt_{i+1}", (x+ax, y+ay, board_z+.0061), .0022, .0032, look["Metal"])
    cuboid(stage, root + "/Base", (0, 0, deck/2), (width, width, deck), col)
    cuboid(stage, root + "/FloorLiner", (0, 0, deck+.00014), (width-2*wall, width-2*wall, .00028), look["Paper"], collision=False)
    for direction, side in ((-1, "Near"), (1, "Far")):
        cuboid(stage, f"{root}/{side}Wall", (0, direction*(width-wall)/2, height/2), (width, wall, height), col)
        cuboid(stage, f"{root}/{side}Side", (direction*(width-wall)/2, 0, height/2), (wall, width-2*wall, height), col)
    pitch, divider, divider_h = (rack[k] for k in ("pitch_m", "divider_m", "divider_height_m"))
    dz = deck + divider_h / 2
    for index in range(1, 10):
        axis = (index - 5) * pitch
        fine_contact(cuboid(stage, f"{root}/Dividers/X_{index:02d}", (axis, 0, dz), (divider, width-2*wall, divider_h), look["Divider"]))
        fine_contact(cuboid(stage, f"{root}/Dividers/Y_{index:02d}", (0, axis, dz - .00005), (width-2*wall, divider, divider_h-.0001), look["Divider"]))
    pivot = UsdGeom.Xform.Define(stage, root + "/Lid")
    pivot.AddTranslateOp().Set(Gf.Vec3d(0, width / 2 - wall / 2, height - .001))
    pivot.AddRotateXOp().Set(rack["lid_slope_degrees"])
    lid = rack["lid_length_m"]
    cuboid(stage, root + "/Lid/Panel", (0, lid/2, 0), (width+.002, lid, .002), col)
    cuboid(stage, root + "/Lid/WhiteLiner", (0, lid/2, .0012), (width-2*wall, lid-2*wall, .0004), look["Paper"], collision=False)
    for i, sign in enumerate((-1, 1), start=1):
        cuboid(stage, f"{root}/Lid/Rim_{i}", (sign*width/2, lid/2, .0035), (.0016, lid, .0068), col)
    cuboid(stage, root + "/Lid/TopRim", (0, lid-.0012, .0035), (width+.002, .0024, .0068), col)
    cuboid(stage, root + "/Lid/Label", (.024, lid-.001, .00705), (.038, .0034, .0003), look["Paper"], collision=False)

    UsdGeom.Xform.Define(stage, root + "/Slots")
    for row, values in enumerate(item["occupancy"], start=1):
        for col_id, occupied in enumerate(values, start=1):
            dx, dy = slot_xy(row, col_id, pitch)
            path = slot_path(root, row, col_id)
            slot = UsdGeom.Xform.Define(stage, path)
            slot.AddTranslateOp().Set(Gf.Vec3d(dx, dy, deck))
            slot.GetPrim().CreateAttribute("tubeSlot:row", Sdf.ValueTypeNames.Int).Set(row)
            slot.GetPrim().CreateAttribute("tubeSlot:column", Sdf.ValueTypeNames.Int).Set(col_id)
            if occupied == "1":
                part = UsdGeom.Xform.Define(stage, f"/World/Tubes/{name}_R{row:02d}_C{col_id:02d}")
                body = part.GetPrim()
                body.GetReferences().AddReference("./vial.usdc")
                part.AddTranslateOp().Set(Gf.Vec3d(x+dx, y+dy, base_z+deck+.00009))
                UsdPhysics.RigidBodyAPI.Apply(body)
                UsdPhysics.MassAPI.Apply(body).CreateMassAttr(vial["mass_kg"])
                body.CreateRelationship("tube:initialSlot").SetTargets([path])
                payload = vial_payload(name, row, col_id)
                body.CreateAttribute("tube:qrPayload", Sdf.ValueTypeNames.String).Set(payload)
                build_qr_label(stage, body, vial, labels[payload], look["VialLabel"])


def build_marker(stage, marker_id, xy, angle, z, spec, look):
    path = f"{ROOT}/Markers/Marker_{marker_id:02d}"
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(*xy, z))
    root.AddRotateZOp().Set(angle)
    width, depth = spec["host_wh_m"]
    h, side = spec["host_height_m"], spec["assumed_black_side_m"]
    rounded_box(stage, path + "/Host", (0, 0, -h/2), (width, depth, h), .0065, look["WhitePlastic"])
    image = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), marker_id, 6)
    step = side / 6
    for j, i in np.argwhere(image == 0):
        cuboid(stage, f"{path}/Ink_{j}_{i}", ((float(i)-2.5)*step, (2.5-float(j))*step, .00008),
               (step, step, .00016), look["Ink"], collision=False)
    for i, sign in enumerate((-1, 1), start=1):
        cylinder(stage, f"{path}/Bolt_{i}", (sign*(width/2-.009), sign*(depth/2-.01), .0008), .0016, .003, look["Metal"])


def aim_camera(stage, path, eye, target, *, focal=36., aperture=(36., 27.), clip=(.008, 15.), up=(0., 0., 1.)):
    camera = UsdGeom.Camera.Define(stage, path)
    camera.CreateHorizontalApertureAttr(aperture[0])
    camera.CreateVerticalApertureAttr(aperture[1])
    camera.CreateFocalLengthAttr(focal)
    camera.CreateClippingRangeAttr(Gf.Vec2f(*clip))
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(*up))
    camera.AddTransformOp().Set(view.GetInverse())
    return camera


def build_scanner(stage, config, board_z, look):
    path = SCANNER_PATH
    x, y = config["scanner"]["xy_m"]
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(x, y, board_z))
    root.AddRotateZOp().Set(config["scanner"]["yaw_degrees"])
    root.GetPrim().CreateAttribute("scanner:workingDistanceM", Sdf.ValueTypeNames.Double).Set(config["scanner"]["working_distance_m"])
    rounded_box(stage, path + "/WhiteBase", (0, 0, .0035), (.175, .105, .007), .009, look["WhitePlastic"])
    rounded_box(stage, path + "/Cradle", (.003, 0, .0085), (.152, .085, .003), .005, look["Black"])
    for i, sign in enumerate((-1, 1), start=1):
        cylinder(stage, f"{path}/MountBolt_{i}", (-.076, sign*.039, .0077), .0015, .003, look["Metal"])
    oriented_bar(stage, path + "/InclinedStand", (-.057, 0, .011), (.012, 0, .103), .021, .033, look["Black"])
    cylinder(stage, path + "/Hinge", (.008, 0, .099), .041, .008, look["Black"], axis="Y")
    oriented_bar(stage, path + "/ScannerHandle", (.056, 0, .019), (.067, 0, .099), .024, .029, look["Black"])
    rounded_box(stage, path + "/ScannerHousing", (.062, 0, .116), (.099, .067, .036), .007, look["Black"])
    rounded_box(stage, path + "/TopPanel", (.064, 0, .1345), (.087, .058, .001), .006, look["Dock"])
    cuboid(stage, path + "/StatusWindow", (.107, .018, .1353), (.008, .009, .001), look["Glass"], collision=False)
    cuboid(stage, path + "/ReadingWindow", (.0127, 0, .115), (.0017, .053, .022), look["Glass"], collision=False)
    aim_camera(stage, SCANNER_CAMERA, (.011, 0., .115), (-.2, 0., .115), focal=60., clip=(.005, .5))


def flatten_robot(source, dest):
    stage = Usd.Stage.Open(str(source))
    if not stage or not stage.GetDefaultPrim():
        raise ValueError(f"Invalid robot asset {source}")
    root = stage.GetDefaultPrim()
    if root.GetName() != "piper_x":
        raise ValueError("Use the confirmed Piper-X asset for this workstation")
    for path in ("gripper_link/visuals", "gripper_link/collisions"):
        phantom = stage.GetPrimAtPath(root.GetPath().AppendPath(path))
        if phantom:
            phantom.SetActive(False)
    flat = Usd.Stage.Open(stage.Flatten())
    layer = flat.GetRootLayer()
    mdl_paths = []

    def collect(path):
        if path.IsPropertyPath() and path.name == "info:mdl:sourceAsset":
            mdl_paths.append(path.GetPrimPath())

    layer.Traverse(Sdf.Path.absoluteRootPath, collect)
    for shader_path in mdl_paths:
        usd_material = UsdShade.Material.Get(flat, shader_path.GetParentPath())
        shader = UsdShade.Shader.Get(flat, shader_path)
        rgb = shader.GetInput("diffuse_color_constant").Get()
        color = tuple(rgb) if rgb is not None else (0.22, 0.23, 0.24)
        for name in ("outputs:mdl:surface", "outputs:mdl:volume", "outputs:mdl:displacement"):
            usd_material.GetPrim().RemoveProperty(name)
        flat.RemovePrim(shader_path)
        path = usd_material.GetPath()
        material(flat, path.name, color, roughness=.37, scope=str(path.GetParentPath()))
    if not layer.Export(str(dest)):
        raise RuntimeError("Could not make the robot layer portable")


def pose_robot_links(stage, root, values):
    """Show the same joint state before Play and when PhysX starts."""
    bodies = {p.GetPath(): UsdGeom.Xformable(p).GetLocalTransformation() for p in root.GetChildren()
              if p.GetName() == "base_link"}
    pending = [p for p in Usd.PrimRange(root) if p.IsA(UsdPhysics.Joint) and p.GetName() != "root_joint"]
    while pending:
        remaining = []
        for prim in pending:
            joint = UsdPhysics.Joint(prim)
            parent, = joint.GetBody0Rel().GetTargets()
            child, = joint.GetBody1Rel().GetTargets()
            if parent not in bodies:
                remaining.append(prim)
                continue
            joint_to_parent = Gf.Matrix4d().SetRotate(joint.GetLocalRot0Attr().Get())
            joint_to_parent.SetTranslateOnly(Gf.Vec3d(joint.GetLocalPos0Attr().Get()))
            joint_to_child = Gf.Matrix4d().SetRotate(joint.GetLocalRot1Attr().Get())
            joint_to_child.SetTranslateOnly(Gf.Vec3d(joint.GetLocalPos1Attr().Get()))
            motion = Gf.Matrix4d(1.)
            value = values.get(prim.GetName(), 0.)
            if value:
                axis = {"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1)}[prim.GetAttribute("physics:axis").Get()]
                direction = Gf.Vec3d(*axis)
                if prim.IsA(UsdPhysics.RevoluteJoint):
                    motion.SetRotate(Gf.Rotation(direction, value))
                else:
                    motion.SetTranslate(direction * value)
            frame = joint_to_child.GetInverse() * motion * joint_to_parent * bodies[parent]
            bodies[child] = frame
            xf = UsdGeom.Xformable(stage.GetPrimAtPath(child))
            xf.ClearXformOpOrder()
            xf.AddTranslateOp(opSuffix="home").Set(frame.ExtractTranslation())
            xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble, opSuffix="home").Set(frame.ExtractRotationQuat())
        if len(remaining) == len(pending):
            raise RuntimeError("The Piper-X joint hierarchy is disconnected")
        pending = remaining


def build_robot(stage, config, table_z, look, d435):
    robot = config["robot"]
    xm, ym = robot["mount_xy_m"]
    w, d = robot["mount_wh_m"]
    thick = robot["mount_height_m"]
    rounded_box(stage, ROOT + "/RobotMount/Plate", (xm, ym, table_z+thick/2), (w, d, thick), .007, look["Black"])
    for i, dx in enumerate((-.103, .103), start=1):
        for j, dy in enumerate((-.032, .032), start=1):
            cylinder(stage, f"{ROOT}/RobotMount/Bolt_{i}_{j}", (xm+dx, ym+dy, table_z+thick+.002), .004, .0038, look["Metal"])
    pose = UsdGeom.Xform.Define(stage, ARM)
    root = pose.GetPrim()
    root.GetReferences().AddReference("./piper_x.usdc")
    root.SetCustomDataByKey("robotModel", robot["model"])
    rz = math.radians(robot["yaw_degrees"])
    p = Gf.Vec3d(*robot["base_xy_m"], table_z+thick)
    rot = Gf.Quatd(math.cos(rz/2), 0, 0, math.sin(rz/2))
    pose.ClearXformOpOrder()
    pose.AddTranslateOp(opSuffix="station").Set(p)
    pose.AddOrientOp(UsdGeom.XformOp.PrecisionDouble, opSuffix="station").Set(rot)
    home = {f"joint{i}": v for i, v in enumerate(robot["home_degrees"], start=1)}
    home["gripper"] = robot["gripper_opening_m"]
    mimic_init = {"gripper_joint1": home["gripper"] / 2, "gripper_joint2": -home["gripper"] / 2}
    for prim in Usd.PrimRange(root):
        name = prim.GetName()
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            prim.AddAppliedSchema("PhysxRigidBodyAPI")
            prim.CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool, custom=False).Set(True)
        if name == "root_joint" and prim.IsA(UsdPhysics.FixedJoint):
            joint = UsdPhysics.Joint(prim)
            joint.CreateLocalPos0Attr(Gf.Vec3f(*p))
            joint.CreateLocalRot0Attr(Gf.Quatf(float(rot.GetReal()), Gf.Vec3f(*rot.GetImaginary())))
        if name in home or name in mimic_init:
            kind = "angular" if name.startswith("joint") else "linear"
            prim.AddAppliedSchema(f"PhysicsJointStateAPI:{kind}")
            value = home[name] if name in home else mimic_init[name]
            prim.CreateAttribute(f"state:{kind}:physics:position", Sdf.ValueTypeNames.Float, custom=False).Set(value)
        if name in home:
            drive = UsdPhysics.DriveAPI.Apply(prim, kind)
            drive.CreateTargetPositionAttr(home[name])
            drive.CreateStiffnessAttr(480. if kind == "angular" else 1200.)
            drive.CreateDampingAttr(25. if kind == "angular" else 75.)
            drive.CreateMaxForceAttr(100. if kind == "angular" else 30.)
    pose_robot_links(stage, root, {**home, **mimic_init})
    link_path = next(str(q.GetPath()) for q in Usd.PrimRange(root) if q.GetName() == "gripper_base" and q.HasAPI(UsdPhysics.RigidBodyAPI))
    path = link_path + "/WristCamera"
    camera_spec = robot["wrist_camera"]
    carrier = UsdGeom.Xform.Define(stage, path)
    carrier.AddTranslateOp().Set(Gf.Vec3d(*camera_spec["xyz_in_gripper_m"]))
    carrier.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(*camera_spec["wxyz_in_gripper"]).GetNormalized())
    carrier.AddRotateXOp().Set(camera_spec["pitch_degrees"])
    cuboid(stage, path + "/Backplate", (0, -.0128, .002), (.092, .004, .027), look["Black"])
    housing = UsdGeom.Xform.Define(stage, path + "/D435").GetPrim()
    housing.GetReferences().AddReference("./d435.usdc")
    housing.SetCustomDataByKey("cameraModel", "RealSense D435")
    collider = box(stage, path + "/HousingCollision", (0, 0, 0), d435["size_m"])
    UsdGeom.Imageable(collider).MakeInvisible()
    for name, hfov, vfov, near in (("OpticalView", 69., 42., .008), ("DepthView", 87., 58., .28)):
        lens = d435["optical_centers_m"][name]
        target = (lens[0], lens[1] + 1., lens[2])
        focal = 18. / math.tan(math.radians(hfov) / 2.)
        vertical_aperture = 2. * focal * math.tan(math.radians(vfov) / 2.)
        aim_camera(stage, f"{path}/{name}", lens, target, focal=focal, aperture=(36., vertical_aperture),
                   clip=(near, 3.))


def build_cameras(stage, calibration, shift):
    dome = UsdLux.DomeLight.Define(stage, "/World/Lighting/Ambient")
    dome.CreateIntensityAttr(360.)
    light = UsdLux.DistantLight.Define(stage, "/World/Lighting/Key")
    light.CreateIntensityAttr(420.)
    light.CreateAngleAttr(49.)
    light.AddRotateXYZOp().Set(Gf.Vec3f(42, -35, 11))
    for name, data in calibration["views"].items():
        camera = UsdGeom.Camera.Define(stage, "/World/Cameras/" + name)
        width, height = calibration["image_wh"]
        camera.CreateHorizontalApertureAttr(36.)
        camera.CreateVerticalApertureAttr(36. * height / width)
        camera.CreateFocalLengthAttr(36. * data["intrinsics_px"][0][0] / width)
        camera.CreateClippingRangeAttr(Gf.Vec2f(.008, 15.))
        pose = np.eye(4)
        pose[:3, :3] = np.array(data["rotation_world_to_camera"]).T @ np.diag([1., -1., -1.])
        pose[:3, 3] = np.array(data["camera_center_m"]) + [0., 0., shift]
        camera.AddTransformOp().Set(Gf.Matrix4d(*(float(x) for x in pose.T.ravel())))
    for name, eye, target, focal in (
        ("Overview", (.52, -1.64, 1.89), (.52, .03, .77), 36.),
        ("RackDetail", (.22, -.59, 1.28), (.22, -.049, .79), 43.),
    ):
        aim_camera(stage, "/World/Cameras/" + name, eye, target, focal=focal)
    camera = aim_camera(stage, "/World/Cameras/Overhead", (.52, -.005, 2.40), (.52, -.005, .76),
                        aperture=(20.4, 15.3), up=(0., 1., 0.))
    camera.CreateProjectionAttr(UsdGeom.Tokens.orthographic)


def build_scene(folder, config, calibration, photos, robot_file, camera_file):
    rack, vial = config["rack"], config["vial"]
    if (rack["rows"], rack["columns"]) != (10, 10) or set(config["racks"]) != {"Rack_A", "Rack_B"}:
        raise ValueError("The source station requires two 10-by-10 boxes")
    for item in config["racks"].values():
        pattern = item["occupancy"]
        if len(pattern) != 10 or any(len(row) != 10 or set(row) - {"0", "1"} for row in pattern):
            raise ValueError("Each occupancy mask must be a 10-by-10 binary matrix")
    if vial["cap_diameter_m"] >= rack["pitch_m"] - rack["divider_m"]:
        raise ValueError("The vial cap must clear the divider geometry")
    side, label_z = vial["qr_label_side_m"], vial["qr_label_center_z_m"]
    if not 0 < side < vial["body_diameter_m"] or not side / 2 < label_z < vial["body_height_m"] - side / 2:
        raise ValueError("The vial QR label must fit on the body")
    d435 = json.loads(camera_file.with_name("d435_provenance.json").read_text())
    shutil.copyfile(camera_file, folder / "d435.usdc")
    shutil.copyfile(camera_file.with_name("d435_provenance.json"), folder / "d435_provenance.json")
    shutil.copyfile(camera_file.with_name("LICENSE"), folder / "D435-LICENSE.txt")
    flatten_robot(robot_file, folder / "piper_x.usdc")
    build_vial(folder / "vial.usdc", vial)
    scene_file = folder / "automatic_sorting_station.usda"
    stage = new_stage(scene_file, "/World")
    stage.GetDefaultPrim().SetCustomDataByKey("scaleReference", "ArUco black square assumed to be 50 mm. Dimensions are preliminary.")
    phys = UsdPhysics.Scene.Define(stage, "/World/Physics")
    phys.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    phys.CreateGravityMagnitudeAttr(9.81)
    scene = phys.GetPrim()
    scene.AddAppliedSchema("PhysxSceneAPI")
    scene.CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.Int, custom=False).Set(240)
    scene.CreateAttribute("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool, custom=False).Set(False)
    scene.CreateAttribute("physxScene:enableCCD", Sdf.ValueTypeNames.Bool, custom=False).Set(True)
    stage.DefinePrim(ROOT, "Xform")
    stage.DefinePrim("/World/Tubes", "Xform")
    look = color_materials(stage)
    build_table(stage, config, look, folder, photos, calibration)
    table_z = config["table"]["surface_z_m"]
    board = config["board"]
    board_z = table_z + board["thickness_m"]
    guide = make_guide(stage, ROOT + "/PerforatedPlate", {**board, "guide_thickness_m": board["thickness_m"]},
                       rows=board["rows"], columns=board["columns"], segments_per_edge=3)
    set_translation(guide, (*board["center_xy_m"], table_z))
    bind(guide, look["Board"])
    labels = label_atlas(config["racks"], folder / "textures/vial_qr.png")
    look["VialLabel"] = material(stage, "VialLabel", (.8, .8, .8), roughness=.83)
    texture_color(stage, look["VialLabel"], "./textures/vial_qr.png", "clamp")
    for name, item in config["racks"].items():
        build_rack(stage, name, item, rack, board_z, look, vial, labels)
    marker_z = board_z + config["markers"]["host_height_m"]
    build_marker(stage, 4, (0., 0.), 180., marker_z, config["markers"], look)
    x = calibration["yellow_marker_xy_yaw_rad"][0]
    build_marker(stage, 3, (x, 0.), 0., marker_z, config["markers"], look)
    build_scanner(stage, config, board_z, look)
    build_robot(stage, config, table_z, look, d435)
    build_cameras(stage, calibration, marker_z)
    stage.Save()
    if not UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(scene_file)), str(folder / "automatic_sorting_station.usdz")):
        raise RuntimeError("Could not package the observed station")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=STATION_DIR / "observed_station.json")
    parser.add_argument("--photos", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--robot", type=Path, required=True)
    parser.add_argument("--d435", type=Path, required=True, help="Converted RealSense asset with provenance and license")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists():
        raise FileExistsError(f"Use a fresh station revision directory: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".observed-build-", dir=output.parent) as scratch:
        stage_root = Path(scratch) / "scene"
        stage_root.mkdir()
        build_scene(stage_root, json.loads(args.config.read_text()), json.loads(args.calibration.read_text()),
                    args.photos, args.robot.resolve(strict=True), args.d435.resolve(strict=True))
        stage_root.rename(output)
    print(output / "automatic_sorting_station.usdz")


if __name__ == "__main__":
    main()
