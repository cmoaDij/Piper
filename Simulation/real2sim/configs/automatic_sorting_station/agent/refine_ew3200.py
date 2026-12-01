"""Replace the station scanner with the EW-3200 model and documented optics."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade, UsdUtils

from build_observed_station import aim_camera, cuboid, cylinder, oriented_bar, rounded_box
from build_station import material
from station_qr import SCANNER_CAMERA, SCANNER_PATH


SPEC_PATH = Path(__file__).resolve().parents[1] / "ew3200.json"
SCENE = "automatic_sorting_station"


def light_material(stage, name, color, emission):
    look = material(stage, name, color, roughness=.3)
    shader = UsdShade.Shader.Get(stage, look.GetPath().AppendChild("Preview"))
    shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emission))
    return look


def spotlight(stage, path, center, direction, color, angle, intensity, radius, softness):
    light = UsdLux.DiskLight.Define(stage, path)
    light.CreateColorAttr(Gf.Vec3f(*color))
    light.CreateIntensityAttr(intensity)
    light.CreateNormalizeAttr(False)
    light.CreateRadiusAttr(radius)
    shading = UsdLux.ShapingAPI.Apply(light.GetPrim())
    shading.CreateShapingConeAngleAttr(angle)
    shading.CreateShapingConeSoftnessAttr(softness)
    start = Gf.Vec3d(*center)
    frame = Gf.Matrix4d().SetLookAt(start, start+Gf.Vec3d(*direction), Gf.Vec3d(0., 0., 1.))
    light.AddTransformOp().Set(frame.GetInverse())


def build_fixture(stage, spec, dark, white, metal):
    path = SCANNER_PATH + "/Stand"
    length, width = spec["simulation"]["fixture_envelope_m"]
    rail = .0085
    rounded_box(stage, path+"/WhiteCrossbar", (-length/2.+rail/2., 0., .0036), (rail, width, .0072), .0038, white)
    for side, label in ((-1., "Near"), (1., "Far")):
        rounded_box(stage, f"{path}/{label}Rail", (rail/2., side*(width-rail)/2., .0036),
                    (length-rail, rail, .0072), .0038, white)
    rounded_box(stage, path+"/Tray", (0., 0., .0031), (length-.014, width-.017, .0062), .006, dark)
    for i, side in enumerate((-1., 1.), 1):
        y = side*.034
        rounded_box(stage, f"{path}/ScrewPad_{i}", (-.075, y, .0035), (.023, .022, .007), .003, white)
        cylinder(stage, f"{path}/MountScrew_{i}", (-.078, y, .0071), .002, .0034, metal)
    rounded_box(stage, path+"/Foot", (-.061, 0., .0112), (.033, .039, .010), .004, dark)
    oriented_bar(stage, path+"/SupportArm", (-.060, 0., .015), (.007, 0., .101), .024, .034, dark)
    cylinder(stage, path+"/Hinge", (.005, 0., .099), .043, .009, dark, axis="Y")
    for side, label in ((-1., "Near"), (1., "Far")):
        cylinder(stage, f"{path}/{label}Knob", (.005, side*.023, .099), .006, .011, dark, axis="Y")
    rounded_box(stage, path+"/HeadCradle", (.028, 0., .0978), (.058, .038, .008), .006, dark)


def build_scanner(stage, spec):
    root = stage.GetPrimAtPath(SCANNER_PATH)
    if not root or not UsdGeom.Camera.Get(stage, SCANNER_CAMERA):
        raise ValueError("The base scene has no existing sorting-station scanner")
    for child in list(root.GetChildren()):
        stage.RemovePrim(child.GetPath())
    dark = material(stage, "EW3200MatteBlack", (.019, .021, .024), roughness=.4)
    shell = material(stage, "EW3200Head", (.016, .019, .022), roughness=.35)
    white = UsdShade.Material.Get(stage, "/World/Materials/WhitePlastic")
    metal = UsdShade.Material.Get(stage, "/World/Materials/Metal")
    window = UsdShade.Material.Get(stage, "/World/Materials/Glass")
    stripe = material(stage, "EW3200StatusStrip", (.16, .17, .18), roughness=.45)
    emitter = light_material(stage, "EW3200WhiteEmitter", (.75, .74, .68), (.34, .33, .30))
    aimer = light_material(stage, "EW3200RedEmitter", (.24, .012, .008), (.42, .019, .009))
    build_fixture(stage, spec, dark, white, metal)

    body = SCANNER_PATH + "/EW3200Body"
    rounded_box(stage, body+"/Head", (.064, 0., .116), (.098, .067, .035), .0065, shell)
    rounded_box(stage, body+"/TopInset", (.089, 0., .1338), (.043, .057, .0015), .004, dark)
    for j in range(7):
        cuboid(stage, f"{body}/StatusStrip_{j+1}", (.103+j*.0008, 0., .1346), (.00032, .043, .00035), stripe,
               collision=False)
    rounded_box(stage, body+"/ReadWindowBezel", (.0148, 0., .115), (.0042, .062, .026), .002, dark)
    cuboid(stage, body+"/ReadWindow", (.01255, 0., .115), (.0009, .053, .0185), window, collision=False)
    cylinder(stage, body+"/ImagingLens", (.0119, 0., .115), .0008, .0043, window, axis="X")
    for i, y in enumerate((-.017, .017), 1):
        cuboid(stage, f"{body}/WhiteEmitter_{i}", (.0119, y, .115), (.001, .0061, .0038), emitter, collision=False)
    cuboid(stage, body+"/RedAimer", (.0119, 0., .110), (.001, .0041, .002), aimer, collision=False)
    oriented_bar(stage, body+"/AngledGrip", (.083, 0., .016), (.065, 0., .103), .024, .035, shell)
    rounded_box(stage, body+"/GripEnd", (.083, 0., .011), (.027, .036, .0068), .0031, dark)
    rounded_box(stage, body+"/Trigger", (.051, 0., .091), (.010, .020, .013), .0038, dark)

    settings = spec["simulation"]
    eye = settings["camera_position_m"]
    horizontal, vertical = spec["field_of_view_hv_deg"]
    aperture = 36.
    focal = aperture / (2. * math.tan(math.radians(horizontal)/2.))
    height = 2. * focal * math.tan(math.radians(vertical)/2.)
    aim_camera(stage, SCANNER_CAMERA, eye, (eye[0]-1., eye[1], eye[2]), focal=focal,
               aperture=(aperture, height), clip=tuple(settings["camera_clip_m"]))
    spotlight(stage, SCANNER_PATH+"/WhiteIllumination", (.009, .012, .115), (-1., -.12, 0.),
              (1., .985, .95), 27., settings["white_light_intensity"], .0025, .42)
    spotlight(stage, SCANNER_PATH+"/RedAimingLight", (.009, 0., .110), (-1., 0., 0.),
              (1., .026, .015), 2., settings["red_aimer_intensity"], .0006, .25)

    slots = (
        ("model", Sdf.ValueTypeNames.String, spec["model"]),
        ("manufacturer", Sdf.ValueTypeNames.String, spec["manufacturer"]),
        ("sensorResolution", Sdf.ValueTypeNames.Int2, Gf.Vec2i(*spec["image_wh_px"])),
        ("fieldOfViewDegrees", Sdf.ValueTypeNames.Double2, Gf.Vec2d(horizontal, vertical)),
        ("declaredMinimumContrast", Sdf.ValueTypeNames.Double, spec["declared_minimum_print_contrast"]),
        ("declaredMinimumQrModuleMil", Sdf.ValueTypeNames.Double, spec["declared_minimum_module_mil"]["QR Code"]),
        ("declaredSkewPitchDegrees", Sdf.ValueTypeNames.Double2, Gf.Vec2d(*spec["declared_skew_pitch_deg"])),
        ("declaredRollDegrees", Sdf.ValueTypeNames.Double, spec["declared_roll_deg"]),
        ("declaredNetMassKg", Sdf.ValueTypeNames.Double, spec["net_mass_kg"]),
        ("declaredInterface", Sdf.ValueTypeNames.Token, spec["interface"]),
        ("declaredWirelessGHz", Sdf.ValueTypeNames.Double, spec["wireless_ghz"]),
        ("declared1DFormats", Sdf.ValueTypeNames.StringArray, spec["declared_symbologies"]["1d"]),
        ("declared2DFormats", Sdf.ValueTypeNames.StringArray, spec["declared_symbologies"]["2d"]),
        ("illumination", Sdf.ValueTypeNames.Token, spec["illumination"]),
        ("aimingColor", Sdf.ValueTypeNames.Token, spec["aiming_color"]),
        ("acquisitionModes", Sdf.ValueTypeNames.TokenArray, spec["acquisition_modes"]),
        ("decodedSymbol", Sdf.ValueTypeNames.Token, "QR"),
        ("workingDistanceM", Sdf.ValueTypeNames.Double, settings["reference_presentation_distance_m"]),
        ("testDistancesM", Sdf.ValueTypeNames.DoubleArray, settings["test_distances_m"]),
    )
    for key, kind, value in slots:
        root.CreateAttribute(f"scanner:{key}", kind).Set(value)
    for depth in spec["declared_depth_of_field"]:
        fmt = depth["symbology"].replace(" ", "").replace("/", "")
        key = f"scanner:declaredDepthOfFieldM:{fmt}_{depth['module_mil']}mil"
        root.CreateAttribute(key, Sdf.ValueTypeNames.Double2).Set(Gf.Vec2d(*(cm/100. for cm in depth["range_cm"])))
    root.SetCustomDataByKey("deviceSpecification", "EW-3200 product specification supplied with this workstation")

    sample = UsdGeom.Mesh.Get(stage, "/World/Tubes/Rack_A_R01_C01/QRCode")
    coords = sample.GetPointsAttr().Get()
    printed_module_m = (Gf.Vec3d(coords[1])-Gf.Vec3d(coords[0])).GetLength()/29.
    if printed_module_m < spec["declared_minimum_module_mil"]["QR Code"]*.0000254:
        raise ValueError("The source vial label is smaller than the documented QR module size")
    root.CreateAttribute("scanner:simulatedQrModuleWidthM", Sdf.ValueTypeNames.Double).Set(printed_module_m)
    return printed_module_m


def build(base, output, document, spec_path):
    spec = json.loads(spec_path.read_text())
    with ZipFile(document) as archive:
        if b"EW-3200" not in archive.read("word/document.xml"):
            raise ValueError("The source document must identify the EW-3200")
        product = archive.read("word/media/image2.png")
    if output.exists():
        raise FileExistsError(f"Use a fresh revision directory: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".ew3200-", dir=output.parent) as scratch:
        folder = Path(scratch)/"scene"
        folder.mkdir()
        for name in ("cad", "textures"):
            shutil.copytree(base/name, folder/name)
        for name in ("d435.usdc", "D435-LICENSE.txt", "d435_provenance.json", "piper_x.usdc", "Piper-X-LICENSE.txt",
                     "piper_x_provenance.json", "vial.usdc", "gripper_registration.json", "v4_scene_evidence.json",
                     SCENE+".usda"):
            shutil.copyfile(base/name, folder/name)
        stage_file = folder/(SCENE+".usda")
        stage = Usd.Stage.Open(str(stage_file))
        module_size = build_scanner(stage, spec)
        aim_camera(stage, "/World/Cameras/ScannerDetail", (.438, -.305, 1.19), (.550, -.12, .831), focal=47.)
        stage.Save()
        package = folder/(SCENE+".usdz")
        if not UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(stage_file)), str(package)):
            raise RuntimeError("Could not package the EW-3200 workstation")
        manifest = {"source_document": str(document), "document_sha256": hashlib.sha256(document.read_bytes()).hexdigest(),
                    "source_scene_sha256": hashlib.sha256((base/(SCENE+".usdz")).read_bytes()).hexdigest(),
                    "scene_sha256": hashlib.sha256(package.read_bytes()).hexdigest(), "specification": spec,
                    "simulation": {"tested_symbol": "QR Code", "label_module_width_m": module_size,
                                   "housing_source": "EW-3200 product picture and workstation photographs",
                                   "presentations": "Configured test poses of the synthetic vial label"}}
        (folder/"scanner_specification.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+"\n")
        (folder/"scanner_product_reference.png").write_bytes(product)
        folder.rename(output)
    print(output/(SCENE+".usdz"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, required=True)
    parser.add_argument("--datasheet", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--spec", type=Path, default=SPEC_PATH)
    args = parser.parse_args()
    build(args.base.resolve(strict=True), args.output.resolve(), args.datasheet.resolve(strict=True), args.spec.resolve(strict=True))


if __name__ == "__main__":
    main()
