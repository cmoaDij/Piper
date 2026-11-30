"""Read QR codes from the sorting station's simulated barcode scanner in Isaac Sim."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np

from station_qr import SCANNER_CAMERA, SCANNER_PATH, decode_frame


MODES = ("continuous", "manual", "auto")


def scanner_setting(stage, name, default=None):
    attr = stage.GetPrimAtPath(SCANNER_PATH).GetAttribute(f"scanner:{name}")
    value = attr.Get() if attr else None
    return default if value is None else value


class BarcodeReader:
    """Attach to an open stage and read the most recently rendered scanner image."""

    def __init__(self, mode="continuous"):
        import omni.replicator.core as rep
        import omni.usd

        self.set_mode(mode)
        stage = omni.usd.get_context().get_stage()
        self.detector = cv2.QRCodeDetector()
        self.resolution = tuple(scanner_setting(stage, "sensorResolution", (960, 720)))
        self.minimum_contrast = float(scanner_setting(stage, "declaredMinimumContrast", 0.))
        self.product = rep.create.render_product(SCANNER_CAMERA, self.resolution)
        self.annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        self.annotator.attach([self.product.path])

    def set_mode(self, mode):
        if mode not in MODES:
            raise ValueError(f"Unsupported scanner acquisition mode {mode}")
        self.mode = mode
        self._pending_trigger = False
        self._background = None

    def trigger(self):
        """Request the next valid camera frame when running in manual mode."""
        self._pending_trigger = True

    def should_decode(self, frame):
        if self.mode == "manual":
            requested = self._pending_trigger
            self._pending_trigger = False
            return requested
        if self.mode == "auto":
            height, width = frame.shape[:2]
            patch = frame[height//3:2*height//3, width//3:2*width//3, :3]
            light = cv2.cvtColor(patch, cv2.COLOR_RGB2GRAY)
            if self._background is None:
                self._background = light.copy()
                return False
            fraction = np.count_nonzero(cv2.absdiff(light, self._background) > 22)/light.size
            return fraction >= .035
        return True

    def read(self):
        frame = self.annotator.get_data()
        if not isinstance(frame, np.ndarray) or frame.shape[:2] != self.resolution[::-1]:
            return None, None
        payload = decode_frame(frame, self.detector, self.minimum_contrast) if self.should_decode(frame) else None
        return payload, frame[..., :3]

    def close(self):
        self.annotator.detach([self.product.path])
        self.product.destroy()


def run_demo(world, scene, output):
    from PIL import Image
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    output.mkdir(parents=True, exist_ok=False)
    stage = world.stage
    camera = UsdGeom.Camera.Get(stage, SCANNER_CAMERA)
    matrix = UsdGeom.XformCache().GetLocalToWorldTransform(camera.GetPrim())
    working_distance = scanner_setting(stage, "workingDistanceM")
    normal = matrix.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
    heading = math.degrees(math.atan2(normal[1], normal[0]))
    cases = {}
    model = scanner_setting(stage, "model")
    report = {"scene": str(scene), "source_sha256": hashlib.sha256(scene.read_bytes()).hexdigest(),
              "method": "RTX RGB render product and OpenCV QRCodeDetector", "reading_view": SCANNER_CAMERA,
              "model": model,
              "working_distance_m": working_distance, "cases": cases, "ok": False}
    reader = None

    def capture(name, expected, distance=None, orientation=None):
        for _ in range(28):
            world.step(render=True)
        actual, frame = reader.read()
        if frame is None:
            capture_data = reader.annotator.get_data()
            raise RuntimeError(f"The scanner produced no RGB frame for {name}. "
                               f"Received {type(capture_data).__name__} {getattr(capture_data, 'shape', '')}")
        image = f"{name}.png"
        Image.fromarray(frame).save(output / image)
        cases[name] = {"expected": expected, "decoded": actual, "distance_m": distance, "image": image,
                       "mode": reader.mode, "label_rotation_deg": orientation, "passed": expected == actual}
        print(json.dumps({"case": name, **cases[name]}), flush=True)

    def present(rack, name, distance, expected, *, roll=0., pitch=0., yaw=0., side=0., trigger=False):
        vial = samples[rack]
        label = UsdGeom.Mesh.Get(stage, vial.GetPath().AppendChild("QRCode"))
        points = label.GetPointsAttr().Get()
        offset = (Gf.Vec3d(points[0]) + Gf.Vec3d(points[2])) * .5
        center = matrix.Transform(Gf.Vec3d(side, 0., -distance))
        angles = (roll, pitch, heading+yaw)
        direction = offset
        for axis, angle in zip((Gf.Vec3d(1, 0, 0), Gf.Vec3d(0, 1, 0), Gf.Vec3d(0, 0, 1)), angles):
            direction = Gf.Rotation(axis, angle).TransformDir(direction)
        pose = UsdGeom.XformCommonAPI(vial)
        original_position, original_rotation, *_ = pose.GetXformVectors(Usd.TimeCode.Default())
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            if not pose.SetTranslate(center-direction) or not pose.SetRotate(Gf.Vec3f(*angles)):
                raise RuntimeError(f"Could not set the demonstration pose of vial {rack}")
            try:
                if trigger:
                    reader.trigger()
                capture(name, expected, distance, [roll, pitch, yaw])
            finally:
                pose.SetTranslate(original_position)
                pose.SetRotate(original_rotation)

    # Kinematic vials follow the temporary demo poses authored on the session layer.
    try:
        samples = {}
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for rack in ("A", "B"):
                vial_path = f"/World/Tubes/Rack_{rack}_R01_C01"
                vial = stage.GetPrimAtPath(vial_path)
                UsdPhysics.RigidBodyAPI(vial).CreateKinematicEnabledAttr(True)
                samples[rack] = vial
        world.reset()
        reader = BarcodeReader()
        report["resolution_px"] = list(reader.resolution)
        focal = camera.GetFocalLengthAttr().Get()
        report["authored_field_of_view_hv_deg"] = [math.degrees(2.*math.atan(value/(2.*focal))) for value in
                                                 (camera.GetHorizontalApertureAttr().Get(), camera.GetVerticalApertureAttr().Get())]
        capture("empty", None)
        distances = scanner_setting(stage, "testDistancesM", (working_distance, working_distance+.025))
        present("A", "vial_a", working_distance, "A0101")
        present("A", "turned_away", working_distance, None, yaw=180.)
        present("B", "vial_b", max(distances), "B0101")
        if model == "EW-3200":
            report["declared_minimum_print_contrast"] = reader.minimum_contrast
            report["label_module_width_m"] = scanner_setting(stage, "simulatedQrModuleWidthM")
            present("A", "near", min(distances), "A0101")
            present("A", "oblique", working_distance, "A0101", yaw=25., pitch=15.)
            present("B", "roll_90", working_distance, "B0101", roll=90.)
            present("A", "outside_view", working_distance, None, side=.075)
            reader.set_mode("manual")
            present("A", "manual_idle", working_distance, None)
            present("A", "manual_trigger", working_distance, "A0101", trigger=True)
            reader.set_mode("auto")
            capture("auto_empty", None)
            present("B", "auto_vial", working_distance, "B0101")
        report["ok"] = all(case["passed"] for case in cases.values())
        if not report["ok"]:
            raise RuntimeError("One or more scanner image checks failed")
    except Exception as error:
        report["error"] = str(error)
        raise
    finally:
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        if reader is not None:
            reader.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--demo", type=Path, metavar="OUTPUT", help="Run the scanner demo and save its images and report")
    parser.add_argument("--gui", action="store_true", help="Open the workstation in an Isaac Sim window")
    parser.add_argument("--mode", choices=MODES, default="continuous", help="Acquisition mode for the live reader")
    args = parser.parse_args()
    scene = args.scene.resolve(strict=True)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": not args.gui, "multi_gpu": False, "active_gpu": 0, "physics_gpu": 0,
                         "renderer": "RaytracedLighting"})
    reader = None
    keyboard = None
    try:
        from isaacsim.core.api import World
        from isaacsim.core.utils.stage import open_stage

        if not open_stage(str(scene)):
            raise RuntimeError(f"Could not open {scene}")
        world = World(physics_dt=1/240, rendering_dt=1/30, stage_units_in_meters=1,
                      physics_prim_path="/World/Physics", set_defaults=False, backend="numpy", device="cpu")
        if not world.stage.GetPrimAtPath(SCANNER_CAMERA):
            raise ValueError("The stage has no sorting-station scanner camera")
        if args.demo:
            run_demo(world, scene, args.demo)
        else:
            world.reset()
            reader = BarcodeReader(args.mode)
            if args.gui and args.mode == "manual":
                import carb.input
                import omni.appwindow

                device = omni.appwindow.get_default_app_window().get_keyboard()
                adapter = carb.input.acquire_input_interface()

                def on_key(event):
                    if event.type == carb.input.KeyboardEventType.KEY_PRESS and event.input == carb.input.KeyboardInput.T:
                        reader.trigger()
                    return True

                subscription = adapter.subscribe_to_keyboard_events(device, on_key)
                keyboard = adapter, device, subscription
            previous = None
            while app.is_running():
                world.step(render=True)
                payload, _ = reader.read()
                if payload and payload != previous:
                    print(json.dumps({"qr": payload}), flush=True)
                previous = payload
    except KeyboardInterrupt:
        pass
    except Exception as error:
        print(f"SCANNER_ERROR {error}", flush=True)
        raise
    finally:
        if keyboard is not None:
            adapter, device, subscription = keyboard
            adapter.unsubscribe_to_keyboard_events(device, subscription)
        if reader is not None:
            reader.close()
        app.close()


if __name__ == "__main__":
    main()
