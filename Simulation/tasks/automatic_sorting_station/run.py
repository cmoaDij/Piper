"""Transfer one vial from the red rack to the yellow rack in Isaac Sim 5.1."""

import argparse
import csv
from datetime import datetime, timezone
from enum import Enum
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import traceback


PROJECT = Path(__file__).resolve().parents[2]
STATION_SESSIONS = PROJECT / "real2sim/sessions/automatic_sorting_station"
BASE_SCENE = STATION_SESSIONS / "cad_revision_06/automatic_sorting_station.usdz"
DUAL_SCENE_REVISIONS = tuple(
    STATION_SESSIONS / revision / "automatic_sorting_station.usda"
    for revision in ("dual_piper_revision_01", "dual_piper_revision_02", "dual_piper_revision_03", "dual_piper_revision_04")
)
SCENE = DUAL_SCENE_REVISIONS[-1]
QR_DECODER = PROJECT / "real2sim/configs/automatic_sorting_station/agent/station_qr.py"
PAD_EFFORT_N = .25
WRIST_MOUNT_AXIAL_OFFSET_M = .006
RACK_LID_OPENING_DEG = 125.
TRAVEL_SPEED_SCALE = 1.20
ARM_SPEED_SCALE = 2.
JOINT_SPEED_LIMIT_RAD_S = .44 * ARM_SPEED_SCALE
ARM_RAMP_TIME_S = .18
PICK_GAP_M = .011
PLACE_GAP_M = .014
SCAN_BAND_Z_M = .0172
SCAN_STEP_DEG = 12.


def scene_evidence_path(scene):
    evidence = scene.with_name("v4_scene_evidence.json")
    if evidence.is_file() or scene not in DUAL_SCENE_REVISIONS:
        return evidence
    return BASE_SCENE.with_name(evidence.name)


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=SCENE)
    parser.add_argument("--source", help="Occupied slot of the left red rack (J6, or F1 in the V4 sequence).")
    parser.add_argument("--destination", help="Empty slot of the right yellow rack (F6, or H2 in the V4 sequence).")
    parser.add_argument("--output", type=Path, help="New directory for the run report, trace, and camera evidence.")
    parser.add_argument("--gpu", type=int, default=0, help="RTX render device index.")
    parser.add_argument("--gui", action="store_true", help="Show the live Isaac Sim viewport.")
    parser.add_argument("--scan", action="store_true",
                        help="Inspect the slots, scan the held vial, and write the updated simulation inventory.")
    parser.add_argument("--video", action="store_true", help="Record the complete run, wrist view and scanner image.")
    parser.add_argument("--real-sequence", action="store_true",
                        help="Use the measured V4 two-observation order, flange heights and image references.")
    parser.add_argument("--v4-skills", action="store_true",
                        help="Run V4 vial pickup and independent placement through the station skill controller.")
    parser.add_argument("--lid-commissioning", action="store_true",
                        help="Continue the V4 skill run through D435-verified closure on a tagged replacement scene.")
    parser.add_argument("--box-replacement", type=Path, nargs="?",
                        const=Path(__file__).with_name("box_replacement_plan.json"),
                        help="Run the six station skills with a calibrated native two-arm box plan.")
    parser.add_argument("--grip-residual", type=Path,
                        help="Apply a validated grip-force residual during loaded-box carry.")
    parser.add_argument("--side-d455", action="store_true", help="Render a fixed station-side D455 RGB-D view.")
    parser.add_argument("--vision-torque-residual", type=Path,
                        help="Apply a small vision-and-joint-torque squeeze residual during box transport.")
    parser.add_argument("--record-vision-torque", action="store_true",
                        help="Record synchronized three-camera observations and both arms' joint torques.")
    parser.add_argument("--instruction",
                        help="Operator instruction for the Responses API skill selector.")
    parser.add_argument("--offline-selector", action="store_true",
                        help="Exercise the local skill controller without making Responses API requests.")
    parser.add_argument("--chatgpt-plan", type=Path, nargs="?",
                        const=Path.home() / ".config/automatic-sorting-station",
                        help="Use a Sign in with ChatGPT registration in the supplied credential directory.")
    parser.add_argument("--insertion-obstruction", action="store_true",
                        help="Add a removable physical stop below the slot in an offline V4 simulation.")
    parser.add_argument("--empty-fixture-slot", action="store_true",
                        help="Prepare a vacant destination in the simulation session before visual inspection.")
    parser.add_argument("--placement-parallax-px", type=float, nargs=2, default=(0.0, 0.0),
                        metavar=("DU", "DV"), help="Register the simulated placement frame to the V4 teaching pixels.")
    parser.add_argument("--initial-xy-error-mm", type=float, nargs=2, default=(0., 0.),
                        metavar=("DX", "DY"), help="Inject a coarse world XY error to validate RGB correction.")
    parser.add_argument("--initial-vial-yaw-deg", type=float, default=0., metavar="DEGREES",
                        help="Rotate the selected vial at simulation reset to test an initially hidden QR code.")
    parser.add_argument("--qr-label-yaw-deg", type=float, default=0., metavar="DEGREES",
                        help="Set the azimuth of the selected vial's printed label for a scanner test.")
    parser.add_argument("--scanner-down-tilt-deg", type=float, default=0., metavar="DEGREES",
                        help="Pitch the scanner pose toward base vertical during V4 calibration.")
    return parser.parse_args()


class State(Enum):
    MOVE_TO_OBSERVATION = "move_to_observation"
    SURVEY = "survey"
    APPROACH_PICK = "approach_pick"
    ALIGN_PICK = "align_pick"
    DESCEND = "descend_pick"
    CLAMP = "clamp"
    VERIFY_GRIP = "verify_grip"
    LIFT = "lift_clear"
    APPROACH_SCANNER = "approach_scanner"
    SCAN = "scan"
    ALIGN_AFTER_SCAN = "align_after_scan"
    TRANSFER = "transfer"
    ALIGN_PLACE = "align_place"
    INSERT = "insert"
    RELEASE = "release"
    RETREAT = "retreat"
    VERIFY = "verify"
    UPDATE_RECORD = "update_record"
    CLOSE_LID = "close_lid"
    OBSERVE_BOX = "observe_box"
    GRIP_BOX = "grip_box"
    LIFT_BOX = "lift_box"
    CARRY_BOX = "carry_box"
    SEAT_BOX = "seat_box"
    OPEN_LID = "open_lid"


def ramped_path_times(path_time, dt, ramp_time):
    import numpy as np

    ramp = min(ramp_time, math.sqrt(path_time * ramp_time))
    peak_rate = ramp / ramp_time
    duration = path_time / peak_rate + ramp
    ticks = math.ceil(duration / dt)
    elapsed = np.linspace(0., duration, ticks + 1)
    from_endpoint = np.minimum(elapsed, duration - elapsed)
    accelerating = np.minimum(from_endpoint, ramp)
    progress = .5 * accelerating**2 / ramp_time + peak_rate * np.maximum(from_endpoint - ramp, 0.)
    return np.where(elapsed < duration / 2., progress, path_time - progress)


def run_simulation(args, output, report):
    # Kit extensions and USD are loaded by SimulationApp before these imports.
    from collections import deque

    import cv2
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation, RigidPrim
    from isaacsim.core.utils.stage import open_stage
    import numpy as np
    from omni.physx import get_physx_simulation_interface
    import omni.replicator.core as rep
    from pxr import Gf, PhysxSchema, PhysicsSchemaTools, UsdGeom, UsdPhysics
    from scipy.spatial.transform import Rotation

    from motion import ARM, FINGERS, FLANGE, GRIPPER_JOINTS, STATION, WRIST, CollisionScene, MotionError, Piper, Planner
    from motion import angle_to_down, apply, downward_attitude, planar_yaw, pose, transform
    from place_vial import Feedback, InsertionTrip
    from recording import CycleVideo
    from vision import WristVision, slot_center, slot_indices

    evidence = json.loads(scene_evidence_path(args.scene).read_text())
    data = evidence["geometry"]
    source_row, source_col = slot_indices(args.source)
    dest_row, dest_col = slot_indices(args.destination)
    occupancy = evidence["observation"]["occupancy"]
    if occupancy["Rack_A"][source_row][source_col] != "1":
        raise ValueError(f"Left rack slot {args.source} is empty in the initial scene.")
    destination_present = occupancy["Rack_B"][dest_row][dest_col] != "0"
    if destination_present and not args.empty_fixture_slot:
        raise ValueError(f"Right rack slot {args.destination} is occupied in the initial scene.")
    if not open_stage(str(args.scene)):
        raise RuntimeError(f"Cannot open {args.scene}.")

    dt = 1. / 240.
    world = World(physics_dt=dt, rendering_dt=1. / 30., stage_units_in_meters=1.,
                  physics_prim_path="/World/Physics", set_defaults=False, backend="numpy", device="cpu")
    stage = world.stage
    stage.SetEditTarget(stage.GetSessionLayer())
    if args.empty_fixture_slot and destination_present:
        staged_tube = f"/World/Tubes/Rack_B_R{dest_row + 1:02d}_C{dest_col + 1:02d}"
        stage.GetPrimAtPath(staged_tube).SetActive(False)
        report["prepared_fixture"] = {"vacant_slot": f"Rack_B/{args.destination}", "removed_tube": staged_tube}
    # The lid hinge carries both the CAD collision mesh and its liner.
    report["rack_lid_opening_deg"] = {}
    for rack_name in ("Rack_A", "Rack_B"):
        hinge = stage.GetAttributeAtPath(f"{STATION}/{rack_name}/Lid.xformOp:rotateY")
        if hinge and (signed_angle := hinge.Get()) is not None:
            opening = max(-float(signed_angle), RACK_LID_OPENING_DEG)
            hinge.Set(-opening)
            report["rack_lid_opening_deg"][rack_name] = opening
    # Apply the tool-axis correction to scenes that do not already author it.
    baked_offset = float(stage.GetPrimAtPath(ARM).GetCustomDataByKey("wristMountAxialOffsetM") or 0.)
    camera_offset = 0.0 if args.real_sequence else WRIST_MOUNT_AXIAL_OFFSET_M
    for path in (FLANGE + "/WristCamera", FLANGE + "/WristColorOptical"):
        mount = UsdGeom.Xformable(stage.GetPrimAtPath(path))
        matrix = np.asarray(mount.GetLocalTransformation()).T.copy()
        offset = WRIST_MOUNT_AXIAL_OFFSET_M if path.endswith("/WristCamera") else camera_offset
        matrix[2, 3] += offset - baked_offset
        mount.GetOrderedXformOps()[0].Set(Gf.Matrix4d(*matrix.T.ravel().tolist()))
    if args.real_sequence:
        # The accepted CAD bracket needs its axial standoff to clear link 4.
        # Keep the RGB projection at the calibrated optical center inside that housing.
        camera_prim = stage.GetPrimAtPath(WRIST)
        camera_xform = UsdGeom.Xformable(camera_prim)
        optical_render = np.asarray(camera_xform.GetLocalTransformation()).T.copy()
        parent = pose(stage, camera_prim.GetParent().GetPath())
        optical_render[:3, 3] -= parent[:3, :3].T @ pose(stage, FLANGE)[:3, 2] * WRIST_MOUNT_AXIAL_OFFSET_M
        camera_xform.MakeMatrixXform().Set(Gf.Matrix4d(*optical_render.T.ravel().tolist()))
    optical_in_flange = np.linalg.inv(pose(stage, FLANGE)) @ pose(stage, FLANGE + "/WristColorOptical")
    camera = data["d435"]
    data["d435"] = {**camera, "sdk_flange_from_color_optical": optical_in_flange.tolist()}
    # Materialize the moving visual instances for RTX updates after the startup reset.
    # The corresponding physics geometry keeps its authored composition.
    for link in stage.GetPrimAtPath(ARM).GetChildren():
        visuals = link.GetChild("visuals")
        if visuals and visuals.IsInstance():
            visuals.SetInstanceable(False)
    source_path = f"/World/Tubes/Rack_A_R{source_row + 1:02d}_C{source_col + 1:02d}"
    source_floor = STATION + "/Rack_A/SlotFloor"
    dest_owner = (STATION + "/MovableYellowBox" if stage.GetPrimAtPath(STATION + "/MovableYellowBox")
                  else STATION + "/Rack_B")
    dest_floor = dest_owner + "/SlotFloor"
    rack = data["rack"]
    world_from_rack = pose(stage, STATION + "/RackFrame")
    rack_attitude = downward_attitude(world_from_rack[:3, 1])
    rack_front = -world_from_rack[:3, 0]
    report["wrist_camera"] = {"mount_axial_offset_mm": WRIST_MOUNT_AXIAL_OFFSET_M * 1000.,
                              "optical_offset_from_calibration_mm": camera_offset * 1000.,
                              "front_direction_world": rack_front.tolist(),
                              "sdk_flange_from_color_optical": optical_in_flange.tolist(), "samples": {}}
    slot_z = float(world_from_rack[2, 3])
    floor_z = slot_z + evidence["slot_floor_rack_z_m"]
    vial_height = rack["tube_top_m"] + slot_z - floor_z
    if abs(vial_height - .04) > .001:
        raise ValueError("The vial length differs from the V4 dimensions used by the wrist servo.")
    if args.initial_vial_yaw_deg:
        vial = UsdGeom.Xformable(stage.GetPrimAtPath(source_path))
        orientation = Gf.Rotation(Gf.Vec3d(0., 0., 1.), args.initial_vial_yaw_deg).GetQuat()
        vial.AddOrientOp(UsdGeom.XformOp.PrecisionDouble, opSuffix="testInitialVialYaw").Set(orientation)
    report["initial_vial_yaw_deg"] = args.initial_vial_yaw_deg
    if args.qr_label_yaw_deg:
        if not np.isfinite(args.qr_label_yaw_deg):
            raise ValueError("The QR label azimuth must be finite.")
        label = UsdGeom.Xformable(stage.GetPrimAtPath(source_path + "/QRCode"))
        if not label:
            raise ValueError("The vial has no printed QR surface.")
        label.AddRotateZOp(opSuffix="testLabelAzimuth").Set(args.qr_label_yaw_deg)
    report["qr_label_yaw_deg"] = args.qr_label_yaw_deg

    qr_reader = scan_resolution = scan_contrast = expected_qr = world_from_scanner = scan_distance = None
    if args.scan or args.v4_skills:
        report["inspection"] = {}
    if args.scan:
        spec = importlib.util.spec_from_file_location("station_qr", QR_DECODER)
        qr_reader = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(qr_reader)
        scanner = stage.GetPrimAtPath(qr_reader.SCANNER_PATH)
        scanner_view = stage.GetPrimAtPath(qr_reader.SCANNER_CAMERA)
        if not scanner or not scanner_view:
            raise ValueError("The scene is missing the EW-3200 scanner or its reading camera.")
        scan_resolution = tuple(scanner.GetAttribute("scanner:sensorResolution").Get())
        scan_distance = float(scanner.GetAttribute("scanner:workingDistanceM").Get())
        scan_contrast = float(scanner.GetAttribute("scanner:declaredMinimumContrast").Get())
        world_from_scanner = pose(stage, qr_reader.SCANNER_CAMERA)
        expected_qr = stage.GetPrimAtPath(source_path).GetAttribute("tube:qrPayload").Get()
        if not expected_qr:
            raise ValueError("The selected tube has no expected QR identity.")
        report["scan"] = {"model": scanner.GetAttribute("scanner:model").Get(), "expected_qr": expected_qr,
                          "read_camera": qr_reader.SCANNER_CAMERA, "method": "RGB feedback at checked rotary poses",
                          "search_step_deg": SCAN_STEP_DEG, "scan_band_height_m": SCAN_BAND_Z_M}

    class Camera:
        def __init__(self, path, resolution, *, depth=False):
            self.product = rep.create.render_product(path, resolution)
            self.sensor = rep.AnnotatorRegistry.get_annotator("rgb")
            self.sensor.attach([self.product.path])
            self.shape = resolution[::-1]
            self.depth = None
            if depth:
                self.depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
                self.depth.attach([self.product.path])

        def capture(self, frames=6):
            for _ in range(frames):
                world.render()
            rgba = self.sensor.get_data()
            if not isinstance(rgba, np.ndarray) or rgba.shape[:2] != self.shape:
                raise MotionError("The RTX camera returned an invalid frame.")
            return cv2.cvtColor(rgba[:, :, :3], cv2.COLOR_RGB2BGR)

        def capture_rgbd(self, frames):
            image = self.capture(frames)
            values = self.depth.get_data()
            if not isinstance(values, np.ndarray) or values.shape[:2] != self.shape or values.size != image.size // 3:
                raise MotionError("The D435 did not return depth aligned to the color frame.")
            return image, values.reshape(self.shape).copy()

        def close(self):
            if self.depth is not None:
                self.depth.detach([self.product.path])
            self.sensor.detach([self.product.path])
            self.product.destroy()

    class Contacts:
        def __init__(self, watched, lid_path=None, opposite_path=None, replacement=None):
            for body in watched:
                PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(body)).CreateThresholdAttr(0.)
            self.watched = watched
            self.lid_path = lid_path
            self.lid_mode = None
            self.lid_force = 0.0
            self.lid_history = deque(maxlen=6)
            self.lid_fingers = {f"{opposite_path}/gripper_link{i}" for i in (1, 2)} if lid_path else set()
            self.green_lid = replacement["green_lid"] if replacement else None
            self.box_watch = {dest_owner, replacement["white_table"]["green_box"], self.green_lid} if replacement else set()
            self.box_pad_indices = {pad: (arm, finger) for arm, pads in enumerate((FINGERS, self.lid_fingers))
                                    for finger, pad in enumerate(sorted(pads))}
            self.box_body = None
            self.box_payload = set()
            self.box_supports = ()
            self.box_forces = np.zeros((2, 2))
            self.box_history = deque(maxlen=12)
            self.box_pad_forces = np.zeros((2, 2))
            self.box_pad_history = deque(maxlen=12)
            self.actor_paths = {}
            self.opposite_links = set()
            self.lid_watch = set()
            if lid_path:
                self.opposite_links = {str(prim.GetPath()) for prim in stage.GetPrimAtPath(opposite_path).GetChildren()
                                       if prim.HasAPI(UsdPhysics.RigidBodyAPI) and prim.GetName() != "base_link"}
                self.lid_watch = self.opposite_links | {lid_path}
                for body in self.lid_watch:
                    PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(body)).CreateThresholdAttr(0.)
            self.box_reporters = {
                body: PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(body)).CreateThresholdAttr(20.)
                for body in self.box_watch
            }
            self.box_arm_links = self.watched - {source_path} | self.opposite_links
            self.mode = "free"
            self.max_force = {}
            self.touched_jaws = set()
            self.blocked = None
            self.insertion_stop = None
            self.pad_forces = {}
            self.pad_history = deque(maxlen=16)
            interface = get_physx_simulation_interface()
            self.subscription = (interface.subscribe_full_contact_report_events(self.receive) if args.v4_skills
                                 else interface.subscribe_contact_report_events(self.receive))

        def receive(self, headers, points, friction=None):
            for header in headers:
                if not header.num_contact_data:
                    continue
                actor0 = self.actor_path(header.actor0)
                actor1 = self.actor_path(header.actor1)
                pair = {actor0, actor1}
                if self.box_body is not None and pair <= self.box_payload:
                    continue
                if self.box_body is None and not self.lid_mode and pair & self.box_watch and not pair & self.watched:
                    if not pair & self.opposite_links:
                        continue
                begin = header.contact_data_offset
                indices = range(begin, begin + header.num_contact_data)
                impulse = sum(float(np.linalg.norm(points[i].impulse)) for i in indices)
                force = impulse / dt
                if self.box_body is not None and pair & self.box_payload:
                    if self.box_body in pair:
                        pad = next((self.box_pad_indices[path] for path in pair if path in self.box_pad_indices), None)
                        if pad is not None:
                            normal = np.sum([points[i].impulse for i in indices], axis=0) / dt
                            start = header.friction_anchors_offset
                            traction = sum(friction[i].impulse[2] for i in
                                           range(start, start + header.num_friction_anchors_data)) / dt
                            arm, _ = pad
                            pressure = abs(float(normal[1]))
                            self.box_forces[arm, 0] += pressure
                            self.box_pad_forces[pad] += pressure
                            sign = 1. if actor0 == self.box_body else -1.
                            self.box_forces[arm, 1] += sign * (normal[2] + traction)
                            continue
                    if not pair & self.box_arm_links:
                        support = [str(PhysicsSchemaTools.intToSdfPath(part))
                                   for part in (header.collider0, header.collider1)]
                        if not any(path == base or path.startswith(base + "/")
                                   for path in support for base in self.box_supports) and force > .30:
                            self.blocked = {"actors": [actor0, actor1], "normal_force_N": force}
                        continue
                opening = self.lid_mode in {"open_approach", "open_press"}
                active_lid = self.green_lid if opening else self.lid_path
                lid_fingers = FINGERS if opening else self.lid_fingers
                if self.lid_mode and active_lid in pair:
                    if pair & lid_fingers and self.lid_mode in {"press", "open_press"}:
                        self.lid_force += force
                        self.max_force["lid"] = max(self.max_force.get("lid", 0.), self.lid_force)
                        if self.lid_force <= (3.0 if opening else 4.0):
                            continue
                    if (pair & lid_fingers and force > .008
                            or any(actor.startswith("/World/Tubes/") for actor in pair) and force > .08):
                        self.blocked = {"actors": [actor0, actor1], "normal_force_N": force}
                        continue
                if self.box_body is not None:
                    if pair & self.box_arm_links and force > .30:
                        self.blocked = {"actors": [actor0, actor1], "normal_force_N": force}
                    continue
                if pair & self.box_watch and not pair & (self.watched | self.opposite_links):
                    continue
                if (pair & self.lid_watch and not pair & self.watched
                        and not ((self.lid_mode or replacement) and pair & self.opposite_links)):
                    continue
                if source_path in pair:
                    other = actor1 if actor0 == source_path else actor0
                    collider = str(PhysicsSchemaTools.intToSdfPath(header.collider1 if actor0 == source_path
                                                                  else header.collider0))
                    if other == self.insertion_stop and self.mode in {"insert", "recover"}:
                        self.max_force["test_stop"] = max(self.max_force.get("test_stop", 0.), force)
                        if force > 1.0 and self.mode == "insert":
                            self.blocked = {"actors": [actor0, actor1], "normal_force_N": force}
                        continue
                    if other in FINGERS and self.mode in {"grasp", "hold", "insert", "recover", "release", "press"}:
                        if args.v4_skills:
                            self.pad_forces[other] = self.pad_forces.get(other, 0.0) + force
                        if force > .04:
                            self.touched_jaws.add(other)
                            self.max_force["pad"] = max(self.max_force.get("pad", 0.), force)
                        if force > 2.:
                            self.blocked = {"actors": [actor0, actor1], "normal_force_N": force}
                        continue
                    if other in {source_floor, dest_floor} or collider in {source_floor, dest_floor}:
                        continue
                    if self.mode in {"insert", "recover", "release"} and collider.startswith(dest_owner + "/Dividers/"):
                        self.max_force["guide"] = max(self.max_force.get("guide", 0.), force)
                        if force <= .8:
                            continue
                if force > .12:
                    self.blocked = {"actors": [actor0, actor1], "normal_force_N": force}

        def actor_path(self, identifier):
            path = self.actor_paths.get(identifier)
            if path is None:
                path = self.actor_paths[identifier] = str(PhysicsSchemaTools.intToSdfPath(identifier))
            return path

        def watch_box_contacts(self, paths):
            for path, reporter in self.box_reporters.items():
                reporter.Set(0. if path in paths else 20.)

        def check(self):
            if self.blocked:
                collision = self.blocked
                self.blocked = None
                if args.v4_skills and self.mode == "insert":
                    raise InsertionTrip("Insertion reached the independent contact limit.",
                                        {"cause": "unexpected_contact_force_limit", **collision})
                raise MotionError(f"Unexpected PhysX contact: {collision}.")

        def update_jaws(self):
            self.pad_history.append(tuple(self.pad_forces.get(side, 0.0) for side in sorted(FINGERS)))
            if self.lid_mode:
                self.lid_history.append(self.lid_force)
            if self.box_body is not None:
                self.box_history.append(self.box_forces.copy())
                self.box_pad_history.append(self.box_pad_forces.copy())

        def jaw_force(self):
            return float(np.min(np.mean(self.pad_history, axis=0))) if self.pad_history else 0.0

        def lid_feedback(self):
            return float(np.mean(self.lid_history)) if self.lid_history else 0.0

        def box_feedback(self):
            return np.mean(self.box_history, axis=0) if self.box_history else np.zeros((2, 2))

        def box_pad_feedback(self):
            return np.mean(self.box_pad_history, axis=0) if self.box_pad_history else np.zeros((2, 2))

    if args.real_sequence:
        from piper_eaik import AnalyticPiper
        from real_visual import CommissioningVision
        from v4_sequence import GRASP_EFFORT_N, calibrate_finger_coupling, shorten_cad_tip

        report["real_tcp_alignment"] = shorten_cad_tip(stage, Piper(stage), FLANGE)
        coupling = calibrate_finger_coupling(stage, ARM)
        robot_model = AnalyticPiper(stage)
        report["ik"] = {"algorithm": "EAIK", "decomposition": robot_model.ik.getKinematicFamily()}
    else:
        robot_model = Piper(stage)
    collision = CollisionScene(stage, robot_model, source_path, source_floor)
    planner = Planner(robot_model, collision)
    robot = world.scene.add(Articulation(prim_paths_expr=ARM, name="piper_x", reset_xform_properties=False))
    opposite_path = STATION + "/RobotOpposite"
    opposite_prim = stage.GetPrimAtPath(opposite_path)
    opposite = None
    if opposite_prim:
        opposite = world.scene.add(Articulation(prim_paths_expr=opposite_path, name="piper_x_opposite",
                                                reset_xform_properties=False))
        report["opposite_arm"] = {
            "path": opposite_path,
            "role": "standby",
            "support": opposite_prim.GetCustomDataByKey("supportPrim"),
            "gripper": opposite_prim.GetCustomDataByKey("gripperVariant"),
            "planning_collision_shapes": sum(shape.owner.startswith(opposite_path + "/")
                                             for shape, *_ in collision.fixture),
        }
    lid_model = lid_params = lid_path = None
    if args.lid_commissioning or args.box_replacement:
        from cooperative_scene import HINGE, LID

        model_file = args.scene.with_name("model_parameters.json")
        if opposite is None or not stage.GetPrimAtPath(HINGE) or not model_file.is_file():
            raise ValueError("Lid commissioning requires the native two-arm tagged replacement scene.")
        lid_params = json.loads(model_file.read_text())
        if not lid_params.get("d435_box_tags") or lid_params["initial_open_deg"] <= 70.:
            raise ValueError("Lid commissioning requires D435 box calibration and an open old lid.")
        lid_path = LID
        lid_model = AnalyticPiper(stage, opposite_path)
        report["opposite_arm"]["role"] = "box_partner" if args.box_replacement else "lid_actuator"
    vial_paths = [str(prim.GetPath()) for prim in stage.GetPrimAtPath("/World/Tubes").GetChildren()
                  if prim.IsActive() and prim.HasAPI(UsdPhysics.RigidBodyAPI)]
    vials = world.scene.add(RigidPrim(prim_paths_expr=vial_paths, name="vials"))
    vision = CommissioningVision(data) if args.real_sequence else WristVision(data)
    coarse_error = np.r_[np.array(args.initial_xy_error_mm) / 1000., 0.]
    if not np.isfinite(coarse_error).all() or np.linalg.norm(coarse_error) > .003:
        raise ValueError("The injected coarse XY error must be finite and at most 3 mm.")
    path_contact_watch = {part.owner for part in collision.moving if part.owner != robot_model.base} | {source_path}
    contacts = Contacts(path_contact_watch, lid_path, opposite_path, lid_params if args.box_replacement else None)
    fixture = None
    if args.insertion_obstruction:
        # This stop sits below the visible opening and is absent from the nominal collision plan.
        opening = apply(world_from_rack, slot_center(rack, "Rack_B", args.destination))
        fixture = UsdGeom.Cube.Define(stage, "/World/InsertionTestStop")
        fixture.CreateSizeAttr(1.)
        fixture.AddTranslateOp().Set(Gf.Vec3d(float(opening[0]), float(opening[1]), float(opening[2] - .0055)))
        fixture.AddScaleOp().Set(Gf.Vec3f(.009, .009, .001))
        fixture.MakeInvisible()
        UsdPhysics.CollisionAPI.Apply(fixture.GetPrim())
        contacts.insertion_stop = str(fixture.GetPath())
        report["insertion_test_fixture"] = {"prim": contacts.insertion_stop,
                                            "stop_top_below_rim_mm": 5.0, "rendered_in_d435": False,
                                            "cleared_on_reobserve": False}
    cameras = []
    video = None
    side_stream = side_calibration = None
    report["collision_model"] = {"robot_shapes": len(collision.moving), "fixture_shapes": len(collision.fixture),
                                 "vial_shapes": len(collision.tubes), "margin_mm": .12}
    report["gripper"] = {"calibrated_clamp_center_in_flange_m": robot_model.grasp_in_flange.tolist(),
                         "model_zero_gap_mm": robot_model.closed_gap * 1000.,
                         "simulated_hold_effort_per_finger_N": PAD_EFFORT_N}
    if args.real_sequence:
        report["gripper"].update(
            simulated_hold_effort_per_finger_N=GRASP_EFFORT_N / 2,
            finger_coupling=coupling,
        )
    report["states"] = []
    report["vision"] = {}
    vertical_states = set(State) - {State.MOVE_TO_OBSERVATION, State.SURVEY, State.APPROACH_PICK}
    approach_states = {State.MOVE_TO_OBSERVATION, State.SURVEY, State.APPROACH_PICK, State.ALIGN_PICK,
                       State.DESCEND, State.CLAMP, State.VERIFY_GRIP, State.LIFT}
    placement_states = {State.TRANSFER, State.ALIGN_PLACE, State.INSERT, State.RELEASE, State.RETREAT,
                        State.VERIFY, State.UPDATE_RECORD}
    travel_states = {State.MOVE_TO_OBSERVATION, State.APPROACH_PICK, State.APPROACH_SCANNER,
                     State.TRANSFER, State.RETREAT}
    report["motion_timing"] = (
        {"mode": "V4 phase percentages", "full_scale_cartesian_m_s": 0.24,
         "full_scale_joint_rad_s": 1.8, "unloaded_ramp_time_s": ARM_RAMP_TIME_S,
         "loaded_ramp_time_s": 0.34, "velocity_feedforward": True}
        if args.real_sequence else
        {"arm_speed_scale_vs_previous": ARM_SPEED_SCALE, "travel_speed_scale": TRAVEL_SPEED_SCALE,
         "joint_speed_limit_rad_s": JOINT_SPEED_LIMIT_RAD_S, "ramp_time_s": ARM_RAMP_TIME_S,
         "velocity_feedforward": True}
    )

    class Transfer:
        def __init__(self, trace):
            self.trace = trace
            names = list(robot.dof_names)
            self.arm = np.array([names.index(name) for name in robot_model.arm_names], dtype=np.int32)
            self.grip = np.array([names.index(name) for name in GRIPPER_JOINTS], dtype=np.int32)
            self.paths = list(vials.prim_paths)
            self.source_index = self.paths.index(source_path)
            self.steps = 0
            self.state = State.SURVEY
            self.attitude = None
            self.held = None
            self.pad_effort = 0.
            self.scan_code = None
            self.scan_frame = None
            self.scan_time = None
            self.live_scanner = None
            self.scanner_grip_check = False
            self.scan_attempt = None
            self.wrist_overlay = None
            self.max_tilt = 0.
            self.max_pick_yaw_error = 0.
            self.max_place_yaw_error = 0.
            self.max_joint_error = 0.
            self.initial_tubes = self.tube_poses()
            self.clamp_z = slot_z + rack["tube_top_m"] - .004

        def q(self):
            return robot.get_joint_positions()[0, self.arm].astype(float)

        def flange(self):
            return robot_model.flange(self.q())

        def jaws(self):
            return robot.get_joint_positions()[0, self.grip].astype(float)

        def tube_poses(self):
            points, wxyz = vials.get_world_poses()
            rotations = Rotation.from_quat(wxyz[:, [1, 2, 3, 0]]).as_matrix()
            return {key: transform(r, p) for key, r, p in zip(self.paths, rotations, points)}

        def observe_tubes(self):
            tubes = self.tube_poses()
            collision.update_tubes(tubes)
            return tubes[source_path]

        def current_payload(self):
            return np.linalg.inv(self.flange()) @ self.tube_poses()[source_path]

        def state_record(self, status):
            item = {"state": self.state.value, "status": status, "simulation_s": self.steps * dt}
            if not args.real_sequence and status == "complete" and self.state in vertical_states:
                tilt = angle_to_down(pose(stage, FLANGE)[:3, 2])
                item["measured_tool_down_error_deg"] = tilt
                self.max_tilt = max(self.max_tilt, tilt)
                if tilt > .8:
                    raise MotionError(f"The physical flange is {tilt:.3f}° away from vertical.")
            if not args.real_sequence and status == "complete" and self.state in {State.CLAMP, State.INSERT, State.RELEASE}:
                flange = pose(stage, FLANGE)
                optical = pose(stage, FLANGE + "/WristColorOptical")
                pinch = apply(flange, robot_model.grasp_in_flange)
                ahead = float((optical[:3, 3] - pinch) @ rack_front)
                nominal_rotation = rack_attitude @ optical_in_flange[:3, :3]
                angle_error = float(np.degrees(Rotation.from_matrix(
                    nominal_rotation.T @ optical[:3, :3]).magnitude()))
                report["wrist_camera"]["samples"][self.state.value] = {
                    "forward_of_grip_mm": ahead * 1000., "optical_angle_from_down_deg": angle_to_down(optical[:3, 2]),
                    "angle_error_deg": angle_error,
                }
                if ahead < .060 or angle_error > .8:
                    raise MotionError("The D435 deviates from the fixed forward working angle.")
            report["states"].append(item)
            print(f"{self.state.value.upper()} {status} t={self.steps * dt:.3f}s", flush=True)

        def advance(self, command=None, servo_feedback=None):
            contacts.pad_forces.clear()
            contacts.lid_force = 0.
            contacts.box_forces.fill(0.)
            contacts.box_pad_forces.fill(0.)
            world.step(render=args.gui and self.steps % 8 == 0)
            self.steps += 1
            if args.v4_skills:
                contacts.update_jaws()
            if servo_feedback is not None:
                servo_feedback()
            contacts.check()
            if video is not None and self.steps % (240 // video.rate) == 0:
                self.record_frame()
            if self.steps % 6:
                return
            actual = self.q()
            flange = robot_model.flange(actual)
            tube = self.tube_poses()[source_path]
            tilt = angle_to_down(flange[:3, 2])
            if not args.real_sequence and self.state in approach_states:
                yaw_error = abs(np.degrees(planar_yaw(rack_attitude[:3, 0], flange[:3, 0])))
                self.max_pick_yaw_error = max(self.max_pick_yaw_error, yaw_error)
                if yaw_error > .8 or tilt > .8:
                    raise MotionError(f"The pick approach deviated from its rack-squared attitude ({yaw_error:.3f}° yaw).")
            if not args.real_sequence and self.state in placement_states:
                error = abs(np.degrees(planar_yaw(rack_attitude[:3, 0], flange[:3, 0])))
                self.max_place_yaw_error = max(self.max_place_yaw_error, error)
                if error > .8:
                    raise MotionError(f"The placement approach deviated from its rack-squared attitude ({error:.3f}° yaw).")
            if not args.real_sequence and self.state in vertical_states:
                self.max_tilt = max(self.max_tilt, tilt)
                if tilt > .8:
                    raise MotionError(f"Measured tool deviation from vertical exceeds 0.8° ({tilt:.3f}°).")
            if command is not None:
                tracking = float(np.max(np.abs(actual - command)))
                self.max_joint_error = max(self.max_joint_error, tracking)
                if tracking > .023:
                    raise MotionError(f"Piper-X joint tracking error exceeded 0.023 rad ({tracking:.4f}).")
            if self.held is not None:
                predicted = flange @ self.held
                offset = tube[:3, 3] - predicted[:3, 3]
                slip = np.linalg.norm(offset)
                if args.real_sequence:
                    peak = report["gripper"].get("peak_relative_displacement_mm", 0.0)
                    if slip * 1000 > peak:
                        report["gripper"]["peak_relative_displacement_mm"] = float(slip * 1000)
                        report["gripper"]["peak_displacement_in_flange_mm"] = (
                            flange[:3, :3].T @ offset * 1000
                        ).tolist()
                if args.real_sequence and self.scanner_grip_check:
                    # The horizontal tube can pivot slightly around its real contact
                    # section. Separate that motion from translation through the jaws.
                    contact_z = self.held[:3, 2] @ (robot_model.grasp_in_flange - self.held[:3, 3])
                    contact_center = np.array([0., 0., np.clip(contact_z, .028, .0395)])
                    clamp_slip = float(np.linalg.norm(apply(tube, contact_center) - apply(predicted, contact_center)))
                    axes_cosine = tube[:3, 2] @ predicted[:3, 2]
                    attitude = float(np.degrees(np.arccos(np.clip(axes_cosine, -1., 1.))))
                    scan = report["scan"]
                    scan["peak_grip_section_slip_mm"] = max(scan.get("peak_grip_section_slip_mm", 0.), clamp_slip * 1000)
                    scan["peak_tube_axis_deviation_deg"] = max(scan.get("peak_tube_axis_deviation_deg", 0.), attitude)
                    if clamp_slip > .00125 or attitude > 14.:
                        raise MotionError(f"Scanner grip moved {clamp_slip * 1000.:.2f} mm at the jaws, "
                                          f"with {attitude:.2f}° tube tilt.")
                elif slip > .0017:
                    raise MotionError(f"The held vial slipped by {slip * 1000.:.2f} mm.")
            row = [self.steps * dt, self.state.value, *actual, *flange[:3, 3], tilt, *tube[:3, 3],
                   *self.jaws(), self.pad_effort]
            if args.real_sequence:
                efforts = robot.get_measured_joint_efforts(joint_indices=self.arm)
                row.extend(efforts[0])
                if args.v4_skills:
                    row.extend((float(efforts[0, 1]) / 2.0, contacts.jaw_force()))
                if args.box_replacement:
                    row.extend(contacts.box_feedback().ravel())
            self.trace.writerow(row)

        def hold(self, seconds, command=None, servo_feedback=None):
            for _ in range(round(seconds / dt)):
                self.advance(command, servo_feedback)

        def stop_arm(self):
            robot.set_joint_velocity_targets(np.zeros((1, 6)), joint_indices=self.arm)
            robot.set_joint_position_targets(self.q()[None], joint_indices=self.arm)

        def insertion_feedback(self):
            # Effective geared motor torque constant for the simulation actuator model.
            motor_torque_per_amp = 2.0
            torque = float(robot.get_measured_joint_efforts(joint_indices=self.arm[1:2])[0, 0])
            return Feedback(self.steps * dt, torque / motor_torque_per_amp, contacts.jaw_force(),
                            float(self.jaws()[0]) + robot_model.closed_gap)

        def clear_test_stop(self):
            if fixture is not None and not report["insertion_test_fixture"]["cleared_on_reobserve"]:
                UsdPhysics.CollisionAPI(fixture.GetPrim()).GetCollisionEnabledAttr().Set(False)
                fixture.MakeInvisible()
                report["insertion_test_fixture"]["cleared_on_reobserve"] = True

        def record_frame(self, *, repetitions=1):
            if side_stream is None:
                overview = cameras[1].capture(1)
            else:
                world.render()
                overview = side_stream.frame(side_world_from_optical, self.steps * dt).bgr
            wrist = self.wrist_overlay if self.wrist_overlay is not None else cameras[0].capture(0)
            scan_image = self.live_scanner.capture(0) if self.live_scanner is not None else self.scan_frame
            controller = report.get("skill_controller", {})
            skill_result = controller.get("last_result")
            state = self.state.value
            active = controller.get("active_skill")
            if active:
                skill_result = {"skill": active, "status": "in_progress"}
            if state == "insert" and contacts.mode == "recover":
                state = "recover_insert"
            video.append(overview, wrist, state, self.steps * dt,
                         route=f"Red {args.source}  >  Yellow {args.destination}",
                         inspection=len(report.get("inspection", {})) == 2, qr=self.scan_code,
                         scanner_frame=scan_image, scan_attempt=self.scan_attempt,
                         updated="inventory_update" in report,
                         skill_result=skill_result,
                         vial_skills=args.v4_skills,
                         repetitions=repetitions)

        def frame(self, name):
            image = cameras[1].capture()
            cv2.imwrite(str(output / f"{name}.jpg"), image)

        def wrist_evidence(self, filename, point, label):
            image = cameras[0].capture()
            x, y = vision.project(np.array([point]), self.flange())[0]
            cv2.drawMarker(image, (round(x), round(y)), (70, 250, 120), cv2.MARKER_CROSS, 19, 2, cv2.LINE_AA)
            cv2.putText(image, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, .63, (245, 245, 245), 2, cv2.LINE_AA)
            cv2.imwrite(str(output / filename), image)

        def drive(self, nodes, *, speed=.045, percent=None, during=None, cartesian_limit=None, servo_feedback=None):
            joint_speed = JOINT_SPEED_LIMIT_RAD_S
            if percent is None:
                speed *= ARM_SPEED_SCALE
                if self.state in travel_states:
                    speed *= TRAVEL_SPEED_SCALE
            else:
                speed = 0.24 * percent / 100
                joint_speed = 1.8 * percent / 100
            if cartesian_limit is not None:
                speed = min(speed, cartesian_limit)
            if len(nodes) > 1:
                positions = np.array([robot_model.flange(q)[:3, 3] for q in nodes])
                linear_times = np.linalg.norm(np.diff(positions, axis=0), axis=1) / speed
                joint_times = np.max(np.abs(np.diff(nodes, axis=0)), axis=1) / joint_speed
                path_times = np.r_[0., np.cumsum(np.maximum(np.maximum(linear_times, joint_times), dt))]
                # Retain the checked path and ramp progress from rest at both endpoints.
                ramp = 0.34 if args.real_sequence and self.held is not None else ARM_RAMP_TIME_S
                progress = ramped_path_times(path_times[-1], dt, ramp)
                targets = np.column_stack([np.interp(progress, path_times, joint) for joint in nodes.T])
                for target, velocity in zip(targets[1:], np.diff(targets, axis=0) / dt):
                    robot.set_joint_position_targets(target[None], joint_indices=self.arm)
                    robot.set_joint_velocity_targets(velocity[None], joint_indices=self.arm)
                    self.advance(target, servo_feedback)
                    if during is not None:
                        during()
            robot.set_joint_velocity_targets(np.zeros((1, 6)), joint_indices=self.arm)
            self.hold(.21, nodes[-1], servo_feedback)
            xyz_error = np.linalg.norm(self.flange()[:3, 3] - robot_model.flange(nodes[-1])[:3, 3])
            if xyz_error > .00034:
                raise MotionError(f"End-effector target missed by {xyz_error * 1000.:.3f} mm.")

        def straight(self, point, *, fine=False, speed=.045, fingers_touch=False, predicted=None):
            nodes = planner.cartesian(self.q(), point, self.attitude, self.jaws(), fine=fine,
                                      holding=self.held if predicted is None else predicted, fingers_touch=fingers_touch)
            self.drive(nodes, speed=speed)

        def check_gap(self, q, initial, target, *, touch):
            nominal = target * np.array([1., .5, -.5])
            samples = np.linspace(initial, nominal, int(np.ceil(np.max(abs(nominal - initial)) / .0004)) + 2)
            for value in samples:
                collision.require_clear(q, value, holding=self.held, fingers_touch=touch)

        def set_gap(self, desired, *, touch=False):
            target = robot_model.opening(desired)
            q = self.q()
            initial = self.jaws()
            self.check_gap(q, initial, target, touch=touch)
            for value in np.linspace(initial[0], target, 98):
                robot.set_joint_position_targets(np.array([[value]]), joint_indices=self.grip[:1])
                self.advance(q)
            self.hold(.26, q)
            if not touch and abs(self.jaws()[0] - target) > .0006:
                raise MotionError("Piper-X did not reach the requested free jaw gap.")

        def set_pad_effort(self, target):
            # Model the active clamp through bounded symmetric joint efforts on the two sliders.
            for force in np.linspace(self.pad_effort, target, 120):
                robot.set_joint_efforts(np.array([[-force, force]]), joint_indices=self.grip[1:])
                self.pad_effort = float(force)
                self.advance()

        def move_to_observation(self):
            self.set_gap(PICK_GAP_M)
            station_point = apply(world_from_rack, slot_center(rack, "Rack_B", args.destination))
            initial = self.q()
            self.attitude = rack_attitude
            corners = station_point + np.array([[-.014, -.014, 0.], [-.014, .014, 0.],
                                                [.014, -.014, 0.], [.014, .014, 0.]])
            error = None
            for setback, height in ((0., .080), (.030, .084), (.040, .092), (.050, .10)):
                stop = station_point - setback * world_from_rack[:3, 1] + np.array([0., 0., height])
                waypoint = stop - rack_attitude @ robot_model.grasp_in_flange
                try:
                    pixels = vision.project(corners, transform(rack_attitude, waypoint))
                    if np.any(pixels < 4.) or np.any(pixels > np.array(vision.resolution) - 5.):
                        raise MotionError("The destination inspection region is outside the wrist image.")
                    path = planner.cartesian(initial, waypoint, rack_attitude, self.jaws())
                except MotionError as blocked:
                    error = blocked
                    continue
                self.drive(path)
                report["observation_move"] = {
                    "viewed_rack": "Rack_B", "joints_before_rad": initial.tolist(), "joints_after_rad": self.q().tolist(),
                    "flange_world_m": self.flange()[:3, 3].tolist(), "collision_samples": len(path),
                    "setback_m": setback,
                }
                return
            raise MotionError(f"No clear rack-squared path to the D435 observation position: {error}")

        def survey(self):
            image = cameras[0].capture(16)
            cv2.imwrite(str(output / "survey_d435.jpg"), image)
            try:
                self.rack_pose, rms = vision.acquire_rack(image, self.flange())
                report["vision"]["survey_marker_rms_px"] = rms
                report["vision"]["coarse_pose"] = "D435 ArUco"
            except MotionError as error:
                self.rack_pose = world_from_rack.copy()
                report["vision"]["coarse_pose"] = "calibrated scene rack frame"
                report["vision"]["survey_observation"] = str(error)
            report["vision"]["initial_xy_error_world_mm"] = list(args.initial_xy_error_mm)
            self.rack_pose[2, 3] = slot_z
            self.src = apply(self.rack_pose, slot_center(rack, "Rack_A", args.source)) + coarse_error
            self.dst = apply(self.rack_pose, slot_center(rack, "Rack_B", args.destination)) + coarse_error
            self.src[2] = self.dst[2] = slot_z
            if args.scan:
                opening, _ = vision.opening_center(image, self.flange(), self.dst, self.rack_pose[:3, :2])
                self.wrist_overlay = vision.annotate(image, self.flange(), self.dst, opening, opening,
                                                    f"Yellow rack {args.destination} empty")
                cv2.imwrite(str(output / "observation_destination.png"), self.wrist_overlay)
                report["inspection"]["destination"] = {"slot": f"Rack_B/{args.destination}", "occupied": False,
                                                       "image": "observation_destination.png"}
                self.hold(.8)
                self.wrist_overlay = None
            self.observe_tubes()

        def pick_approach(self):
            self.set_gap(PICK_GAP_M)
            self.pick_view_z = self.clamp_z + .058
            self.attitude = rack_attitude
            waypoint = np.r_[self.src[:2], self.pick_view_z] - rack_attitude @ robot_model.grasp_in_flange
            q = self.q()
            start = self.flange()[:3, 3]
            row = world_from_rack[:3, 0]
            # Set up along the rack axes at a fixed height before the vertical approach.
            waypoints = [start + ((waypoint - start) @ row) * row, np.r_[waypoint[:2], start[2]], waypoint]
            paths = [q[None]]
            for point in waypoints:
                if np.linalg.norm(robot_model.flange(q)[:3, 3] - point) < .00008:
                    continue
                segment = planner.cartesian(q, point, rack_attitude, self.jaws())
                paths.append(segment[1:])
                q = segment[-1]
            report["pick_motion"] = {"method": "rack-axis straight approach with locked wrist yaw",
                                     "closing_axis_world": rack_attitude[:3, 0].tolist(),
                                     "waypoints_world_m": [point.tolist() for point in waypoints]}
            self.drive(np.concatenate(paths))

        def visual_align(self, *, place):
            name = "place" if place else "pick"
            nominal = self.dst.copy() if place else self.src + np.array([0., 0., rack["tube_top_m"]])
            for attempt in range(6):
                flange = self.flange()
                image = cameras[0].capture()
                try:
                    if place:
                        measured, _ = vision.opening_center(image, flange, nominal, self.rack_pose[:3, :2])
                        held = flange @ self.held
                        length = (nominal[2] - held[2, 3]) / held[2, 2]
                        axis_point = held[:3, 3] + held[:3, 2] * length
                    else:
                        measured = vision.tube_center(image, flange, nominal, self.rack_pose[:3, :2])
                        axis_point = apply(flange, robot_model.grasp_in_flange)
                        axis_point[2] = nominal[2]
                except MotionError:
                    cv2.imwrite(str(output / f"d435_{name}_failed.png"), image)
                    raise
                delta = measured - axis_point
                delta[2] = 0.
                error = float(np.linalg.norm(delta))
                annotated = vision.annotate(image, flange, nominal, measured, axis_point, f"{name}: {error * 1000.:.2f} mm")
                cv2.imwrite(str(output / f"d435_{name}_{attempt:02d}.png"), annotated)
                report["vision"].setdefault(name, []).append({"iteration": attempt, "residual_mm": error * 1000.,
                                                             "xy_mm": (delta[:2] * 1000.).tolist()})
                if error <= .00032:
                    return measured
                if error > .005 or attempt == 5:
                    break
                step = delta * min(.9, .0025 / error)
                self.straight(flange[:3, 3] + step, fine=True, speed=.012)
            raise MotionError(f"D435 {name} XY servo did not converge to 0.32 mm.")

        def pick_align(self):
            self.pick_point = self.visual_align(place=False)
            if args.scan:
                last = report["vision"]["pick"][-1]["iteration"]
                report["inspection"]["source"] = {"slot": f"Rack_A/{args.source}", "occupied": True,
                                                  "image": f"d435_pick_{last:02d}.png"}

        def descend(self):
            at = np.r_[self.pick_point[:2], self.clamp_z] - self.attitude @ robot_model.grasp_in_flange
            rejected = []
            for gap in (PICK_GAP_M, .0108, .0106, .0104):
                if gap != PICK_GAP_M:
                    self.set_gap(gap)
                    self.hold(.32)
                joints = self.q()
                sliders = self.jaws()
                try:
                    path = planner.cartesian(joints, at, self.attitude, sliders, fine=True)
                except MotionError as error:
                    rejected.append({"command_gap_mm": gap * 1000., "reason": str(error)})
                    continue
                report["pick_motion"].update({"command_gap_mm": gap * 1000.,
                                              "measured_gap_mm": (sliders[1] - sliders[2]) * 1000.,
                                              "rejected_approach_gaps": rejected})
                self.drive(path, speed=.017)
                return
            report["pick_motion"]["rejected_approach_gaps"] = rejected
            raise MotionError(f"No clear front-facing descent between the neighboring vials: {rejected[-1]['reason']}")

        def clamp(self):
            contacts.mode = "grasp"
            self.set_gap(.004, touch=True)
            self.set_pad_effort(PAD_EFFORT_N)
            self.hold(.35)
            self.frame("01_clamp")

        def proof(self):
            contacts.mode = "hold"
            start = self.tube_poses()[source_path]
            initial_holding = self.current_payload()
            waypoint = self.flange()[:3, 3] + np.array([0., 0., .008])
            self.straight(waypoint, fine=True, speed=.012, predicted=initial_holding)
            raised = self.tube_poses()[source_path]
            lift = float(raised[2, 3] - start[2, 3])
            report["gripper"]["proof_lift_mm"] = lift * 1000.
            report["gripper"]["fingers_in_contact"] = sorted(part.rsplit("/", 1)[1] for part in contacts.touched_jaws)
            if lift < .0068 or lift > .0092 or FINGERS != contacts.touched_jaws:
                raise MotionError(f"Native grip not confirmed. Vial rose {lift * 1000.:.2f} mm.")
            self.held = self.current_payload()
            tilt = self.attitude @ self.held[:3, 2]
            report["gripper"]["held_vial_tilt_deg"] = angle_to_down(-tilt)
            self.observe_tubes()

        def lift(self):
            current = self.flange()[:3, 3]
            payload_offset = self.attitude @ self.held[:3, 3]
            self.travel_bottom_z = slot_z + .047
            self.straight(np.r_[current[:2], self.travel_bottom_z - payload_offset[2]])
            self.frame("02_lift")
            self.wrist_evidence("d435_source_after.png", np.r_[self.pick_point[:2], slot_z],
                                f"Red rack {args.source} after pickup")

        def approach_scanner(self):
            self.held = self.current_payload()
            self.scan_pivot = self.held[:3, 3] + SCAN_BAND_Z_M * self.held[:3, 2]
            failures = []
            # Position a band of the cylinder inside the scanner view using the mount geometry.
            for distance in (scan_distance + .010, scan_distance, .095):
                self.scan_center = apply(world_from_scanner, np.array([0., 0., -distance]))
                for angle in (0., -12., -24., -36.):
                    try:
                        route, attitude = self.plan_scan_angle(angle)
                    except MotionError as error:
                        failures.append({"distance_m": distance, "wrist_yaw_deg": angle, "reason": str(error)})
                        continue
                    self.drive(route, speed=.060)
                    self.attitude = attitude
                    self.scan_start_angle = angle
                    report["scan"]["planned_distance_mm"] = distance * 1000.
                    report["scan"]["entry_wrist_yaw_deg"] = angle
                    report["scan"]["rejected_poses"] = failures
                    self.frame("scanner_presentation")
                    return
            report["scan"]["rejected_poses"] = failures
            raise MotionError("No collision-free entry to the scanner rotation region was found.")

        def plan_scan_angle(self, angle):
            attitude = Rotation.from_euler("z", angle, degrees=True).as_matrix() @ rack_attitude
            start = self.q()
            yaw = planar_yaw(robot_model.flange(start)[:3, 0], attitude[:3, 0])
            return planner.carry(start, self.scan_center, self.held, yaw, self.jaws(),
                                 pivot_in_flange=self.scan_pivot)

        def read_scanner(self):
            read_camera = Camera(qr_reader.SCANNER_CAMERA, scan_resolution)
            cameras.append(read_camera)
            detector = cv2.QRCodeDetector()
            scan = report["scan"]
            scan["mode"] = "stop-and-read axial rotation"
            scan["observations"] = []
            scan["blocked_rotation"] = []
            scanner_from_world = np.linalg.inv(world_from_scanner)
            first_tube = self.tube_poses()[source_path]

            def sample(angle):
                index = len(scan["observations"])
                image = read_camera.capture(12 if index == 0 else 5)
                self.live_scanner = read_camera
                self.scan_frame = image
                payload = qr_reader.decode_frame(cv2.cvtColor(image, cv2.COLOR_BGR2RGB), detector, scan_contrast)
                matched = payload == expected_qr
                status = "matched" if matched else "other QR" if payload else "no read"
                measured = self.tube_poses()[source_path]
                axis_point = apply(scanner_from_world @ measured, np.array([0., 0., SCAN_BAND_Z_M]))
                filename = f"scanner_trial_{index + 1:02d}.png"
                cv2.imwrite(str(output / filename), image)
                actual = float(np.degrees(planar_yaw(rack_attitude[:3, 0], self.flange()[:3, 0])))
                self.scan_attempt = {"number": index + 1, "yaw_deg": actual, "status": status}
                scan["observations"].append({
                    "target_yaw_deg": angle, "measured_yaw_deg": actual, "decoded_qr": payload,
                    "status": status, "image": filename, "simulation_s": self.steps * dt,
                    "measured_tube_turn_deg": float(np.degrees(planar_yaw(first_tube[:3, 0], measured[:3, 0]))),
                    "axis_center_in_scanner_mm": (axis_point * 1000.).tolist(),
                })
                print(f"SCANNER VIEW {index + 1} yaw={actual:.1f} {status}", flush=True)
                if matched:
                    self.scan_code = payload
                    self.scan_time = datetime.now(timezone.utc).isoformat()
                    cv2.imwrite(str(output / "scanner_read.png"), image)
                    scan.update({"decoded_qr": payload, "attempts": index + 1, "image": "scanner_read.png",
                                 "measured_distance_mm": -axis_point[2] * 1000.,
                                 "matched_wrist_yaw_deg": actual, "read_at_utc": self.scan_time})
                self.hold(.30 if matched else .18)
                return matched

            def sweep():
                start_angle = self.scan_start_angle
                if sample(start_angle):
                    return
                for direction in (-1., 1.):
                    passed = [start_angle]
                    for step in range(1, int(360. / SCAN_STEP_DEG)):
                        angle = start_angle + direction * step * SCAN_STEP_DEG
                        try:
                            path, attitude = self.plan_scan_angle(angle)
                        except MotionError as blocked:
                            scan["blocked_rotation"].append({"yaw_deg": angle, "reason": str(blocked)})
                            break
                        self.scan_attempt = {"number": len(scan["observations"]) + 1, "yaw_deg": angle,
                                             "status": "turning"}
                        self.drive(path, speed=.035)
                        self.attitude = attitude
                        passed.append(angle)
                        if sample(angle):
                            return
                    if direction < 0.:
                        # Return along the checked sector before trying the opposite direction.
                        for angle in reversed(passed[:-1]):
                            path, self.attitude = self.plan_scan_angle(angle)
                            self.scan_attempt = {"number": len(scan["observations"]), "yaw_deg": angle,
                                                 "status": "returning"}
                            self.drive(path, speed=.035)

            try:
                sweep()
            finally:
                self.live_scanner = None
                read_camera.product.hydra_texture.set_updates_enabled(False)
            if self.scan_code is None:
                cv2.imwrite(str(output / "scanner_unread.png"), self.scan_frame)
                raise MotionError("The EW-3200 found no matching QR in the reachable rotation sector.")
            self.hold(.8)

        def square_after_scan(self):
            path, attitude = self.plan_scan_angle(0.)
            self.drive(path, speed=.035)
            self.attitude = attitude
            report["scan"]["exit_wrist_yaw_deg"] = float(
                np.degrees(planar_yaw(rack_attitude[:3, 0], self.flange()[:3, 0])))

        def transfer(self):
            goal = np.r_[self.dst[:2], self.travel_bottom_z]
            current = self.q()
            opening = self.jaws()
            self.attitude = rack_attitude
            offset = rack_attitude @ self.held[:3, 3]
            path = planner.cartesian(current, goal - offset, rack_attitude, opening, holding=self.held)
            near = np.r_[self.dst[:2], slot_z + .006] - offset
            planner.cartesian(path[-1], near, rack_attitude, opening, holding=self.held)
            self.drive(path, speed=.060)
            report["transfer"] = {"yaw_change_deg": 0., "method": "straight with the camera facing the racks"}
            self.frame("03_transfer")

        def place_align(self):
            self.place_point = self.visual_align(place=True)

        def insert(self):
            contacts.mode = "insert"
            offset = self.attitude @ self.held[:3, 3]
            axis = self.attitude @ self.held[:3, 2]
            tilt = angle_to_down(-axis)
            if tilt > 3.:
                raise MotionError(f"Held vial axis is tilted by {tilt:.2f}° at insertion.")
            # Enter the opening axially and leave a short final seating distance for gravity.
            bottom_z = floor_z + .005
            current_bottom = self.flange()[:3, 3] + offset
            target_axis = self.place_point[:2] - axis[:2] * (slot_z - bottom_z) / axis[2]
            entry_z = slot_z + .004
            above = np.r_[target_axis, entry_z] - offset
            self.straight(above, fine=True, speed=.027)
            end = np.r_[target_axis, bottom_z] - offset
            if current_bottom[2] <= slot_z:
                raise MotionError("No vertical approach clearance remains over the destination slot.")
            self.straight(end, fine=True, speed=.008)
            self.frame("04_insert")

        def release(self):
            contacts.mode = "release"
            self.held = None
            self.set_pad_effort(0.)
            self.observe_tubes()
            self.set_gap(PLACE_GAP_M, touch=True)
            self.hold(.35)
            self.observe_tubes()

        def retreat(self):
            waypoint = self.flange()[:3, 3] + np.array([0., 0., .070])
            self.straight(waypoint, speed=.032)
            self.hold(.45)
            self.frame("05_placed")

        def verify(self):
            final = self.tube_poses()
            tube = final[source_path]
            nominal_target = apply(world_from_rack, slot_center(rack, "Rack_B", args.destination))
            nominal_source = apply(world_from_rack, slot_center(rack, "Rack_A", args.source))
            targets = np.array([item[:3, 3] for item in final.values()])
            drift = max(float(np.linalg.norm(final[name][:3, 3] - self.initial_tubes[name][:3, 3]))
                        for name in self.paths if name != source_path)
            linear_speed = float(np.linalg.norm(vials.get_velocities()[self.source_index, :3]))
            outcome = {
                "source_empty": bool(np.min(np.linalg.norm(targets[:, :2] - nominal_source[:2], axis=1)) > .006),
                "placed_vial": source_path,
                "destination_xy_error_mm": float(np.linalg.norm(tube[:2, 3] - nominal_target[:2]) * 1000.),
                "seating_height_error_mm": float(abs(tube[2, 3] - floor_z) * 1000.),
                "placed_vial_tilt_deg": float(np.degrees(np.arccos(np.clip(tube[2, 2], -1., 1.)))),
                "placed_vial_speed_mm_s": linear_speed * 1000.,
                "other_vials_max_displacement_mm": drift * 1000.,
            }
            report["outcome"] = outcome
            if (not outcome["source_empty"] or outcome["destination_xy_error_mm"] > 1.05
                    or outcome["seating_height_error_mm"] > .55 or outcome["placed_vial_tilt_deg"] > 3.
                    or linear_speed > .006 or drift > .0006):
                raise MotionError(f"Physical placement verification failed: {outcome}.")
            self.wrist_evidence("d435_destination_after.png", apply(tube, np.array([0., 0., vial_height])),
                                f"Yellow rack {args.destination} after placement")

        def update_record(self):
            if self.scan_code != expected_qr or not report["outcome"]["source_empty"]:
                raise MotionError("The inventory update requires a matching QR read and a verified placement.")
            slots = {}
            for rack_name in ("Rack_A", "Rack_B"):
                grid = stage.GetPrimAtPath(f"{STATION}/{rack_name}/Slots")
                slots.update({f"{rack_name}/{slot.GetAttribute('tubeSlot:id').Get()}": None for slot in grid.GetChildren()})
            tubes = {}
            for path in sorted(self.paths):
                prim = stage.GetPrimAtPath(path)
                identity = prim.GetAttribute("tube:qrPayload").Get()
                location_path, = prim.GetRelationship("tube:initialSlot").GetTargets()
                slot = stage.GetPrimAtPath(location_path).GetAttribute("tubeSlot:id").Get()
                location = f"{location_path.GetParentPath().GetParentPath().name}/{slot}"
                if identity in tubes or slots[location] is not None:
                    raise MotionError(f"An initial simulation inventory entry is duplicated at {location}.")
                slots[location] = identity
                tubes[identity] = {"qr_code": identity, "location": location}
            origin = f"Rack_A/{args.source}"
            destination = f"Rack_B/{args.destination}"
            if slots[origin] != self.scan_code or slots[destination] is not None:
                raise MotionError("The scanned vial and planned move disagree with the initial inventory.")
            timestamp = datetime.now(timezone.utc).isoformat()
            slots[origin] = None
            slots[destination] = self.scan_code
            change = {"qr_code": self.scan_code, "previous_location": origin, "location": destination,
                      "scan_at_utc": self.scan_time, "updated_at_utc": timestamp, "state": "placed_verified"}
            tubes[self.scan_code] = change
            inventory = {"scope": "Isaac Sim cycle", "scene_sha256": report["source_sha256"],
                         "vial_count": len(tubes), "slots": slots, "tubes": tubes, "last_move": change}
            target = output / "inventory.json"
            pending = target.with_suffix(".json.pending")
            pending.write_text(json.dumps(inventory, indent=2) + "\n")
            pending.replace(target)
            report["inventory_update"] = {"file": target.name, **change}
            if video is not None:
                self.hold(1.5)

        def run(self):
            steps = [(State.MOVE_TO_OBSERVATION, self.move_to_observation)] if args.scan else []
            steps.extend([
                (State.SURVEY, self.survey), (State.APPROACH_PICK, self.pick_approach),
                (State.ALIGN_PICK, self.pick_align), (State.DESCEND, self.descend), (State.CLAMP, self.clamp),
                (State.VERIFY_GRIP, self.proof), (State.LIFT, self.lift),
            ])
            if args.scan:
                steps.extend([(State.APPROACH_SCANNER, self.approach_scanner), (State.SCAN, self.read_scanner),
                              (State.ALIGN_AFTER_SCAN, self.square_after_scan)])
            steps.extend([
                (State.TRANSFER, self.transfer),
                (State.ALIGN_PLACE, self.place_align), (State.INSERT, self.insert), (State.RELEASE, self.release),
                (State.RETREAT, self.retreat), (State.VERIFY, self.verify),
            ])
            if args.scan:
                steps.append((State.UPDATE_RECORD, self.update_record))
            for state, command in steps:
                self.state = state
                self.state_record("start")
                command()
                self.state_record("complete")

    task = None
    opposite_start = None
    completed = False
    try:
        world.reset()
        seed = np.array(data["robot"]["survey_seed_rad"])
        initial_opening = float(robot.get_joint_positions()[0, list(robot.dof_names).index("gripper")])
        overlap = collision.first_collision(seed, initial_opening)
        seed_attitude = robot_model.flange(seed)[:3, :3]
        needs_alignment = (angle_to_down(seed_attitude[:, 2]) > .3
                           or abs(np.degrees(planar_yaw(rack_attitude[:3, 0], seed_attitude[:, 0]))) > .3)
        if overlap or (needs_alignment and not args.real_sequence):
            # Initialize the simulation in a clear observation pose before any commanded motion.
            close = rack_attitude
            middle = .5 * (slot_center(rack, "Rack_A", "F4") + slot_center(rack, "Rack_B", "F6"))
            center = apply(world_from_rack, middle) + np.array([0., 0., .080])
            seed = robot_model.solve(center - close @ robot_model.grasp_in_flange, close,
                                     np.deg2rad([20., 104., -92., 79., 1., 112.]))
            collision.require_clear(seed, initial_opening)
            axis = np.array([list(robot.dof_names).index(name) for name in robot_model.arm_names], dtype=np.int32)
            robot.set_joint_positions(seed[None], joint_indices=axis)
            robot.set_joint_velocities(np.zeros((1, 6)), joint_indices=axis)
            robot.set_joint_position_targets(seed[None], joint_indices=axis)
            if overlap:
                report["archived_survey_overlap"] = list(overlap)
        report["initial_joints_rad"] = seed.tolist()
        for _ in range(120):
            world.step(render=False)
        contacts.check()
        if opposite is not None:
            opposite_start = opposite.get_joint_positions().copy()
            base = pose(stage, opposite_path + "/base_link")[:3, 3]
            rack_edge_y = opposite_prim.GetCustomDataByKey("rackEdgeWorldYM")
            report["opposite_arm"].update({
                "dof_count": opposite.num_dof,
                "base_world_m": base.tolist(),
                "axis_to_rack_edge_m": float(base[1] - rack_edge_y) if rack_edge_y is not None else None,
                "standby_gripper_drive_m": float(opposite_start[0, list(opposite.dof_names).index("gripper")]),
            })
        cameras.append(Camera(WRIST, vision.resolution, depth=args.real_sequence))
        overview_path = "/World/Cameras/Overview"
        dual_view = stage.GetPrimAtPath("/World/Cameras/DualArmOverview")
        if dual_view:
            overview_path = str(dual_view.GetPath())
            eye = pose(stage, overview_path)[:3, 3].tolist()
            target = list(dual_view.GetCustomDataByKey("lookAtWorldM"))
        elif args.video:
            overview_path = "/World/Cameras/CycleOverview"
            view = UsdGeom.Camera.Define(stage, overview_path)
            # Face the EW-3200 reading window across the racks from the robot's left.
            eye = (-.76, -.121, 1.57)
            target = (.24, eye[1], 1.035)
            view.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
                Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0., 0., 1.)).GetInverse())
            view.CreateFocalLengthAttr(50.)
            view.CreateHorizontalApertureAttr(36.)
            view.CreateVerticalApertureAttr(27.)
            view.CreateClippingRangeAttr(Gf.Vec2f(.025, 8.))
        if args.video:
            report["recording_camera"] = {"path": overview_path, "eye_world_m": list(eye),
                                          "target_world_m": list(target)}
            video = CycleVideo(output)
        cameras.append(Camera(overview_path, CycleVideo.render_size if args.video else CycleVideo.overview_size))
        if args.side_d455:
            from isaac_vision_torque import save_side_view
            from side_d455 import DEPTH_FAR_M, DEPTH_NEAR_M, PRIM, RESOLUTION, RGBDStream, author_camera

            side_calibration = author_camera(stage)
            side_world_from_optical = np.asarray(side_calibration["world_from_color_optical"])
            side_stream = RGBDStream(rep, PRIM, RESOLUTION, depth_range=(DEPTH_NEAR_M, DEPTH_FAR_M))
            cameras.append(side_stream)
            for _ in range(16):
                world.render()
            side = side_stream.frame(side_world_from_optical, 0.)
            save_side_view(output, side)
            report["side_d455"] = {**side_calibration, "image": "side_d455.png",
                                   "valid_depth_pixels": int(np.isfinite(side.depth_m).sum())}
            if args.video:
                report["recording_camera"] = side_calibration
        if video is not None:
            cameras[0].capture(16)
        if args.gui:
            from isaacsim.core.utils.viewports import set_camera_view

            if side_stream is not None:
                from omni.kit.viewport.utility import get_active_viewport

                get_active_viewport().camera_path = side_calibration["prim"]
            elif dual_view:
                set_camera_view(eye=eye, target=target)
            else:
                set_camera_view(eye=[.98, -.92, 1.48], target=[.28, -.12, .91])
        with (output / "trajectory.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            headings = ["simulation_s", "state", *robot_model.arm_names, "flange_x_m", "flange_y_m",
                        "flange_z_m", "flange_down_error_deg", "vial_x_m", "vial_y_m", "vial_z_m",
                        "gripper_drive_m", "left_slider_m", "right_slider_m", "pad_effort_N"]
            if args.real_sequence:
                headings.extend(f"{name}_physx_effort_Nm" for name in robot_model.arm_names)
                if args.v4_skills:
                    headings.extend(("j2_model_current_a", "jaw_feedback_force_n"))
                if args.box_replacement:
                    headings.extend(("main_box_normal_n", "main_box_vertical_n",
                                     "opposite_box_normal_n", "opposite_box_vertical_n"))
            writer.writerow(headings)
            task = Transfer(writer)
            report["fk_start_error_mm"] = float(np.linalg.norm(task.flange()[:3, 3] - pose(stage, FLANGE)[:3, 3]) * 1000.)
            if report["fk_start_error_mm"] > .3:
                raise MotionError("Piper-X forward kinematics do not match the running rigid links.")
            if args.real_sequence:
                from v4_sequence import V4Sequence

                sequence = V4Sequence(
                    task, args, output, report, stage, robot_model, robot, planner, contacts,
                    cameras, Camera, vision, source_path, rack_attitude, world_from_rack, dt,
                    qr_reader, scan_resolution, scan_contrast, expected_qr, world_from_scanner, scan_distance,
                )
                if args.v4_skills:
                    from v4_skills import run_vial_skills

                    lid_drive = None
                    if lid_model is not None:
                        from isaac_lid_drive import IsaacLidDrive

                        lid_drive = IsaacLidDrive(sequence, opposite, lid_model, lid_params)
                        if args.box_replacement:
                            from isaac_box_drive import IsaacBoxDrive

                            lid_drive = IsaacBoxDrive(sequence, lid_drive, args.box_replacement, Camera,
                                                     side_stream=side_stream, side_calibration=side_calibration)
                    run_vial_skills(sequence, lid_drive=lid_drive)
                else:
                    sequence.run()
            else:
                task.run()
        if opposite_start is not None:
            drift = np.abs(opposite.get_joint_positions() - opposite_start)[0]
            rotary = [i for i, name in enumerate(opposite.dof_names) if name in robot_model.arm_names]
            report["opposite_arm"]["max_angular_joint_drift_rad"] = float(np.max(drift[rotary]))
        completed = True
    finally:
        report["collision_model"]["sample_checks"] = collision.checked
        report["contact_peaks_N"] = contacts.max_force
        if task is not None:
            report["last_state"] = task.state.value
            report["max_vertical_error_deg"] = task.max_tilt
            report["max_joint_tracking_error_rad"] = task.max_joint_error
            report["max_pick_yaw_error_deg"] = task.max_pick_yaw_error
            report["max_place_yaw_error_deg"] = task.max_place_yaw_error
        try:
            if video is not None:
                if video.frames and task is not None and report.get("skill_controller", {}).get("last_result"):
                    try:
                        task.record_frame(repetitions=video.rate)
                    except Exception as error:
                        report["video_final_frame_error"] = type(error).__name__
                report["video"] = video.close(completed)
        finally:
            for camera in reversed(cameras):
                camera.close()
            contacts.subscription = None
            world.stop()
    report["ok"] = True
    print("PIPER_X_TRANSFER_OK", flush=True)


def main():
    args = arguments()
    if args.v4_skills and args.scan:
        raise ValueError("Select either independent V4 skills or the scanner transaction.")
    if (args.offline_selector or args.chatgpt_plan) and not args.v4_skills:
        raise ValueError("Responses selector options require --v4-skills.")
    if args.offline_selector and args.chatgpt_plan:
        raise ValueError("Select one authorization or test mode.")
    if args.insertion_obstruction and not (args.v4_skills and args.offline_selector):
        raise ValueError("The insertion test fixture requires --v4-skills --offline-selector.")
    if (args.lid_commissioning or args.box_replacement) and not args.v4_skills:
        raise ValueError("Box skills require --v4-skills.")
    if args.lid_commissioning and args.box_replacement:
        raise ValueError("Select either lid commissioning or the full box replacement.")
    if args.grip_residual:
        if not args.box_replacement:
            raise ValueError("A grip residual requires the full box replacement.")
        args.grip_residual = args.grip_residual.expanduser().resolve(strict=True)
    if args.vision_torque_residual or args.record_vision_torque:
        if not args.box_replacement or args.grip_residual:
            raise ValueError("The vision-and-torque residual requires box replacement with no force residual.")
        args.side_d455 = True
        if args.vision_torque_residual is not None:
            args.vision_torque_residual = args.vision_torque_residual.expanduser().resolve(strict=True)
    if args.v4_skills and not (args.offline_selector or args.chatgpt_plan or os.environ.get("OPENAI_API_KEY")):
        raise RuntimeError("Set OPENAI_API_KEY or use an authorized --chatgpt-plan registration.")
    args.real_sequence = args.real_sequence or args.v4_skills
    if args.instruction is None:
        args.instruction = "Transfer the requested vial into the empty destination slot."
        if args.box_replacement:
            args.instruction += " Close the old box, move it to the white table, and dock and open the full new box."
        elif args.lid_commissioning:
            args.instruction += " Close the old box."
    if not math.isfinite(args.initial_vial_yaw_deg) or abs(args.initial_vial_yaw_deg) > 180.:
        raise ValueError("The initial vial yaw perturbation must be within ±180 degrees.")
    args.scene = args.scene.expanduser().resolve(strict=True)
    args.source = (args.source or ("F1" if args.real_sequence else "J6")).upper()
    args.destination = (args.destination or ("H2" if args.real_sequence else "F6")).upper()
    args.scan = args.scan or (args.real_sequence and not args.v4_skills)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output = args.output or PROJECT / "outputs/automatic_sorting_station" / f"{args.source}_to_{args.destination}_{stamp}"
    output = output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=False)
    report = {"scene": str(args.scene), "source_sha256": hashlib.sha256(args.scene.read_bytes()).hexdigest(),
              "backend": "Isaac Sim 5.1, PhysX CPU and RTX",
              "source_slot": f"Rack_A/{args.source}", "destination_slot": f"Rack_B/{args.destination}", "ok": False}
    if args.scene in DUAL_SCENE_REVISIONS:
        report["base_scene"] = {"path": str(BASE_SCENE), "sha256": hashlib.sha256(BASE_SCENE.read_bytes()).hexdigest()}
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": not args.gui, "multi_gpu": False, "active_gpu": args.gpu,
                         "physics_gpu": args.gpu, "renderer": "RaytracedLighting",
                         "disable_viewport_updates": args.video and not args.gui})
    status = 0
    try:
        run_simulation(args, output, report)
    except Exception as error:
        report["error"] = str(error)
        status = 1
        traceback.print_exc()
    finally:
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        print(f"Run report: {output / 'report.json'}", flush=True)
        if status:
            from omni.kit.app import get_app

            get_app().post_quit(status)
        app.close(wait_for_replicator=False)
    return status


if __name__ == "__main__":
    raise SystemExit(main())
