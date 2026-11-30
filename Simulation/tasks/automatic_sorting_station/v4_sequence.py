"""Replay the V4 two-observation workflow using measured simulation feedback."""

import json
import sqlite3
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
from datetime import datetime, timezone
from time import monotonic

import cv2
import numpy as np
from motion import MotionError, apply, pose
from place_vial import align_vial_bottom, place_vial
from pxr import Gf, UsdGeom
from real_visual import DESTINATION_TEACH_PX, SOURCE_TEACH_PX, LKTubeTracker
from run import State, ramped_path_times
from scipy.spatial.transform import Rotation
from station_vision import Keyframe, inspect_held_opening
from vision import slot_center

OBSERVATION_1 = np.array([0.084352, 1.411099, -1.955659, 1.534197, 0.055187, 0.053477])
OBSERVATION_2 = np.array([0.516897, 0.864985, -1.258138, 1.247998, 0.280527, 0.428932])
SCANNER_JOINTS = np.array([-0.951204, 1.199809, -0.338105, -0.658617, -0.885702, 0.100007])
REAL_TCP_M = 0.1130
GRASP_COMMAND_GAP_M = 0.007
GRASP_CAD_GAP_OFFSET_M = 0.0011
GRASP_EFFORT_N = 1.0
KP_M_PER_PX = 0.00015
KD_M_S_PER_PX = 0.00000625


def shorten_cad_tip(stage, model, flange_path):
    """Match the V4 flange-to-tip depth while retaining the STEP finger shape."""
    tool_axis = pose(stage, flange_path)[:3, 2]
    previous = float(model.grasp_in_flange[2])
    translation = tool_axis * (REAL_TCP_M - previous)
    for finger in sorted(model.fingers):
        path = finger + "/FingerCAD"
        xform = UsdGeom.Xformable(stage.GetPrimAtPath(path))
        local = np.asarray(xform.GetLocalTransformation()).T.copy()
        local[:3, 3] += pose(stage, finger)[:3, :3].T @ translation
        xform.GetOrderedXformOps()[0].Set(Gf.Matrix4d(*local.T.ravel().tolist()))
    return {
        "original_tip_depth_m": previous,
        "target_tip_depth_m": REAL_TCP_M,
        "basis": "V4 physical TCP from the workstation geometry record",
    }


def calibrate_finger_coupling(stage, arm_path):
    # The jaws share one rack drive. The imported underdamped coupling lets
    # both sliders drift sideways together when the loaded wrist tilts.
    frequency, damping = 60.0, 1.2
    for finger in ("gripper_joint1", "gripper_joint2"):
        joint = stage.GetPrimAtPath(f"{arm_path}/joints/{finger}")
        joint.GetAttribute("physxMimicJoint:rotZ:naturalFrequency").Set(frequency)
        joint.GetAttribute("physxMimicJoint:rotZ:dampingRatio").Set(damping)
    return {"natural_frequency_per_s": frequency, "damping_ratio": damping}


class V4Sequence:
    def __init__(
        self,
        task,
        args,
        output,
        report,
        stage,
        model,
        robot,
        planner,
        contacts,
        cameras,
        camera_factory,
        vision,
        source_path,
        rack_attitude,
        world_from_rack,
        dt,
        qr_reader,
        scan_resolution,
        scan_contrast,
        expected_qr,
        world_from_scanner,
        scan_distance,
    ):
        self.task = task
        self.args = args
        self.output = output
        self.report = report
        self.stage = stage
        self.model = model
        self.robot = robot
        self.planner = planner
        self.contacts = contacts
        self.cameras = cameras
        self.camera_factory = camera_factory
        self.vision = vision
        self.source_path = source_path
        self.vial_radius_m = float(UsdGeom.Cylinder.Get(stage, source_path + "/Body").GetRadiusAttr().Get())
        self.dt = dt
        self.observation_clock = self.simulation_time if args.offline_selector else monotonic
        self.qr = qr_reader
        self.scan_resolution = scan_resolution
        self.scan_contrast = scan_contrast
        self.expected_qr = expected_qr
        self.scanner_from_world = np.linalg.inv(world_from_scanner) if world_from_scanner is not None else None
        self.scan_distance = scan_distance
        self.scanner_buffer = ""
        self.placement_parallax = np.array(args.placement_parallax_px)
        if not np.isfinite(self.placement_parallax).all() or np.linalg.norm(self.placement_parallax) > 50:
            raise ValueError("The placement parallax registration must be a finite near-view pixel shift.")
        self.rack_plane_z = float(world_from_rack[2, 3])
        self.world_from_base = model.world_from_base
        self.base_from_world = np.linalg.inv(model.world_from_base)
        self.vertical = (
            self.world_from_base[:3, :3] @ Rotation.from_euler("xyz", [np.pi, 0.0, -np.pi / 2.0]).as_matrix()
        )
        self.observe1 = OBSERVATION_1
        self.observe2 = OBSERVATION_2
        self.source_slot = f"Rack_A/{args.source}"
        self.dest_slot = f"Rack_B/{args.destination}"
        self.placed_flange = None
        self.capture_trace = []
        self.held_frame_serial = 0
        self.report["feedback"] = {
            "joint_effort": "six measured PhysX joint efforts in trajectory.csv",
            "motor_current": "no motor electrical model in the USD articulation",
        }
        self.report["v4_settings"] = {
            "move_percent": {
                "observation_transport": 30,
                "tracking_and_xy": 20,
                "vertical": 10,
                "scan_move": 30,
                "scan_joint_6": 30,
            },
            "flange_heights_mm_base": {
                "rough": 193,
                "tracked_high": 223,
                "grasp": 177,
                "lift": 227,
                "placement_high": 250,
                "press": 190,
            },
            "pd_Kp_m_per_px": KP_M_PER_PX,
            "pd_Kd_m_s_per_px": KD_M_S_PER_PX,
            "target_pixels": {"destination": DESTINATION_TEACH_PX.tolist(), "source": SOURCE_TEACH_PX.tolist()},
            "placement_parallax_px_raw_minus_teaching": self.placement_parallax.tolist(),
        }
        if "scan" in self.report:
            self.report["scan"].pop("search_step_deg", None)
            self.report["scan"].update(
                method="RGB decoding during a continuous J6 scan",
                joint6_requested_range_rad=[-2.7, 2.7],
                commanded_joint6_rate_rad_s=0.54,
                full_roundtrip_limit=2,
                wait_budget_s=90.0,
            )

    def advance_state(self, state, command):
        self.task.state = state
        self.task.state_record("start")
        command()
        self.task.state_record("complete")

    def flange(self):
        return pose(self.stage, self.model.root + "/flange_link/SDKFlange")

    def sample(self, frames=3):
        image = self.cameras[0].capture(frames)
        flange = self.flange()
        return image, flange, self.simulation_time()

    def save_feedback_image(self, name, image, flange, timestamp):
        cv2.imwrite(str(self.output / name), image)
        self.capture_trace.append(
            {
                "image": name,
                "simulation_s": timestamp,
                "base_from_flange": (self.base_from_world @ flange).tolist(),
                "joints_rad": self.task.q().tolist(),
            }
        )

    def move_j(self, goal, percent=30, during=None):
        route = self.planner.joint(self.task.q(), goal, self.task.jaws(), holding=self.task.held)
        self.task.drive(route, percent=percent, during=during)

    def move_l(self, point, attitude, percent=10, touch=False, *, speed_m_s=None, during=None):
        route = self.planner.cartesian(
            self.task.q(),
            point,
            attitude,
            self.task.jaws(),
            fine=True,
            holding=self.task.held,
            fingers_touch=touch,
        )
        self.task.drive(route, percent=percent, cartesian_limit=speed_m_s, servo_feedback=during)
        reached = self.flange()
        tilt = np.degrees(np.arccos(np.clip(reached[:3, 2] @ -self.world_from_base[:3, 2], -1.0, 1.0)))
        if tilt > 0.45:
            raise MotionError(f"The measured MoveL tool tilt is {tilt:.3f} degrees from base vertical.")

    def height(self, xyz, meters):
        location = apply(self.base_from_world, xyz)
        return apply(self.world_from_base, np.r_[location[:2], meters])

    def coarse_flange(self, point, height):
        nominal = point - self.vertical @ self.model.grasp_in_flange
        return self.height(nominal, height)

    def first_observation(self):
        self.task.set_gap(0.0)
        self.move_j(self.observe1)
        image, flange, stamp = self.sample(12)
        self.save_feedback_image("observation_1.png", image, flange, stamp)
        frame, rms = self.vision.acquire_rack(image, flange, (4, 3))
        occupancy = self.vision.inspect_both(image, flange, frame)
        self.report["vision"]["observation_1_joint_marker_rms_px"] = rms
        (self.output / "observation_1_occupancy.json").write_text(json.dumps(occupancy, indent=2) + "\n")
        self.report["inspection"]["destination"] = occupancy[self.dest_slot]
        if occupancy[self.dest_slot]["state"] != "empty" or occupancy[self.dest_slot]["review"]:
            raise MotionError(f"V4 does not recognize {self.dest_slot} as empty and clear for placement.")
        self.destination_rack, fit = self.vision.locate_id4_on_plane(image, flange, self.rack_plane_z)
        self.report["vision"]["destination_single_id4"] = fit
        self.destination = apply(
            self.destination_rack, slot_center(self.vision.rack, "Rack_B", self.args.destination)
        )

    def observation_pose(self):
        self.advance_state(State.MOVE_TO_OBSERVATION, lambda: self.move_j(self.observe1))

    def simulation_time(self):
        return self.task.steps * self.dt

    def keyframe(self):
        bgr, depth = self.cameras[0].capture_rgbd(6)
        return Keyframe(bgr, depth, self.task.flange(), captured_at=self.observation_clock())

    def pickup(self, grip):
        self.advance_state(State.APPROACH_PICK, self.source_approach)
        self.advance_state(State.ALIGN_PICK, self.align_source)
        self.check_grasp_path()
        self.task.state = State.LIFT
        self.task.state_record("start")
        lift = self.grasp_and_lift(grip)
        self.task.state_record("complete")
        return lift

    def check_grasp_path(self):
        q, jaws = self.task.q(), self.task.jaws()
        flange = self.task.flange()
        point = self.height(flange[:3, 3], .177)
        try:
            self.planner.cartesian(q, point, self.vertical, jaws, fine=True, fingers_touch=True)
        except MotionError as blocked:
            original = str(blocked)
        else:
            return
        image, measured, _ = self.sample(6)
        _, rim = self.vision.inner_rim_ellipse(image, measured, self.source, self.source_rack[:3, :2])
        choices = []
        for radius in (.00035, .00065, .00095):
            for angle in np.linspace(0., 2 * np.pi, 8, endpoint=False):
                offset = radius * np.array([np.cos(angle), np.sin(angle)])
                target = flange[:3, 3] + self.world_from_base[:3, :2] @ offset
                try:
                    route = self.planner.cartesian(q, target, self.vertical, jaws, fine=True)
                    view = self.model.flange(route[-1])
                    error = float(np.linalg.norm(self.vision.project(rim[None], view)[0] - SOURCE_TEACH_PX))
                    if error > 3.0:
                        continue
                    end = self.height(target, .177)
                    self.planner.cartesian(route[-1], end, self.vertical, jaws, fine=True, fingers_touch=True)
                except MotionError:
                    continue
                choices.append((error, offset, route))
            if choices:
                break
        if not choices:
            raise MotionError(original)
        error, offset, route = min(choices, key=lambda item: item[0])
        self.task.drive(route, percent=10)
        image, measured, _ = self.sample(6)
        pixel, _ = self.vision.inner_rim_ellipse(image, measured, self.source, self.source_rack[:3, :2])
        actual = float(np.linalg.norm(pixel - SOURCE_TEACH_PX))
        self.report["vision"]["clear_grasp_path"] = {
            "shift_m_base_xy": offset.tolist(), "predicted_error_px": error, "measured_error_px": actual,
        }
        if actual > 3.0:
            raise MotionError(f"The clear grasp path failed the D435 pickup reference ({actual:.2f} px).")

    def observe_opening_while_held(self, nominal, rack_axes):
        nominal = np.asarray(nominal)
        high = self.coarse_flange(nominal, 0.250)
        self.move_j(self.model.solve(high, self.vertical, self.task.q()))
        keyframes = self.output / "keyframes"
        keyframes.mkdir(exist_ok=True)

        def capture():
            frame = self.keyframe()
            self.held_frame_serial += 1
            np.savez_compressed(keyframes / f"held_{self.held_frame_serial:02d}_rgbd.npz",
                                bgr=frame.bgr, depth_m=frame.depth_m, world_from_flange=frame.world_from_flange)
            return frame

        return inspect_held_opening(self.vision, capture, nominal, rack_axes,
                                    self.model.grasp_in_flange, self.vial_radius_m,
                                    revisit=lambda shift: self.move_l(self.height(high + shift, .250), self.vertical))

    def align_held_destination(self, nominal, rack_axes, release_height_m):
        self.task.state = State.ALIGN_PLACE
        self.task.state_record("start")
        center, tube_bottom, frame = self.observe_opening_while_held(nominal, rack_axes)
        reached = align_vial_bottom(self, center, tube_bottom, self.vertical, release_height_m)
        self.report["vision"]["held_destination_alignment"] = {
            "slot_center_world_m": list(nominal), "opening_world_m": center.tolist(),
            "observed_vial_bottom_in_flange_m": tube_bottom.tolist(),
            "insertion_pose_world": reached.tolist(),
        }
        self.task.state_record("complete")
        return reached, frame

    def guarded_place(self, aligned_flange, calibration, grip):
        self.task.state = State.INSERT
        self.task.state_record("start")
        evidence = place_vial(self, aligned_flange, calibration=calibration, grip=grip)
        self.task.state_record("complete")
        return evidence

    def align_pixels(self, name, feature, reference, tolerance, count, spread=None, parallax=None):
        streak = []
        last = None
        attempts = self.report["vision"].setdefault(name, [])
        offset = np.zeros(2) if parallax is None else parallax
        for i in range(32):
            self.task.hold(0.08)
            image, flange, stamp = self.sample()
            raw = np.asarray(feature(image, flange))
            observed = raw - offset
            error = observed - reference
            norm = float(np.linalg.norm(error))
            attempts.append({"time_s": stamp, "pixel": observed.tolist(), "raw_pixel": raw.tolist(), "error_px": norm})
            display = image.copy()
            cv2.drawMarker(display, tuple(np.rint(raw).astype(int)), (90, 250, 120))
            cv2.drawMarker(display, tuple(np.rint(reference + offset).astype(int)), (100, 170, 255))
            cv2.putText(display, f"{name}: {norm:.2f} px", (10, 22), 0, 0.6, (240, 240, 240), 1)
            self.task.wrist_overlay = display
            if norm <= tolerance:
                streak.append(observed)
                if len(streak) >= count:
                    extremes = np.linalg.norm(np.asarray(streak)[:, None] - np.asarray(streak)[None, :], axis=2)
                    if spread is None or np.max(extremes) <= spread:
                        self.save_feedback_image(name + "_accepted.png", display, flange, stamp)
                        self.task.wrist_overlay = None
                        return flange
                    streak.pop(0)
                continue
            streak.clear()
            rate = (error - last[0]) / max(stamp - last[1], 0.06) if last else np.zeros(2)
            last = (error, stamp)
            correction = np.clip(-(KP_M_PER_PX * error + KD_M_S_PER_PX * rate)[::-1], -0.0016, 0.0016)
            world = flange[:3, 3] + self.world_from_base[:3, :2] @ correction
            q = self.model.solve(world, self.vertical, self.task.q())
            self.move_j(q, 20)
        self.save_feedback_image(name + "_unsettled.png", display, flange, stamp)
        raise MotionError(f"D435 {name} did not converge to its consecutive frame gate ({norm:.2f} px).")

    def align_destination(self):
        goal = self.coarse_flange(self.destination, 0.193)
        self.move_j(self.model.solve(goal, self.vertical, self.task.q()))
        self.task.set_gap(0.040)
        self.save_feedback_image("destination_rough.png", *self.sample(6))

        def feature(image, flange):
            center, _ = self.vision.destination_midpoint(
                image, flange, self.destination, self.destination_rack[:3, :2]
            )
            return center

        self.placed_flange = self.align_pixels(
            "destination", feature, DESTINATION_TEACH_PX, 1.0, 3, 1.0, self.placement_parallax
        )
        base_pose = self.base_from_world @ self.placed_flange
        output = self.output / "destination"
        output.mkdir()
        (output / "aligned_pose.json").write_text(
            json.dumps(
                {
                    "slot": self.dest_slot,
                    "joints_rad": self.task.q().tolist(),
                    "base_from_flange": base_pose.tolist(),
                    "world_from_flange": self.placed_flange.tolist(),
                    "yaw_rad": float(Rotation.from_matrix(base_pose[:3, :3]).as_euler("xyz")[2]),
                    "source_teach_gap_mm": 30,
                    "actual_gap_command_mm": 40,
                },
                indent=2,
            )
            + "\n"
        )

    def source_approach(self):
        self.move_j(self.observe2)
        image, flange, stamp = self.sample(10)
        self.save_feedback_image("observation_2.png", image, flange, stamp)
        self.source_rack, fit = self.vision.locate_id4_on_plane(image, flange, self.rack_plane_z)
        self.report["vision"]["source_observation_single_id4"] = fit
        slot = slot_center(self.vision.rack, "Rack_A", self.args.source)
        slot[2] = 0.015
        self.source = apply(self.source_rack, slot)
        self.task.set_gap(0.030)

        def reset_tracker():
            frame, view, _ = self.sample()
            point, _ = self.vision.inner_rim_ellipse(frame, view, self.source, self.source_rack[:3, :2])
            return LKTubeTracker(frame, point, radius=22)

        try:
            tracking = reset_tracker()
        except MotionError as error:
            self.report["vision"]["lk_initialization_at_observation_2"] = str(error)
            tracking = None
        stable = self.task.q()
        frames = self.report["vision"].setdefault("lk_frames", [])
        pending = None
        refreshes = 0
        with ThreadPoolExecutor(max_workers=1) as executor:

            def on_frame():
                nonlocal tracking, stable, pending, refreshes
                if self.task.steps % 8:
                    return
                rgb, measured_flange, now = self.sample(1)
                point = tracking.track(rgb)
                stable = self.task.q()
                if pending is not None and pending.done():
                    result = pending
                    pending = None
                    try:
                        _, found_world = result.result()
                        (projected,) = self.vision.project(found_world[None], measured_flange)
                        if np.linalg.norm(projected - point) < 5.0:
                            tracking = LKTubeTracker(rgb, projected, radius=22)
                            refreshes += 1
                    except MotionError:
                        pass
                if len(frames) % 5 == 0 and pending is None:
                    pending = executor.submit(
                        self.vision.inner_rim_ellipse,
                        rgb.copy(),
                        measured_flange,
                        self.source,
                        self.source_rack[:3, :2],
                    )
                frames.append(
                    {"simulation_s": now, "pixel": point.tolist(), "joints_rad": stable.tolist(),
                     "leg_goal_flange_z_mm": round(height * 1000)}
                )

            for height in (0.223, 0.193):
                goal = self.model.solve(self.coarse_flange(self.source, height), self.vertical, stable)
                try:
                    self.move_j(goal, 20, during=on_frame if tracking is not None else None)
                except MotionError as error:
                    if "LK" not in str(error) and "tracked tube" not in str(error):
                        raise
                    self.move_j(stable, 20)
                    tracking = reset_tracker()
                    pending = None
                    self.move_j(goal, 20, during=on_frame)
                    self.report["vision"].setdefault("lk_recovered", []).append(str(error))
                if height == 0.223:
                    stable = self.task.q()
                    tracking = reset_tracker()
                    pending = None
        self.report["vision"]["lk_redetection_accepted"] = refreshes

    def align_source(self):
        def feature(image, flange):
            result, _ = self.vision.inner_rim_ellipse(image, flange, self.source, self.source_rack[:3, :2])
            return result

        self.align_pixels("source_gap30", feature, SOURCE_TEACH_PX, 3.0, 2)
        self.task.set_gap(0.013)
        self.align_pixels("source_gap13", feature, SOURCE_TEACH_PX, 3.0, 2)
        self.report["inspection"]["source"] = {"slot": self.source_slot, "occupied": True}

    def grasp_and_lift(self, grip=None):
        self.contacts.mode = "grasp"
        where = self.height(self.flange()[:3, 3], 0.177)
        self.move_l(where, self.vertical, touch=True)
        # The opening is defined at the CAD tip, ahead of the contact section
        # that held the vial in the measured grasp. Register the close command
        # to that section while keeping the inspection and release gaps intact.
        cad_gap = GRASP_COMMAND_GAP_M - GRASP_CAD_GAP_OFFSET_M
        self.task.set_gap(cad_gap, touch=True)
        self.task.set_pad_effort(GRASP_EFFORT_N / 2)
        self.task.hold(0.35)
        feedback = self.task.jaws()
        self.task.hold(0.16)
        if grip is None:
            confirmed = len(self.contacts.touched_jaws) == 2
        else:
            sample = self.insertion_feedback()
            self.report["gripper"]["grasp_feedback"] = asdict(sample)
            confirmed = grip.held(sample) is True
        if not confirmed or np.max(np.abs(feedback - self.task.jaws())) > 0.0004:
            raise MotionError("V4 simulated gripper failed the stable bilateral contact gate.")
        self.contacts.mode = "hold"
        flange_before = self.task.flange()[:3, 3]
        before = self.task.tube_poses()[self.source_path][2, 3]
        self.task.held = self.task.current_payload()
        self.move_l(self.height(self.flange()[:3, 3], 0.227), self.vertical)
        raise_m = self.task.tube_poses()[self.source_path][2, 3] - before
        self.report["gripper"].update(
            close_target_mm=GRASP_COMMAND_GAP_M * 1000,
            simulated_close_target_mm=cad_gap * 1000,
            effort_command_N=GRASP_EFFORT_N,
            measured_sliders_m=self.task.jaws().tolist(),
            measured_lift_m=float(raise_m),
        )
        if grip is None and raise_m < 0.047:
            raise MotionError("V4 tube did not follow the 50 mm vertical lift.")
        self.task.observe_tubes()
        self.task.held = self.task.current_payload()
        if grip is not None:
            from station_skills import LiftCheck

            measured_lift = (self.task.flange()[:3, 3] - flange_before) @ self.world_from_base[:3, 2]
            return LiftCheck(float(measured_lift), grip.held(self.insertion_feedback()) is True)

    def commit_scan(self, code):
        if code != self.expected_qr:
            raise MotionError("The simulated scanner submitted a code for another tube.")
        self.task.scan_code = code
        self.task.scan_time = datetime.now(timezone.utc).isoformat()
        with sqlite3.connect(self.output / "inventory.sqlite") as db:
            db.execute(
                "CREATE TABLE moves (run_id TEXT PRIMARY KEY, qr TEXT NOT NULL, source TEXT NOT NULL, "
                "destination TEXT NOT NULL, scanned_utc TEXT NOT NULL, state TEXT NOT NULL)"
            )
            db.execute(
                "INSERT INTO moves VALUES (?, ?, ?, ?, ?, ?)",
                (self.output.name, code, self.source_slot, self.dest_slot, self.task.scan_time, "scanned"),
            )
        self.report["inventory_scan"] = {
            "database": "inventory.sqlite",
            "state": "scanned",
            "submission": "virtual keyboard wedge with Enter",
            "code": code,
        }

    def wedge_key(self, key):
        if key not in {"\r", "\n"}:
            self.scanner_buffer += key
            return False
        code, self.scanner_buffer = self.scanner_buffer, ""
        if code != self.expected_qr:
            return False
        self.commit_scan(code)
        return True

    def fitted_scan_pose(self):
        archived = self.model.flange(SCANNER_JOINTS)
        tilt = self.args.scanner_down_tilt_deg
        if not np.isfinite(tilt) or not 0.0 <= tilt <= 75.0:
            raise ValueError("The scanner tilt correction must lie between 0 and 75 degrees.")
        attitude = archived[:3, :3]
        if tilt:
            pitch_axis = np.cross(attitude[:, 2], -self.world_from_base[:3, 2])
            pitch_axis /= np.linalg.norm(pitch_axis)
            attitude = Rotation.from_rotvec(np.deg2rad(tilt) * pitch_axis).as_matrix() @ attitude
        local_band = self.task.held[:3, 3] + 0.0172 * self.task.held[:3, 2]
        camera = np.linalg.inv(self.scanner_from_world)
        failures = []
        for distance, rise in ((self.scan_distance + 0.025, 0.012), (0.106, 0.012), (0.125, 0.012),
                               (0.106, 0.020), (0.125, 0.020)):
            aimed = apply(camera, np.array([0.0, rise, -distance]))
            requested = aimed - attitude @ local_band
            try:
                start = self.model.solve(requested, attitude, SCANNER_JOINTS)
                self.planner.joint(self.task.q(), start, self.task.jaws(), holding=self.task.held)
                a, b = start.copy(), start.copy()
                a[5], b[5] = -2.7, 2.7
                self.planner.joint(a, b, self.task.jaws(), holding=self.task.held)
            except MotionError as error:
                failures.append(str(error))
                continue
            self.report["scan"]["pose_calibration"] = {
                "basis": "recorded wrist direction and simulated scanner working distance",
                "fixed_joints_1_to_5_rad": start[:5].tolist(),
                "flange_offset_from_recorded_pose_mm": ((requested - archived[:3, 3]) * 1000).tolist(),
                "downward_tilt_from_recorded_pose_deg": tilt,
                "reading_distance_mm": distance * 1000,
                "scan_band_offset_in_reader_mm": [0.0, rise * 1000],
            }
            return start
        raise MotionError("No fixed-J1–J5 scanner pose admits the requested J6 sweep. " + failures[-1])

    def scan(self):
        self.move_j(self.observe1)
        self.task.held = self.task.current_payload()
        self.move_j(self.fitted_scan_pose(), 30)
        self.task.held = self.task.current_payload()
        scanner = self.camera_factory(self.qr.SCANNER_CAMERA, self.scan_resolution)
        self.cameras.append(scanner)
        self.task.scan_frame = scanner.capture(16)
        cv2.imwrite(str(self.output / "scanner_first_frame.png"), self.task.scan_frame)
        self.task.live_scanner = scanner
        self.task.scanner_grip_check = True
        decode = cv2.QRCodeDetector()
        start = self.task.steps
        scan_samples = self.report["scan"].setdefault("continuous_samples", [])
        fixed = self.task.q()
        self.scan_entry = fixed.copy()

        def read():
            if self.task.steps % 16:
                return False
            rgb = scanner.capture(1)
            self.task.scan_frame = rgb
            measured = self.task.q()
            self.planner.collision.require_clear(
                measured, self.task.jaws(), holding=self.task.current_payload()
            )
            code = self.qr.decode_frame(cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB), decode, self.scan_contrast)
            scan_samples.append(
                {
                    "elapsed_s": (self.task.steps - start) * self.dt,
                    "j6_rad": float(measured[5]),
                    "joints_1_to_5_max_drift_rad": float(np.max(np.abs(measured[:5] - fixed[:5]))),
                    "decoded": code,
                }
            )
            self.task.scan_attempt = {
                "number": len(scan_samples),
                "yaw_deg": float(np.degrees(measured[5])),
                "status": "Read" if code else "Searching",
            }
            if code:
                submitted = False
                for key in code + "\r":
                    submitted = self.wedge_key(key)
                if submitted:
                    cv2.imwrite(str(self.output / "scanner_read.png"), rgb)
                    return True
            return False

        # Precheck the path with the first five joints fixed. No wrist flips or recentering occur in the sweep.
        for endpoint in (2.7, -2.7, 2.7, -2.7, 2.7):
            current = self.task.q()
            finish = fixed.copy()
            finish[5] = endpoint
            self.planner.joint(current, finish, self.task.jaws(), holding=self.task.held)
            distance = endpoint - current[5]
            schedule = ramped_path_times(abs(distance) / 0.54, self.dt, 0.18)
            angles = current[5] + np.sign(distance) * 0.54 * schedule
            for j6, speed in zip(angles[1:], np.diff(angles) / self.dt):
                demand = fixed.copy()
                demand[5] = j6
                velocity = np.zeros(6)
                velocity[5] = speed
                self.robot.set_joint_position_targets(demand[None], joint_indices=self.task.arm)
                self.robot.set_joint_velocity_targets(velocity[None], joint_indices=self.task.arm)
                self.task.advance(demand)
                if read():
                    stopped = self.task.q()
                    self.robot.set_joint_position_targets(stopped[None], joint_indices=self.task.arm)
                    self.robot.set_joint_velocity_targets(np.zeros((1, 6)), joint_indices=self.task.arm)
                    self.task.hold(0.20, stopped)
                    self.task.held = self.task.current_payload()
                    self.task.live_scanner = None
                    scanner.product.hydra_texture.set_updates_enabled(False)
                    return
                if (self.task.steps - start) * self.dt >= 90:
                    raise MotionError("The 90-second simulated scan budget expired.")
        raise MotionError("No matching QR was decoded in two checked J6 sweeps.")

    def return_from_reader(self):
        current = self.task.q()
        opening = self.task.jaws()
        saved = self.task.held
        if abs(current[5] - self.scan_entry[5]) > 0.30:
            try:
                unwind = self.planner.joint(current, self.scan_entry, opening, holding=saved)
                self.planner.joint(self.scan_entry, self.observe1, opening, holding=saved)
            except MotionError:
                pass
            else:
                self.task.drive(unwind, percent=30)
                self.task.held = self.task.current_payload()
                self.move_j(self.observe1)
                self.report["scan"]["exit_path"] = "restore the checked transport attitude after stopping the scan"
                return
        try:
            direct = self.planner.joint(current, self.observe1, opening, holding=saved)
        except MotionError as blocked:
            failure = blocked
        else:
            self.task.drive(direct, percent=30)
            self.report["scan"]["exit_path"] = "direct checked MoveJ to observation 1"
            return
        flange = self.flange()
        away = -np.linalg.inv(self.scanner_from_world)[:3, 2]
        candidates = ((.035, .012), (.055, .020), (.075, .030), (.055, .045), (0., 0.))
        for distance, rise in candidates:
            try:
                if distance:
                    point = flange[:3, 3] + distance * away + np.array([0., 0., rise])
                    waypoint = self.model.solve(point, flange[:3, :3], current)
                else:
                    waypoint = self.scan_entry
                retreat = self.planner.joint(current, waypoint, opening, holding=saved)
                self.planner.joint(waypoint, self.observe1, opening, holding=saved)
            except MotionError as blocked:
                failure = blocked
                continue
            self.task.drive(retreat, percent=30)
            self.task.held = self.task.current_payload()
            self.move_j(self.observe1)
            self.report["scan"]["exit_path"] = {
                "waypoint_joints_rad": waypoint.tolist(),
                "retreat_from_reader_mm": 1000 * distance,
                "rise_mm": 1000 * rise,
            }
            return
        raise failure

    def place(self):
        if "inventory_scan" not in self.report:
            raise MotionError("V4 placement requires the committed scanner transaction.")
        self.return_from_reader()
        self.task.held = self.task.current_payload()
        self.task.scanner_grip_check = False
        # Scanning can shift the held vial relative to the taught empty-jaw placement pose.
        aligned, _ = self.align_held_destination(self.destination, self.destination_rack[:3, :2], .193)
        vial_pose = self.task.tube_poses()[self.source_path]
        vial_axis = vial_pose[:3, 2]
        tilt = float(np.degrees(np.arccos(np.clip(vial_axis @ self.world_from_base[:3, 2], -1., 1.))))
        self.report["gripper"]["vial_tilt_before_insertion_deg"] = tilt
        self.report["gripper"]["vial_world_pose_before_insertion"] = vial_pose.tolist()
        self.task.held = self.task.current_payload()
        self.task.state = State.INSERT
        place_vial(self, aligned, legacy_press=True)
        self.move_j(self.observe1)

    def insertion_mode(self, mode):
        self.contacts.mode = mode

    def insertion_feedback(self):
        return self.task.insertion_feedback()

    def stop_descent(self):
        self.task.stop_arm()

    def release_vial(self):
        release_gap = .030
        self.task.check_gap(self.task.q(), self.task.jaws(), self.model.opening(release_gap), touch=True)
        self.task.held = None
        self.task.set_pad_effort(0.0)
        self.task.observe_tubes()
        self.task.set_gap(release_gap, touch=True)
        self.task.hold(0.36)
        self.task.observe_tubes()

    def close_empty_gripper(self):
        self.task.set_gap(0.0)

    def settle(self, seconds):
        self.task.hold(seconds)

    def verify(self):
        image, flange, stamp = self.sample(10)
        self.save_feedback_image("observation_1_after.png", image, flange, stamp)
        frame, rms = self.vision.acquire_rack(image, flange, (4, 3))
        occupancy = self.vision.inspect_both(image, flange, frame)
        self.report["vision"]["destination_after"] = occupancy[self.dest_slot]
        self.report["vision"]["recheck_joint_marker_rms_px"] = rms
        if occupancy[self.dest_slot]["state"] != "occupied" or occupancy[self.dest_slot]["review"]:
            raise MotionError("V4 visual verification did not return an unambiguous occupied destination.")
        self.task.verify()
        with sqlite3.connect(self.output / "inventory.sqlite") as db:
            db.execute("UPDATE moves SET state='placed_verified' WHERE run_id=?", (self.output.name,))
        self.report["inventory_update"] = {
            "database": "inventory.sqlite",
            "state": "placed_verified",
            "qr_code": self.task.scan_code,
        }

    def run(self):
        phases = [
            (State.MOVE_TO_OBSERVATION, self.first_observation),
            (State.ALIGN_PLACE, self.align_destination),
            (State.APPROACH_PICK, self.source_approach),
            (State.ALIGN_PICK, self.align_source),
            (State.LIFT, self.grasp_and_lift),
            (State.SCAN, self.scan),
            (State.INSERT, self.place),
            (State.VERIFY, self.verify),
        ]
        try:
            for phase, command in phases:
                self.advance_state(phase, command)
        finally:
            (self.output / "synchronized_d435_frames.json").write_text(
                json.dumps(self.capture_trace, indent=2) + "\n"
            )
