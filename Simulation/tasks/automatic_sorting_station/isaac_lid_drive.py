"""Native Piper-X lid motion commanded from the shared controller's D435 observations."""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np

from box_grip_plan import arm_home, finger_points_in_flange
from cooperative_scene import HINGE, LID
from lid_sweep import PUSH_GAP_M, READY_CLEARANCE_M, lid_rotation, lid_target
from motion import CollisionScene, MotionError, Planner, apply, transform
from run import State, ramped_path_times


NEAR_SEAT_RELEASE_DEG = 3.0


@dataclass(frozen=True)
class PushPoint:
    angle_deg: float
    flange: np.ndarray
    outward: np.ndarray
    lid: np.ndarray
    body: np.ndarray


class LidSweepMotion:
    """Register the commissioned top-face trajectory to the observed box and its hinge."""

    def __init__(self, stage, robot, params):
        self.open_stop_deg = params["initial_open_deg"]
        self.reference_body = np.asarray(params["dock_box_frame_world"])
        self.reference_closed_lid = np.asarray(params["world_from_closed_lid"])
        self.pivot = np.asarray(params["world_hinge_pivot_m"])
        self.home = arm_home(stage, robot.root)
        self.fingertips = finger_points_in_flange(stage, robot, self.home, PUSH_GAP_M)
        self.candidate = json.loads(Path(__file__).with_name("cooperative_table_plan.json").read_text())["lid_sweep"][0]
        self.contact = np.asarray(self.candidate["contact_closed_world_m"]) + [
            0., 0., params.get("optical_plate_height_offset_m", 0.)]

    def arc(self, world_from_body, start_deg, goal_deg):
        adjustment = world_from_body @ np.linalg.inv(self.reference_body)
        angle = start_deg
        while True:
            position, attitude, outward = lid_target(
                angle, self.open_stop_deg, self.pivot, self.contact, self.candidate["pitch_closed_open_deg"],
                self.candidate["jaw_direction_x"], self.fingertips,
            )
            rotation = lid_rotation(angle)
            shift = self.pivot - rotation @ self.pivot
            yield PushPoint(angle, adjustment @ transform(attitude, position), adjustment[:3, :3] @ outward,
                            adjustment @ transform(rotation, shift) @ self.reference_closed_lid, world_from_body)
            if angle <= goal_deg:
                break
            progress = np.clip(1.0 - angle / self.open_stop_deg, 0.0, 1.0)
            brake = np.clip(angle / 13.0, 0.0, 1.0)
            rate = (12.0 + 15.0 * np.sin(np.pi * progress)) * (0.35 + 0.65 * brake)
            angle = max(goal_deg, angle - rate / 40.0)


class IsaacArm:
    def __init__(self, sequence, actuator, robot):
        self.sequence = sequence
        self.actuator = actuator
        self.robot = robot
        names = list(actuator.dof_names)
        self.axes = np.array([names.index(name) for name in robot.arm_names], dtype=np.int32)
        self.sliders = np.array([names.index(name) for name in ("gripper", "gripper_joint1", "gripper_joint2")],
                                dtype=np.int32)
        self.dt = sequence.dt
        self.clock = sequence.task
        self.contacts = sequence.contacts

    def settle(self, seconds):
        self.clock.hold(seconds)

    def q(self):
        return self.actuator.get_joint_positions()[0, self.axes].astype(float)

    def gap(self):
        return self.actuator.get_joint_positions()[0, self.sliders].astype(float)

    def command(self, q, velocity):
        self.actuator.set_joint_position_targets(q[None], joint_indices=self.axes)
        self.actuator.set_joint_velocity_targets(velocity[None], joint_indices=self.axes)

    def stop_arms(self):
        self.command(self.q(), np.zeros(6))
        self.clock.stop_arm()

    def run_path(self, nodes, speed, settle=.10):
        lengths = np.max(np.abs(np.diff(nodes, axis=0)), axis=1)
        knots = np.r_[0., np.cumsum(np.maximum(lengths / speed, self.dt))]
        t = ramped_path_times(knots[-1], self.dt, .24)
        targets = np.column_stack([np.interp(t, knots, values) for values in nodes.T])
        for q, dq in zip(targets[1:], np.diff(targets, axis=0) / self.dt):
            self.command(q, dq)
            self.clock.advance()
        self.command(targets[-1], np.zeros(6))
        self.settle(settle)

    def set_gap(self, planner, gap=PUSH_GAP_M, **contact):
        start = self.gap()[0]
        q = self.q()
        for width in np.linspace(start, gap, 17):
            planner.collision.require_clear(q, width, **contact)
        for width in np.linspace(start, gap, round(.55 / self.dt)):
            self.actuator.set_joint_position_targets(np.array([[width]]), joint_indices=self.sliders[:1])
            self.clock.advance()
        self.settle(.25)

    @staticmethod
    def update_obstacles(collision, frames):
        for index, (shape, *_) in enumerate(collision.fixture):
            if shape.owner in frames:
                part = collision.placed(shape, frames[shape.owner])
                collision.fixture[index] = collision.obstacles[index] = part
                collision.bounds_min[index], collision.bounds_max[index] = part[2:]


class IsaacLidDrive(IsaacArm):
    def __init__(self, sequence, actuator, robot, params):
        super().__init__(sequence, actuator, robot)
        self.params = params
        self.motion = LidSweepMotion(sequence.stage, robot, params)
        self.closed_view_body = None

    def box_keyframes(self, phase, *, move_to_observation):
        if move_to_observation and self.closed_view_body is not None:
            self.view_closed_lid()
        first = self.sequence.keyframe()
        self.settle(.20)
        return {"YellowBox": (first, self.sequence.keyframe())}

    def view_closed_lid(self):
        # The closed cover occludes the body tag in the overhead vial survey.
        look = apply(self.closed_view_body, np.array([.0625, .0625, .001]))
        eye = look + np.array([0., -.21, .20])
        forward = look - eye
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0., 0., 1.])
        right /= np.linalg.norm(right)
        optical = transform(np.column_stack((right, np.cross(forward, right), forward)), eye)
        flange = optical @ np.linalg.inv(self.sequence.vision.flange_from_camera)
        q = self.sequence.model.solve(flange[:3, 3], flange[:3, :3], self.clock.q())
        self.sequence.move_j(q)
        self.closed_view_body = None

    def approach(self, planner, point):
        self.set_gap(planner)
        start, opening = self.q(), self.gap()
        rotation = point.flange[:3, :3]
        ready_at = point.flange[:3, 3] + READY_CLEARANCE_M * point.outward
        seed = np.asarray(self.motion.candidate["approach_joints_rad"][-1])
        ready = self.robot.solve(ready_at, rotation, seed)
        for offset in ((0., 0., 0.), (-.035, .05, .075), (-.065, .05, .10), (0., .075, .09)):
            try:
                via = self.robot.solve(ready_at + offset, rotation, ready) if any(offset) else start
                from_start = planner.joint(start, via, opening)
                to_ready = planner.joint(via, ready, opening)
            except MotionError as error:
                last_error = error
                continue
            if any(offset):
                self.run_path(from_start, .40)
            self.run_path(to_ready, .40)
            return
        raise last_error

    def press_lid(self, planner, points, report):
        first = points[0]
        for clearance in np.linspace(.003, -.0019, 18):
            position = first.flange[:3, 3] + clearance * first.outward
            near = planner.cartesian(self.q(), position, first.flange[:3, :3], self.gap(),
                                     fine=True, fingers_touch=True)
            self.run_path(near, .17, settle=.022)
            if self.contacts.lid_feedback() >= .014:
                break
        else:
            raise MotionError("The approach did not establish measured fingertip force on the lid.")

        self.clock.state = State.CLOSE_LID
        damper = self.sequence.stage.GetAttributeAtPath(HINGE + ".drive:angular:physics:damping")
        damping_at_open = self.params["passive_hinge_damping"]
        current = self.q()
        compression = float(np.clip(-clearance, .0001, .0011))
        control_ticks = 6
        peak = longest_gap = force_gap = 0.
        seat_ticks = 0
        released_near_seat = False
        for point in points:
            brake = np.clip(point.angle_deg / 13.0, 0.0, 1.0)
            cushion = 1.0 - np.clip(point.angle_deg / 22.0, 0.0, 1.0)
            damper.Set(float(damping_at_open + .014 * cushion**2))
            force = self.contacts.lid_feedback()
            force_target = .07 + .18 * brake
            compression = float(np.clip(compression + np.clip((force_target - force) * .00016, -.00014, .00009),
                                        -.00032, .0001 + .001 * brake))
            goal = self.robot.solve(point.flange[:3, 3] - compression * point.outward, point.flange[:3, :3], current)
            self.update_obstacles(planner.collision, {LID: point.lid})
            planner.collision.require_clear(goal, self.gap(), fingers_touch=True)
            velocity = (goal - current) / (control_ticks * self.dt)
            if np.max(np.abs(velocity)) > 1.8:
                raise MotionError("The opposing wrist cannot follow the lid within its calibrated speed limit.")
            for tick in range(1, control_ticks + 1):
                self.command(current + (goal - current) * (tick / control_ticks), velocity)
                self.clock.advance()
                force = self.contacts.lid_force
                peak = max(peak, force)
                force_gap = 0. if force >= .008 else force_gap + self.dt
                longest_gap = max(longest_gap, force_gap)
                if force_gap > .18:
                    if point.angle_deg > NEAR_SEAT_RELEASE_DEG:
                        raise MotionError(f"Fingertip force was lost near the {point.angle_deg:.2f}° lid reference.")
                    # Near the seat the lid can reach its stop ahead of the finger.
                    # Retract here and leave the measured angle check to the D435.
                    released_near_seat = True
                    break
                seat_ticks = seat_ticks + 1 if point.angle_deg <= .08 and force >= .025 else 0
            if released_near_seat:
                current = self.q()
                break
            current = goal
        if not released_near_seat:
            for _ in range(round(.20 / self.dt)):
                self.command(current, np.zeros(6))
                self.clock.advance()
                seat_ticks = seat_ticks + 1 if self.contacts.lid_force >= .025 else 0
                if seat_ticks >= 4:
                    break
            else:
                raise MotionError("Fingertip force did not settle at the closed lid reference.")
        self.command(current, np.zeros(6))
        report.update(peak_fingertip_force_N=peak, longest_force_gap_s=longest_gap,
                      seated_contact_force_N=self.contacts.lid_force, released_near_seat=released_near_seat,
                      last_reference_angle_deg=point.angle_deg)

        position = point.flange[:3, 3] + .040 * point.outward
        retreat = planner.cartesian(self.q(), position, point.flange[:3, :3], self.gap(), fine=True, fingers_touch=True)
        self.run_path(retreat, .35, settle=.22)

    def follow_lid_arc(self, poses, *, opening):
        if opening:
            raise MotionError("The native opening drive is awaiting commissioning.")
        planner = Planner(self.robot, CollisionScene(self.sequence.stage, self.robot, source=LID, source_floor=""))
        points = tuple(poses)
        self.update_obstacles(planner.collision, {LID: points[0].lid})
        report = self.sequence.report["lid_drive"] = {"initial_d435_angle_deg": points[0].angle_deg}
        parked = self.q()
        self.clock.state = State.CLOSE_LID
        self.contacts.lid_history.clear()
        self.contacts.lid_mode = "approach"
        try:
            self.approach(planner, points[0])
            self.contacts.lid_mode = "press"
            self.press_lid(planner, points, report)
            self.update_obstacles(planner.collision, {LID: points[-1].lid})
            self.contacts.lid_mode = "approach"
            self.run_path(planner.joint(self.q(), parked, self.gap()), .48)
        except Exception:
            self.stop_arms()
            raise
        finally:
            self.contacts.lid_mode = None
        frames = {LID: points[-1].lid}
        frames.update(self.robot.bodies(self.q(), self.gap()))
        self.update_obstacles(self.sequence.planner.collision, frames)
        self.closed_view_body = points[0].body
