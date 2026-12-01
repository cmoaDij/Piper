"""Shared box skill execution using D435 images and measured actuator feedback."""

from dataclasses import dataclass, replace
from time import monotonic
from typing import Protocol

import numpy as np
from scipy.spatial.transform import Rotation

from grip_residual import MAX_SAMPLE_INTERVAL_S, SlipSample
from station_geometry import apply, transform
from station_skills import CarryCheck, Observation, Phase, StationError
from station_vision import Keyframe, oldest_capture_time


@dataclass(frozen=True)
class HingeMotion:
    pivot_body_m: np.ndarray
    opening_axis_body: np.ndarray
    closed_flange_in_body: np.ndarray
    open_stop_deg: float
    arc_step_deg: float

    def __post_init__(self):
        if (not np.isfinite((self.open_stop_deg, self.arc_step_deg)).all()
                or not 0 < self.arc_step_deg <= self.open_stop_deg < 180
                or np.shape(self.pivot_body_m) != (3,) or np.shape(self.opening_axis_body) != (3,)
                or np.shape(self.closed_flange_in_body) != (4, 4)
                or not np.isfinite(self.pivot_body_m).all() or not np.isfinite(self.closed_flange_in_body).all()
                or not .99 <= np.linalg.norm(self.opening_axis_body) <= 1.01):
            raise ValueError("Invalid hinge motion calibration.")

    def arc(self, world_from_body, start_deg, goal_deg):
        count = max(2, int(np.ceil(abs(goal_deg - start_deg) / self.arc_step_deg)) + 1)
        axis = self.opening_axis_body / np.linalg.norm(self.opening_axis_body)
        angles = np.deg2rad(np.linspace(start_deg, goal_deg, count))
        for angle in angles:
            rotation = Rotation.from_rotvec(angle * axis).as_matrix()
            shift = self.pivot_body_m - rotation @ self.pivot_body_m
            yield world_from_body @ transform(rotation, shift) @ self.closed_flange_in_body


@dataclass(frozen=True)
class BoxTelemetry:
    """Pad poses and forces, timestamped with the oldest contributing arm reading."""

    frames: tuple[Keyframe, ...]
    world_from_grippers: tuple[np.ndarray, np.ndarray]
    grip_force_n: tuple[float, float]
    jaw_gap_m: tuple[float, float]
    arm_supported_load_n: float
    arm_sampled_at: float | None = None
    arm_vertical_forces_n: tuple[float, float] | None = None

    @property
    def residual_vertical_load_n(self):
        if self.arm_vertical_forces_n is None:
            return abs(self.arm_supported_load_n)
        return sum(abs(force) for force in self.arm_vertical_forces_n)


class BoxDrive(Protocol):
    def box_keyframes(self, phase: Phase, *, move_to_observation: bool) -> dict[str | None, tuple]:
        """Return settled D435 pairs keyed by the observed box, with None for an overview."""
        ...

    def box_telemetry(self, box: str) -> BoxTelemetry: ...
    def follow_lid_arc(self, poses, *, opening: bool) -> None: ...
    def grip_opposed_sides(self, box: str, world_from_box) -> None: ...
    def lift_together(self, meters: float, *, during) -> None: ...
    def carry_together(self, world_from_box, world_from_goal, *, during) -> None: ...
    def stop_arms(self) -> None: ...
    def release_both(self) -> None: ...
    def settle(self, seconds: float) -> None: ...


@dataclass(frozen=True)
class BoxMove:
    support: object
    trial_lift_m: float
    min_grip_force_n: tuple[float, float]
    max_gap_change_m: float
    max_rotation_slip_deg: float
    min_airborne_load_n: float
    max_supported_load_n: float

    def __post_init__(self):
        limits = (*self.min_grip_force_n, self.trial_lift_m, self.max_gap_change_m, self.max_rotation_slip_deg,
                  self.min_airborne_load_n, self.max_supported_load_n)
        if (not np.isfinite(limits).all() or min(limits) <= 0 or len(self.min_grip_force_n) != 2
                or self.max_supported_load_n >= self.min_airborne_load_n):
            raise ValueError("Invalid opposed-grip and support calibration.")


class BoxStation:
    def __init__(self, vial_station, drive, vision, job, acceptance, hinge, moves, *, clock=monotonic,
                 motion_sample_max_age_s=None, grip_residual=None, grip_event=None):
        if motion_sample_max_age_s is not None and (not np.isfinite(motion_sample_max_age_s)
                                                     or motion_sample_max_age_s <= 0):
            raise ValueError("The box motion feedback age must be finite and positive.")
        self.vials = vial_station
        self.pick_vial = vial_station.pick_vial
        self.place_vial = vial_station.place_vial
        self.drive = drive
        self.vision = vision
        self.job = job
        self.acceptance = acceptance
        self.hinge = hinge
        self.moves = moves
        self.clock = clock
        self.motion_sample_max_age_s = motion_sample_max_age_s
        if grip_residual is not None and not callable(getattr(drive, "set_grip_force_offset", None)):
            raise ValueError("The grip residual requires a calibrated drive force-offset interface.")
        self.grip_residual = grip_residual
        self.grip_event = grip_event
        self.serial = 0
        self.close_commanded = False

    def observe(self, phase, *, retry_alignment=False):
        if phase in {Phase.PICK, Phase.PLACE}:
            return self.vials.observe(phase, retry_alignment=retry_alignment)
        needs_seating_check = phase is Phase.CLOSE and not self.close_commanded
        try:
            vial = self.vials.observe(Phase.PLACE) if needs_seating_check else None
            started_at = self.clock()
            views = self.drive.box_keyframes(phase, move_to_observation=True)
        except StationError:
            self.drive.stop_arms()
            raise
        boxes, dock_empty = {}, None
        contents_for = self.job.new_box if phase is Phase.OPEN else None
        for target, pair in views.items():
            readings, clear = self.vision.inspect(pair, contents_for=contents_for)
            if target is None:
                dock_empty = clear
                for name, box in readings.items():
                    if name not in views:
                        boxes[name] = box
            elif target in readings:
                boxes[target] = readings[target]
        frames = tuple(frame for pair in views.values() for frame in pair)
        self.serial += 1
        observation_id = f"box_obs_{self.serial:03d}"
        jpeg = tuple(frame.jpeg() for frame in frames)
        for number, image in enumerate(jpeg, 1):
            self.vials.evidence(f"{observation_id}_{number}.jpg", image)
        self.vials.seating_frames(observation_id, frames)
        captured_at = oldest_capture_time(frames, started_at)
        if vial is not None:
            captured_at = min(captured_at, vial.captured_at)
        observation = Observation(observation_id, captured_at, jpeg, boxes=boxes, dock_empty=dock_empty,
                                  held=self.vials.grip.held(self.vials.drive.insertion_feedback()))
        if vial is not None:
            observation = replace(observation, frames_jpeg=vial.frames_jpeg + jpeg, slots=vial.slots,
                                  rack_pose_world=vial.rack_pose_world)
        return observation

    def follow_hinge(self, box, *, opening):
        phase = Phase.OPEN if opening else Phase.CLOSE
        views = self.drive.box_keyframes(phase, move_to_observation=False)
        frames = views.get(box, views.get(None, ()))
        boxes, _ = self.vision.inspect(frames)
        state = boxes.get(box)
        body = next((pose for frame in reversed(frames)
                     if (pose := self.vision.body_pose(box, frame)) is not None), None)
        if body is None or state is None or not state.stable or not state.lid_stable or state.lid_deg is None:
            raise StationError("The D435 does not confirm a stable body and hinge angle.")
        if state.location != self.job.dock:
            raise StationError("Hinge motion requires a box seated in the locating dock.")
        if opening and abs(state.lid_deg) > self.acceptance.lid_closed_deg:
            raise StationError("The lid angle changed before opening.")
        if not opening and state.lid_deg < self.acceptance.lid_open_deg:
            raise StationError("The lid angle changed before closing.")
        motion = self.hinge[box, opening]
        goal = motion.open_stop_deg if opening else 0.0
        self.drive.follow_lid_arc(tuple(motion.arc(body, state.lid_deg, goal)), opening=opening)

    def close_lid(self, box):
        self.follow_hinge(box, opening=False)
        self.close_commanded = True

    def open_lid(self, box):
        self.follow_hinge(box, opening=True)

    def move_box_bimanual(self, box, destination):
        move = self.moves[box, destination]
        calibration = self.vision.calibration[box]
        center = calibration.center_in_body

        def fresh(stamp, now):
            return (self.motion_sample_max_age_s is None or
                    (stamp is not None and 0 <= now - stamp <= self.motion_sample_max_age_s))

        def observed_body(sample, *, motion_time=None):
            frames = sample.frames if motion_time is None else tuple(
                frame for frame in sample.frames if fresh(getattr(frame, "captured_at", None), motion_time))
            estimates = [pose for frame in frames if (pose := self.vision.body_pose(box, frame)) is not None]
            if len(estimates) == 1:
                return estimates[0]
            if not estimates:
                return None
            points = center[None, :]
            if motion_time is not None:
                pads = np.asarray(sample.world_from_grippers)[:, :3, 3]
                points = np.vstack((points, apply(np.linalg.inv(estimates[0]), pads)))
            # Camera estimates may rotate differently about the observed box.
            # Compare at the load center and the measured grasp sites.
            positions = np.stack([apply(pose, points) for pose in estimates])
            attitudes = np.stack([pose[:3, :3] for pose in estimates])
            angular_disagreement = Rotation.from_matrix(attitudes[0].T @ attitudes).magnitude()
            if (np.max(np.linalg.norm(positions - positions[0], axis=2)) > self.acceptance.box_slip_m
                    or np.max(np.rad2deg(angular_disagreement)) > move.max_rotation_slip_deg):
                return None
            rotation = Rotation.from_matrix(attitudes).mean().as_matrix()
            return transform(rotation, positions[:, 0].mean(axis=0) - rotation @ center)

        start_sample = self.drive.box_telemetry(box)
        start = observed_body(start_sample)
        if start is None:
            raise StationError("The D435 does not resolve the box body for the opposed grips.")
        location = self.job.dock if box == self.job.old_box else self.job.table
        if not any(support.name == location and support.contains(start) for support in calibration.supports):
            raise StationError("The observed box left its qualified starting support.")
        peak_slip = 0.0
        residual = self.grip_residual if box == self.job.new_box else None
        carrying = False

        def read():
            for _ in range(3):
                sample = self.drive.box_telemetry(box)
                now = self.clock()
                if not fresh(sample.arm_sampled_at, now):
                    continue
                if (np.shape(sample.world_from_grippers) != (2, 4, 4)
                        or not np.isfinite(sample.world_from_grippers).all()
                        or np.shape(sample.jaw_gap_m) != (2,) or not np.isfinite(sample.jaw_gap_m).all()
                        or not np.isfinite(sample.arm_supported_load_n)):
                    break
                forces = sample.arm_vertical_forces_n
                if forces is not None and (np.shape(forces) != (2,) or not np.isfinite(forces).all()):
                    break
                if not all(np.isfinite(force) and force >= threshold
                           for force, threshold in zip(sample.grip_force_n, move.min_grip_force_n, strict=True)):
                    raise StationError("The opposed grip force fell below the calibrated limit.")
                pose = observed_body(sample, motion_time=now)
                if pose is not None:
                    return pose, sample
            raise StationError("Box tracking became stale or uncertain while the two grippers were closed.")

        try:
            if residual is not None:
                residual.reset()
                self.drive.set_grip_force_offset(0.)
            self.drive.grip_opposed_sides(box, start)
            initial, grasped = read()
            box_from_world = np.linalg.inv(initial)
            contact_points = [apply(box_from_world, gripper[:3, 3]) for gripper in grasped.world_from_grippers]
            local_rotations = [gripper[:3, :3].T @ initial[:3, :3] for gripper in grasped.world_from_grippers]

            def track():
                nonlocal peak_slip
                measured, sample = read()
                displacement = np.stack([gripper[:3, 3] - apply(measured, point)
                                         for point, gripper in zip(contact_points, sample.world_from_grippers,
                                                                   strict=True)])
                slip = float(np.max(np.linalg.norm(displacement, axis=1)))
                rotations = Rotation.from_matrix(np.stack([
                    measured[:3, :3].T @ gripper[:3, :3] @ orientation
                    for gripper, orientation in zip(sample.world_from_grippers, local_rotations, strict=True)
                ]))
                rotation_slip = np.max(np.rad2deg(rotations.magnitude()))
                peak_slip = max(peak_slip, slip)
                if slip > self.acceptance.box_slip_m or rotation_slip > move.max_rotation_slip_deg:
                    raise StationError(
                        f"The carried box slipped {slip * 1000:.2f} mm / {rotation_slip:.2f}° in the opposed grippers."
                    )
                gap_change = np.max(np.abs(np.subtract(grasped.jaw_gap_m, sample.jaw_gap_m)))
                if gap_change > move.max_gap_change_m:
                    raise StationError(
                        f"The opposed jaw gap changed {gap_change * 1000:.2f} mm "
                        f"(limit {move.max_gap_change_m * 1000:.2f} mm)."
                    )
                if residual is not None and carrying:
                    now = self.clock()
                    stamps = (sample.arm_sampled_at, *(getattr(frame, "captured_at", None) for frame in sample.frames))
                    if all(stamp is not None and 0. <= now - stamp <= MAX_SAMPLE_INTERVAL_S for stamp in stamps):
                        observation = SlipSample(sample.arm_sampled_at, float(1000. * displacement[:, 2].mean()),
                                                 1000. * slip, sample.arm_supported_load_n, sample.grip_force_n,
                                                 gap_change, rotation_slip)
                        offset = residual.update(observation, slip_limit_mm=1000. * self.acceptance.box_slip_m,
                                                 rotation_limit_deg=move.max_rotation_slip_deg,
                                                 gap_limit_m=move.max_gap_change_m,
                                                 min_airborne_load_n=move.min_airborne_load_n)
                        self.drive.set_grip_force_offset(offset)
                        if self.grip_event is not None:
                            self.grip_event(observation, residual.rate.mm_s, offset)
                    else:
                        residual.reset()
                        self.drive.set_grip_force_offset(0.)
                return measured, sample

            def track_for_drive():
                measured, sample = track()
                return measured, sample.arm_supported_load_n

            self.drive.lift_together(move.trial_lift_m, during=track_for_drive)
            lifted, lift_sample = track()
            rise = float(lifted[2, 3] - start[2, 3])
            if rise < self.acceptance.box_lift_m or not lift_sample.arm_supported_load_n >= move.min_airborne_load_n:
                raise StationError("The D435 did not confirm that the trial lift cleared the source.")
            carrying = True
            self.drive.carry_together(lifted, move.support.world_from_body, during=track_for_drive)
            carrying = False
            if residual is not None:
                self.drive.set_grip_force_offset(0.)
            self.release_supported(move, track=track)
        except Exception:
            self.drive.stop_arms()
            raise
        finally:
            if residual is not None:
                residual.reset()
                self.drive.set_grip_force_offset(0.)
        return CarryCheck(rise, peak_slip, True, True)

    def release_supported(self, move, *, track):
        first, first_sample = track()
        self.drive.settle(.25)
        final, final_sample = track()
        if not (move.support.contains(first) and move.support.contains(final)
                and np.linalg.norm(final[:3, 3] - first[:3, 3]) <= .001
                and first_sample.residual_vertical_load_n <= move.max_supported_load_n
                and final_sample.residual_vertical_load_n <= move.max_supported_load_n):
            raise StationError("The box did not settle onto the destination support before release.")
        self.drive.release_both()
