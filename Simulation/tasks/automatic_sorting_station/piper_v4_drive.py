"""Operator-side V4 drive adapter for the shared D435 and placement controller."""

from dataclasses import dataclass
from time import monotonic
from typing import Callable, Protocol

import numpy as np

from place_vial import Feedback, align_vial_bottom, place_vial
from real_visual import SOURCE_TEACH_PX
from station_geometry import MotionError, apply
from station_skills import LiftCheck
from station_vision import Keyframe, inspect_held_opening
from vision import slot_center


@dataclass(frozen=True)
class ArmSample:
    feedback: Feedback
    joints_rad: np.ndarray
    received_at: float


@dataclass(frozen=True)
class RgbdCapture:
    """Aligned D435 exposure and its encoder sample on the station monotonic clock."""

    bgr: np.ndarray
    depth_m: np.ndarray
    arm: ArmSample
    captured_at: float


class PiperIO(Protocol):
    """The deployed V4 servo and camera transport. Motion and sample callbacks are synchronous."""

    def arm_sample(self) -> ArmSample: ...
    def forward_kinematics(self, joints_rad: np.ndarray) -> np.ndarray: ...
    def synchronized_rgbd(self) -> RgbdCapture | tuple[np.ndarray, np.ndarray, ArmSample]: ...
    def move_joints(self, joints_rad, *, speed_percent: int) -> None: ...
    def move_pose(self, xyz, attitude, *, speed_percent: int) -> None: ...
    def move_linear(self, xyz, attitude, *, speed_m_s: float, touch: bool,
                    on_sample: Callable[[ArmSample], None] | None) -> None:
        """Deliver live feedback as the motion advances and honor an immediate stop from the callback."""
        ...
    def set_jaws(self, gap_m: float, *, force_n: float | None) -> None: ...
    def hold(self, seconds: float) -> None: ...
    def stop_arm_hold_jaws(self) -> None: ...


@dataclass(frozen=True)
class V4Calibration:
    world_from_base: np.ndarray
    vertical_world: np.ndarray
    flange_to_vial_m: np.ndarray
    survey_joints_rad: np.ndarray
    source_view_joints_rad: np.ndarray
    rack_plane_z_m: float
    grip_force_n: float
    travel_speed_m_s: float
    sample_max_age_s: float
    vial_radius_m: float
    rgbd_encoder_max_skew_s: float | None = None

    def __post_init__(self):
        intervals = [self.sample_max_age_s]
        if self.rgbd_encoder_max_skew_s is not None:
            intervals.append(self.rgbd_encoder_max_skew_s)
        if not np.isfinite(intervals).all() or min(intervals) <= 0.:
            raise ValueError("Piper feedback timing limits must be finite and positive.")


class PiperV4Drive:
    """Bind the local station skills to an operator's commissioned V4 transport."""

    def __init__(self, io: PiperIO, calibration: V4Calibration, vision, source_slot, *, clock=monotonic):
        self.io = io
        self.calibration = calibration
        self.vision = vision
        self.source_box, self.source_name = source_slot.split("/")
        self.world_from_base = calibration.world_from_base
        self.base_from_world = np.linalg.inv(self.world_from_base)
        self.vertical = calibration.vertical_world
        self.guarded_sample = None
        self.clock = clock

    def checked(self, sample):
        age = self.clock() - sample.received_at
        if (not 0 <= age <= self.calibration.sample_max_age_s
                or np.shape(sample.joints_rad) != (6,) or not np.isfinite(sample.joints_rad).all()):
            raise MotionError("The V4 encoder sample is stale or invalid.")
        return sample

    def observation_pose(self):
        self.io.move_joints(self.calibration.survey_joints_rad, speed_percent=30)

    def keyframe(self):
        capture = self.io.synchronized_rgbd()
        if not isinstance(capture, RgbdCapture):
            # A legacy transport supplies an exposure synchronized to the encoder timestamp.
            color, depth, sample = capture
            capture = RgbdCapture(color, depth, sample, sample.received_at)
        if capture.bgr.ndim != 3 or capture.depth_m.shape != capture.bgr.shape[:2]:
            raise MotionError("V4 supplied a D435 depth frame that is not aligned to the color frame.")
        sample = self.checked(capture.arm)
        if not 0 <= self.clock() - capture.captured_at <= self.calibration.sample_max_age_s:
            raise MotionError("The V4 D435 exposure is stale or invalid.")
        max_skew = self.calibration.rgbd_encoder_max_skew_s or self.calibration.sample_max_age_s
        if abs(capture.captured_at - sample.received_at) > max_skew:
            raise MotionError("The V4 D435 exposure is not synchronized to the encoders.")
        return Keyframe(capture.bgr, capture.depth_m, self.io.forward_kinematics(sample.joints_rad),
                        captured_at=capture.captured_at)

    def flange(self):
        return self.io.forward_kinematics(self.checked(self.io.arm_sample()).joints_rad)

    def insertion_feedback(self):
        sample = self.guarded_sample if self.guarded_sample is not None else self.io.arm_sample()
        return self.checked(sample).feedback

    def height(self, point, meters):
        local = apply(self.base_from_world, point)
        return apply(self.world_from_base, np.r_[local[:2], meters])

    def coarse_flange(self, point, height):
        return self.height(point - self.vertical @ self.calibration.flange_to_vial_m, height)

    def move_l(self, point, attitude, *, speed_m_s=None, touch=False, during=None):
        def monitor(sample):
            self.guarded_sample = sample
            try:
                during()
            finally:
                self.guarded_sample = None

        self.io.move_linear(point, attitude, speed_m_s=speed_m_s or self.calibration.travel_speed_m_s,
                            touch=touch, on_sample=monitor if during else None)

    def stop_descent(self):
        self.io.stop_arm_hold_jaws()

    def insertion_mode(self, mode):
        pass

    def release_vial(self):
        self.io.set_jaws(.030, force_n=None)
        self.settle(.36)

    def settle(self, seconds):
        self.io.hold(seconds)

    def align_pick(self, source, axes):
        consecutive = 0
        for _ in range(32):
            frame = self.keyframe()
            pixel, _ = self.vision.inner_rim_ellipse(frame.bgr, frame.world_from_flange, source, axes)
            error = pixel - SOURCE_TEACH_PX
            if np.linalg.norm(error) <= 3.0:
                consecutive += 1
                if consecutive == 2:
                    return
                continue
            consecutive = 0
            shift = self.world_from_base[:3, :2] @ np.clip(-.00015 * error[::-1], -.0016, .0016)
            self.io.move_pose(frame.world_from_flange[:3, 3] + shift, self.vertical, speed_percent=20)
        raise MotionError("The D435 did not confirm the V4 pickup rim.")

    def pickup(self, grip):
        self.io.move_joints(self.calibration.source_view_joints_rad, speed_percent=30)
        frame = self.keyframe()
        rack, _ = self.vision.locate_id4_on_plane(frame.bgr, frame.world_from_flange,
                                                  self.calibration.rack_plane_z_m)
        slot = slot_center(self.vision.rack, self.source_box, self.source_name)
        slot[2] = self.vision.rack["tube_top_m"]
        source = apply(rack, slot)
        self.io.set_jaws(.030, force_n=None)
        for height in (.223, .193):
            self.io.move_pose(self.coarse_flange(source, height), self.vertical, speed_percent=20)
        self.align_pick(source, rack[:3, :2])
        self.io.set_jaws(.013, force_n=None)
        self.align_pick(source, rack[:3, :2])
        self.move_l(self.height(self.flange()[:3, 3], .177), self.vertical, touch=True)
        self.io.set_jaws(.007, force_n=self.calibration.grip_force_n)
        self.settle(.35)
        if grip.held(self.insertion_feedback()) is not True:
            raise MotionError("The V4 gripper feedback did not confirm the vial grasp.")
        before = self.flange()[:3, 3]
        self.move_l(self.height(before, .227), self.vertical)
        lifted = (self.flange()[:3, 3] - before) @ self.world_from_base[:3, 2]
        return LiftCheck(float(lifted), grip.held(self.insertion_feedback()) is True)

    def observe_opening_while_held(self, nominal, rack_axes):
        nominal = np.asarray(nominal)
        high = self.coarse_flange(nominal, .250)
        self.io.move_pose(high, self.vertical, speed_percent=30)
        return inspect_held_opening(self.vision, self.keyframe, nominal, rack_axes,
                                    self.calibration.flange_to_vial_m, self.calibration.vial_radius_m,
                                    revisit=lambda shift: self.move_l(self.height(high + shift, .250), self.vertical))

    def align_held_destination(self, nominal, rack_axes, release_height_m):
        center, tube_bottom, frame = self.observe_opening_while_held(nominal, rack_axes)
        return align_vial_bottom(self, center, tube_bottom, self.vertical, release_height_m), frame

    def guarded_place(self, aligned_flange, calibration, grip):
        return place_vial(self, aligned_flange, calibration=calibration, grip=grip)
