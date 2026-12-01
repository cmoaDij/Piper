"""Checks for the visual box calibration and pre-release guards."""

from dataclasses import replace
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from box_skills import BoxMove, BoxStation, BoxTelemetry, HingeMotion
from box_vision import BoxCalibration, BoxVision, DockedRim, Support, Tag
from grip_residual import TABLE_SHAPE, GripResidual
from station_geometry import transform
from station_skills import Acceptance, Box, Job, Phase, StationError
from station_vision import Keyframe


@pytest.mark.parametrize("metric_depth", (True, False))
def test_box_body_pose_comes_from_a_calibrated_d435_marker(metric_depth):
    intrinsics = np.array([[605., 0., 320.], [0., 605., 240.], [0., 0., 1.]])
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    camera = SimpleNamespace(K=intrinsics, flange_from_camera=np.eye(4), markers=cv2.aruco.ArucoDetector(dictionary))
    tag = Tag(18, .08, transform(np.eye(3), [.01, .015, .0]))
    surface = np.array([[-.04, .04, 0.], [.04, .04, 0.], [.04, -.04, 0.], [-.04, -.04, 0.]])
    turn = Rotation.from_euler("xyz", [176., -18., 3.], degrees=True)
    center = np.array([.03, -.02, .44])
    pixels, _ = cv2.projectPoints(surface, turn.as_rotvec(), center, intrinsics, None)
    texture = cv2.aruco.generateImageMarker(dictionary, 18, 200)
    warp = cv2.getPerspectiveTransform(np.float32([[0, 0], [199, 0], [199, 199], [0, 199]]),
                                       pixels[:, 0, :].astype(np.float32))
    mono = cv2.warpPerspective(texture, warp, (640, 480), flags=cv2.INTER_NEAREST, borderValue=255)
    if metric_depth:
        rows, columns = np.indices((480, 640))
        rays = np.stack((columns, rows, np.ones_like(rows)), axis=2) @ np.linalg.inv(intrinsics).T
        normal = turn.as_matrix()[:, 2]
        depth = (center @ normal) / (rays @ normal)
    else:
        depth = np.full((480, 640), .44)
    frame = Keyframe(cv2.cvtColor(mono, cv2.COLOR_GRAY2BGR), depth, np.eye(4))
    vision = BoxVision(camera, {"GreenBox": SimpleNamespace(body_tags=(tag,))}, tag, np.eye(4))
    observed = vision.body_pose("GreenBox", frame)
    assert observed is not None
    estimated_tag = observed @ tag.object_from_tag
    assert np.linalg.norm(estimated_tag[:3, 3] - center) < (.001 if metric_depth else .006)
    angle = np.rad2deg(Rotation.from_matrix(estimated_tag[:3, :3].T @ turn.as_matrix()).magnitude())
    assert angle < (.15 if metric_depth else 3.0)


def test_hinge_approach_follows_rigid_arc():
    mechanism = HingeMotion(np.array([.1, 0., 0.]), np.array([1., 0., 0.]),
                            transform(np.eye(3), [.1, -.05, .02]), 125., 5.)
    poses = tuple(mechanism.arc(np.eye(4), 0., 125.))
    assert np.allclose(poses[0], mechanism.closed_flange_in_body)
    distances = [np.linalg.norm(pose[:3, 3] - mechanism.pivot_body_m) for pose in poses]
    assert np.ptp(distances) <= 1e-8
    angle = Rotation.from_matrix(poses[-1][:3, :3]).as_rotvec(degrees=True)
    assert np.allclose(angle, [125., 0., 0.])


def test_docked_body_can_be_located_from_metric_color_rim_when_side_tags_are_hidden():
    intrinsics = np.array([[605., 0., 320.], [0., 605., 240.], [0., 0., 1.]])
    camera = SimpleNamespace(K=intrinsics, flange_from_camera=np.eye(4))
    body = transform(np.eye(3), [0., 0., .46])
    support = Support("Dock_B", body, .004, .003, 3.)
    true_xform = transform(Rotation.from_euler("z", 1.1, degrees=True).as_matrix(), [.0012, -.0008, .46])
    local = np.array([[-.0625, -.0625, 0.], [.0625, -.0625, 0.], [.0625, .0625, 0.], [-.0625, .0625, 0.]])
    points = local @ true_xform[:3, :3].T + true_xform[:3, 3]
    pixels = points @ intrinsics.T
    polygon = np.rint(pixels[:, :2] / pixels[:, 2:]).astype(np.int32)
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.polylines(image, [polygon], True, (10, 205, 222), thickness=3)
    frame = Keyframe(image, np.full((480, 640), .46), np.eye(4))
    rim = DockedRim((-.0625, -.0625), (.0625, .0625), 0., (16, 39))
    settings = BoxCalibration((), (), np.eye(4), np.array([0., 1., 0.]), np.eye(4), .012545, .015,
                              (support,), rim)
    tag = Tag(24, .045, np.eye(4))
    vision = BoxVision(camera, {"YellowBox": settings}, tag, np.eye(4))
    measured = vision.body_pose("YellowBox", frame, detections={})
    assert measured is not None
    assert np.linalg.norm(measured[:3, 3] - true_xform[:3, 3]) < .0008
    assert np.rad2deg(Rotation.from_matrix(measured[:3, :3].T @ true_xform[:3, :3]).magnitude()) < .5


class BoxDriveFixture:
    def __init__(self, fault):
        self.fault = fault
        self.xyz = np.array([.1, .2, .05])
        self.jaws = False
        self.slip = False
        self.attitude = np.eye(3)
        self.load = 0.0
        self.actions = []

    def box_telemetry(self, box):
        contact_in_body = np.array([.105, 0., 0.])
        contact = self.xyz + contact_in_body
        xform = transform(self.attitude, contact - self.attitude @ contact_in_body)
        gripper_xyz = contact - [0., 0., .01 if self.slip else 0.]
        grippers = (transform(np.eye(3), gripper_xyz), transform(np.eye(3), gripper_xyz))
        other_view = transform(self.attitude, self.xyz + [.01, 0., 0.]) if self.jaws and self.fault == "view_conflict" else None
        if self.jaws and self.fault == "view_pivot":
            attitude = Rotation.from_euler("z", 1.4, degrees=True).as_matrix()
            other_view = transform(attitude, contact - attitude @ contact_in_body)
        at_release = self.actions and self.actions[-1] == "settle"
        capture = .90 if at_release and self.fault == "stale_camera" else 1.0
        arm = .90 if at_release and self.fault == "stale_gripper" else 1.0
        frames = tuple(SimpleNamespace(pose=view, captured_at=capture) for view in (other_view, xform)
                       if view is not None)
        vertical = None
        if at_release and self.fault == "cancelled_load":
            vertical = (1.2, -1.2)
        elif at_release and self.fault == "small_individual_load":
            vertical = (.075, .025)
        elif at_release and self.fault == "invalid_individual_load":
            vertical = (0., np.nan)
        gap = (.0062, .005) if self.fault == "jaw_gap" and "lift" in self.actions else (.005, .005)
        return BoxTelemetry(frames, grippers, (4., 4.) if self.jaws else (0., 0.), gap,
                            self.load, arm, arm_vertical_forces_n=vertical)

    def grip_opposed_sides(self, box, start):
        self.jaws = True
        self.actions.append("grip")
        if self.fault == "grip":
            raise StationError("The opposed grip failed after making contact.")

    def lift_together(self, height, *, during):
        self.xyz += [0., 0., height]
        self.load = np.inf if self.fault == "load_feedback" else 4.0
        self.actions.append("lift")
        self.slip = self.fault == "slip"
        if self.fault == "contact_pivot":
            self.attitude = Rotation.from_euler("z", 1.4, degrees=True).as_matrix()
        during()

    def carry_together(self, start, goal, *, during):
        self.xyz = goal[:3, 3].copy()
        self.attitude = np.eye(3)
        self.load = {"unsupported": 4., "downward_load": -4., "cancelled_load": 0.}.get(self.fault, .1)
        self.actions.append("carry")
        during()

    def settle(self, seconds):
        self.actions.append("settle")

    def release_both(self):
        self.actions.append("release")

    def stop_arms(self):
        self.actions.append("stop")


def test_each_box_uses_its_settled_view_when_the_other_view_sees_it_in_passing():
    job = Job("Rack_A/F1", "Rack_B/H2", "Replace the box")
    old = Box(job.table, (.7, .1, .9), 0., True, True)
    new = Box(job.table, (.6, .2, .9), 0., True, True)
    pairs = {key: tuple(SimpleNamespace(view=key, captured_at=stamp + offset, jpeg=lambda: b"image")
                        for offset in (0., .2))
             for key, stamp in ((None, 5.), (job.old_box, 6.), (job.new_box, 7.))}
    results = {
        None: ({}, True),
        job.old_box: ({job.old_box: old}, None),
        job.new_box: ({job.old_box: Box(stable=False), job.new_box: new}, None),
    }
    drive = SimpleNamespace(box_keyframes=lambda phase, move_to_observation: pairs)
    vision = SimpleNamespace(inspect=lambda readings, contents_for: results[readings[0].view])
    vials = SimpleNamespace(pick_vial=None, place_vial=None, evidence=lambda *_: None,
                            seating_frames=lambda *_: None, grip=SimpleNamespace(held=lambda _: False),
                            drive=SimpleNamespace(insertion_feedback=lambda: None))
    station = BoxStation(vials, drive, vision, job, None, {}, {}, clock=lambda: 8.)
    observed = station.observe(Phase.INSTALL)
    assert observed.boxes == {job.old_box: old, job.new_box: new}
    assert observed.dock_empty is True
    assert len(observed.frames_jpeg) == 6
    assert observed.captured_at == 5.


@pytest.mark.parametrize("fault", (None, "contact_pivot", "slip", "jaw_gap", "unsupported", "downward_load", "grip",
                                  "load_feedback", "view_conflict", "view_pivot", "stale_camera", "stale_gripper",
                                  "cancelled_load", "small_individual_load", "invalid_individual_load"))
def test_bimanual_trial_lift_and_supported_release(fault):
    goal = Support("Dock_B", transform(np.eye(3), [.4, .1, .05]), .0015, .001, 2.)
    job = Job("Rack_A/F1", "Rack_B/H2", "Replace the box")
    acceptance = Acceptance(.047, .00105, .00055, .027, .002, 2., 70.)
    vials = SimpleNamespace(pick_vial=None, place_vial=None)
    drive = BoxDriveFixture(fault)
    start = Support(job.table, transform(np.eye(3), drive.xyz), .0015, .001, 2.)
    vision = SimpleNamespace(body_pose=lambda box, frame: frame.pose,
                             calibration={job.new_box: SimpleNamespace(supports=(start,),
                                                                       center_in_body=np.array([.105, 0., 0.]))})
    move = BoxMove(goal, .03, (2., 2.), .001, 2., 2.5, .4)
    station = BoxStation(vials, drive, vision, job, acceptance, {}, {(job.new_box, job.dock): move},
                         clock=lambda: 1.01, motion_sample_max_age_s=.04)
    if fault in (None, "contact_pivot", "view_pivot", "small_individual_load"):
        result = station.move_box_bimanual(job.new_box, job.dock)
        assert result.grip_stable and result.stable_at_goal_before_release
        assert drive.actions == ["grip", "lift", "carry", "settle", "release"]
    else:
        message = "jaw gap changed 1.20 mm" if fault == "jaw_gap" else "slipped|settle|grip failed|uncertain"
        with pytest.raises(StationError, match=message):
            station.move_box_bimanual(job.new_box, job.dock)
        assert drive.actions[-1] == "stop" and "release" not in drive.actions


@pytest.mark.parametrize("hard_slip", (False, True))
def test_residual_requests_force_only_during_carry_and_preserves_stop(hard_slip):
    class DriftDrive(BoxDriveFixture):
        def __init__(self):
            super().__init__(None)
            self.stamp = 1.
            self.drift_m = 0.
            self.offsets = []

        def box_telemetry(self, box):
            sample = super().box_telemetry(box)
            frames = tuple(SimpleNamespace(pose=frame.pose, captured_at=self.stamp) for frame in sample.frames)
            grippers = tuple(frame.copy() for frame in sample.world_from_grippers)
            for frame in grippers:
                frame[2, 3] += self.drift_m
            return replace(sample, frames=frames, world_from_grippers=grippers, arm_sampled_at=self.stamp)

        def carry_together(self, start, goal, *, during):
            self.actions.append("carry")
            during()
            self.stamp += .10
            self.drift_m = .0007
            during()
            self.stamp += .10
            self.drift_m = .0022 if hard_slip else .0007
            during()
            self.xyz = goal[:3, 3].copy()
            self.load = .10

        def set_grip_force_offset(self, value):
            self.offsets.append((self.actions[-1] if self.actions else "start", value))

    drive = DriftDrive()
    job = Job("Rack_A/F1", "Rack_B/H2", "Replace the box")
    support = Support(job.table, transform(np.eye(3), drive.xyz), .0015, .001, 2.)
    goal = Support(job.dock, transform(np.eye(3), [.4, .1, .05]), .0015, .001, 2.)
    vision = SimpleNamespace(body_pose=lambda box, frame: frame.pose, calibration={
        job.new_box: SimpleNamespace(supports=(support,), center_in_body=np.zeros(3))})
    q_values = np.zeros(TABLE_SHAPE)
    q_values[..., -1] = 1.
    station = BoxStation(SimpleNamespace(pick_vial=None, place_vial=None), drive, vision, job,
                         Acceptance(.047, .00105, .00055, .027, .002, 2., 70.), {},
                         {(job.new_box, job.dock): BoxMove(goal, .03, (2., 2.), .001, 2., 2.5, .4)},
                         clock=lambda: drive.stamp + .01, motion_sample_max_age_s=.04,
                         grip_residual=GripResidual(q_values))
    if hard_slip:
        with pytest.raises(StationError, match="slipped 2.20 mm"):
            station.move_box_bimanual(job.new_box, job.dock)
        assert drive.actions[-1] == "stop" and "release" not in drive.actions
    else:
        assert station.move_box_bimanual(job.new_box, job.dock).stable_at_goal_before_release
    assert [stage for stage, value in drive.offsets if value > 0.] == (["carry"] if hard_slip else ["carry", "carry"])
    assert drive.offsets[-1][1] == 0.
