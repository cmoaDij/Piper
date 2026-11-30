"""Isaac Sim camera adapter and recorder for the vision-and-torque residual."""

import json
from pathlib import Path
from time import perf_counter_ns

import cv2
import numpy as np
from box_vision import BoxVision
from side_d455 import OpticalCamera
from station_geometry import apply
from vision_torque_residual import (
    MAX_AGE_S,
    ClosureCommand,
    FeatureTracker,
    SensorSample,
    VisionTorquePolicy,
    visible_box_pose,
)


class IsaacVisionTorque:
    def __init__(self, output, report, profile, wrist_visions, side_calibration, *, policy=None, record=False):
        side_camera = OpticalCamera(np.asarray(side_calibration["intrinsics_px"]), np.eye(4))
        side_vision = BoxVision.from_profile(side_camera, profile, horizontal_m=.004, vertical_m=.003, rotation_deg=3.)
        self.vision = (*wrist_visions, side_vision)
        self.features = FeatureTracker()
        self.command = ClosureCommand()
        self.policy = VisionTorquePolicy.load(policy) if policy is not None else None
        self.explore = None
        self.directory = Path(output) / "vision_torque" if record else None
        if self.directory is not None:
            self.directory.mkdir()
        self.report = report["vision_torque_residual"] = {
            "policy": None if policy is None else str(policy),
            "action": "additional opposed infeed per arm, in meters",
            "joint_torque_source": "six measured rotational joint efforts per arm",
            "samples": 0, "view_detections": [0, 0, 0], "update_count": 0, "max_offset_mm": 0.,
        }
        self.reset()

    def reset(self):
        self.features.reset()
        self.command.mm = 0.
        self.time = None
        self.box = None
        self.truth_reference = None
        self.saved_frame_at = None

    def observe(self, box, frames, points, torques, now, phase, *, anchor, active, witness=None):
        if self.box != box:
            self.reset()
            self.box = box
        if self.time is not None and now <= self.time:
            return
        started = perf_counter_ns()
        center = np.mean(points, axis=0)
        poses = tuple(visible_box_pose(vision, box, frame, closed_lid=i == 2, center_world=center)
                      for i, (vision, frame) in enumerate(zip(self.vision, frames, strict=True)))
        after_vision = perf_counter_ns()
        view_times = tuple(None if frame is None else frame.captured_at for frame in frames)
        sample = SensorSample(now, view_times, poses, points, torques, now)
        if anchor and self.features.fresh(sample):
            self.features.anchor(sample)
            self.truth_reference = None if witness is None else apply(np.linalg.inv(witness), points)
        state = self.features.features(sample, self.command.mm)
        requested_mm = 0.
        if active and state is not None:
            if self.policy is not None:
                requested_mm = self.policy.action_mm(state)
            elif self.explore is not None:
                requested_mm = self.explore(state, now)
        after_inference = perf_counter_ns()
        dt = .05 if self.time is None else now - self.time
        if active:
            self.command.step(requested_mm, dt)
        else:
            self.command.mm = 0.
        self.time = now
        self.report["samples"] += 1
        for i, pose in enumerate(poses):
            self.report["view_detections"][i] += int(pose is not None)
        self.report["update_count"] += int(self.command.mm > 0.)
        self.report["max_offset_mm"] = max(self.report["max_offset_mm"], self.command.mm)
        if self.directory is None:
            return
        true_down = None
        if witness is not None and self.truth_reference is not None and np.isfinite(points).all():
            true_down = 1000. * float(np.mean((points - apply(witness, self.truth_reference))[:, 2]))
        filename = None
        if self.saved_frame_at is None or now - self.saved_frame_at >= .65:
            self.saved_frame_at = now
            filename = f"{self.report['samples']:05d}.npz"
            arrays = {}
            for i, frame in enumerate(frames):
                if frame is not None:
                    arrays[f"{i}_bgr"] = frame.bgr
                    arrays[f"{i}_depth_m"] = frame.depth_m
                    arrays[f"{i}_world_from_flange"] = frame.world_from_flange
            stamps = [np.nan if stamp is None else stamp for stamp in view_times]
            np.savez_compressed(self.directory / filename, **arrays, timestamps=stamps)
        row = {
            "t_s": now, "box": box, "phase": phase, "active": active, "anchor": anchor,
            "state": None if state is None else state.tolist(),
            "observed_poses": [None if value is None else value.tolist() for value in poses],
            "joint_torques_nm": torques.tolist() if np.isfinite(torques).all() else None,
            "world_contacts_m": points.tolist() if np.isfinite(points).all() else None,
            "true_down_mm_reward_only": true_down,
            "requested_mm": requested_mm, "applied_mm": self.command.mm, "frames_file": filename,
            "vision_ms": (after_vision - started) / 1e6, "policy_ms": (after_inference - after_vision) / 1e6,
        }
        with (self.directory / "samples.jsonl").open("a") as stream:
            stream.write(json.dumps(row, allow_nan=False) + "\n")

    def offset_m(self, now):
        return (self.command.mm / 1000.
                if self.time is not None and 0. <= now - self.time <= MAX_AGE_S else 0.)


def save_side_view(output, frame):
    if not cv2.imwrite(str(Path(output) / "side_d455.png"), frame.bgr):
        raise RuntimeError("The D455 overview image could not be saved.")
