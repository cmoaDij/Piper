"""Fast, force-free residual observation, inference and command limits."""

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from station_geometry import apply

INPUTS = tuple(f"{view}_{feature}" for view in ("primary_d435", "opposite_d435", "side_d455")
               for feature in ("down_mm", "down_mm_s", "valid")) + tuple(
    f"arm_{arm}_joint_{joint}_delta_nm" for arm in (1, 2) for joint in range(1, 7)
) + ("previous_closure_mm",)
ACTION_MM = (0., .03, .06, .10, .15)
MAX_CLOSURE_M = ACTION_MM[-1] / 1000.
MAX_AGE_S = .24
MAX_SKEW_S = .06
INCREASE_MM_S = .8
DECREASE_MM_S = .4


@dataclass(frozen=True)
class SensorSample:
    now: float
    view_times: tuple
    body_poses: tuple
    contact_centers_world_m: np.ndarray
    joint_torque_nm: np.ndarray
    torque_time: float


def visible_box_pose(vision, box, frame, *, closed_lid=False, center_world=None):
    """Use aligned depth for metric tag poses and a closed lid as an optional view."""
    if frame is None:
        return None
    settings = vision.calibration[box]
    tags = (settings.lid_tags[:1] if closed_lid else ()) + settings.body_tags
    preferred = {tag.number for tag in (settings.lid_tags[:1] if closed_lid else settings.body_tags)}
    world_from_camera = frame.world_from_flange @ vision.camera.flange_from_camera
    bounds = None
    if closed_lid and center_world is not None:
        optical = apply(np.linalg.inv(world_from_camera), center_world)
        if optical[2] > .2:
            k = vision.camera.K
            pixel = (k @ optical)[:2] / optical[2]
            half_width = max(65., .15 * k[0, 0] / optical[2])
            width, height = frame.depth_m.shape[::-1]
            low = np.clip(np.floor(pixel - half_width).astype(int), 0, [width, height])
            high = np.clip(np.ceil(pixel + half_width).astype(int), 0, [width, height])
            if np.all(high - low >= 40):
                bounds = (*low, *high)
    detections = vision.detect(frame, bounds=bounds, stop_at=preferred)
    if bounds is not None and preferred.isdisjoint(detections):
        detections.update(vision.detect(frame, stop_at=preferred))
    poses = []
    for tag in tags:
        pixels = detections.get(tag.number)
        if pixels is None:
            continue
        edge = float(np.min(np.linalg.norm(pixels - np.roll(pixels, 1, axis=0), axis=1)))
        if edge < 8.:
            continue
        half = tag.side_m / 2.
        points = np.array([[-half, half, 0.], [half, half, 0.], [half, -half, 0.], [-half, -half, 0.]])
        x, y = np.rint(pixels.mean(axis=0)).astype(int)
        height, width = frame.depth_m.shape
        if not (2 <= x < width - 2 and 2 <= y < height - 2):
            continue
        interior = frame.depth_m[y - 2:y + 3, x - 2:x + 3]
        interior = interior[np.isfinite(interior) & (interior > .05)]
        if len(interior) < 15:
            continue
        depth_pose = vision.tag_depth_pose(frame.depth_m, pixels, points, float(np.median(interior)))
        if depth_pose is None:
            continue
        attachment = tag.object_from_tag
        lid = bool(settings.lid_tags and tag.number == settings.lid_tags[0].number)
        if lid:
            attachment = settings.body_from_closed_lid @ attachment
        body = world_from_camera @ depth_pose @ np.linalg.inv(attachment)
        if lid:
            return body
        poses.append((edge, body))
    if not poses:
        return None
    return max(poses, key=lambda row: row[0])[1]


class FeatureTracker:
    """Use per-camera grasp references so an occlusion never looks like a slip."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.reference = [None] * 3
        self.previous = [None] * 3
        self.torque_reference = None

    @staticmethod
    def fresh(sample):
        return (np.shape(sample.contact_centers_world_m) == (2, 3)
                and np.isfinite(sample.contact_centers_world_m).all()
                and np.shape(sample.joint_torque_nm) == (2, 6)
                and np.isfinite(sample.joint_torque_nm).all()
                and 0. <= sample.now - sample.torque_time <= MAX_AGE_S)

    @staticmethod
    def views(sample):
        for stamp, body in zip(sample.view_times, sample.body_poses, strict=True):
            if (stamp is not None and 0. <= sample.now - stamp <= MAX_AGE_S
                    and abs(stamp - sample.torque_time) <= MAX_SKEW_S
                    and np.shape(body) == (4, 4) and np.isfinite(body).all()):
                yield stamp, body
            else:
                yield stamp, None

    def anchor(self, sample):
        if not self.fresh(sample):
            return
        self.torque_reference = np.asarray(sample.joint_torque_nm, dtype=float).copy()
        for i, (stamp, body) in enumerate(self.views(sample)):
            if body is not None:
                self.reference[i] = apply(np.linalg.inv(body), sample.contact_centers_world_m)
            self.previous[i] = None if body is None else (stamp, 0., 0.)

    def features(self, sample, closure_mm):
        if not self.fresh(sample) or self.torque_reference is None:
            return None
        visual = np.zeros((3, 3))
        for i, (stamp, body) in enumerate(self.views(sample)):
            if body is None or self.reference[i] is None:
                continue
            delta = sample.contact_centers_world_m - apply(body, self.reference[i])
            down = 1000. * float(np.mean(delta[:, 2]))
            if abs(down) > 15.:
                self.previous[i] = None
                continue
            previous = self.previous[i]
            if previous is not None and stamp <= previous[0]:
                continue
            rate = 0.
            if previous is not None and stamp - previous[0] <= 2. * MAX_AGE_S:
                instant = (down - previous[1]) / (stamp - previous[0])
                rate = .6 * np.clip(instant, -40., 40.) + .4 * previous[2]
            self.previous[i] = (stamp, down, rate)
            visual[i] = (down, rate, 1.)
        torque_delta = np.asarray(sample.joint_torque_nm) - self.torque_reference
        return np.r_[visual.ravel(), torque_delta.ravel(), closure_mm].astype(np.float32)


def visual_signal(features):
    """Return a repeatable downward trend; reject strongly contradictory views."""
    measurements = np.asarray(features[:9]).reshape(3, 3)
    valid = measurements[measurements[:, 2] == 1.]
    if not len(valid):
        return None
    if len(valid) == 1:
        return float(valid[0, 0]), float(valid[0, 1]), 1
    selected = valid
    if len(valid) == 3:
        midpoint = np.median(valid[:, 0])
        selected = valid[np.abs(valid[:, 0] - midpoint) <= 1.4]
    if len(selected) < 2 or np.ptp(selected[:, 0]) > 1.8:
        return None
    down, rate = selected.mean(axis=0)[:2]
    return float(down), float(rate), len(selected)


def intervention_allowed(features):
    if np.shape(features) != (len(INPUTS),) or not np.isfinite(features).all():
        return False
    signal = visual_signal(features)
    if signal is None:
        return False
    down, rate, count = signal
    if count == 1:
        return .65 <= down <= 4. and rate > .8 and np.linalg.norm(features[9:21]) >= .035
    return .30 <= down <= 4. and (rate > .32 or down >= .95)


class VisionTorquePolicy:
    def __init__(self, mean, scale, layers):
        self.mean = np.asarray(mean, dtype=np.float32)
        self.scale = np.asarray(scale, dtype=np.float32)
        self.layers = tuple((np.asarray(w, dtype=np.float32), np.asarray(b, dtype=np.float32)) for w, b in layers)
        size = len(INPUTS)
        if (self.mean.shape != (size,) or self.scale.shape != (size,) or not np.isfinite(self.mean).all()
                or not np.isfinite(self.scale).all() or np.any(self.scale <= 0.) or len(self.layers) != 3):
            raise ValueError("Invalid residual input normalization or layer count.")
        for index, (weights, bias) in enumerate(self.layers):
            if (weights.shape != (size, len(bias)) or not np.isfinite(weights).all() or not np.isfinite(bias).all()
                    or bias.shape != ((len(ACTION_MM) if index == 2 else 16),)):
                raise ValueError("Invalid residual MLP dimensions or values.")
            size = len(bias)

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text())
        if data["schema"] != 1 or tuple(data["inputs"]) != INPUTS or tuple(data["actions_mm"]) != ACTION_MM:
            raise ValueError("The residual checkpoint does not match the vision-and-torque contract.")
        return cls(data["mean"], data["scale"], [(row["weights"], row["bias"]) for row in data["layers"]])

    def q_values(self, features):
        value = np.clip((features - self.mean) / self.scale, -6., 6.)
        for weight, bias in self.layers[:-1]:
            value = np.maximum(value @ weight + bias, 0.)
        weight, bias = self.layers[-1]
        return value @ weight + bias

    def action_mm(self, features):
        if not intervention_allowed(features):
            return 0.
        return ACTION_MM[int(np.argmax(self.q_values(features)))]


class ClosureCommand:
    def __init__(self):
        self.mm = 0.

    def step(self, proposal_mm, dt):
        if not np.isfinite(proposal_mm) or proposal_mm not in ACTION_MM or not 0. < dt <= MAX_AGE_S:
            self.mm = 0.
            return 0.
        step = np.clip(proposal_mm - self.mm, -DECREASE_MM_S * dt, INCREASE_MM_S * dt)
        self.mm = float(np.clip(self.mm + step, 0., ACTION_MM[-1]))
        return self.mm / 1000.
