"""Estimate box pose, hinge angle, dock vacancy and retained vials from D435 images."""

from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from station_geometry import MotionError, apply, transform
from station_skills import Box
from station_vision import vial_rim_height
from vision import ROWS, red_mask


@dataclass(frozen=True)
class Tag:
    number: int
    side_m: float
    object_from_tag: np.ndarray


@dataclass(frozen=True)
class Support:
    name: str
    world_from_body: np.ndarray
    horizontal_tolerance_m: float
    vertical_tolerance_m: float
    rotation_tolerance_deg: float

    def contains(self, body):
        error = body[:3, 3] - self.world_from_body[:3, 3]
        rotation = Rotation.from_matrix(self.world_from_body[:3, :3].T @ body[:3, :3])
        return (np.linalg.norm(error[:2]) <= self.horizontal_tolerance_m and abs(error[2]) <= self.vertical_tolerance_m
                and np.rad2deg(rotation.magnitude()) <= self.rotation_tolerance_deg)


@dataclass(frozen=True)
class DockedRim:
    xy_min_m: tuple[float, float]
    xy_max_m: tuple[float, float]
    z_m: float
    hue: tuple[int, int]


@dataclass(frozen=True)
class BoxCalibration:
    body_tags: tuple[Tag, ...]
    lid_tags: tuple[Tag, ...]
    body_from_closed_lid: np.ndarray
    opening_axis_body: np.ndarray
    body_from_slot_grid: np.ndarray
    pitch_m: float
    seated_top_m: float
    supports: tuple[Support, ...]
    docked_rim: DockedRim | None = None

    @property
    def center_in_body(self):
        row_center = (len(ROWS) - 1) * self.pitch_m / 2
        column_center = 4.5 * self.pitch_m
        return apply(self.body_from_slot_grid, [row_center, column_center, 0.])


class BoxVision:
    def __init__(self, camera, calibration, empty_dock_tag, dock_tag_world):
        self.camera = camera
        self.calibration = calibration
        self.dock_tag = empty_dock_tag
        self.dock_tag_world = np.asarray(dock_tag_world)

    @classmethod
    def from_profile(cls, camera, profile, *, horizontal_m, vertical_m, rotation_deg):
        def tag(data):
            return Tag(data["number"], data["side_m"], np.asarray(data["object_from_tag"], dtype=float))

        calibrations = {}
        for name, record in profile["boxes"].items():
            supports = tuple(Support(location, np.asarray(pose, dtype=float), horizontal_m, vertical_m, rotation_deg)
                             for location, pose in record["support_poses"].items())
            calibrations[name] = BoxCalibration(
                tuple(tag(data) for data in record["body_tags"]),
                tuple(tag(data) for data in record["lid_tags"]),
                np.asarray(record["body_from_closed_lid"], dtype=float),
                np.asarray(record["opening_axis_body"], dtype=float),
                np.asarray(record["body_from_slot_grid"], dtype=float),
                record["pitch_m"], record["seated_top_m"], supports,
                DockedRim(**record["docked_rim"]) if "docked_rim" in record else None,
            )
        return cls(camera, calibrations, tag(profile["empty_dock_tag"]), profile["world_from_empty_dock_tag"])

    def detect(self, frame, *, bounds=None, stop_at=()):
        visible = {}
        x, y = 0, 0
        image = frame.bgr
        if bounds is not None:
            x, y, right, bottom = bounds
            image = image[y:bottom, x:right]
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        for equalize in (False, True):
            image = cv2.equalizeHist(gray) if equalize else gray
            corners, numbers, _ = self.camera.markers.detectMarkers(image)
            if numbers is not None:
                for number, quad in zip(numbers.ravel(), corners, strict=True):
                    visible.setdefault(int(number), quad.reshape(4, 2).astype(float) + [x, y])
            if not visible.keys().isdisjoint(stop_at):
                break
        return visible

    def tag_depth_pose(self, depth, pixels, tag_points, reference_z):
        low = np.maximum(np.floor(pixels.min(axis=0)).astype(int), 0)
        high = np.minimum(np.ceil(pixels.max(axis=0)).astype(int) + 1, depth.shape[::-1])
        if np.any(high <= low):
            return None
        x, y = low
        interior = np.zeros((high - low)[::-1], dtype=np.uint8)
        center = pixels.mean(axis=0)
        inset = np.rint(center + .75 * (pixels - center) - low).astype(np.int32)
        cv2.fillConvexPoly(interior, inset, 1)
        patch = depth[y:high[1], x:high[0]]
        valid = interior & np.isfinite(patch) & (patch > .05) & (np.abs(patch - reference_z) < .04)
        rows, columns = np.nonzero(valid)
        if len(rows) < 20:
            return None
        rays = np.linalg.inv(self.camera.K).T
        plane = np.column_stack((columns + x, rows + y, np.ones(len(rows)))) @ rays * patch[rows, columns, None]
        origin = plane.mean(axis=0)
        _, singular_values, axes = np.linalg.svd(plane - origin, full_matrices=False)
        if singular_values[-1] > .001 * np.sqrt(len(plane)):
            return None
        normal = axes[-1]
        corner_rays = np.column_stack((pixels, np.ones(4))) @ rays
        ray_cosines = corner_rays @ normal
        if np.min(np.abs(ray_cosines)) < .10:
            return None
        distances = (origin @ normal) / ray_cosines
        if np.any(distances <= .05):
            return None
        corners = corner_rays * distances[:, None]
        translation = corners.mean(axis=0)
        rotation, corner_error = Rotation.align_vectors(corners - translation, tag_points)
        return transform(rotation.as_matrix(), translation) if corner_error < .004 else None

    def tagged_pose(self, frame, detections, tag):
        pixels = detections.get(tag.number)
        if pixels is None:
            return None
        half = tag.side_m / 2
        points = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])
        valid, rvec, tvec = cv2.solvePnP(points, pixels, self.camera.K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not valid or tvec[2, 0] <= 0:
            return None
        projected, _ = cv2.projectPoints(points, rvec, tvec, self.camera.K, None)
        rms = float(np.sqrt(np.mean(np.sum((pixels - projected[:, 0]) ** 2, axis=1))))
        if rms > 1.8:
            return None
        rotation_rgb = cv2.Rodrigues(rvec)[0]
        camera_from_tag = self.tag_depth_pose(frame.depth_m, pixels, points, tvec[2, 0])
        if camera_from_tag is None or camera_from_tag[:3, 2] @ rotation_rgb[:, 2] < .975:
            camera_from_tag = transform(rotation_rgb, tvec[:, 0])
        world_from_camera = frame.world_from_flange @ self.camera.flange_from_camera
        return world_from_camera @ camera_from_tag @ np.linalg.inv(tag.object_from_tag)

    def object_pose(self, frame, detections, tags):
        poses = [pose for tag in tags if (pose := self.tagged_pose(frame, detections, tag)) is not None]
        if not poses or any(np.linalg.norm(pose[:3, 3] - poses[0][:3, 3]) > .005 for pose in poses):
            return None
        xyz = np.mean([pose[:3, 3] for pose in poses], axis=0)
        rotation = Rotation.from_matrix(np.stack([pose[:3, :3] for pose in poses])).mean().as_matrix()
        return transform(rotation, xyz)

    def docked_rim_pose(self, frame, settings):
        rim = settings.docked_rim
        dock = next((support for support in settings.supports if support.name == "Dock_B"), None)
        if rim is None or dock is None:
            return None
        hsv = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2HSV)
        valid = ((hsv[:, :, 0] >= rim.hue[0]) & (hsv[:, :, 0] <= rim.hue[1])
                 & (hsv[:, :, 1] > 92) & (hsv[:, :, 2] > 45)
                 & np.isfinite(frame.depth_m) & (frame.depth_m > .05))
        v, u = np.nonzero(valid)
        rays = np.column_stack((u, v, np.ones(len(u)))) @ np.linalg.inv(self.camera.K).T
        dock_from_camera = (np.linalg.inv(dock.world_from_body)
                            @ frame.world_from_flange @ self.camera.flange_from_camera)
        points = apply(dock_from_camera, rays * frame.depth_m[valid, None])
        low = np.asarray(rim.xy_min_m)
        high = np.asarray(rim.xy_max_m)
        inside = np.all((low - .006 <= points[:, :2]) & (points[:, :2] <= high + .006), axis=1)
        points = points[inside & (np.abs(points[:, 2] - rim.z_m) < .004)]
        if len(points) < 48:
            return None
        coordinates = points[:, :2]
        offsets = np.column_stack((coordinates - low, coordinates - high))
        assignments = np.argmin(np.abs(offsets), axis=1)
        distance = offsets[np.arange(len(points)), assignments]
        keep = np.abs(distance) < .004
        points, assignments = points[keep], assignments[keep]
        for edge in range(4):
            strip = points[assignments == edge, 1 - edge % 2]
            if len(strip) < 12 or np.ptp(strip) < .05:
                return None

        def errors(values):
            rotation = Rotation.from_euler("z", values[2]).as_matrix()[:2, :2]
            local = (points[:, :2] - values[:2]) @ rotation
            deltas = np.column_stack((local - low, local - high))
            return deltas[np.arange(len(points)), assignments]

        fit = least_squares(errors, np.zeros(3), loss="soft_l1", f_scale=.0006, max_nfev=32)
        if not fit.success or np.sqrt(np.mean(fit.fun**2)) > .0018:
            return None
        z = float(np.median(points[:, 2]) - rim.z_m)
        yaw = Rotation.from_euler("z", fit.x[2]).as_matrix()
        result = dock.world_from_body @ transform(yaw, [*fit.x[:2], z])
        return result if dock.contains(result) else None

    def body_pose(self, box, frame, detections=None):
        settings = self.calibration[box]
        visible = detections if detections is not None else self.detect(frame)
        measured = self.object_pose(frame, visible, settings.body_tags)
        return measured if measured is not None else self.docked_rim_pose(frame, settings)

    def lid_angle(self, body, lid, settings):
        rotation = (body[:3, :3].T @ lid[:3, :3]) @ settings.body_from_closed_lid[:3, :3].T
        vector = Rotation.from_matrix(rotation).as_rotvec()
        axis = settings.opening_axis_body / np.linalg.norm(settings.opening_axis_body)
        angle = float(vector @ axis)
        if np.linalg.norm(vector - angle * axis) > np.deg2rad(4.0) or not -.1 < angle < np.pi:
            return None
        return float(np.rad2deg(angle))

    def inspect_contents(self, frame, body, settings):
        # Grid origin is the center of A1, at the plane of the slot openings.
        centers = np.array([[row * settings.pitch_m, column * settings.pitch_m, settings.seated_top_m]
                            for row in range(len(ROWS)) for column in range(10)])
        world = apply(body @ settings.body_from_slot_grid, centers)
        offsets = np.array([[.0033, 0., 0.], [0., .0033, 0.]])
        probes = apply(body @ settings.body_from_slot_grid, centers[:, None, :] + offsets)
        pixels = self.camera.project(world, frame.world_from_flange)
        edges = self.camera.project(probes.reshape(-1, 3), frame.world_from_flange).reshape(-1, 2, 2)
        radii = np.floor(np.min(np.linalg.norm(edges - pixels[:, None, :], axis=2), axis=1)).astype(int)
        mask = red_mask(frame.bgr)
        result = []
        for index, ((u, v), radius) in enumerate(zip(np.rint(pixels).astype(int), radii)):
            if radius < 2 or not (radius <= u < mask.shape[1] - radius and radius <= v < mask.shape[0] - radius):
                return None
            yy, xx = np.ogrid[-radius:radius + 1, -radius:radius + 1]
            disk = xx**2 + yy**2 <= radius**2
            patch = mask[v - radius:v + radius + 1, u - radius:u + radius + 1]
            fraction = float(np.mean(patch[disk]))
            if .40 <= fraction <= .60:
                return None
            if fraction > .60:
                top = world[index]
                opening = top - [0., 0., settings.seated_top_m]
                try:
                    height = vial_rim_height(self.camera, frame, opening, settings.seated_top_m)
                except MotionError:
                    return None
                if abs(height - top[2]) > .003:
                    return None
                result.append(f"{ROWS[index // 10]}{index % 10 + 1}")
        return tuple(result)

    def inspect(self, frames, *, contents_for=None):
        if len(frames) < 2:
            raise MotionError("Box verification needs two independent D435 keyframes.")
        detections = [self.detect(frame) for frame in frames]
        boxes = {}
        for name, settings in self.calibration.items():
            readings = []
            for frame, visible in zip(frames, detections):
                body = self.body_pose(name, frame, visible)
                lid = self.object_pose(frame, visible, settings.lid_tags)
                if body is not None:
                    angle = self.lid_angle(body, lid, settings) if lid is not None else None
                    readings.append((frame, body, angle))
            if len(readings) < 2:
                continue
            first, last = readings[-2:]
            _, beginning, prior_angle = first
            frame, body, angle = last
            displacement = np.linalg.norm(body[:3, 3] - beginning[:3, 3])
            attitude = Rotation.from_matrix(body[:3, :3].T @ beginning[:3, :3]).magnitude()
            stable = displacement <= .0015 and np.rad2deg(attitude) <= 1.0
            locations = {support.name for support in settings.supports if support.contains(body)}
            location = next(iter(locations)) if len(locations) == 1 else None
            lid_stable = angle is not None and prior_angle is not None and abs(angle - prior_angle) <= 1.0
            contents = None
            if contents_for == name and lid_stable and angle > 60.0:
                a = self.inspect_contents(first[0], beginning, settings)
                b = self.inspect_contents(frame, body, settings)
                if a is not None and a == b:
                    contents = b
            boxes[name] = Box(location, tuple(body[:3, 3]), angle, bool(stable), bool(lid_stable), contents)
        clear_frames = 0
        for frame, visible in zip(frames, detections):
            dock = self.tagged_pose(frame, visible, self.dock_tag)
            if dock is not None and np.linalg.norm(dock[:3, 3] - self.dock_tag_world[:3, 3]) < .003:
                clear_frames += 1
        return boxes, True if clear_frames >= 2 else None
