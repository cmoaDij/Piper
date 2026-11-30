"""D435 image features used by the real workstation's two-observation sequence."""

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from station_geometry import MotionError, apply, transform
from vision import ROWS, WristVision, slot_center

DESTINATION_TEACH_PX = np.array([338.0, 317.0])
SOURCE_TEACH_PX = np.array([339.63, 343.31])


class CommissioningVision(WristVision):
    def locate_id4_on_plane(self, image, flange, rack_plane_z):
        initial, raw_rms = self.acquire_rack(image, flange, (4,))
        corners, ids, _ = self.markers.detectMarkers(image)
        observed = corners[list(ids.ravel()).index(4)].reshape(4, 2)
        xy = np.array([[-1.0, -1.0], [-1.0, 1.0], [1.0, 1.0], [1.0, -1.0]]) * self.rack["marker_side_m"] / 2
        code = np.column_stack(
            (
                np.roll(xy, 2, axis=0) + self.rack["markers"]["4"],
                np.full(4, self.rack["marker_z_m"]),
            )
        )

        def candidate(values):
            x, y, yaw = values
            return transform(Rotation.from_euler("z", yaw).as_matrix(), [x, y, rack_plane_z])

        def residual(values):
            return (self.project(apply(candidate(values), code), flange) - observed).ravel()

        yaw = np.arctan2(initial[1, 0], initial[0, 0])
        fit = least_squares(residual, [*initial[:2, 3], yaw], max_nfev=30)
        rms = float(np.sqrt(np.mean(np.sum(fit.fun.reshape(-1, 2) ** 2, axis=1))))
        if not fit.success or rms > 1.8:
            raise MotionError(f"ID 4 is inconsistent with the measured rack support plane ({rms:.2f} px).")
        return candidate(fit.x), {
            "rms_px": rms,
            "unconstrained_rms_px": raw_rms,
            "unconstrained_top_z_m": float(initial[2, 3]),
        }

    def inspect_both(self, image, flange, rack_pose):
        hue, saturation, value = np.moveaxis(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), -1, 0)
        red = ((hue <= 12) | (hue >= 168)) & (saturation >= 80) & (value >= 40)
        result = {}
        for box, correction in (("Rack_A", (5, 3)), ("Rack_B", (0, 0))):
            for row in ROWS:
                for column in range(1, 11):
                    name = f"{row}{column}"
                    slot = slot_center(self.rack, box, name)
                    slot[2] = 0.015
                    pitch = self.rack["pitch_m"]
                    projected = self.project(
                        apply(
                            rack_pose,
                            np.array(
                                [
                                    slot,
                                    slot + [pitch, 0, 0],
                                    slot + [0, pitch, 0],
                                ]
                            ),
                        ),
                        flange,
                    )
                    center = projected[0] + correction
                    radius = int(np.floor(0.3 * min(np.linalg.norm(projected[1:] - projected[0], axis=1))))
                    u, v = np.rint(center).astype(int)
                    if radius < 2 or not (
                        radius <= u < image.shape[1] - radius and radius <= v < image.shape[0] - radius
                    ):
                        result[f"{box}/{name}"] = {"state": "unknown", "review": True}
                        continue
                    yy, xx = np.ogrid[-radius : radius + 1, -radius : radius + 1]
                    disk = xx**2 + yy**2 <= radius**2
                    roi = red[v - radius : v + radius + 1, u - radius : u + radius + 1]
                    fraction = float(np.mean(roi[disk]))
                    result[f"{box}/{name}"] = {
                        "state": "occupied" if fraction >= 0.50 else "empty",
                        "review": 0.40 <= fraction <= 0.60,
                        "red_fraction": fraction,
                        "center_px": center.tolist(),
                    }
        return result

    def destination_midpoint(self, image, flange, center, rack_xy):
        # Nearby vials project onto the slot plane in the close oblique view.
        # The independent survey already resolved occupancy at the tube rim plane.
        _, edges = self.opening_center(image, flange, center, rack_xy, check_occupancy=False)
        _, scale, axes = self.patch(image, flange, center, rack_xy, 0.012)
        left_right, upper_lower = (scale * (np.array(line) - 120.0) for line in edges)
        points = np.array(
            [
                [left_right[0], upper_lower[0]],
                [left_right[1], upper_lower[0]],
                [left_right[0], upper_lower[1]],
                [left_right[1], upper_lower[1]],
            ]
        )
        world = center + points @ axes.T
        pixels = self.project(world, flange)
        edges_px = pixels[np.array([[0, 1], [1, 3], [3, 2], [2, 0]])]
        lower = edges_px[int(np.argmax(np.mean(edges_px[:, :, 1], axis=1)))]
        return lower.mean(axis=0), lower

    def inner_rim_ellipse(self, image, flange, center, rack_xy):
        estimate = self.tube_center(image, flange, center, rack_xy)
        patch, scale, axes = self.patch(image, flange, estimate, rack_xy, 0.0068)
        origin = (patch.shape[0] - 1) / 2
        angles = np.linspace(0, 2 * np.pi, 48, endpoint=False)
        radii = np.linspace(0.0028, 0.0045, 29)
        direction = np.column_stack((np.cos(angles), np.sin(angles)))
        samples = origin + direction[:, None, :] * radii[None, :, None] / scale
        x, y = np.moveaxis(samples.astype(np.float32), -1, 0)
        red = cv2.remap(patch[:, :, 2].astype(np.float32), x, y, cv2.INTER_LINEAR)
        edge = np.diff(red, axis=1)
        peak = np.argmax(edge, axis=1)
        strength = edge[np.arange(len(edge)), peak]
        keep = strength > max(2.2, np.percentile(strength, 25))
        if np.count_nonzero(keep) < 14:
            raise MotionError("The D435 image does not resolve the inner tube rim.")
        radius = 0.5 * (radii[peak] + radii[peak + 1])
        contour = origin + direction[keep] * radius[keep, None] / scale
        ellipse = cv2.fitEllipse(contour.astype(np.float32))
        offset = (np.array(ellipse[0]) - origin) * scale
        aspect = max(ellipse[1]) / min(ellipse[1])
        if aspect > 1.35 or np.linalg.norm(offset) > 0.0016:
            raise MotionError("The fitted inner rim is inconsistent with the selected vial.")
        measured = estimate + axes @ offset
        (pixel,) = self.project(measured[None], flange)
        return pixel, measured


class LKTubeTracker:
    def __init__(self, image, center, radius=16):
        self.gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        self.center = np.asarray(center, dtype=float)
        mask = np.zeros_like(self.gray)
        cv2.circle(mask, tuple(np.rint(center).astype(int)), radius, 255, -1)
        self.points = cv2.goodFeaturesToTrack(self.gray, 24, 0.025, 3, mask=mask)
        if self.points is None or len(self.points) < 4:
            raise MotionError("Too few D435 tube features to initialize pyramidal LK.")

    def track(self, image):
        next_gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        settings = {"winSize": (21, 21), "maxLevel": 3}
        next_points, forward, _ = cv2.calcOpticalFlowPyrLK(self.gray, next_gray, self.points, None, **settings)
        if next_points is None:
            raise MotionError("The tracked tube left the D435 image.")
        backward_points, backward, _ = cv2.calcOpticalFlowPyrLK(
            next_gray, self.gray, next_points, None, **settings
        )
        if backward_points is None:
            raise MotionError("Pyramidal LK lost the backward tube feature check.")
        valid = (forward.ravel() != 0) & (backward.ravel() != 0)
        valid &= np.linalg.norm((self.points - backward_points)[:, 0], axis=1) < 1.0
        if np.count_nonzero(valid) < 4:
            raise MotionError("Pyramidal LK lost the tube feature consensus.")
        self.center += np.median((next_points - self.points)[valid, 0], axis=0)
        self.points = next_points[valid]
        self.gray = next_gray
        return self.center.copy()
