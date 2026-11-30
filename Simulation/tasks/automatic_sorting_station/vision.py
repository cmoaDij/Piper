"""Locate V4 rack, tube rims and slot openings in the wrist D435 RGB frames."""

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.signal import find_peaks
from scipy.spatial.transform import Rotation

from station_geometry import MotionError, apply, transform


ROWS = "ABCDEFGHJK"


def slot_indices(slot):
    try:
        row, column = ROWS.index(slot[0]), int(slot[1:]) - 1
    except (ValueError, IndexError):
        raise ValueError(f"Invalid slot {slot!r}.") from None
    if not 0 <= column < 10 or slot != f"{ROWS[row]}{column + 1}":
        raise ValueError(f"Invalid slot {slot!r}.")
    return row, column


def slot_center(rack, rack_name, slot):
    row, column = slot_indices(slot)
    pitch = rack["pitch_m"]
    half = rack["clear_width_m"] / 2.
    offset = rack["offset_between_boxes_m"] if rack_name == "Rack_B" else 0.
    return np.array([half + row * pitch, half + column * pitch + offset, 0.])


def red_mask(bgr):
    hue, saturation, value = np.moveaxis(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), -1, 0)
    return ((hue < 17) | (hue > 166)) & (saturation > 95) & (value > 48)


def subpixel_peak(left, center, right):
    curvature = left - 2. * center + right
    return 0. if curvature >= -1e-7 else np.clip(.5 * (left - right) / curvature, -.5, .5)


class WristVision:
    def __init__(self, data):
        camera, self.rack = data["d435"], data["rack"]
        self.K = np.array(camera["intrinsics_px"])
        self.resolution = tuple(camera["image_wh"])
        hand_eye = np.array(camera["sdk_flange_from_color_optical"])
        hand_eye[:3, :3] = Rotation.from_matrix(hand_eye[:3, :3]).as_matrix()
        self.flange_from_camera = hand_eye
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.markers = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), parameters)

    def acquire_rack(self, image, world_from_flange, marker_ids=(3, 4)):
        pixels, ids, _ = self.markers.detectMarkers(image)
        if ids is None or not set(marker_ids).issubset(ids.ravel()):
            observed = [] if ids is None else ids.ravel().tolist()
            raise MotionError(f"The D435 needs marker IDs {list(marker_ids)} and detected {observed}.")
        xy = np.array([[-1., -1.], [-1., 1.], [1., 1.], [1., -1.]]) * self.rack["marker_side_m"] / 2.
        object_points = []
        image_points = []
        for marker_id in marker_ids:
            corners = xy if marker_id == 3 else np.roll(xy, 2, axis=0)
            corners = np.column_stack((corners + self.rack["markers"][str(marker_id)],
                                       np.full(4, self.rack["marker_z_m"])))
            object_points.extend(corners)
            image_points.extend(pixels[list(ids.ravel()).index(marker_id)].reshape(4, 2))
        model = np.array(object_points)
        observed = np.array(image_points, dtype=float)
        success, rvec, tvec = cv2.solvePnP(model, observed, self.K, None)
        if not success:
            raise MotionError("D435 rack pose could not be estimated.")
        reprojected, _ = cv2.projectPoints(model, rvec, tvec, self.K, None)
        rms = float(np.sqrt(np.mean(np.sum((observed - reprojected[:, 0]) ** 2, axis=1))))
        result = world_from_flange @ self.flange_from_camera @ transform(cv2.Rodrigues(rvec)[0], tvec[:, 0])
        if rms > 1.8 or result[2, 2] < .99:
            raise MotionError(f"Invalid D435 survey pose, reprojection RMS {rms:.2f} px.")
        return result, rms

    def project(self, world_points, world_from_flange):
        camera_from_world = np.linalg.inv(world_from_flange @ self.flange_from_camera)
        points = apply(camera_from_world, world_points)
        if np.any(points[:, 2] <= 0.):
            raise MotionError("The target lies behind the wrist camera.")
        projected = points @ self.K.T
        return projected[:, :2] / projected[:, 2:]

    def patch(self, image, world_from_flange, center, rack_xy, half, size=241):
        axes = rack_xy.copy()
        axes[2] = 0.
        axes /= np.linalg.norm(axes, axis=0)
        corners = np.array([[-half, -half], [half, -half], [half, half], [-half, half]])
        projected = self.project(corners @ axes.T + center, world_from_flange)
        last = size - 1
        if np.any(projected < 2) or np.any(projected > np.array(self.resolution) - 3):
            raise MotionError(f"D435 target patch is outside the image ({projected.round(0).tolist()}).")
        rectification = cv2.getPerspectiveTransform(projected.astype(np.float32),
                                                    np.float32([[0, 0], [last, 0], [last, last], [0, last]]))
        return cv2.warpPerspective(image, rectification, (size, size)), 2. * half / last, axes

    def tube_center(self, image, world_from_flange, expected_top, rack_xy):
        patch, scale, axes = self.patch(image, world_from_flange, expected_top, rack_xy, .012)
        origin = (patch.shape[0] - 1) // 2
        radius = .00445  # The V4 rendered lip is at 84% of the 5.3 mm cap radius.
        reach = int(np.ceil(.0064 / scale))
        y, x = np.mgrid[-reach:reach + 1, -reach:reach + 1]
        distance = np.hypot(y, x) * scale
        kernel_size = .00034
        rings = [np.exp(-.5 * ((distance - r) / kernel_size) ** 2).astype(np.float32)
                 for r in (radius, radius - .001, radius + .001)]
        lip, inside, outside = (ring / ring.sum() for ring in rings)
        correlation = cv2.filter2D(patch[:, :, 2].astype(np.float32), -1, lip - .5 * (inside + outside))
        disk = (distance < .0045).astype(np.float32)
        red_coverage = cv2.filter2D(red_mask(patch).astype(np.float32), -1, disk / disk.sum())
        y, x = np.indices(correlation.shape)
        allowed = (np.hypot(y - origin, x - origin) * scale <= .005) & (red_coverage >= .6)
        _, best, _, (u, v) = cv2.minMaxLoc(correlation, mask=allowed.astype(np.uint8))
        if best < 12.:
            raise MotionError("The source tube rim is missing or occluded in the D435 image.")
        u_sub = subpixel_peak(*correlation[v, u - 1:u + 2])
        v_sub = subpixel_peak(*correlation[v - 1:v + 2, u])
        offset = (np.array([u + u_sub, v + v_sub]) - origin) * scale
        return expected_top + axes @ offset

    def opening_center(self, image, world_from_flange, expected_opening, rack_xy, *, check_occupancy=True,
                       strip_half_width_m=.004):
        patch, scale, axes = self.patch(image, world_from_flange, expected_opening, rack_xy, .012)
        origin = (patch.shape[0] - 1) // 2
        grey = cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY).astype(float)
        red = red_mask(patch)
        central = round(.0035 / scale)
        if check_occupancy and np.mean(red[origin - central:origin + central, origin - central:origin + central]) > .25:
            raise MotionError("A tube occupies the destination slot in the D435 image.")
        grey[red] = np.nan
        half_pitch = self.rack["pitch_m"] / (2. * scale)
        search = round(.0032 / scale)
        strip_half = round(strip_half_width_m / scale)
        offsets = []
        edges = []
        for grid in (grey, grey.T):
            strip = grid[origin - strip_half:origin + strip_half + 1, :]
            samples = np.sum(np.isfinite(strip), axis=0)
            profile = np.divide(np.nansum(strip, axis=0), samples, out=np.zeros(strip.shape[1]),
                                where=samples > 0)
            smooth = gaussian_filter1d(profile, .00022 / scale)
            response = smooth - gaussian_filter1d(smooth, .0014 / scale)
            line = []
            candidates = []
            for sign in (-1, 1):
                nominal = round(origin + sign * half_pitch)
                begin, end = nominal - search, nominal + search + 1
                if not check_occupancy:
                    maxima, _ = find_peaks(response[begin - 1:end + 1], height=1.6)
                    candidates.append([int(i + begin - 1) for i in maxima if begin <= i + begin - 1 < end])
                    continue
                peak = int(begin + np.argmax(response[begin:end]))
                if response[peak] < 2.:
                    raise MotionError("D435 could not locate a destination grid divider.")
                line.append(peak + subpixel_peak(*response[peak - 1:peak + 2]))
            if not check_occupancy:
                pairs = [(left, right) for left in candidates[0] for right in candidates[1]
                         if abs((right - left) * scale - self.rack["pitch_m"]) < .0025]
                if not pairs:
                    raise MotionError("The close image does not resolve a consistent pair of grid dividers.")
                best = max(pairs, key=lambda pair: (
                    response[pair[0]] + response[pair[1]]
                    - 4.0 * abs((pair[1] - pair[0]) * scale - self.rack["pitch_m"]) / .001
                ))
                line = [peak + subpixel_peak(*response[peak - 1:peak + 2]) for peak in best]
            width = (line[1] - line[0]) * scale
            if abs(width - self.rack["pitch_m"]) > .003:
                raise MotionError(f"The detected D435 opening has an inconsistent divider spacing ({width * 1000:.1f} mm).")
            edges.append(line)
            offsets.append((np.mean(line) - origin) * scale)
        return expected_opening + axes @ offsets, edges

    def annotate(self, image, world_from_flange, expected, measured, axis_point, name):
        result = image.copy()
        for point, color, marker in ((expected, (240, 180, 50), cv2.MARKER_TILTED_CROSS),
                                     (measured, (70, 250, 120), cv2.MARKER_CROSS),
                                     (axis_point, (40, 120, 255), cv2.MARKER_CROSS)):
            x, y = self.project(np.array([point]), world_from_flange)[0]
            cv2.drawMarker(result, (round(x), round(y)), color, marker, 16, 2, cv2.LINE_AA)
        cv2.putText(result, name, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, .64, (245, 245, 245), 2, cv2.LINE_AA)
        cv2.putText(result, "nominal / detected / gripper axis", (12, image.shape[0] - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, .52, (245, 245, 245), 1, cv2.LINE_AA)
        return result
