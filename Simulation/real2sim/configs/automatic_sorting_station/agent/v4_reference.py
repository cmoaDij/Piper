"""Read the V4 observation and project the documented rack geometry into it."""

import hashlib
from pathlib import Path

import cv2
import numpy as np


ROOT = "/World/Workstation"
ARM = ROOT + "/Robot"
RACK_FRAME = ROOT + "/RackFrame"
SDK_FLANGE = ARM + "/flange_link/SDKFlange"
WRIST = SDK_FLANGE + "/WristCamera"
ROW_NAMES = "ABCDEFGHJK"
MARKER_IDS = (4, 3)
OPENCV_FROM_USD_CAMERA = np.diag([1., -1., -1., 1.])
CONFIG = Path(__file__).resolve().parents[1] / "v4_station.json"


def homogeneous(rotation, translation):
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def exact_rotation(matrix):
    """Remove rounding from rotations transcribed at nine decimal places."""
    transform = np.asarray(matrix, dtype=float).copy()
    u, _, v = np.linalg.svd(transform[:3, :3])
    transform[:3, :3] = u @ v
    if np.linalg.det(transform[:3, :3]) < 0.:
        raise ValueError("An assembly transform has a reflected rotation")
    return transform


def slots_in_rack(spec, box_number, z=0.):
    indices = np.arange(10, dtype=float)
    axis = spec["clear_width_m"] / 2. + indices * spec["pitch_m"]
    box_y = (box_number - 1) * spec["offset_between_boxes_m"]
    x, y = np.meshgrid(axis, axis + box_y, indexing="ij")
    return np.stack((x, y, np.full_like(x, z)), axis=-1)


def marker_corners(spec):
    offset = spec["marker_side_m"] / 2.
    corners = offset * np.array([[-1., -1.], [-1., 1.], [1., 1.], [1., -1.]])
    result = {}
    for marker_id in MARKER_IDS:
        center = spec["markers"][str(marker_id)]
        xy = center + (corners if marker_id == 3 else np.roll(corners, 2, axis=0))
        result[marker_id] = np.column_stack((xy, np.full(4, spec["marker_z_m"])))
    return result


def observed_markers(image):
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(image)
    if ids is None or len(ids) != 2 or set(ids.ravel()) != set(MARKER_IDS):
        raise ValueError("Expected ArUco markers 4 and 3 in the V4 observation")
    return {int(i): pts.reshape(4, 2).astype(float) for i, pts in zip(ids.ravel(), corners)}


def project(points, camera_from_rack, intrinsics):
    xyz = points @ camera_from_rack[:3, :3].T + camera_from_rack[:3, 3]
    xyz = xyz @ np.asarray(intrinsics).T
    return xyz[..., :2] / xyz[..., 2:]


def observe_v4(image_path, config):
    image = cv2.imread(str(image_path))
    camera = config["d435"]
    if image is None or list(image.shape[1::-1]) != camera["image_wh"]:
        raise ValueError("Expected the original 640 by 480 V4 camera image")
    intrinsics = np.array(camera["intrinsics_px"])
    rack = config["rack"]
    reference = observed_markers(image)
    xyz = np.concatenate(list(marker_corners(rack).values()))
    uv = np.concatenate([reference[marker_id] for marker_id in MARKER_IDS])
    ok, rotation, translation = cv2.solvePnP(xyz, uv, intrinsics, None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("Could not register the recorded V4 observation")
    camera_from_rack = homogeneous(cv2.Rodrigues(rotation)[0], translation.ravel())
    diff = project(xyz, camera_from_rack, intrinsics) - uv

    hue, saturation, value = np.moveaxis(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), 2, 0)
    red = ((hue <= 12) | (hue >= 168)) & (saturation >= 80) & (value >= 40)
    rows, cols = np.indices(red.shape)
    occupancy, red_ratios = {}, {}
    for box_number, name, pixel_shift in ((1, "Rack_A", (5, 3)), (2, "Rack_B", (0, 0))):
        points = slots_in_rack(rack, box_number, rack["tube_top_m"]).reshape(-1, 3)
        pixels = project(points, camera_from_rack, intrinsics)
        pitch = rack["pitch_m"]
        projected_dx = project(points + [pitch, 0., 0.], camera_from_rack, intrinsics) - pixels
        projected_dy = project(points + [0., pitch, 0.], camera_from_rack, intrinsics) - pixels
        radius = .15 * (np.linalg.norm(projected_dx, axis=1) + np.linalg.norm(projected_dy, axis=1))
        ratios = []
        for (x, y), r in zip(pixels + pixel_shift, radius):
            inside = (cols-x)**2 + (rows-y)**2 <= r*r
            ratios.append(float(red[inside].mean()))
        ratio_grid = np.asarray(ratios).reshape(10, 10)
        occupancy[name] = ["".join("1" if item >= .5 else "0" for item in row) for row in ratio_grid]
        red_ratios[name] = ratio_grid.tolist()
    return {"image_sha256": hashlib.sha256(image_path.read_bytes()).hexdigest(),
            "camera_from_rack": camera_from_rack.tolist(),
            "reprojection_rms_px": float(np.sqrt(np.mean(np.sum(diff**2, axis=1)))),
            "markers_px": {str(i): reference[i].tolist() for i in MARKER_IDS},
            "occupancy": occupancy, "red_fraction_by_slot": red_ratios}
