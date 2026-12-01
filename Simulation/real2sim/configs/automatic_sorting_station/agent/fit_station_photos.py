"""Recover the workstation photo cameras from the two observed ArUco markers."""

import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares


TAG_RED = 4
TAG_YELLOW = 3
TAG_ORDER = (TAG_RED, TAG_YELLOW)


def read_markers(paths):
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), params)
    records = []
    size = None
    for path in paths:
        photo = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if photo is None:
            raise ValueError(f"Unreadable photograph: {path}")
        width, height = photo.shape[::-1]
        if size is not None and size != (width, height):
            raise ValueError("The joint calibration assumes a shared image size")
        size = width, height
        corners, ids, _ = detector.detectMarkers(photo)
        if ids is None or len(ids) != 2 or set(ids.ravel()) != set(TAG_ORDER):
            raise ValueError(f"Expected one red-side and one yellow-side marker in {path}")
        records.append({int(i): pts.reshape(4, 2).astype(np.float64) for i, pts in zip(ids.ravel(), corners)})
    return size, records


def intrinsics(size, focal_px):
    width, height = size
    return np.array([[focal_px, 0., width / 2], [0., focal_px, height / 2], [0., 0., 1.]])


def square(size):
    return size / 2 * np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])


def plane_points(pixels, camera, z):
    """Intersect pixels in the original image raster with a constant-height plane."""
    rotation = np.array(camera["rotation_world_to_camera"])
    origin = -rotation.T @ np.array(camera["translation_world_to_camera_m"])
    rays = cv2.undistortPoints(np.asarray(pixels, dtype=np.float64).reshape(-1, 1, 2),
                               np.array(camera["intrinsics_px"]), np.array(camera["distortion"])).reshape(-1, 2)
    directions = np.column_stack((rays, np.ones(len(rays)))) @ rotation
    return origin + directions * ((z - origin[2]) / directions[:, 2])[:, None]


def solve_cameras(paths, marker_size):
    size, markers = read_markers(paths)
    standard = square(marker_size)
    # The red marker is printed 180 degrees from the yellow marker in the robot-facing view.
    red = standard[[2, 3, 0, 1]]
    def points(red_and_yellow):
        x, y, theta = red_and_yellow
        co, si = np.cos(theta), np.sin(theta)
        yellow = standard @ np.array([[co, si, 0.], [-si, co, 0.], [0., 0., 1.]]) + [x, y, 0.]
        return np.vstack((red, yellow))

    focal = 0.65 * size[0]
    linear_camera = intrinsics(size, focal)
    extrinsics, yellow_centers = [], []
    for found in markers:
        ok, rvec, trans = cv2.solvePnP(red, found[TAG_RED], linear_camera, None, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            raise RuntimeError("The red marker did not provide an initial camera pose")
        rotation = cv2.Rodrigues(rvec)[0]
        extrinsics.extend(np.r_[rvec.ravel(), trans.ravel()])
        center = plane_points(found[TAG_YELLOW], {"intrinsics_px": linear_camera,
            "distortion": [0., 0., 0., 0.], "rotation_world_to_camera": rotation,
            "translation_world_to_camera_m": trans.ravel()}, 0.).mean(axis=0)
        yellow_centers.append(center[:2])
    target = [np.vstack([found[i] for i in TAG_ORDER]) for found in markers]

    def project(parameters):
        camera = intrinsics(size, parameters[0])
        distortion = np.array([parameters[1], 0., 0., 0.])
        coords = points(parameters[2:5])
        return [cv2.projectPoints(coords, rvec, trans, camera, distortion)[0].reshape(8, 2)
                for rvec, trans in parameters[5:].reshape(-1, 2, 3)]

    def residual(parameters):
        return (np.array(project(parameters)) - target).ravel()

    center = np.median(yellow_centers, axis=0)
    initial = np.r_[focal, 0., center, 0., extrinsics]
    lower = np.r_[size[0] * 0.36, -0.22, 0.12, -0.12, -0.42, [-np.inf] * len(extrinsics)]
    upper = np.r_[size[0] * 1.1, 0.22, 0.85, 0.12, 0.42, [np.inf] * len(extrinsics)]
    fitted = least_squares(residual, initial, bounds=(lower, upper), x_scale="jac", loss="soft_l1", f_scale=1.8)
    if not fitted.success:
        raise RuntimeError(f"Marker calibration failed: {fitted.message}")
    coeff = fitted.x
    camera = intrinsics(size, coeff[0])
    distortion = [float(coeff[1]), 0., 0., 0.]
    projected = project(coeff)
    views = {}
    for path, observed, coords, (rvec, trans) in zip(paths, target, projected, coeff[5:].reshape(-1, 2, 3), strict=True):
        rotation = cv2.Rodrigues(rvec)[0]
        eye = -rotation.T @ trans
        if eye[2] <= 0:
            raise RuntimeError(f"Camera below the plate in {path}")
        error = np.linalg.norm(coords - observed, axis=1)
        views[path.stem] = {"source_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "intrinsics_px": camera.tolist(), "distortion": distortion, "rotation_world_to_camera": rotation.tolist(),
            "translation_world_to_camera_m": trans.tolist(), "camera_center_m": eye.tolist(),
            "observed_corners_px": observed.tolist(), "projected_corners_px": coords.tolist(),
            "rms_reprojection_px": float(np.sqrt(np.mean(error**2))), "max_reprojection_px": float(error.max())}
    return {"image_wh": list(size), "marker_dictionary": "DICT_4X4_50", "marker_ids": list(TAG_ORDER),
            "assumed_black_marker_side_m": marker_size, "metric_scale_source": "assumed marker side, unmeasured",
            "frame": "Origin at red marker center, X toward yellow marker, Y toward the open lids, Z up",
            "yellow_marker_xy_yaw_rad": coeff[2:5].tolist(), "markers_xyz_m": points(coeff[2:5]).tolist(), "views": views}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--photos", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--marker-side-m", type=float, default=0.05)
    args = parser.parse_args()
    paths = sorted(args.photos.glob("view_*.jpg"))
    if len(paths) < 3 or args.marker_side_m <= 0:
        parser.error("supply at least three views and a positive marker size")
    report = solve_cameras(paths, args.marker_side_m)
    with args.output.open("x") as stream:
        json.dump(report, stream, indent=2)
        stream.write("\n")
    for view, data in report["views"].items():
        print(f"{view} marker reprojection RMS {data['rms_reprojection_px']:.2f}px")


if __name__ == "__main__":
    main()
