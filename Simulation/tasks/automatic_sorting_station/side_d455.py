"""Fixed station-side RGB-D view and its modeled optical calibration."""

from dataclasses import dataclass

import cv2
import numpy as np
from station_geometry import MotionError
from station_vision import Keyframe

PRIM = "/World/Cameras/StationSideD455"
RESOLUTION = (1280, 720)
EYE_M = (1.26, -.47, 1.53)
TARGET_M = (.48, .055, .90)
HORIZONTAL_FOV_DEG = 86.
DEPTH_NEAR_M = .40
DEPTH_FAR_M = 6.


@dataclass(frozen=True)
class OpticalCamera:
    K: np.ndarray
    flange_from_camera: np.ndarray

    def __post_init__(self):
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        object.__setattr__(self, "markers", cv2.aruco.ArucoDetector(dictionary, parameters))


def author_camera(stage):
    """Author a shared RGB and depth projection in the active USD session layer."""
    from pxr import Gf, UsdGeom

    camera = UsdGeom.Camera.Define(stage, PRIM)
    world_from_usd = Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(*EYE_M), Gf.Vec3d(*TARGET_M), Gf.Vec3d(0., 0., 1.),
    ).GetInverse()
    camera.MakeMatrixXform().Set(world_from_usd)
    width, height = RESOLUTION
    horizontal_aperture = 36.
    focal_length = horizontal_aperture / (2. * np.tan(np.deg2rad(HORIZONTAL_FOV_DEG / 2.)))
    camera.CreateFocalLengthAttr(focal_length)
    camera.CreateHorizontalApertureAttr(horizontal_aperture)
    camera.CreateVerticalApertureAttr(horizontal_aperture * height / width)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.05, DEPTH_FAR_M))
    fx = width * focal_length / horizontal_aperture
    intrinsics = np.array([[fx, 0., width / 2.], [0., fx, height / 2.], [0., 0., 1.]])
    world_from_optical = np.asarray(world_from_usd).T @ np.diag([1., -1., -1., 1.])
    return {
        "model": "RealSense D455",
        "prim": PRIM,
        "calibration": "modeled pinhole with aligned metric depth",
        "image_wh": RESOLUTION,
        "eye_world_m": EYE_M,
        "target_world_m": TARGET_M,
        "horizontal_fov_deg": HORIZONTAL_FOV_DEG,
        "depth_range_m": (DEPTH_NEAR_M, DEPTH_FAR_M),
        "intrinsics_px": intrinsics.tolist(),
        "world_from_color_optical": world_from_optical.tolist(),
    }


class RGBDStream:
    """Read RGB and aligned axial depth after the caller updates all render products."""

    def __init__(self, replicator, path, resolution, *, depth_range=None):
        self.product = replicator.create.render_product(path, resolution)
        self.sensors = tuple(replicator.AnnotatorRegistry.get_annotator(name)
                             for name in ("rgb", "distance_to_image_plane"))
        for sensor in self.sensors:
            sensor.attach([self.product.path])
        self.shape = tuple(resolution[::-1])
        self.depth_range = depth_range

    def frame(self, world_from_flange, captured_at):
        rgb, depth = (sensor.get_data() for sensor in self.sensors)
        if (not isinstance(rgb, np.ndarray) or rgb.shape[:2] != self.shape
                or not isinstance(depth, np.ndarray) or depth.size != np.prod(self.shape)):
            raise MotionError("The station RGB-D stream returned an invalid image pair.")
        bgr = cv2.cvtColor(rgb[:, :, :3], cv2.COLOR_RGB2BGR)
        depth = depth.reshape(self.shape).copy()
        if self.depth_range is not None:
            near, far = self.depth_range
            depth[(depth < near) | (depth > far)] = np.inf
        return Keyframe(bgr, depth, world_from_flange, captured_at)

    def try_frame(self, world_from_flange, captured_at):
        try:
            return self.frame(world_from_flange, captured_at)
        except MotionError:
            return None

    def close(self):
        for sensor in self.sensors:
            sensor.detach([self.product.path])
        self.product.destroy()
