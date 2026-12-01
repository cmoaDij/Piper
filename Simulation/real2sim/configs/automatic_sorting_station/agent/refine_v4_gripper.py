"""Register the two STEP fingers to the recorded D435 image and package a V4 derivative."""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdUtils
from scipy.optimize import least_squares

from build_v4_station import usd_matrix
from v4_reference import ARM, CONFIG, OPENCV_FROM_USD_CAMERA, SDK_FLANGE, WRIST, project


DEFAULT_LANDMARKS = CONFIG.with_name("v4_gripper_observation.json")
SCENE_NAME = "automatic_sorting_station"
EVIDENCE_FILE = "v4_scene_evidence.json"


def world_from_prim(stage, cache, path):
    return np.array(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T


def projection_geometry(stage, initial_opening):
    cache = UsdGeom.XformCache()
    world_from_flange = world_from_prim(stage, cache, SDK_FLANGE)
    flange_from_world = np.linalg.inv(world_from_flange)
    world_from_cv = world_from_prim(stage, cache, WRIST+"/OpticalView") @ OPENCV_FROM_USD_CAMERA
    camera_from_flange = np.linalg.inv(world_from_cv) @ world_from_flange
    jaws = []
    for index in (2, 1):
        path = f"{ARM}/gripper_link{index}"
        mesh_path = path + "/FingerCAD/Surface"
        jaw = UsdGeom.Mesh.Get(stage, mesh_path)
        shape = np.array(jaw.GetPointsAttr().Get())
        triangles = np.array(jaw.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
        edges = np.unique(np.sort(np.concatenate([triangles[:, [0, 1]], triangles[:, [1, 2]],
                                                  triangles[:, [2, 0]]]), axis=1), axis=0)
        flange_from_link = flange_from_world @ world_from_prim(stage, cache, path)
        flange_from_mesh = flange_from_world @ world_from_prim(stage, cache, mesh_path)
        outward = flange_from_link[:3, 2]
        rest_translation = flange_from_mesh[:3, 3] - initial_opening/2. * outward
        neutral_vertices = shape @ flange_from_mesh[:3, :3].T + rest_translation
        jaws.append({"link": path, "flange_from_link": flange_from_link, "neutral_vertices": neutral_vertices,
                     "outward": outward, "edges": edges})
    return camera_from_flange, jaws


def projected_profile(jaws, camera_from_flange, intrinsics, shift_m, opening_m, rows):
    tips, profiles = [], []
    for jaw in jaws:
        pose = shift_m + opening_m/2. * jaw["outward"]
        pixels = project(jaw["neutral_vertices"] + pose, camera_from_flange, intrinsics)
        min_y = float(pixels[:, 1].min())
        top_x = pixels[pixels[:, 1] <= min_y+3., 0]
        center_u = (top_x.min()+top_x.max())/2.
        tips.append((center_u, min_y))
        start, end = pixels[jaw["edges"].T]
        y0, y1 = np.minimum(start[:, 1], end[:, 1]), np.maximum(start[:, 1], end[:, 1])
        extent = []
        for row in rows:
            hit = (y0 <= row) & (y1 >= row) & (y1-y0 > 1e-8)
            if not hit.any():
                extent.append((center_u, center_u))
                continue
            a, b = start[hit], end[hit]
            roots = a[:, 0] + (b[:, 0]-a[:, 0]) * (row-a[:, 1])/(b[:, 1]-a[:, 1])
            extent.append((roots.min(), roots.max()))
        profiles.append(np.asarray(extent).reshape(-1, 2))
    return np.asarray(tips), np.hstack(profiles)


def fit_registration(stage, geometry, landmarks):
    initial_opening = geometry["robot"]["initial_gripper_command_m"]
    low, high = landmarks["survey_opening_range_m"]
    if not 0. <= low < high <= geometry["robot"]["max_gripper_command_m"]:
        raise ValueError("Observation opening range exceeds the V4 gripper limits")
    camera, jaws = projection_geometry(stage, initial_opening)
    intrinsics = geometry["d435"]["intrinsics_px"]
    reference_tips = np.array(landmarks["tip_centers_px"])
    scanlines = np.array(landmarks["silhouette_scanlines_px"])
    rows, columns = scanlines[:, 0], scanlines[:, 1:]
    weight = np.where(rows < 400, 1., .75)[:, None] * np.array([1., .8, .8, 1.])
    seam_rows = rows >= landmarks["visible_seam_from_v_px"]
    reference_gap = columns[seam_rows, 2] - columns[seam_rows, 1]

    def features(shift_mm, at_opening):
        return projected_profile(jaws, camera, intrinsics, np.asarray(shift_mm)/1000., at_opening, rows)

    def cost(parameters):
        tips, profile = features(parameters[:3], parameters[3]/1000.)
        gap = profile[seam_rows, 2] - profile[seam_rows, 1]
        return np.r_[((tips-reference_tips)*[1., 1.6]).ravel(), ((profile-columns)*weight).ravel(), gap-reference_gap]

    # The fiducials already register the camera. Fit a common translation of the metric STEP meshes.
    seed = [-6.6, 0., 10., 1000.*(.84*low+.16*high)]
    fit = least_squares(cost, seed, bounds=([-20., -20., -20., 1000.*low], [20., 20., 20., 1000.*high]),
                        loss="soft_l1", f_scale=2., diff_step=.0005)
    if not fit.success:
        raise RuntimeError(f"Could not fit the wrist silhouette: {fit.message}")

    def score(shift_mm, at_opening):
        tips, profile = features(shift_mm, at_opening)
        samples = np.r_[(tips-reference_tips).ravel(), (profile-columns).ravel()]
        return {"opening_m": at_opening, "tips_px": tips.tolist(), "scanline_u_px": profile.tolist(),
                "coordinate_rms_px": float(np.sqrt(np.mean(samples**2)))}

    before = score(np.zeros(3), initial_opening)
    shift_mm, opening = fit.x[:3], float(fit.x[3]/1000.)
    after = score(shift_mm, opening)
    holdout = landmarks["holdout"]
    holdout_before, _ = features(np.zeros(3), holdout["comparison_opening_m"])
    holdout_after, _ = features(shift_mm, holdout["comparison_opening_m"])
    holdout_tips = np.array(holdout["approximate_tip_centers_px"])
    error = np.linalg.norm(holdout_after-holdout_tips, axis=1)
    if after["coordinate_rms_px"] >= 5. or after["coordinate_rms_px"] >= before["coordinate_rms_px"]*.25 or error.max() > 12.:
        raise RuntimeError(f"The fit missed the visible finger contours. Survey RMS {after['coordinate_rms_px']:.2f} px, "
                           f"F6 tip errors {error.tolist()}")
    return jaws, {"translation_in_sdk_flange_m": (shift_mm/1000.).tolist(), "survey_opening_m": opening,
                  "before": before, "after": after,
                  "f6_comparison": {"opening_m": holdout["comparison_opening_m"],
                                    "observed_tips_px": holdout["approximate_tip_centers_px"],
                                    "before_tips_px": holdout_before.tolist(), "after_tips_px": holdout_after.tolist(),
                                    "after_tip_errors_px": error.tolist()}}


def update_assembly(stage, jaws, fit):
    shift = np.array(fit["translation_in_sdk_flange_m"])
    opening = fit["survey_opening_m"]
    change = opening-fit["before"]["opening_m"]
    for jaw in jaws:
        part_path = jaw["link"] + "/FingerCAD"
        part = UsdGeom.Xformable(stage.GetPrimAtPath(part_path))
        transform = np.array(part.GetLocalTransformation()).T
        transform[:3, 3] += jaw["flange_from_link"][:3, :3].T @ shift
        part.GetOrderedXformOps()[0].Set(usd_matrix(transform))

    for name, ratio in (("gripper", 1.), ("gripper_joint1", .5), ("gripper_joint2", -.5)):
        prim = stage.GetPrimAtPath(f"{ARM}/joints/{name}")
        joint = UsdPhysics.PrismaticJoint(prim)
        prim.GetAttribute("state:linear:physics:position").Set(opening*ratio)
        if name == "gripper":
            UsdPhysics.DriveAPI(prim, "linear").GetTargetPositionAttr().Set(opening)
        body_path, = joint.GetBody1Rel().GetTargets()
        body = stage.GetPrimAtPath(body_path)
        local = UsdGeom.Xformable(body).GetLocalTransformation()
        # The two mirrored finger bodies move outward along their own +Z axes.
        distance = change if name == "gripper" else change/2.
        position = local.ExtractTranslation() + local.TransformDir(Gf.Vec3d(0., 0., distance))
        body.GetAttribute("xformOp:translate:home").Set(position)
    stage.GetPrimAtPath(ARM).SetCustomDataByKey("gripperVisualRegistration", "V4 observation 1, common rigid translation")


def build(base, output, reference, landmark_file):
    landmarks = json.loads(landmark_file.read_text())
    evidence = json.loads((base/EVIDENCE_FILE).read_text())
    image_hash = hashlib.sha256(reference.read_bytes()).hexdigest()
    if image_hash != evidence["observation"]["image_sha256"] or landmarks["image_wh"] != evidence["geometry"]["d435"]["image_wh"]:
        raise ValueError("The landmarks must refer to the original observation used in the base scene")
    if output.exists():
        raise FileExistsError(f"Use a fresh revision directory: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".gripper-fit-", dir=output.parent) as scratch:
        folder = Path(scratch)/"scene"
        folder.mkdir()
        for name in ("cad", "textures"):
            shutil.copytree(base/name, folder/name)
        for name in ("d435.usdc", "D435-LICENSE.txt", "d435_provenance.json", "piper_x.usdc", "Piper-X-LICENSE.txt",
                     "piper_x_provenance.json", "vial.usdc", f"{SCENE_NAME}.usda"):
            shutil.copyfile(base/name, folder/name)
        scene_file = folder/f"{SCENE_NAME}.usda"
        stage = Usd.Stage.Open(str(scene_file))
        jaws, fit = fit_registration(stage, evidence["geometry"], landmarks)
        update_assembly(stage, jaws, fit)
        stage.Save()
        package = folder/f"{SCENE_NAME}.usdz"
        if not UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(scene_file)), str(package)):
            raise RuntimeError("Could not package the refined workstation")

        fit["source_sha256"] = hashlib.sha256(package.read_bytes()).hexdigest()
        fit["baseline_sha256"] = hashlib.sha256((base/f"{SCENE_NAME}.usdz").read_bytes()).hexdigest()
        fit["reference_image_sha256"] = image_hash
        fit["landmarks"] = landmarks
        evidence["geometry"]["robot"]["initial_gripper_command_m"] = fit["survey_opening_m"]
        evidence["gripper_registration"] = {"reference_image_sha256": image_hash,
                                            "translation_in_sdk_flange_m": fit["translation_in_sdk_flange_m"]}
        for name, data in ((EVIDENCE_FILE, evidence), ("gripper_registration.json", fit)):
            (folder/name).write_text(json.dumps(data, indent=2) + "\n")
        folder.rename(output)
    print(json.dumps({"scene": str(output/f"{SCENE_NAME}.usdz"), "shift_mm": (np.array(fit["translation_in_sdk_flange_m"])*1000).tolist(),
                      "before_rms_px": fit["before"]["coordinate_rms_px"], "after_rms_px": fit["after"]["coordinate_rms_px"]}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, required=True)
    parser.add_argument("--reference-image", type=Path, required=True)
    parser.add_argument("--landmarks", type=Path, default=DEFAULT_LANDMARKS)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    build(args.base.resolve(strict=True), args.output.resolve(), args.reference_image.resolve(strict=True), args.landmarks.resolve(strict=True))


if __name__ == "__main__":
    main()
