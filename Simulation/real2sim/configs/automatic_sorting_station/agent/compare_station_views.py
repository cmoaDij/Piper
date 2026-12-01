"""Review the real photographs against renders from the fitted USD cameras."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw


def marker_corners(image):
    args = cv2.aruco.DetectorParameters()
    args.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), args)
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
    return {} if ids is None else {int(i): pixels.reshape(4, 2) for i, pixels in zip(ids.ravel(), corners)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--photos", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--renders", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    calibration = json.loads(args.calibration.read_text())
    panel_width, panel_height = 720, 540
    report = {"render_method": "Isaac Sim 5.1 RTX", "scale_reference": calibration["metric_scale_source"], "views": {}}
    rows = []
    for name, camera in calibration["views"].items():
        exact = cv2.imread(str(args.photos / f"{name}.jpg"))
        render = cv2.imread(str(args.renders / f"{name}.png"))
        if exact is None or render is None:
            raise ValueError(f"Missing original or rendered image for {name}")
        image = cv2.undistort(exact, np.array(camera["intrinsics_px"]), np.array(camera["distortion"]))
        raster = render.shape[1], render.shape[0]
        ref = cv2.resize(image, raster, interpolation=cv2.INTER_AREA)
        before, after = marker_corners(ref), marker_corners(render)
        matches = sorted(set(before) & set(after))
        residual = np.concatenate([np.linalg.norm(before[i] - after[i], axis=1) for i in matches]) if matches else None
        report["views"][name] = {"reference_sha256": camera["source_sha256"], "raster_wh": list(raster),
            "reference_marker_ids": sorted(before), "render_marker_ids": sorted(after), "paired_ids": matches,
            "paired_corner_rms_px": None if residual is None else float(np.sqrt(np.mean(residual**2))),
            "paired_corner_max_px": None if residual is None else float(residual.max())}
        if name in ("view_01", "view_04"):
            rows.append((ref, render))
    title_h = 28
    preview = Image.new("RGB", (2 * panel_width, title_h + len(rows) * panel_height), (244, 245, 246))
    text = ImageDraw.Draw(preview)
    text.text((10, 8), "Reference photograph", fill=(23, 31, 39))
    text.text((panel_width + 10, 8), "Isaac Sim", fill=(23, 31, 39))
    for row, pair in enumerate(rows):
        for col, view in enumerate(pair):
            pixels = cv2.cvtColor(cv2.resize(view, (panel_width, panel_height), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
            preview.paste(Image.fromarray(pixels), (col * panel_width, row * panel_height + title_h))
    args.output.mkdir(mode=0o700, parents=True, exist_ok=False)
    preview.save(args.output / "matched_views.jpg", quality=92)
    (args.output / "alignment_report.json").write_text(json.dumps(report, indent=2) + "\n")
    for name, data in report["views"].items():
        print(name, data["paired_ids"], data["paired_corner_rms_px"])


if __name__ == "__main__":
    main()
