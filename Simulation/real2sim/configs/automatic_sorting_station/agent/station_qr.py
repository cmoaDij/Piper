"""Encode synthetic vial labels and read codes from rendered scanner frames."""

import math

import cv2
import numpy as np


SCANNER_PATH = "/World/Workstation/BarcodeScanner"
SCANNER_CAMERA = SCANNER_PATH + "/ReadingView"


def vial_payload(rack, row, column):
    return f"{rack[-1]}{row:02d}{column:02d}"


def label_atlas(racks, path):
    payloads = [vial_payload(name, row, column) for name, rack in racks.items()
                for row, values in enumerate(rack["occupancy"], 1)
                for column, occupied in enumerate(values, 1) if occupied == "1"]
    if not payloads:
        return {}
    columns = min(12, len(payloads))
    rows = math.ceil(len(payloads) / columns)
    tile = 29 * 8  # 21 symbol modules and four quiet modules on each edge.
    width, height = columns * tile, rows * tile
    atlas = np.full((height, width), 255, dtype=np.uint8)
    options = cv2.QRCodeEncoder_Params()
    options.version = 1
    options.mode = cv2.QRCodeEncoder_MODE_BYTE
    options.correction_level = cv2.QRCodeEncoder_CORRECT_LEVEL_M
    encoder = cv2.QRCodeEncoder_create(options)
    regions = {}
    for i, payload in enumerate(payloads):
        printed = encoder.encode(payload)
        ink_y, ink_x = np.nonzero(printed == 0)
        symbol = printed[ink_y.min():ink_y.max()+1, ink_x.min():ink_x.max()+1]
        if symbol.shape != (21, 21):
            raise ValueError(f"Expected a version-one symbol for {payload}")
        quiet = np.pad(symbol, 4, constant_values=255)
        label = cv2.resize(quiet, (tile, tile), interpolation=cv2.INTER_NEAREST)
        row, column = divmod(i, columns)
        x, y = column * tile, row * tile
        atlas[y:y+tile, x:x+tile] = label
        regions[payload] = ((x+.5)/width, 1-(y+tile-.5)/height, (x+tile-.5)/width, 1-(y+.5)/height)
    if not cv2.imwrite(str(path), atlas):
        raise OSError(f"Could not save the QR label atlas to {path}")
    return regions


def decode_frame(frame, detector, minimum_contrast=0.):
    frame = np.asarray(frame)
    if frame.ndim != 3 or frame.shape[2] not in (3, 4) or not frame.size or frame.dtype != np.uint8:
        raise ValueError("Expected an RGB or RGBA byte image from the scanner camera")
    gray = cv2.cvtColor(frame[..., :3], cv2.COLOR_RGB2GRAY)
    payload, corners, _ = detector.detectAndDecode(gray)
    if not minimum_contrast:
        return payload or None
    if not payload:
        # Small or skewed symbols at the aim point can fall between pixels in the first pass.
        h, w = gray.shape
        y, x = h//5, w//5
        crop = cv2.resize(gray[y:h-y, x:w-x], None, fx=3., fy=3., interpolation=cv2.INTER_CUBIC)
        payload, corners, _ = detector.detectAndDecode(crop)
        if not payload:
            return None
        corners = corners/3. + [x, y]
    # Evaluate contrast in the original sensor image, even if the detector used the resized crop.
    plane = np.array([[0., 0.], [83., 0.], [83., 83.], [0., 83.]], dtype=np.float32)
    warp = cv2.getPerspectiveTransform(corners.reshape(4, 2).astype(np.float32), plane)
    symbol = cv2.warpPerspective(gray, warp, (84, 84))
    dark, light = np.percentile(symbol, [10., 90.])
    contrast = (light-dark)/max(light, 1.)
    return payload if contrast >= minimum_contrast else None
