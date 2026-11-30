"""Record time-aligned Isaac Sim camera frames as a single H.264 movie."""

import shutil
import subprocess

import cv2
import numpy as np


class CycleVideo:
    rate = 10
    overview_size = (1080, 810)
    render_size = (960, 720)
    frame_size = (1440, 810)
    captions = {
        "move_to_observation": "Move to observation",
        "survey": "Inspect source and destination",
        "approach_pick": "Straight rack-aligned approach",
        "align_pick": "D435 pick alignment",
        "descend_pick": "Forward D435 - vertical pickup",
        "clamp": "Close jaws",
        "verify_grip": "Verify grip",
        "lift_clear": "Lift clear of the rack",
        "approach_scanner": "Carry vial to scanner",
        "scan": "Rotate vial until QR is read",
        "align_after_scan": "Restore the forward D435 angle",
        "transfer": "Carry vial to destination",
        "align_place": "D435 placement alignment",
        "insert": "Forward D435 - vertical placement",
        "recover_insert": "Retract vertically after the insertion interlock",
        "release": "Release the vial",
        "retreat": "Retract the arm",
        "verify": "Verify seating",
        "update_record": "Update the vial record",
        "close_lid": "Push the lid along its hinge",
        "observe_box": "Inspect the box and its support with the D435",
        "grip_box": "Establish force at both box contacts",
        "lift_box": "Trial lift with both arms",
        "carry_box": "Move both arms together",
        "seat_box": "Verify support before releasing the box",
        "open_lid": "Open the lid and inspect the retained vials",
    }

    def __init__(self, output):
        self.output = output
        self.frames = 0
        self.partial = output / "sorting_cycle_partial.mp4"
        encoder = shutil.which("ffmpeg")
        if encoder is None:
            raise RuntimeError("FFmpeg is required to record a sorting video.")
        width, height = self.frame_size
        with (output / "ffmpeg.log").open("wb") as log:
            self.process = subprocess.Popen([
                encoder, "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pixel_format", "bgr24",
                "-video_size", f"{width}x{height}", "-framerate", str(self.rate), "-i", "-", "-an",
                "-c:v", "libx264", "-preset", "fast", "-crf", "18", "-pix_fmt", "yuv420p", "-threads", "4",
                "-g", str(self.rate * 2), "-movflags", "+frag_keyframe+empty_moov+default_base_moof",
                str(self.partial),
            ], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=log)

    @staticmethod
    def text(image, value, origin, *, scale=.58, color=(232, 236, 240)):
        cv2.putText(image, value, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)

    def append(self, overview, wrist, state, seconds, *, route, inspection, qr, scanner_frame, scan_attempt, updated,
               skill_result=None, vial_skills=False, repetitions=1):
        width, height = self.frame_size
        canvas = np.full((height, width, 3), (24, 24, 28), dtype=np.uint8)
        x_max, y_max = self.overview_size
        scale = min(x_max / overview.shape[1], y_max / overview.shape[0])
        w, h = round(overview.shape[1] * scale), round(overview.shape[0] * scale)
        x, y = (x_max - w) // 2, (y_max - h) // 2
        canvas[y:y + h, x:x + w] = cv2.resize(overview, (w, h), interpolation=cv2.INTER_LINEAR)
        canvas[:76, :self.overview_size[0]] = canvas[:76, :self.overview_size[0]] * .30
        self.text(canvas, "PIPER-X SORTING STATION", (24, 28), scale=.66)
        caption = self.captions[state]
        if updated and state in {"verify", "update_record"}:
            caption = "Placement verified and record updated"
        self.text(canvas, caption, (24, 57), scale=.8)
        self.text(canvas, f"{seconds:05.1f} s", (966, 47), scale=.63)

        self.text(canvas, "WRIST D435", (1100, 26), scale=.56)
        canvas[39:279, 1100:1420] = cv2.resize(wrist, (320, 240), interpolation=cv2.INTER_AREA)
        if vial_skills:
            self.text(canvas, "V4 SKILL CONTROLLER", (1100, 321), scale=.56)
            if skill_result:
                status = skill_result["status"].replace("_", " ").title()
                name = skill_result["skill"].replace("_", " ").capitalize()
                self.text(canvas, name, (1100, 365))
                self.text(canvas, status, (1100, 397), color=(150, 214, 239))
        elif scanner_frame is None:
            self.text(canvas, "EW-3200 SCANNER", (1100, 321), scale=.56)
            canvas[334:574, 1100:1420] = (37, 39, 44)
            self.text(canvas, "Waiting for a vial", (1157, 462), color=(170, 173, 178))
        else:
            self.text(canvas, "EW-3200 SCANNER", (1100, 321), scale=.56)
            canvas[334:574, 1100:1420] = cv2.resize(scanner_frame, (320, 240), interpolation=cv2.INTER_AREA)

        self.text(canvas, route, (1100, 617), scale=.6)
        if inspection:
            self.text(canvas, "Initial inspection", (1100, 643), scale=.47, color=(170, 173, 178))
            self.text(canvas, "Source occupied", (1100, 666), color=(155, 227, 172))
            self.text(canvas, "Destination empty", (1100, 690), color=(155, 227, 172))
        if qr:
            self.text(canvas, f"QR  {qr}", (1100, 724), scale=.78, color=(155, 227, 172))
        if scan_attempt is not None:
            angle = scan_attempt["yaw_deg"]
            status = scan_attempt["status"]
            self.text(canvas, f'View {scan_attempt["number"]}  {angle:.0f} deg  {status}', (1100, 751), scale=.49)
        if updated:
            self.text(canvas, "Inventory updated", (1100, 773), color=(155, 227, 172))
        frame = canvas.tobytes()
        for _ in range(repetitions):
            self.process.stdin.write(frame)
            self.frames += 1

    def close(self, complete):
        self.process.stdin.close()
        if self.process.wait(timeout=45) != 0 or (complete and self.frames == 0):
            raise RuntimeError("FFmpeg did not encode the camera frames. See ffmpeg.log.")
        if self.frames == 0:
            return {"frames": 0}
        path = self.partial
        if complete:
            path = self.output / "sorting_cycle.mp4"
            self.partial.replace(path)
        return {"file": path.name, "frames": self.frames, "fps": self.rate,
                "size_px": list(self.frame_size), "duration_s": self.frames / self.rate}
