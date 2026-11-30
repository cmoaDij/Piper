"""V4 vertical placement motion and the local insertion interlock."""

from collections import deque
from dataclasses import asdict, dataclass
from math import isfinite

import numpy as np

from station_skills import Obstructed, StationError


@dataclass(frozen=True)
class Feedback:
    time_s: float
    j2_current_a: float
    jaw_force_n: float
    jaw_gap_m: float


@dataclass(frozen=True)
class GripCalibration:
    min_force_n: float
    min_held_gap_m: float
    max_held_gap_m: float

    def __post_init__(self):
        if (not all(isfinite(value) for value in asdict(self).values()) or self.min_force_n <= 0
                or not 0 <= self.min_held_gap_m < self.max_held_gap_m):
            raise ValueError("Invalid calibrated vial grip limits.")

    def held(self, sample):
        if not all(isfinite(value) for value in (sample.jaw_force_n, sample.jaw_gap_m)):
            return None
        if sample.jaw_force_n < self.min_force_n:
            return False
        if self.min_held_gap_m <= sample.jaw_gap_m <= self.max_held_gap_m:
            return True
        return None


@dataclass(frozen=True)
class InsertionCalibration:
    sample_window_s: float
    max_sample_gap_s: float
    j2_slope_a_s: float
    jaw_force_change_n: float
    descent_speed_m_s: float
    coincidence_window_s: float = 0.0
    release_height_m: float = .193

    def __post_init__(self):
        limits = (self.sample_window_s, self.max_sample_gap_s, self.j2_slope_a_s,
                  self.jaw_force_change_n, self.descent_speed_m_s)
        if (any(not isfinite(value) or value <= 0 for value in limits)
                or self.max_sample_gap_s >= self.sample_window_s
                or not isfinite(self.coincidence_window_s) or self.coincidence_window_s < 0
                or not 0.0 < self.release_height_m < .250):
            raise ValueError("Invalid calibrated insertion limits.")


class InsertionTrip(StationError):
    def __init__(self, message, evidence):
        super().__init__(message)
        self.evidence = evidence


class InsertionMonitor:
    def __init__(self, calibration, grip, baseline):
        self.calibration = calibration
        self.grip = grip
        self.baseline = baseline
        self.samples = deque([baseline])
        self.peak_current_slope_a_s = 0.0
        self.peak_force_change_n = 0.0
        self.feedback_count = 0
        self.last_current_rise = None
        self.last_grip_change = None

    def check(self, sample):
        cfg = self.calibration
        evidence = {"feedback": asdict(sample), "baseline": asdict(self.baseline)}
        if not all(isfinite(value) for value in asdict(sample).values()):
            raise InsertionTrip("Insertion telemetry is invalid.", {"cause": "invalid_feedback"})
        elapsed = sample.time_s - self.samples[-1].time_s
        if not 0 < elapsed <= cfg.max_sample_gap_s:
            raise InsertionTrip("Insertion telemetry is stale.", {"cause": "feedback_gap", **evidence})
        self.samples.append(sample)
        self.feedback_count += 1
        while (len(self.samples) > 2
               and sample.time_s - self.samples[1].time_s >= cfg.sample_window_s):
            self.samples.popleft()
        force = abs(sample.jaw_force_n - self.baseline.jaw_force_n)
        self.peak_force_change_n = max(self.peak_force_change_n, force)
        if force >= cfg.jaw_force_change_n:
            self.last_grip_change = sample.time_s, force
        history = self.samples[0]
        span = sample.time_s - history.time_s
        if span < cfg.sample_window_s - cfg.max_sample_gap_s:
            if self.grip.held(sample) is not True:
                raise InsertionTrip("Insertion grip could not be confirmed.", {"cause": "grip_uncertain", **evidence})
            return
        count = len(self.samples)
        mean_time = sum(item.time_s - history.time_s for item in self.samples) / count
        mean_current = sum(item.j2_current_a for item in self.samples) / count
        centered = [item.time_s - history.time_s - mean_time for item in self.samples]
        slope = abs(sum(t * (item.j2_current_a - mean_current) for t, item in zip(centered, self.samples))
                    / sum(t * t for t in centered))
        self.peak_current_slope_a_s = max(self.peak_current_slope_a_s, slope)
        if slope >= cfg.j2_slope_a_s:
            self.last_current_rise = sample.time_s, slope
        if self.last_current_rise is not None and self.last_grip_change is not None:
            current_at, current_rise = self.last_current_rise
            force_at, grip_change = self.last_grip_change
            if sample.time_s - min(current_at, force_at) <= cfg.coincidence_window_s:
                raise InsertionTrip("Insertion contact changed J2 current and jaw force.", {
                    "cause": "j2_current_and_jaw_force", **evidence,
                    "j2_slope_a_s": current_rise, "jaw_force_change_n": grip_change,
                    "j2_slope_observed_at_s": current_at, "jaw_force_observed_at_s": force_at,
                })
        if self.grip.held(sample) is not True:
            raise InsertionTrip("Insertion grip could not be confirmed.", {"cause": "grip_uncertain", **evidence})

    def confirm_complete(self, latest):
        last = self.samples[-1]
        covered = last.time_s - self.baseline.time_s
        if covered < self.calibration.sample_window_s - self.calibration.max_sample_gap_s:
            raise InsertionTrip("The descent ended without a complete live insertion feedback window.",
                                {"cause": "feedback_gap", "samples": self.feedback_count})
        if latest.time_s != last.time_s:
            self.check(latest)
        elif (not all(isfinite(value) for value in asdict(latest).values()) or self.grip.held(latest) is not True):
            raise InsertionTrip("Insertion grip could not be confirmed at the end of descent.",
                                {"cause": "grip_uncertain"})


def align_vial_bottom(drive, center, tube_bottom_in_flange, attitude, release_height_m):
    """Line up the observed vial bottom with the opening in the insertion plane."""
    high_height = .250
    xy = (center - attitude @ tube_bottom_in_flange)[:2]
    world_to_base_z = drive.base_from_world[2, :]
    z = (release_height_m - world_to_base_z[3] - world_to_base_z[:2] @ xy) / world_to_base_z[2]
    end = np.r_[xy, z]
    high = end + (high_height - release_height_m) * drive.world_from_base[:3, 2]
    if np.linalg.norm(high - drive.flange()[:3, 3]) > .004:
        raise StationError("The observed vial needs a correction beyond the calibrated placement envelope.")
    drive.move_l(high, attitude)
    reached = drive.flange()
    reached[:3, 3] = drive.height(reached[:3, 3], release_height_m)
    return reached


def guarded_descent(drive, end, attitude, clearance_height, calibration, grip):
    """Monitor descent synchronously. Leave the jaws energized throughout recovery."""
    baseline = drive.insertion_feedback()
    if not all(isfinite(value) for value in asdict(baseline).values()) or grip.held(baseline) is not True:
        raise StationError("Insertion requires fresh telemetry and a confirmed vial grip.")
    monitor = InsertionMonitor(calibration, grip, baseline)
    trip = None
    stopped_at_callback = False

    def check():
        nonlocal trip, stopped_at_callback
        if trip is not None:
            raise trip
        try:
            monitor.check(drive.insertion_feedback())
        except StationError as error:
            trip = error
            drive.stop_descent()
            stopped_at_callback = True
            raise

    try:
        drive.move_l(end, attitude, speed_m_s=calibration.descent_speed_m_s, during=check)
        if trip is not None:
            raise trip
        monitor.confirm_complete(drive.insertion_feedback())
    except Exception as error:
        if not stopped_at_callback:
            drive.stop_descent()
        if not isinstance(error, InsertionTrip):
            raise
        before = drive.flange()[:3, 3]
        stopped = drive.insertion_feedback()
        if grip.held(stopped) is not True:
            raise StationError("Descent stopped and the holding state requires operator inspection.") from error
        up = drive.height(before, clearance_height)
        drive.insertion_mode("recover")
        if (up - before) @ drive.world_from_base[:3, 2] > 0:
            drive.move_l(up, attitude)
        after = drive.insertion_feedback()
        if grip.held(after) is not True:
            raise StationError("The grip could not be confirmed after the vertical retreat.") from error
        if error.evidence["cause"] not in {"j2_current_and_jaw_force", "unexpected_contact_force_limit"}:
            raise StationError(str(error)) from error
        raise Obstructed({**error.evidence, "stop_xyz_m": before.tolist(),
                          "retreat_xyz_m": drive.flange()[:3, 3].tolist(), "held_after_retreat": True}) from error
    return {"feedback_samples": monitor.feedback_count,
            "peak_j2_slope_a_s": monitor.peak_current_slope_a_s,
            "peak_jaw_force_change_n": monitor.peak_force_change_n}


def place_vial(drive, aligned_flange, *, calibration=None, grip=None, legacy_press=False):
    """Insert from a measured high, vertical alignment, then release and withdraw."""
    end, attitude = aligned_flange[:3, 3], aligned_flange[:3, :3]
    drive.insertion_mode("insert")
    releasing = False
    try:
        if calibration is None:
            drive.move_l(end, attitude)
            evidence = {}
        else:
            evidence = guarded_descent(drive, end, attitude, 0.250, calibration, grip)
        drive.insertion_mode("release")
        releasing = True
        drive.release_vial()
        up = end + drive.world_from_base[:3, 2] * 0.030
        drive.move_l(up, attitude)
        if legacy_press:
            drive.close_empty_gripper()
            drive.insertion_mode("press")
            drive.move_l(drive.height(end, 0.190), attitude, touch=True)
            drive.settle(0.30)
            drive.move_l(up, attitude, touch=True)
        return evidence
    finally:
        drive.insertion_mode("free" if releasing else "hold")
