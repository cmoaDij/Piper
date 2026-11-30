"""Bounded learned grip-force correction for incipient downward box slip."""

from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path

import numpy as np


ACTION_N = np.array([0., .35, .70, 1.05, 1.40])
FORCE_TARGET_MAX_N = 13.
MEASURED_FORCE_MAX_N = 13.5
ONSET_MM = .55
ONSET_RATE_MM_S = 1.35
STABLE_RATE_MM_S = .65
STABLE_DWELL_S = .20
MAX_SAMPLE_INTERVAL_S = .32
MAX_RISE_N_S = 6.
RETURN_N_S = 1.4
SPEED_EDGES_MM_S = np.array([.65, 1.35, 2.5, 4.5, 8.])
SLIP_FRACTION_EDGES = np.array([.32, .55, .75, .90])
LOAD_FRACTION_EDGES = np.array([.92, 1.04])
OFFSET_EDGES_N = (ACTION_N[:-1] + ACTION_N[1:]) * .5
TABLE_SHAPE = (len(SPEED_EDGES_MM_S) + 1, len(SLIP_FRACTION_EDGES) + 1,
               len(LOAD_FRACTION_EDGES) + 1, len(ACTION_N), len(ACTION_N))


def state_index(rate_mm_s, slip_fraction, load_fraction, previous_offset_n):
    """Return the same discretized observations in training and at the station."""
    return tuple(np.searchsorted(edges, values, side="right") for edges, values in (
        (SPEED_EDGES_MM_S, rate_mm_s), (SLIP_FRACTION_EDGES, slip_fraction),
        (LOAD_FRACTION_EDGES, load_fraction), (OFFSET_EDGES_N, previous_offset_n),
    ))


def limit_target_force(base_n, measured_n, offset_n):
    """Return the per-arm setpoint with an independent measured-force reserve."""
    offset_n = float(np.clip(offset_n, 0., ACTION_N[-1]))
    headroom = np.maximum(0., FORCE_TARGET_MAX_N - np.maximum(base_n, measured_n))
    return base_n + np.minimum(offset_n, headroom)


def incipient_slip(downward_mm, slip_fraction, downward_rate_mm_s):
    moving = downward_mm >= ONSET_MM and downward_rate_mm_s >= ONSET_RATE_MM_S
    growing_near_limit = downward_mm >= .90 and slip_fraction >= .72 and downward_rate_mm_s >= .22
    return moving or growing_near_limit


def grip_engagement(active, stable_s, downward_mm, slip_fraction, speed_mm_s, dt):
    detected = incipient_slip(downward_mm, slip_fraction, speed_mm_s)
    stable_s = stable_s + dt if speed_mm_s <= STABLE_RATE_MM_S and not detected else 0.
    return (active or detected) and stable_s < STABLE_DWELL_S, stable_s


def slew_force_offset(previous_n, desired_n, dt):
    change = np.clip(desired_n - previous_n, -RETURN_N_S * dt, MAX_RISE_N_S * dt)
    return float(np.clip(previous_n + change, 0., ACTION_N[-1]))


def first_reaction_n(previous_n, requested_n, downward_mm, downward_rate_mm_s):
    if previous_n == 0. and downward_mm >= ONSET_MM and downward_rate_mm_s >= ONSET_RATE_MM_S:
        return max(float(ACTION_N[1]), requested_n)
    return requested_n


@dataclass(frozen=True)
class SlipSample:
    time_s: float
    downward_mm: float
    slip_mm: float
    load_n: float
    normal_n: tuple[float, float]
    gap_change_m: float
    rotation_deg: float


class SlipRate:
    """Filter encoder-relative motion at the rate of qualified camera samples."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.previous = None
        self.mm_s = 0.

    def update(self, sample):
        previous = self.previous
        if previous is None:
            self.previous = sample
            return None
        dt = sample.time_s - previous.time_s
        if dt <= 0.:
            return None
        self.previous = sample
        if dt > MAX_SAMPLE_INTERVAL_S:
            self.mm_s = 0.
            return None
        raw = (sample.downward_mm - previous.downward_mm) / dt
        self.mm_s = .30 * self.mm_s + .70 * float(np.clip(raw, -30., 30.))
        return dt


class GripResidual:
    """Run frozen Q values inside a slip, force, slew and freshness envelope."""

    def __init__(self, q_values, *, sha256_hex=None):
        q_values = np.asarray(q_values, dtype=float)
        if q_values.shape != TABLE_SHAPE or not np.isfinite(q_values).all():
            raise ValueError("Invalid grip-residual Q table.")
        self.q_values = q_values.copy()
        self.sha256 = sha256_hex
        self.rate = SlipRate()
        self.reset()

    @classmethod
    def load(cls, path):
        raw = Path(path).read_bytes()
        record = json.loads(raw)
        if record.get("format") != "station-grip-residual-q-v1" or record.get("actions_N") != ACTION_N.tolist():
            raise ValueError("Unsupported grip-residual artifact.")
        return cls(record["q_values"], sha256_hex=sha256(raw).hexdigest())

    def reset(self):
        self.rate.reset()
        self.active = False
        self.stable_s = 0.
        self.offset_n = 0.

    def update(self, sample, *, slip_limit_mm, rotation_limit_deg, gap_limit_m, min_airborne_load_n):
        values = (sample.time_s, sample.downward_mm, sample.slip_mm, sample.load_n, *sample.normal_n,
                  sample.gap_change_m, sample.rotation_deg)
        if len(sample.normal_n) != 2 or not np.isfinite(values).all():
            self.reset()
            return 0.
        previous = self.rate.previous
        dt = self.rate.update(sample)
        if dt is None:
            if previous is not None and (sample.time_s < previous.time_s
                                         or sample.time_s - previous.time_s > MAX_SAMPLE_INTERVAL_S):
                self.reset()
                self.rate.previous = sample
            return self.offset_n
        if (sample.load_n < min_airborne_load_n or sample.slip_mm >= slip_limit_mm
                or sample.rotation_deg >= .85 * rotation_limit_deg or sample.gap_change_m >= .85 * gap_limit_m
                or max(sample.normal_n) >= FORCE_TARGET_MAX_N):
            self.active = False
            self.stable_s = 0.
            self.offset_n = 0.
            return 0.
        speed = self.rate.mm_s
        slip_fraction = sample.slip_mm / slip_limit_mm
        self.active, self.stable_s = grip_engagement(self.active, self.stable_s, sample.downward_mm,
                                                     slip_fraction, speed, dt)
        if self.active:
            key = state_index(max(0., speed), slip_fraction,
                              sample.load_n / (min_airborne_load_n / .80), self.offset_n)
            desired = ACTION_N[int(np.argmax(self.q_values[key]))]
            desired = first_reaction_n(self.offset_n, desired, sample.downward_mm, speed)
        else:
            desired = 0.
        self.offset_n = slew_force_offset(self.offset_n, desired, dt)
        return self.offset_n
