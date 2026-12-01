import json

import numpy as np
import pytest

from grip_residual import ACTION_N, TABLE_SHAPE, GripResidual, SlipSample, limit_target_force


LIMITS = {"slip_limit_mm": 2., "rotation_limit_deg": 2.5, "gap_limit_m": .0015, "min_airborne_load_n": 4.1}


def actor():
    q = np.zeros(TABLE_SHAPE)
    q[..., 4] = 1.
    return GripResidual(q)


def sample(time, drift=0., *, slip=None, force=(10.5, 10.6), load=5.12, gap=0., angle=0.):
    return SlipSample(time, drift, abs(drift) if slip is None else slip, load, force, gap, angle)


def arm(policy):
    assert policy.update(sample(0.), **LIMITS) == 0.
    assert policy.update(sample(.10, .62), **LIMITS) == pytest.approx(.60)


def test_force_only_after_motion_and_stable_rate_returns_to_base():
    policy = actor()
    assert policy.update(sample(0.), **LIMITS) == 0.
    assert policy.update(sample(.10, .03), **LIMITS) == 0.
    assert policy.update(sample(.20, .62), **LIMITS) == pytest.approx(.60)
    offsets = [policy.update(sample(i * .10, .63), **LIMITS) for i in range(3, 18)]
    assert all(0. <= value <= 1.4 for value in offsets)
    assert offsets[-1] == 0.


@pytest.mark.parametrize("barrier", (
    dict(slip=2.01), dict(angle=2.3), dict(gap=.0014), dict(load=4.), dict(force=(10.5, 13.)),
))
def test_guard_cancels_any_residual(barrier):
    policy = actor()
    arm(policy)
    assert policy.update(sample(.20, 1.10, **barrier), **LIMITS) == 0.
    assert not policy.active


def test_stale_or_out_of_order_samples_reset_correction():
    policy = actor()
    arm(policy)
    assert policy.update(sample(.10, .90), **LIMITS) == pytest.approx(.60)
    assert policy.update(sample(.44, .95), **LIMITS) == 0.
    policy.reset()
    arm(policy)
    assert policy.update(sample(.09, .70), **LIMITS) == 0.


def test_first_qualified_slip_starts_a_small_correction_even_in_an_unvisited_cell():
    policy = GripResidual(np.zeros(TABLE_SHAPE))
    assert policy.update(sample(0.), **LIMITS) == 0.
    assert policy.update(sample(.10, .62), **LIMITS) == pytest.approx(.35)


def test_target_is_limited_against_each_measured_hand():
    np.testing.assert_allclose(limit_target_force(10.65, [10.5, 12.7], 1.4), [12.05, 10.95])
    np.testing.assert_allclose(limit_target_force(12.8, [12.7, 13.1], 1.4), [13., 12.8])


def test_frozen_table_deserialization(tmp_path):
    artifact = tmp_path / "policy.json"
    payload = {"format": "station-grip-residual-q-v1", "actions_N": ACTION_N.tolist(),
               "q_values": actor().q_values.tolist()}
    artifact.write_text(json.dumps(payload))
    assert len(GripResidual.load(artifact).sha256) == 64
    arm(GripResidual.load(artifact))
    payload["q_values"][0][0][0][0][0] = float("nan")
    artifact.write_text(json.dumps(payload))
    with pytest.raises(ValueError, match="Invalid grip-residual Q table"):
        GripResidual.load(artifact)
