import numpy as np
import pytest
from station_geometry import apply
from vision_torque_residual import (
    ACTION_MM,
    INPUTS,
    MAX_CLOSURE_M,
    ClosureCommand,
    FeatureTracker,
    SensorSample,
    VisionTorquePolicy,
    intervention_allowed,
)


def sample(now, descent_mm, views=(True, True, True), *, torque_time=None):
    body = np.eye(4)
    body[2, 3] = -descent_mm / 1000.
    return SensorSample(
        now, tuple(now if valid else None for valid in views), tuple(body if valid else None for valid in views),
        np.array([[0., -.1, .01], [0., .1, .01]]), np.full((2, 6), .03 * descent_mm),
        now if torque_time is None else torque_time,
    )


def test_features_are_relative_to_both_hands_and_ignore_stale_data():
    tracker = FeatureTracker()
    tracker.anchor(sample(0., 0.))
    result = tracker.features(sample(.1, .7), 0.)
    np.testing.assert_allclose(result[:9].reshape(3, 3), [[.7, 4.2, 1.]] * 3)
    np.testing.assert_allclose(result[9:21], [.021] * 12)
    assert intervention_allowed(result)
    missing = tracker.features(sample(.2, .8, (False, False, True)), 0.)
    assert missing[:9][[2, 5, 8]].tolist() == [0., 0., 1.]
    assert intervention_allowed(missing)
    assert tracker.features(sample(.4, 1., torque_time=.1), 0.) is None


def test_conflicting_views_and_stable_transport_do_not_authorize_squeezing():
    tracker = FeatureTracker()
    tracker.anchor(sample(0., 0.))
    assert not intervention_allowed(tracker.features(sample(.1, .02), 0.))
    disagreement = tracker.features(sample(.2, 1.), 0.)
    disagreement[:9] = [1., 5., 1., -2., -4., 1., 3., 5., 1.]
    assert not intervention_allowed(disagreement)
    assert not intervention_allowed(None)
    disagreement[9] = np.nan
    assert not intervention_allowed(disagreement)


def test_rigid_common_motion_does_not_look_like_downward_slip():
    tracker = FeatureTracker()
    initial = sample(0., 0.)
    tracker.anchor(initial)
    motion = np.array([[0., 0., 1., .3], [0., 1., 0., .1], [-1., 0., 0., .2], [0., 0., 0., 1.]])
    state = tracker.features(
        SensorSample(.1, (.1,) * 3, (motion,) * 3, apply(motion, initial.contact_centers_world_m),
                     np.ones((2, 6)), .1),
        0.,
    )
    np.testing.assert_allclose(state[:9].reshape(3, 3), [[0., 0., 1.]] * 3, atol=1e-11)
    assert not intervention_allowed(state)


def test_policy_returns_small_absolute_squeeze_and_command_limits_its_rate():
    layers = [(np.zeros((len(INPUTS), 16)), np.zeros(16)), (np.zeros((16, 16)), np.zeros(16)),
              (np.zeros((16, len(ACTION_MM))), np.arange(len(ACTION_MM)))]
    policy = VisionTorquePolicy(np.zeros(len(INPUTS)), np.ones(len(INPUTS)), layers)
    tracker = FeatureTracker()
    tracker.anchor(sample(0., 0.))
    state = tracker.features(sample(.10, 1.), 0.)
    assert policy.action_mm(state) == ACTION_MM[-1]
    command = ClosureCommand()
    assert command.step(policy.action_mm(state), .05) == pytest.approx(.00004)
    for _ in range(6):
        command.step(policy.action_mm(state), .05)
    assert command.mm / 1000 == MAX_CLOSURE_M
    assert command.step(policy.action_mm(None), .05) == pytest.approx(.00013)
    assert command.step(ACTION_MM[-1], .5) == 0.
