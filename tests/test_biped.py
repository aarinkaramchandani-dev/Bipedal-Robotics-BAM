"""Tests for the biped simulation code. Run with:  uv run pytest"""

import mujoco
import numpy as np
import pytest

from biped.sim_core import (
    JOINTS,
    MOTION_SECONDS,
    MOTIONS,
    ROBOT_XML,
    SERVO_KINDS,
    DefaultServo,
    run,
)
from servo_models import (
    STANDIN_FRICTION_FACTOR,
    STANDIN_KT_FACTOR,
    load_servo_model,
    standin_params,
)


def test_robot_file_has_one_actuator_per_joint():
    m = mujoco.MjModel.from_xml_path(ROBOT_XML)
    for name in JOINTS:
        assert m.actuator(name).trnid[0] == m.joint(name).id


@pytest.mark.parametrize("servo", SERVO_KINDS)
def test_every_servo_kind_runs_without_blowing_up(servo):
    result = run("walk", servo, duration=0.5)
    assert np.all(np.isfinite(result.actual))
    assert result.actual.shape == result.goal.shape == (len(result.time), len(JOINTS))
    assert not result.fell


def test_standin_is_m6_with_worn_servo_changes():
    m6 = {k: p.value for k, p in load_servo_model("m6").get_parameters().items()}
    standin = standin_params()
    assert standin["kt"] == pytest.approx(m6["kt"] * STANDIN_KT_FACTOR)
    for k, v in m6.items():
        if "friction" in k:
            assert standin[k] == pytest.approx(v * STANDIN_FRICTION_FACTOR)
        elif k != "kt":
            assert standin[k] == pytest.approx(v)


@pytest.mark.parametrize("motion", sorted(MOTIONS))
def test_motions_start_and_end_in_the_same_pose(motion):
    fn = MOTIONS[motion]
    start = fn(0.0)
    end = fn(MOTION_SECONDS[motion])
    np.testing.assert_allclose(start, end, atol=1e-6)


@pytest.mark.parametrize("motion", sorted(MOTIONS))
def test_motions_keep_the_feet_flat(motion):
    # For each leg, hip + knee + ankle = 0 means the foot stays level
    for t in np.linspace(0, MOTION_SECONDS[motion], 50):
        q = MOTIONS[motion](t)
        assert q[0] + q[1] + q[2] == pytest.approx(0.0, abs=1e-9)
        assert q[3] + q[4] + q[5] == pytest.approx(0.0, abs=1e-9)


def test_default_servo_matches_sts3215_numbers():
    m = mujoco.MjModel.from_xml_path(ROBOT_XML)
    servo = DefaultServo(m, mujoco.MjData(m))
    assert 15 < servo.stiffness < 30      # about 21 Nm/rad
    assert 2.5 < servo.max_torque < 4.0   # about 3.3 Nm


def test_squat_stays_upright_with_bam_servos():
    result = run("squat", "m6")
    assert not result.fell
    assert result.tracking_error_deg.mean() < 3.0


def test_bam_is_closer_to_standin_than_default_in_fast_walk():
    real = run("fast_walk", "standin")
    gap = {s: np.mean(np.abs(run("fast_walk", s).actual - real.actual)) for s in ("default", "m6")}
    assert gap["m6"] < gap["default"] / 5
