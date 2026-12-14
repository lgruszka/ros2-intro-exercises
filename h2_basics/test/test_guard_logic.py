"""Bezpieczniki strażnika H2 (guard_logic) bez ROS i bez robota."""
import math

import pytest
from h2_basics import h2_spec as S
from h2_basics.guard_logic import ArmContext, ArmGate, FREE, HELD, RELEASING, TAIL, VelocityGate

DT = 0.1
HELD_R1 = {'R1'}


def run_vel(gate, seconds, fsm=S.FSM_STD_LOCO, buttons=HELD_R1, arms_busy=False, cmd=None, t0=0.0):
    """Kroki co DT; cmd odświeżane co krok. Zwraca listę (wysłane?, v)."""
    out, t = [], t0
    for _ in range(int(round(seconds / DT))):
        if cmd is not None:
            gate.on_cmd(*cmd, t)
        out.append(gate.step(t, DT, fsm, buttons, arms_busy))
        t += DT
    return out, t


def test_velocity_limits_and_accel():
    g = VelocityGate()
    out, _ = run_vel(g, 3.0, cmd=(1.0, -1.0, 2.0))
    sent, v = out[-1]
    assert sent and v == pytest.approx((0.3, -0.15, 0.4))
    # przyspieszenie 0.5 m/s^2 -> po 0.1 s najwyżej 0.05 m/s
    assert out[0][1][0] == pytest.approx(0.05)
    g2 = VelocityGate()
    out, _ = run_vel(g2, 3.0, cmd=(-1.0, 0.0, 0.0))
    assert out[-1][1][0] == pytest.approx(-0.2)        # wstecz wolniej


def test_timeout_brings_to_zero_and_goes_silent():
    g = VelocityGate()
    run_vel(g, 2.0, cmd=(0.3, 0.0, 0.0))
    out, _ = run_vel(g, 3.0, cmd=None, t0=2.0)          # cisza na /cmd_vel
    assert out[-1] == (False, (0.0, 0.0, 0.0))          # po hamowaniu i serii zer: nic nie wysyła
    zeros = [o for o in out if o[0] and o[1] == (0.0, 0.0, 0.0)]
    assert len(zeros) == g.stop_burst


def test_deadman_release_stops_immediately():
    g = VelocityGate()
    run_vel(g, 2.0, cmd=(0.3, 0.0, 0.0))
    sent, v = g.step(2.0, DT, S.FSM_STD_LOCO, set(), False)
    assert sent and v == (0.0, 0.0, 0.0)
    assert 'czuwak' in g.reason


def test_deadman_off_allows_motion_without_button():
    g = VelocityGate(deadman='off')
    out, _ = run_vel(g, 1.0, buttons=set(), cmd=(0.2, 0.0, 0.0))
    assert out[-1][0] and out[-1][1][0] > 0


def test_other_buttons_do_not_count_as_deadman():
    g = VelocityGate()
    out, _ = run_vel(g, 1.0, buttons={'L1', 'R2', 'A'}, cmd=(0.2, 0.0, 0.0))
    assert all(v == (0.0, 0.0, 0.0) for _, v in out)


@pytest.mark.parametrize('fsm', [S.FSM_DAMP, S.FSM_LOCKED_STAND, S.FSM_ZERO_TORQUE])
def test_no_walk_outside_locomotion(fsm):
    g = VelocityGate()
    out, _ = run_vel(g, 1.0, fsm=fsm, cmd=(0.2, 0.0, 0.0))
    assert all(v == (0.0, 0.0, 0.0) for _, v in out)
    assert 'FSM' in g.reason


def test_no_walk_with_arms_busy():
    g = VelocityGate()
    out, _ = run_vel(g, 1.0, arms_busy=True, cmd=(0.2, 0.0, 0.0))
    assert all(v == (0.0, 0.0, 0.0) for _, v in out)
    assert 'ręce' in g.reason


def test_walking_recently_flag():
    g = VelocityGate(walk_hold_s=1.0)
    _, t = run_vel(g, 1.0, cmd=(0.2, 0.0, 0.0))
    assert g.walking_recently(t)
    assert not g.walking_recently(t + 1.5)


# ---- ręce ------------------------------------------------------------------------------------------
def seed_q(**over):
    q = {s: 0.0 for s in S.UPPER_SLOTS}
    q[18] = q[25] = 1.1
    for name, v in over.items():
        q[S.JOINT_BY_NAME[name].slot] = v
    return q


def ctx(**kw):
    base = dict(fsm=S.FSM_LOCKED_STAND, arm_sdk_status=True, lowstate_age=0.01, q=seed_q())
    base.update(kw)
    return ArmContext(**base)


def run_arm(gate, c, t0, seconds, follow=True):
    """Kroki 50 Hz; przy follow=True robot idealnie śledzi cele (q = q_cmd)."""
    frames, t = [], t0
    for _ in range(int(round(seconds * 50))):
        f = gate.step(t, c)
        frames.append(f)
        if follow and gate.q_cmd:
            c.q = dict(gate.q_cmd)
        t += 0.02
    return frames, t


@pytest.mark.parametrize('kw,needle', [
    (dict(fsm=S.FSM_WALK_RUN), 'FSM'),
    (dict(fsm=S.FSM_DAMP), 'FSM'),
    (dict(arm_sdk_status=False), 'zgoda'),
    (dict(lowstate_age=1.0), 'lowstate'),
    (dict(walking=True), 'szedł'),
    (dict(gesture_busy=True), 'gest'),
    (dict(foreign_arm_sdk=True), 'nadaje'),
    (dict(temps={18: 75.0}), 'cieplejszy'),
    (dict(faults={25: 1}), 'błąd'),
])
def test_enable_refused(kw, needle):
    g = ArmGate()
    ok, why = g.request_enable(0.0, ctx(**kw))
    assert not ok and needle in why
    assert g.state == FREE and g.step(0.0, ctx(**kw)) is None    # nic nie wysyła


def test_takeover_holds_measured_pose_and_ramps_weight():
    g = ArmGate(ramp_up_s=0.5)
    c = ctx()
    assert g.request_enable(0.0, c)[0]
    frames, _ = run_arm(g, c, 0.0, 0.6)
    weights = [f[0] for f in frames]
    assert weights[0] == 0.0 and weights[-1] == 1.0
    assert all(b >= a for a, b in zip(weights, weights[1:]))
    assert frames[0][1] == c.q and g.state == HELD                  # cele = zmierzona poza


def test_goal_clipped_and_speed_limited():
    g = ArmGate(max_speed=0.5, head_max_speed=0.8)
    c = ctx()
    g.request_enable(0.0, c)
    _, t = run_arm(g, c, 0.0, 0.6)
    ok, msg = g.set_goal(t, {S.JOINT_BY_NAME['right_elbow_joint'].slot: -2.0,      # poza 50% URDF
                             S.JOINT_BY_NAME['head_yaw_joint'].slot: 0.6})
    assert ok and 'przycięte' in msg
    lo, _ = S.safe_limits(25)
    frames, _ = run_arm(g, c, t, 10.0)
    assert g.q_cmd[25] == pytest.approx(lo)
    # prędkość celu: ręka <= 0.5, głowa <= 0.8 rad/s (krok 20 ms)
    for a, b in zip(frames, frames[1:]):
        assert abs(b[1][25] - a[1][25]) / 0.02 <= 0.5 + 1e-6
        assert abs(b[1][30] - a[1][30]) / 0.02 <= 0.8 + 1e-6


def test_goal_rejected_when_not_held_or_bad_slot():
    g = ArmGate()
    assert not g.set_goal(0.0, {25: 0.5})[0]
    c = ctx()
    g.request_enable(0.0, c)
    _, t = run_arm(g, c, 0.0, 0.6)
    assert not g.set_goal(t, {12: 0.1})[0]          # talia nie jest pod arm_sdk
    assert not g.set_goal(t, {25: math.nan})[0]


@pytest.mark.parametrize('spoil,needle', [
    (lambda c: c.q.__setitem__(25, c.q[25] + 0.5), 'uchyb'),
    (lambda c: setattr(c, 'rpy', (0.0, math.radians(7.0), 0.0)), 'pochylił'),
    (lambda c: c.temps.__setitem__(16, 71.0), 'cieplejszy'),
    (lambda c: setattr(c, 'lowstate_age', 0.5), 'nieświeży'),
    (lambda c: setattr(c, 'fsm', S.FSM_DAMP), 'tryb'),
])
def test_abort_ramps_weight_down_then_tail_then_silence(spoil, needle):
    g = ArmGate(abort_release_s=1.0, tail_s=0.5)
    c = ctx()
    g.request_enable(0.0, c)
    _, t = run_arm(g, c, 0.0, 0.6)
    spoil(c)
    g.step(t, c)
    assert g.state == RELEASING and needle in g.reason
    frames, _ = run_arm(g, c, t + 0.02, 2.0, follow=False)
    assert frames[0][0] < 1.0                        # waga już schodzi
    sent = [f for f in frames if f is not None]
    assert sent[-1][0] == 0.0
    zeros = [f for f in sent if f[0] == 0.0]
    assert len(zeros) >= 25                          # ogon >= 0.5 s ramek z wagą 0 przy 50 Hz
    assert g.state == FREE and frames[-1] is None    # potem cisza (wbudowana usługa ramion może działać)


def test_release_returns_to_seed_first():
    g = ArmGate()
    c = ctx()
    g.request_enable(0.0, c)
    _, t = run_arm(g, c, 0.0, 0.6)
    g.set_goal(t, {29: 0.3})
    _, t = run_arm(g, c, t, 3.0)
    assert g.q_cmd[29] == pytest.approx(0.3)
    g.request_release(t)
    frames, _ = run_arm(g, c, t, 6.0)
    heavy = [f for f in frames if f is not None and f[0] == 1.0]
    assert heavy[-1][1][29] == pytest.approx(0.0, abs=1e-6)        # wróciła do pozy z przejęcia pod pełną wagą
    assert g.state in (FREE, TAIL)


def test_library_poses_within_safe_limits():
    for name, pose in S.POSES.items():
        for joint, q in pose.items():
            lo, hi = S.safe_limits(S.JOINT_BY_NAME[joint].slot)
            assert lo - 1e-9 <= q <= hi + 1e-9, f'{name}: {joint}={q} poza [{lo:.3f}, {hi:.3f}]'
    for name in S.HEAD_POSES:
        assert set(S.POSES[name]) == {'head_pitch_joint', 'head_yaw_joint'}
    for name in set(S.POSES) - set(S.HEAD_POSES):
        assert all(S.JOINT_BY_NAME[j].slot in S.ARM_SLOTS for j in S.POSES[name])
