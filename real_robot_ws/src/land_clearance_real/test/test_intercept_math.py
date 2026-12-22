"""Offline rejection / accuracy tests for interface A (v1.3).

Pure Python + numpy: no ROS imports, so the GitHub PR gate runs this file.

Metric definitions:
- False release = evaluate() returns True on any negative/rejection scenario
  (occlusion, wrong ID, degenerate geometry, deadzone, time regression, ...).
  Counted only in test_false_release_count_is_zero_across_adversarial_cases.
- P95 prediction error = 95th percentile of Euclidean prediction error over
  valid (should-fire) samples with +-2 px noise and 10% dropped frames across
  multiple random seeds.  Acceptance: false releases == 0, P95 <= 3 px.
"""
import math

import numpy as np
import pytest

from land_clearance_real.algo.intercept_math import (
    MovingInterceptor, WheelInterceptor, angular_z_sign)

CX, CY, RADIUS = 320.0, 240.0, 35.0
WHEEL_OMEGA = 0.5
DT = 0.05


def _noise(rng, amplitude=2.0):
    return rng.uniform(-amplitude, amplitude), rng.uniform(-amplitude, amplitude)


def _wheel_markers(t, theta0=0.0, omega=WHEEL_OMEGA, *, visible=(1, 2, 3, 4, 5),
                   rng=None, noise=0.0):
    markers = []
    for index in range(5):
        marker_id = index + 1
        if marker_id not in visible:
            continue
        theta = theta0 + omega * t + index * 2.0 * math.pi / 5.0
        u = CX + RADIUS * math.cos(theta)
        v = CY + RADIUS * math.sin(theta)
        if rng is not None and noise:
            du, dv = _noise(rng, noise)
            u += du
            v += dv
        markers.append((marker_id, u, v))
    return markers


def _feed_wheel(interceptor, end_t, *, start_t=0.0, theta0=0.0, omega=WHEEL_OMEGA,
                target_id=1, visible=(1, 2, 3, 4, 5), rng=None, noise=0.0, drop=0.0,
                dt=DT):
    count = int(round((end_t - start_t) / dt))
    t = start_t
    for step in range(count + 1):
        t = start_t + step * dt
        if drop and rng is not None and rng.random() < drop:
            markers = []
        else:
            markers = _wheel_markers(t, theta0, omega, visible=visible, rng=rng, noise=noise)
        interceptor.add_frame(t, markers, target_id)
    return t


def _moving_u(t, *, center=320.0, amplitude=40.0, period=4.0):
    # Start at the lower extreme so both stroke ends are observed after one reversal.
    return center - amplitude * math.cos(2.0 * math.pi * t / period)


def _moving_v(t, *, center=240.0):
    return center


def _moving_markers(t, target_id=6, *, rng=None, noise=0.0, extra_ids=(7, 8)):
    markers = []
    for marker_id in (target_id, *extra_ids):
        if marker_id == target_id:
            u, v = _moving_u(t), _moving_v(t)
        else:
            u, v = 120.0 + 10.0 * marker_id, 80.0
        if rng is not None and noise:
            du, dv = _noise(rng, noise)
            u += du
            v += dv
        markers.append((marker_id, u, v))
    return markers


def _feed_moving(interceptor, end_t, *, start_t=0.0, target_id=6, rng=None,
                 noise=0.0, drop=0.0, dt=DT, visible_target=True):
    count = int(round((end_t - start_t) / dt))
    t = start_t
    for step in range(count + 1):
        t = start_t + step * dt
        if not visible_target:
            markers = [(7, 100.0, 80.0), (8, 110.0, 80.0)]
        elif drop and rng is not None and rng.random() < drop:
            markers = []
        else:
            markers = _moving_markers(t, target_id, rng=rng, noise=noise)
        interceptor.add_frame(t, markers, target_id)
    return t


# ---------------------------------------------------------------------------
# WheelInterceptor
# ---------------------------------------------------------------------------


def test_wheel_circle_fit_and_steering_sign_convention():
    interceptor = WheelInterceptor()
    _feed_wheel(interceptor, 0.4)
    assert interceptor.circle is not None
    cx, cy, radius = interceptor.circle
    assert abs(cx - CX) < 0.5 and abs(cy - CY) < 0.5
    assert abs(radius - RADIUS) < 0.5

    # Circle intersects v=cy at u=285 and u=355.  Hit points left of the nearest
    # intersection give a positive error; points right give a negative error.
    valid, error_right_of_hit, reason = interceptor.get_aim_error_u((280.0, CY))
    assert valid and reason == 'ok'
    assert error_right_of_hit == pytest.approx(5.0, abs=1e-6)
    # Contract: error_u_px > 0 -> target on right -> angular.z < 0.
    assert angular_z_sign(error_right_of_hit) == -1
    assert angular_z_sign(-error_right_of_hit) == 1
    assert angular_z_sign(0.0) == 0
    assert angular_z_sign(float('nan')) == 0

    valid, error_left_of_hit, reason = interceptor.get_aim_error_u((300.0, CY))
    assert valid and reason == 'ok'
    assert error_left_of_hit == pytest.approx(-15.0, abs=1e-6)
    assert angular_z_sign(error_left_of_hit) == 1


def test_wheel_rejects_degenerate_circle_and_out_of_range_intersection():
    # Short arc: points span only ~2 px of arc, below the 15 px gate.
    short_arc = WheelInterceptor()
    for step in range(6):
        t = step * DT
        markers = []
        for marker_id, angle in ((1, 0.0), (2, 0.02), (3, 0.04)):
            markers.append((marker_id,
                            CX + RADIUS * math.cos(angle),
                            CY + RADIUS * math.sin(angle)))
        short_arc.add_frame(t, markers, 1)
    assert short_arc.circle is None
    assert short_arc.get_aim_error_u((CX + RADIUS, CY)) == (False, 0.0, 'not_converged')
    assert short_arc.evaluate(0.6, (CX + RADIUS, CY), 0.1)[0] is False

    # Radius outside [12, 80] px.
    tiny = WheelInterceptor()
    for step in range(6):
        t = step * DT
        markers = [(index + 1,
                    CX + 5.0 * math.cos(index * 2 * math.pi / 5),
                    CY + 5.0 * math.sin(index * 2 * math.pi / 5))
                   for index in range(5)]
        tiny.add_frame(t, markers, 1)
    assert tiny.circle is None

    # Residual above 3 px: alternating radii around the nominal circle.
    noisy = WheelInterceptor()
    for step in range(6):
        t = step * DT
        markers = []
        for index in range(5):
            angle = index * 2.0 * math.pi / 5.0
            radius = 20.0 if index % 2 else 50.0
            markers.append((index + 1,
                            CX + radius * math.cos(angle),
                            CY + radius * math.sin(angle)))
        noisy.add_frame(t, markers, 1)
    assert noisy.circle is None

    # Valid circle but impact row too close to the tangent (0.92 r gate).
    valid = WheelInterceptor()
    _feed_wheel(valid, 0.4)
    assert valid.get_aim_error_u((CX, CY + 0.95 * RADIUS)) == (False, 0.0, 'no_range')
    assert valid.evaluate(0.5, (CX, CY + 0.95 * RADIUS), 0.1)[0] is False


def test_wheel_predicts_with_noise_and_dropout_multiseed_p95():
    errors = []
    fire_count = 0
    trials = 40

    for fire_delay in (0.1, 0.2):
        for seed in range(20):
            rng = np.random.default_rng(seed)
            interceptor = WheelInterceptor()
            theta0 = rng.uniform(-math.pi, math.pi)
            last_t = _feed_wheel(
                interceptor, 1.0, theta0=theta0, rng=rng, noise=2.0, drop=0.1)
            now = last_t + 0.05
            true_theta = theta0 + WHEEL_OMEGA * (now + fire_delay)
            hit = (CX + RADIUS * math.cos(true_theta),
                   CY + RADIUS * math.sin(true_theta))
            should_fire, pred_u, pred_v, _ = interceptor.evaluate(
                now, hit, fire_delay, tol_px=(8.0, 8.0), max_stale_sec=0.3)
            if should_fire:
                fire_count += 1
                errors.append(math.hypot(pred_u - hit[0], pred_v - hit[1]))

    assert fire_count >= trials - 2
    assert float(np.percentile(errors, 95)) <= 3.0


def test_wheel_dual_timestamp_rejects_target_occlusion_while_frames_fresh():
    interceptor = WheelInterceptor()
    _feed_wheel(interceptor, 0.5)
    # Other leaves keep arriving, but the requested target leaf is hidden.
    _feed_wheel(interceptor, 0.85, start_t=0.55, visible=(2, 3, 4, 5))
    assert interceptor.last_frame_stamp == pytest.approx(0.85)
    assert interceptor.last_target_stamp == pytest.approx(0.5)
    fire, _, _, debug = interceptor.evaluate(
        0.85, (CX + RADIUS, CY), 0.1, max_stale_sec=0.30)
    assert fire is False
    assert debug['reason'] == 'stale_target'


def test_wheel_wrong_id_and_id_switch_are_rejected():
    interceptor = WheelInterceptor()
    _feed_wheel(interceptor, 0.5, target_id=1)
    assert interceptor.circle is not None
    # Switch the requested target: history for leaf 1 must be discarded.
    interceptor.add_frame(0.55, _wheel_markers(0.55), target_id=2)
    assert interceptor.last_target_stamp == pytest.approx(0.55)
    fire, _, _, debug = interceptor.evaluate(
        0.56, (CX + RADIUS, CY), 0.1, max_stale_sec=0.3)
    assert fire is False
    assert debug['reason'] == 'insufficient_samples'

    # Frames that only contain the wrong ID never make the target fresh.
    wrong_only = WheelInterceptor()
    for step in range(10):
        t = step * DT
        wrong_only.add_frame(t, _wheel_markers(t, visible=(2, 3, 4, 5)), 1)
    assert wrong_only.last_frame_stamp == pytest.approx(9 * DT)
    assert wrong_only.last_target_stamp is None
    fire, _, _, debug = wrong_only.evaluate(10 * DT, (CX + RADIUS, CY), 0.1)
    assert fire is False
    assert debug['reason'] in ('no_target', 'insufficient_samples')


def test_wheel_time_regression_duplicate_and_nonfinite_inputs():
    interceptor = WheelInterceptor()
    _feed_wheel(interceptor, 0.5)
    # Duplicate / backwards stamps reset the state and are rejected.
    interceptor.add_frame(0.5, _wheel_markers(0.5), 1)
    assert interceptor.circle is None
    assert interceptor.evaluate(0.55, (CX + RADIUS, CY), 0.1)[0] is False

    _feed_wheel(interceptor, 0.5)
    interceptor.add_frame(0.2, _wheel_markers(0.2), 1)
    assert interceptor.circle is None

    _feed_wheel(interceptor, 0.5)
    assert interceptor.evaluate(float('nan'), (CX + RADIUS, CY), 0.1)[0] is False
    assert interceptor.evaluate(0.55, (CX + RADIUS, CY), -0.1)[0] is False
    assert interceptor.evaluate(0.55, (float('nan'), CY), 0.1)[0] is False
    assert interceptor.evaluate(0.55, (CX + RADIUS, CY), 0.1, tol_px=(-1, 1))[0] is False
    assert interceptor.evaluate(0.55, (CX + RADIUS, CY), 0.1, max_stale_sec=0.0)[0] is False

    # Non-finite / malformed markers are ignored without corrupting the fit.
    interceptor.add_frame(0.55, [(1, float('nan'), 1.0), (2, 1.0, float('inf')),
                                 (1, 300.0, 240.0), (1, 300.0, 240.0)], 1)
    assert interceptor.last_frame_stamp == pytest.approx(0.55)
    # Time regression detected from evaluate resets state as well.
    fire, _, _, debug = interceptor.evaluate(0.4, (CX + RADIUS, CY), 0.1)
    assert fire is False
    assert debug['reason'] == 'time_regression'


def test_wheel_micro_turn_reset_requires_reconvergence():
    interceptor = WheelInterceptor()
    last_t = _feed_wheel(interceptor, 1.0)
    now = last_t + 0.05
    true_theta = WHEEL_OMEGA * (now + 0.1)
    hit = (CX + RADIUS * math.cos(true_theta), CY + RADIUS * math.sin(true_theta))
    assert interceptor.evaluate(now, hit, 0.1)[0] is True

    interceptor.reset()
    assert interceptor.circle is None
    assert interceptor.get_aim_error_u(hit) == (False, 0.0, 'not_converged')
    assert interceptor.evaluate(now, hit, 0.1)[0] is False

    # After a fresh batch of post-turn frames it converges and fires again.
    last_t = _feed_wheel(interceptor, 0.5, start_t=0.0)
    now = last_t + 0.05
    true_theta = WHEEL_OMEGA * (now + 0.1)
    hit = (CX + RADIUS * math.cos(true_theta), CY + RADIUS * math.sin(true_theta))
    assert interceptor.evaluate(now, hit, 0.1)[0] is True


# ---------------------------------------------------------------------------
# MovingInterceptor
# ---------------------------------------------------------------------------


def test_moving_reversal_range_and_lead_fire():
    interceptor = MovingInterceptor()
    _feed_moving(interceptor, 2.9)
    assert interceptor.get_aim_error_u((320.0, 240.0)) == (True, 0.0, 'ok')
    assert interceptor._reversals >= 1
    assert interceptor._range_stable

    # At t=2.9 the target moves left and reaches u=320 at t=3.0.
    fire, pred_u, pred_v, debug = interceptor.evaluate(
        2.9, (320.0, 240.0), 0.1, tol_px=(8.0, 12.0), max_stale_sec=0.30)
    assert fire is True
    assert debug['reason'] == 'ok'
    assert pred_u == pytest.approx(320.0, abs=3.0)
    assert pred_v == pytest.approx(240.0, abs=1.0)


def test_moving_deadzone_rejects_prediction_near_turnaround():
    interceptor = MovingInterceptor()
    _feed_moving(interceptor, 5.7)
    assert interceptor._range_stable
    # u(5.7)=355.6 moving right at ~28.5 px/s; +0.3 s lands near 364.2,
    # inside the upper 15% deadzone (u_max=360, deadzone starts at 348).
    fire, pred_u, _, debug = interceptor.evaluate(
        5.7, (355.6, 240.0), 0.3, tol_px=(8.0, 12.0), max_stale_sec=0.30)
    assert fire is False
    assert debug['reason'] == 'deadzone'
    assert pred_u > 348.0


def test_moving_occlusion_wrong_id_gap_jump_and_time_regression():
    # Target occlusion: other markers remain visible, frame clock stays fresh.
    interceptor = MovingInterceptor()
    _feed_moving(interceptor, 2.9)
    _feed_moving(interceptor, 3.4, start_t=2.95, visible_target=False)
    assert interceptor.last_frame_stamp == pytest.approx(3.4)
    assert interceptor.last_target_stamp == pytest.approx(2.9)
    fire, _, _, debug = interceptor.evaluate(3.4, (320.0, 240.0), 0.1)
    assert fire is False and debug['reason'] == 'stale_target'

    # Wrong ID: switching target clears the extrema / reversal state.
    wrong = MovingInterceptor()
    _feed_moving(wrong, 2.4, target_id=6)
    assert wrong._range_stable
    wrong.add_frame(2.45, _moving_markers(2.45, target_id=7), target_id=7)
    assert wrong.get_aim_error_u((320.0, 240.0)) == (False, 0.0, 'no_range')
    assert wrong.evaluate(2.5, (320.0, 240.0), 0.1)[0] is False

    # Gap > 0.35 s invalidates the motion model.
    gap = MovingInterceptor()
    _feed_moving(gap, 1.0)
    gap.add_frame(1.5, _moving_markers(1.5), 6)
    assert gap._reversals == 0 and not gap._range_stable
    assert gap.evaluate(1.55, (320.0, 240.0), 0.1)[0] is False

    # Single-frame jump > 40 px invalidates the motion model.
    jump = MovingInterceptor()
    _feed_moving(jump, 1.0)
    jump.add_frame(1.05, [(6, 320.0 + 60.0, 240.0)], 6)
    assert jump._reversals == 0 and not jump._range_stable
    assert jump.evaluate(1.1, (320.0, 240.0), 0.1)[0] is False

    # Time regression / duplicate stamp resets state.
    backwards = MovingInterceptor()
    _feed_moving(backwards, 2.4)
    backwards.add_frame(2.3, _moving_markers(2.3), 6)
    assert backwards._range_stable is False
    assert backwards.evaluate(2.45, (320.0, 240.0), 0.1)[0] is False


def test_moving_short_range_and_low_speed_are_rejected():
    # Stroke width 16 px < 20 px: never marked stable even after a reversal.
    short = MovingInterceptor(min_speed_px_s=2.0)
    for step in range(80):
        t = step * DT
        u = 320.0 - 8.0 * math.cos(2.0 * math.pi * t / 4.0)
        short.add_frame(t, [(6, u, 240.0)], 6)
    assert short._reversals >= 1
    assert not short._range_stable
    assert short.get_aim_error_u((320.0, 240.0)) == (False, 0.0, 'no_range')
    assert short.evaluate(3.9, (320.0, 240.0), 0.1)[0] is False

    # Monotonic motion: no reversal -> no range, no fire.
    monotonic = MovingInterceptor()
    for step in range(30):
        t = step * DT
        monotonic.add_frame(t, [(6, 200.0 + 20.0 * t, 240.0)], 6)
    assert monotonic.get_aim_error_u((250.0, 240.0)) == (False, 0.0, 'no_range')
    assert monotonic.evaluate(1.5, (250.0, 240.0), 0.1)[0] is False

    # Low speed: stationary / below min_speed_px_s cannot fire.
    slow = MovingInterceptor()
    for step in range(30):
        t = step * DT
        slow.add_frame(t, [(6, 320.0 + 0.1 * t, 240.0)], 6)
    assert slow.evaluate(1.5, (320.0, 240.0), 0.1)[0] is False


def test_moving_predicts_with_noise_and_dropout_multiseed_p95():
    errors = []
    fire_count = 0
    trials = 40

    for fire_delay in (0.1, 0.2):
        for seed in range(20):
            rng = np.random.default_rng(seed)
            interceptor = MovingInterceptor()
            _feed_moving(interceptor, 2.9, rng=rng, noise=2.0, drop=0.1)
            now = 2.9
            true_u = 320.0 - 40.0 * math.cos(2.0 * math.pi * (now + fire_delay) / 4.0)
            fire, pred_u, pred_v, _ = interceptor.evaluate(
                now, (true_u, 240.0), fire_delay, tol_px=(8.0, 12.0), max_stale_sec=0.30)
            if fire:
                fire_count += 1
                errors.append(math.hypot(pred_u - true_u, pred_v - 240.0))

    assert fire_count >= trials - 2
    assert float(np.percentile(errors, 95)) <= 3.0


def test_moving_constant_speed_stroke_with_noise_and_dropout_p95():
    def triangle(t):
        phase = t % 4.0
        return 280.0 + 40.0 * phase if phase <= 2.0 else 360.0 - 40.0 * (phase - 2.0)

    errors = []
    fire_count = 0
    trials = 10
    for seed in range(trials):
        rng = np.random.default_rng(seed)
        interceptor = MovingInterceptor()
        for step in range(59):
            t = step * DT
            if rng.random() < 0.1:
                markers = []
            else:
                u = triangle(t)
                markers = [(6, u + rng.uniform(-2.0, 2.0), 240.0 + rng.uniform(-2.0, 2.0)),
                           (7, 100.0, 80.0)]
            interceptor.add_frame(t, markers, 6)
        now, fire_delay = 2.9, 0.1
        true_u = triangle(now + fire_delay)
        fire, pred_u, pred_v, _ = interceptor.evaluate(
            now, (true_u, 240.0), fire_delay, tol_px=(8.0, 12.0), max_stale_sec=0.30)
        if fire:
            fire_count += 1
            errors.append(math.hypot(pred_u - true_u, pred_v - 240.0))

    assert fire_count >= trials - 1
    assert float(np.percentile(errors, 95)) <= 3.0


def test_moving_invalid_arguments_never_release():
    interceptor = MovingInterceptor()
    _feed_moving(interceptor, 2.9)
    cases = [
        (float('nan'), (320.0, 240.0), 0.1, {}),
        (2.95, (float('nan'), 240.0), 0.1, {}),
        (2.95, (320.0, 240.0), -0.1, {}),
        (2.95, (320.0, 240.0), 0.1, {'tol_px': (-1.0, 1.0)}),
        (2.95, (320.0, 240.0), 0.1, {'max_stale_sec': 0.0}),
        (2.95, (320.0, 240.0), 0.1, {'deadzone_ratio': 0.5}),
        (2.95, (320.0, 240.0), 0.1, {'min_speed_px_s': 0.0}),
    ]
    for now, hit, delay, kwargs in cases:
        fire, _, _, _ = interceptor.evaluate(now, hit, delay, **kwargs)
        assert fire is False


def test_false_release_count_is_zero_across_adversarial_cases():
    false_releases = 0

    # Wheel: occluded target beyond stale window.
    wheel = WheelInterceptor()
    _feed_wheel(wheel, 0.5)
    _feed_wheel(wheel, 0.9, start_t=0.55, visible=(2, 3, 4, 5))
    false_releases += int(wheel.evaluate(0.9, (CX + RADIUS, CY), 0.1)[0])

    # Wheel: degenerate short arc.
    short = WheelInterceptor()
    for step in range(8):
        short.add_frame(step * DT, [(1, CX + RADIUS, CY),
                                    (2, CX + RADIUS * math.cos(0.02),
                                     CY + RADIUS * math.sin(0.02))], 1)
    false_releases += int(short.evaluate(0.5, (CX + RADIUS, CY), 0.1)[0])

    # Wheel: wrong ID only.
    wrong = WheelInterceptor()
    for step in range(10):
        wrong.add_frame(step * DT,
                        _wheel_markers(step * DT, visible=(2, 3, 4, 5)), 1)
    false_releases += int(wrong.evaluate(0.55, (CX + RADIUS, CY), 0.1)[0])

    # Wheel: valid target but predicted point far from the impact point.
    far = WheelInterceptor()
    _feed_wheel(far, 0.5)
    false_releases += int(far.evaluate(0.55, (0.0, 0.0), 0.1)[0])

    # Moving: occluded target.
    moving = MovingInterceptor()
    _feed_moving(moving, 2.9)
    _feed_moving(moving, 3.4, start_t=2.95, visible_target=False)
    false_releases += int(moving.evaluate(3.4, (320.0, 240.0), 0.1)[0])

    # Moving: deadzone prediction.
    moving2 = MovingInterceptor()
    _feed_moving(moving2, 5.7)
    false_releases += int(moving2.evaluate(5.7, (355.6, 240.0), 0.3)[0])

    # Moving: no reversal (monotonic).
    monotonic = MovingInterceptor()
    for step in range(30):
        t = step * DT
        monotonic.add_frame(t, [(6, 200.0 + 20.0 * t, 240.0)], 6)
    false_releases += int(monotonic.evaluate(1.5, (250.0, 240.0), 0.1)[0])

    # Moving: time regression / duplicate stamp.
    backwards = MovingInterceptor()
    _feed_moving(backwards, 2.4)
    backwards.add_frame(2.3, _moving_markers(2.3), 6)
    false_releases += int(backwards.evaluate(2.45, (320.0, 240.0), 0.1)[0])

    # Invalid numeric arguments on both interceptors.
    false_releases += int(wheel.evaluate(float('nan'), (CX, CY), 0.1)[0])
    false_releases += int(moving2.evaluate(5.75, (320.0, 240.0), -0.1)[0])

    assert false_releases == 0
