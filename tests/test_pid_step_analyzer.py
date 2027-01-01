"""Unit tests for headless PID step-response analyzer and tuning advisor."""

import math
import pytest

from nexcore_ground_station.pid_step_analyzer import (
    StepSample,
    analyze_step_response,
    recommend_pid_adjustments,
)


def _simulate_second_order_step(wn: float, zeta: float, duration_s: float = 1.0, dt: float = 0.005, target: float = 100.0):
    """Generate an analytical 2nd-order step response for deterministic testing."""
    samples = []
    n_steps = int(duration_s / dt) + 1
    for i in range(n_steps):
        t = i * dt
        if zeta < 1.0:
            wd = wn * math.sqrt(1.0 - zeta * zeta)
            phi = math.acos(zeta)
            y = target * (1.0 - (math.exp(-zeta * wn * t) / math.sqrt(1.0 - zeta * zeta)) * math.sin(wd * t + phi))
        elif abs(zeta - 1.0) < 1e-6:
            y = target * (1.0 - math.exp(-wn * t) * (1.0 + wn * t))
        else:
            s1 = wn * (-zeta + math.sqrt(zeta * zeta - 1.0))
            s2 = wn * (-zeta - math.sqrt(zeta * zeta - 1.0))
            y = target * (1.0 + (s2 * math.exp(s1 * t) - s1 * math.exp(s2 * t)) / (s1 - s2))
        samples.append(StepSample(time_s=round(t, 4), setpoint=target, measured=y))
    return samples


def test_underdamped_overshoot_recommends_damping():
    samples = _simulate_second_order_step(wn=25.0, zeta=0.25, duration_s=1.2)
    metrics = analyze_step_response(samples)
    assert metrics.damping_classification == "underdamped"
    assert metrics.overshoot_pct > 35.0
    assert metrics.oscillation_crossings >= 2

    advice = recommend_pid_adjustments(metrics)
    assert "increase_d" in advice.actions
    assert "decrease_p" in advice.actions


def test_critically_damped_response_is_optimal():
    samples = _simulate_second_order_step(wn=35.0, zeta=0.85, duration_s=0.8)
    metrics = analyze_step_response(samples)
    assert metrics.damping_classification == "critically_damped"
    assert metrics.overshoot_pct < 5.0
    assert metrics.rise_time_s is not None and metrics.rise_time_s < 0.15
    assert metrics.settling_time_s is not None

    advice = recommend_pid_adjustments(metrics)
    assert advice.actions == ["optimal"]


def test_overdamped_sluggish_recommends_increase_p():
    samples = _simulate_second_order_step(wn=6.0, zeta=1.6, duration_s=2.5)
    metrics = analyze_step_response(samples)
    assert metrics.damping_classification == "overdamped"
    assert metrics.overshoot_pct <= 1.0

    advice = recommend_pid_adjustments(metrics)
    assert "increase_p" in advice.actions


def test_steady_state_bias_recommends_increase_i():
    # Reaches only 85% of setpoint -> 15% steady-state error
    samples = [
        StepSample(time_s=round(i * 0.01, 4), setpoint=100.0, measured=85.0 * (1.0 - math.exp(-12.0 * i * 0.01)))
        for i in range(100)
    ]
    metrics = analyze_step_response(samples)
    assert abs(metrics.steady_state_error - 15.0) < 1.0
    advice = recommend_pid_adjustments(metrics)
    assert "increase_i" in advice.actions


def test_invalid_inputs_raise_value_error():
    with pytest.raises(ValueError):
        analyze_step_response([StepSample(0.0, 100.0, 0.0)])

    with pytest.raises(ValueError):
        analyze_step_response([StepSample(i * 0.01, 0.0, 0.0) for i in range(10)])
