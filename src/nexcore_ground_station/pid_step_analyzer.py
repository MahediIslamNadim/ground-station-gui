"""Headless PID step-response analyzer and tuning advisor for NexCore Ground Station.

Pure-Python (zero GUI/Qt/numpy dependencies) step-response metrics calculator for
analyzing drone roll/pitch/yaw rate or angle step tests from telemetry logs.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Literal, Optional, Sequence

TuningAction = Literal["increase_p", "decrease_p", "increase_i", "increase_d", "decrease_d", "optimal"]


@dataclass(frozen=True)
class StepSample:
    time_s: float
    setpoint: float
    measured: float


@dataclass(frozen=True)
class StepResponseMetrics:
    step_amplitude: float
    rise_time_s: Optional[float]
    settling_time_s: Optional[float]
    overshoot_pct: float
    steady_state_error: float
    oscillation_crossings: int
    rms_tracking_error: float
    damping_classification: Literal["underdamped", "critically_damped", "overdamped"]


@dataclass(frozen=True)
class PidTuningAdvice:
    actions: List[TuningAction] = field(default_factory=list)
    summary: str = ""
    details: List[str] = field(default_factory=list)


def analyze_step_response(
    samples: Sequence[StepSample],
    settling_band_pct: float = 5.0,
) -> StepResponseMetrics:
    """Compute rise time (10%-90%), settling time, overshoot %, steady-state error, and ringing."""
    if len(samples) < 5:
        raise ValueError("At least 5 telemetry samples are required for step analysis")

    # Ensure finite values and non-decreasing timestamps
    for idx, s in enumerate(samples):
        if not (math.isfinite(s.time_s) and math.isfinite(s.setpoint) and math.isfinite(s.measured)):
            raise ValueError(f"Non-finite value at sample index {idx}")
        if idx > 0 and s.time_s < samples[idx - 1].time_s:
            raise ValueError("Timestamps must be monotonically non-decreasing")

    t0 = samples[0].time_s
    initial_val = samples[0].measured
    target_val = samples[-1].setpoint
    step_amp = target_val - initial_val
    if abs(step_amp) < 1e-6:
        raise ValueError("Step amplitude is near zero; provide a non-zero setpoint step")

    direction = 1.0 if step_amp > 0 else -1.0
    abs_amp = abs(step_amp)

    # Normalized response y_norm(t) = (measured - initial) / step_amp
    norm_vals = [((s.measured - initial_val) * direction) / abs_amp for s in samples]

    # Rise time (10% to 90%)
    t10: Optional[float] = None
    t90: Optional[float] = None
    for s, y in zip(samples, norm_vals):
        if t10 is None and y >= 0.10:
            t10 = s.time_s
        if t10 is not None and t90 is None and y >= 0.90:
            t90 = s.time_s
            break
    rise_time_s = round(t90 - t10, 4) if (t10 is not None and t90 is not None) else None

    # Peak overshoot %
    peak_norm = max(norm_vals)
    overshoot_pct = max(0.0, (peak_norm - 1.0) * 100.0)

    # Settling time (last index outside +/- settling_band_pct around 1.0)
    band = max(0.005, settling_band_pct / 100.0)
    last_outside_idx = -1
    for idx, y in enumerate(norm_vals):
        if abs(y - 1.0) > band:
            last_outside_idx = idx
    if last_outside_idx == -1:
        settling_time_s: Optional[float] = 0.0
    elif last_outside_idx >= len(samples) - 1:
        settling_time_s = None  # Did not settle within recording window
    else:
        settling_time_s = round(samples[last_outside_idx + 1].time_s - t0, 4)

    # Steady-state error over last 15% of samples (min 3 samples)
    tail_count = max(3, int(len(samples) * 0.15))
    tail_errors = [s.setpoint - s.measured for s in samples[-tail_count:]]
    steady_state_error = sum(tail_errors) / len(tail_errors)

    # Count crossings around target after first reaching 90%
    crossings = 0
    started = False
    prev_sign = 0
    for y in norm_vals:
        if not started and y >= 0.90:
            started = True
        if started:
            diff = y - 1.0
            if abs(diff) > 0.02:
                sign = 1 if diff > 0 else -1
                if prev_sign != 0 and sign != prev_sign:
                    crossings += 1
                prev_sign = sign

    # RMS tracking error
    sq_err = sum((s.setpoint - s.measured) ** 2 for s in samples)
    rms_error = math.sqrt(sq_err / len(samples))

    if overshoot_pct > 15.0 or crossings >= 2:
        damping: Literal["underdamped", "critically_damped", "overdamped"] = "underdamped"
    elif overshoot_pct <= 2.0 and (rise_time_s is None or rise_time_s > 0.25):
        damping = "overdamped"
    else:
        damping = "critically_damped"

    return StepResponseMetrics(
        step_amplitude=round(step_amp, 4),
        rise_time_s=rise_time_s,
        settling_time_s=settling_time_s,
        overshoot_pct=round(overshoot_pct, 2),
        steady_state_error=round(steady_state_error, 4),
        oscillation_crossings=crossings,
        rms_tracking_error=round(rms_error, 4),
        damping_classification=damping,
    )


def recommend_pid_adjustments(metrics: StepResponseMetrics) -> PidTuningAdvice:
    """Translate step-response metrics into concrete P/I/D tuning recommendations."""
    actions: List[TuningAction] = []
    details: List[str] = []

    if metrics.overshoot_pct > 20.0:
        actions.append("increase_d")
        actions.append("decrease_p")
        details.append(
            f"High overshoot ({metrics.overshoot_pct:.1f}%): add D-term damping or trim P gain by 10-15%."
        )
    elif metrics.oscillation_crossings >= 3:
        actions.append("decrease_p")
        actions.append("decrease_d")
        details.append(
            f"Sustained ringing ({metrics.oscillation_crossings} crossings): lower P/D gains or tighten gyro LPF."
        )

    rel_ss_err = abs(metrics.steady_state_error) / max(abs(metrics.step_amplitude), 1e-6)
    if rel_ss_err > 0.05:
        actions.append("increase_i")
        details.append(
            f"Persistent steady-state offset ({rel_ss_err * 100:.1f}%): increase I gain gradually."
        )

    if metrics.damping_classification == "overdamped" and rel_ss_err <= 0.05:
        actions.append("increase_p")
        details.append("Sluggish overdamped response: increase P gain by 10-20% for snappier tracking.")

    if not actions:
        actions.append("optimal")
        details.append("Step response is well-damped with low overshoot and tight steady-state tracking.")
        summary = "PID tune looks well-balanced."
    else:
        # Deduplicate while preserving order
        seen = set()
        actions = [a for a in actions if not (a in seen or seen.add(a))]
        summary = f"Recommended adjustments: {', '.join(actions)}."

    return PidTuningAdvice(actions=actions, summary=summary, details=details)
