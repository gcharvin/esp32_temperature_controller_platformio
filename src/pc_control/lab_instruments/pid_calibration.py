"""Estimate conservative PI gains from one ESP32 heat-trial serial log."""
import argparse
import math
import statistics
import sys
from pathlib import Path


class RejectedTrial(ValueError):
    """The log does not support a reliable recommendation."""


def completed_trial(log):
    points = []
    outcome = None
    recording = False
    for line in log.splitlines():
        _, marker, event = line.partition("TUNE ")
        if not marker:
            continue
        if event == "BEGIN":
            points = []
            outcome = None
            recording = True
        elif event.startswith("ERROR "):
            outcome = event[6:]
            recording = False
        elif recording and event.startswith("SAMPLE,"):
            try:
                milliseconds, temperature, duty = map(float, event.split(",")[1:])
            except ValueError as exc:
                raise RejectedTrial("Malformed trial sample.") from exc
            points.append((milliseconds / 1000, temperature, duty))
        elif recording and event == "COMPLETE":
            outcome = ""
            recording = False
    if outcome is None:
        raise RejectedTrial("No complete heat trial in this log.")
    if outcome:
        raise RejectedTrial(f"Firmware aborted the trial: {outcome}.")
    return points


def prepare(points):
    if not points or not all(math.isfinite(value) for point in points for value in point):
        raise RejectedTrial("Temperature samples are missing or invalid.")
    if any(not 0 < second[0] - first[0] <= 1 for first, second in zip(points, points[1:])):
        raise RejectedTrial("The log has a sampling gap or invalid timestamps.")

    heated = [i for i, (_, _, duty) in enumerate(points) if duty > 0]
    if not heated or heated[0] == 0 or heated[-1] == len(points) - 1:
        raise RejectedTrial("The log must include baseline, heating and cooling.")
    first, end = heated[0], heated[-1] + 1
    duty = points[first][2]
    if not 0 < duty <= 9.81 or any(
        abs(point[2] - (duty if first <= i < end else 0)) > 0.01
        for i, point in enumerate(points)
    ):
        raise RejectedTrial("Expected a single, constant, low-duty heat pulse.")

    on, off = points[first][0], points[end][0]
    if on - points[0][0] < 10 or off - on < 10 or points[-1][0] - off < 20:
        raise RejectedTrial("The baseline, heat pulse or cooling phase is too short.")

    baseline = [point[1] for point in points[:first]]
    midpoint = len(baseline) // 2
    if abs(statistics.mean(baseline[:midpoint]) - statistics.mean(baseline[midpoint:])) > 0.25:
        raise RejectedTrial("Temperature was drifting before the heat pulse.")
    initial = statistics.mean(baseline)
    rise = max(point[1] for point in points) - initial
    if rise < max(0.35, 6 * statistics.pstdev(baseline)):
        raise RejectedTrial("Temperature rise is too small compared with the baseline noise.")
    if max(point[1] for point in points[end:]) - points[-1][1] < max(0.15, 0.12 * rise):
        raise RejectedTrial("Cooling trace is too flat to estimate the thermal time constant.")
    return initial, on, off, duty, rise


def recommend(points):
    initial, on, off, duty, rise = prepare(points)
    stride = max(1, len(points) // 500)
    response = [(seconds - on, celsius - initial) for seconds, celsius, _ in points[::stride]]
    duration = off - on
    max_tau = 2 * (points[-1][0] - on)
    max_delay = min(duration / 2, 60)
    fits = []
    for delay_index in range(41):
        delay = max_delay * delay_index / 40
        for tau_index in range(65):
            tau = math.exp(math.log(max_tau) * tau_index / 64)
            basis = []
            for seconds, _ in response:
                since_on = max(0, seconds - delay)
                since_off = max(0, seconds - duration - delay)
                basis.append(duty * (-math.expm1(-since_on / tau) + math.expm1(-since_off / tau)))
            norm = sum(value * value for value in basis)
            if norm == 0:
                continue
            gain = sum(value * observed for value, (_, observed) in zip(basis, response)) / norm
            if gain <= 0:
                continue
            mse = statistics.mean(
                (gain * value - observed) ** 2 for value, (_, observed) in zip(basis, response)
            )
            fits.append((mse, delay_index, tau_index, gain, tau, delay))
    if not fits:
        raise RejectedTrial("No positive thermal gain could be estimated.")
    mse, delay_index, tau_index, gain, tau, delay = min(fits)
    if math.sqrt(mse) > max(0.1, 0.12 * rise) or tau_index in (0, 64) or delay_index == 40:
        raise RejectedTrial("The thermal model does not explain the trial reliably.")
    near = [fit[4] for fit in fits if fit[0] <= mse + (0.03 * rise) ** 2]
    if max(near) > 4 * min(near):
        raise RejectedTrial("Several different time constants fit equally well. Record a longer trial.")

    # Conservative SIMC for a first-order-plus-delay plant, with output in PWM percentage points.
    closed_loop_time = max(tau, 3 * delay, 10)
    kp = tau / (gain * (closed_loop_time + delay))
    ti = min(tau, 4 * (closed_loop_time + delay))
    ki = kp / ti
    kp, ki = math.floor(kp * 10) / 10, math.floor(ki * 1000) / 1000
    if not 0 < kp <= 20 or not 0 < ki <= 2:
        raise RejectedTrial("The recommended gains are outside the firmware editor's range or resolution.")
    return kp, ki, gain, tau, delay, math.sqrt(mse)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="Serial terminal log containing TUNE records")
    args = parser.parse_args()
    try:
        raw = args.log.read_bytes()
        charset = "utf-16" if raw.startswith((b"\xff\xfe", b"\xfe\xff")) else "utf-8-sig"
        log = raw.decode(charset, errors="replace")
        kp, ki, gain, tau, delay, rmse = recommend(completed_trial(log))
    except (OSError, RejectedTrial) as exc:
        print(f"ERROR: {exc} Previous PID gains unchanged.", file=sys.stderr)
        return 1
    print(f"SUCCESS: candidate Kp={kp:.1f}, Ki={ki:.3f}, Kd=0.00")
    print(f"Model: {gain:.3f} C/% PWM, time constant {tau:.1f} s, delay {delay:.1f} s, RMSE {rmse:.3f} C")
    print("Gains have not been applied. Enter them in Control parameters and validate at the setpoint.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
