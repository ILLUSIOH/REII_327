"""Compare three feedforward shapers in the REII linear pendulum model."""

import argparse
import csv
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[1]
sys.path.insert(0, str(HERE.parent))

from dashboard_core import motion_parameters, shaped_reference, zvd_parameters


DISTANCE_M = 2.0
MAX_SPEED_MPS = 0.30
MAX_ACCEL_MPS2 = 0.20
DESIGN_LENGTH_M = 1.0
DAMPING_RATIO = 0.02
GRAVITY_MPS2 = 9.81
LENGTHS_M = tuple(mm / 1000 for mm in range(800, 1201))
SWAY_TARGET_DEG = 0.25
SWAY_WEIGHT = 0.75
WEIGHT_CHANGE = 0.10
EI_RESIDUAL_RATIO = 0.03


def profiles():
    zvd = zvd_parameters(DESIGN_LENGTH_M, DAMPING_RATIO)
    half_period_s = zvd['delays_s'][1]
    period_s = zvd['delays_s'][-1]
    k = math.exp(-math.sqrt(GRAVITY_MPS2 / DESIGN_LENGTH_M)
                 * DAMPING_RATIO * half_period_s)

    # Three-impulse damped EI fit, US 5,638,267, Eq. (22).
    z = DAMPING_RATIO
    v = EI_RESIDUAL_RATIO
    first = 0.2497 + 0.2496 * v + 0.8001 * z + 1.233 * v * z + (0.4960 + 3.173 * v) * z**2
    last = 0.2515 + 0.2147 * v - 0.8325 * z + 1.415 * v * z + (0.8518 - 4.901 * v) * z**2
    middle_fraction = (0.5000 + 0.4616 * v * z + 4.262 * v * z**2 + 1.756 * v * z**3
                       + 8.578 * v**2 * z - 108.6 * v**2 * z**2 + 337.0 * v**2 * z**3)

    return {
        'Unshaped': {'weights': [1.0], 'delays_s': [0.0]},
        'ZV': {'weights': [1 / (1 + k), k / (1 + k)], 'delays_s': [0.0, half_period_s]},
        'ZVD': zvd,
        'EI': {'weights': [first, 1 - first - last, last],
               'delays_s': [0.0, middle_fraction * period_s, period_s]},
    }


def residual_peak_deg(length_m, acceleration_steps, base_duration_s, shaper):
    """Solve the acceleration steps exactly, then find the peak after stopping."""
    natural_frequency = math.sqrt(GRAVITY_MPS2 / length_m)
    decay = DAMPING_RATIO * natural_frequency
    damped_frequency = natural_frequency * math.sqrt(1 - DAMPING_RATIO**2)
    added_time_s = shaper['delays_s'][-1]
    angle = 0.0
    rate = 0.0

    for weight, delay_s in zip(shaper['weights'], shaper['delays_s']):
        for step_s, acceleration_change in acceleration_steps:
            age_s = (base_duration_s - step_s) + (added_time_s - delay_s)
            amplitude = weight * acceleration_change
            attenuation = math.exp(-decay * age_s)
            cosine = math.cos(damped_frequency * age_s)
            sine = math.sin(damped_frequency * age_s)
            angle -= amplitude / GRAVITY_MPS2 * (
                1 - attenuation * (cosine + decay / damped_frequency * sine))
            rate -= amplitude / (length_m * damped_frequency) * attenuation * sine

    # Later extrema of the damped free response have smaller magnitudes.
    quadrature = (rate + decay * angle) / damped_frequency
    phase = math.atan2(quadrature, angle)
    peak_time_s = (phase - math.atan2(decay, damped_frequency)) % math.pi / damped_frequency
    first_extremum = (math.hypot(angle, quadrature) * math.exp(-decay * peak_time_s)
                      * math.cos(math.atan2(decay, damped_frequency)))
    return math.degrees(max(abs(angle), first_extremum))


def check_reference(profile, acceleration_steps, base_duration_s):
    weights = profile['weights']
    delays = profile['delays_s']
    assert all(weight > 0 for weight in weights)
    assert math.isclose(sum(weights), 1.0, abs_tol=1e-12)
    assert delays[0] == 0 and all(a < b for a, b in zip(delays, delays[1:]))
    events = sorted({step_s + delay_s for step_s, _ in acceleration_steps for delay_s in delays})
    for time_s in events + [(a + b) / 2 for a, b in zip(events, events[1:])]:
        position, speed, acceleration = shaped_reference(
            time_s, DISTANCE_M, MAX_SPEED_MPS, MAX_ACCEL_MPS2, profile)
        assert -1e-12 <= position <= DISTANCE_M + 1e-12
        assert abs(speed) <= MAX_SPEED_MPS + 1e-12
        assert abs(acceleration) <= MAX_ACCEL_MPS2 + 1e-12
    end = shaped_reference(base_duration_s + delays[-1], DISTANCE_M,
                           MAX_SPEED_MPS, MAX_ACCEL_MPS2, profile)
    assert all(math.isclose(actual, expected, abs_tol=1e-12)
               for actual, expected in zip(end, (DISTANCE_M, 0.0, 0.0)))


def check_against_matlab(sweep):
    """Cross-check the two shared profiles against the archived MATLAB run."""
    archived_csv = WORKSPACE / 'evidence' / '2026-11-18_baseline' / 'AntiSway_Batch_Results.csv'
    samples = {'Matched example': 1.0, 'Length minus 20 percent': 0.8,
               'Length plus 20 percent': 1.2}
    errors = []
    with archived_csv.open(newline='', encoding='utf-8-sig') as source:
        for reference in csv.DictReader(source):
            if reference['Scenario'] in samples:
                result = sweep[samples[reference['Scenario']]]
                errors.extend((abs(result['Unshaped'] - float(reference['UnshapedResidual_deg'])),
                               abs(result['ZVD'] - float(reference['ZVDResidual_deg']))))
    assert len(errors) == 2 * len(samples)
    assert max(errors) < 0.0002, f'Residuals differ from MATLAB by {max(errors):.6f} deg'
    return max(errors)


def utility(value, limit):
    return max(0.0, min(1.0, 1.0 - value / limit))


def write_csv(path, columns, rows):
    with path.open('w', newline='', encoding='utf-8') as destination:
        writer = csv.writer(destination)
        writer.writerow(columns)
        writer.writerows(rows)


def run(evidence_dir):
    ramp_s, cruise_s, base_duration_s = motion_parameters(
        DISTANCE_M, MAX_SPEED_MPS, MAX_ACCEL_MPS2)
    steps = tuple(zip((0.0, ramp_s, ramp_s + cruise_s, base_duration_s),
                      (MAX_ACCEL_MPS2, -MAX_ACCEL_MPS2, -MAX_ACCEL_MPS2, MAX_ACCEL_MPS2)))
    shapers = profiles()
    candidates = ('ZV', 'ZVD', 'EI')
    for shaper in shapers.values():
        check_reference(shaper, steps, base_duration_s)

    sweep = {length: {name: residual_peak_deg(length, steps, base_duration_s, shaper)
                      for name, shaper in shapers.items()}
             for length in LENGTHS_M}
    max_error_deg = check_against_matlab(sweep)
    assert sweep[DESIGN_LENGTH_M]['ZV'] < 1e-8
    assert sweep[DESIGN_LENGTH_M]['ZVD'] < 1e-8
    ei_ratio = sweep[DESIGN_LENGTH_M]['EI'] / sweep[DESIGN_LENGTH_M]['Unshaped']
    assert abs(ei_ratio - EI_RESIDUAL_RATIO) < 0.001

    metrics = {}
    utility_values = {}
    delay_target_s = shapers['ZVD']['delays_s'][-1]
    for name, shaper in shapers.items():
        worst_length = max(LENGTHS_M, key=lambda length: sweep[length][name])
        worst_peak = sweep[worst_length][name]
        added_time = shaper['delays_s'][-1]
        metrics[name] = (sweep[DESIGN_LENGTH_M][name], worst_peak, worst_length,
                         added_time, base_duration_s + added_time)
        utility_values[name] = (utility(worst_peak, SWAY_TARGET_DEG),
                                utility(added_time, delay_target_s))

    evidence_dir.mkdir(parents=True, exist_ok=True)
    write_csv(evidence_dir / 'length_sweep.csv', ('Length_m', *shapers),
              ((length, *result.values()) for length, result in sweep.items()))
    write_csv(evidence_dir / 'shaper_parameters.csv', ('Profile', 'Impulse', 'Weight', 'Delay_s'),
              ((name, i, weight, delay) for name, shaper in shapers.items()
               for i, (weight, delay) in enumerate(zip(shaper['weights'], shaper['delays_s']), 1)))
    write_csv(evidence_dir / 'profile_metrics.csv',
              ('Profile', 'NominalPeak_deg', 'WorstPeak_deg', 'WorstLength_m', 'Added_s', 'Command_s'),
              ((name, *row) for name, row in metrics.items()))

    print(f'{len(sweep)} fixed-length cases per profile. Maximum difference from MATLAB: '
          f'{max_error_deg:.8f} deg at archived comparison cases.')
    print(f'All 4 references reached {DISTANCE_M:.2f} m at zero speed and stayed within '
          f'{MAX_SPEED_MPS:.2f} m/s and {MAX_ACCEL_MPS2:.2f} m/s^2.')
    print(f'EI nominal residual ratio: {ei_ratio:.5%}.')
    print('Profile      Nominal peak   Worst peak   Worst length    Added time    Command time')
    for name, (nominal, worst, length, added, command) in metrics.items():
        print(f'{name:10} {nominal:13.6f} {worst:12.6f} {length:14.3f} {added:13.6f} {command:15.6f}')

    score_rows = []
    for name in candidates:
        sway, time = utility_values[name]
        weighted_sway = SWAY_WEIGHT * sway
        weighted_time = (1 - SWAY_WEIGHT) * time
        score_rows.append((name, sway, time, weighted_sway, weighted_time, weighted_sway + weighted_time))
    write_csv(evidence_dir / 'weighted_scores.csv',
              ('Profile', 'SwayUtility', 'TimeUtility', 'WeightedSway', 'WeightedTime', 'Total'), score_rows)

    sensitivity_rows = []
    for sway_weight in (SWAY_WEIGHT - WEIGHT_CHANGE, SWAY_WEIGHT, SWAY_WEIGHT + WEIGHT_CHANGE):
        time_weight = 1 - sway_weight
        scores = [sway_weight * utility_values[name][0] + time_weight * utility_values[name][1]
                  for name in candidates]
        sensitivity_rows.append((sway_weight, time_weight, *scores))
    write_csv(evidence_dir / 'weight_sensitivity.csv',
              ('SwayWeight', 'TimeWeight', *candidates), sensitivity_rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evidence_dir', type=Path, help='Directory for comparison CSVs')
    run(parser.parse_args().evidence_dir)


if __name__ == '__main__':
    main()
