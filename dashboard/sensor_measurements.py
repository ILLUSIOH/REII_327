"""Measurement conversions shared by the dashboard and the sensor benches."""

import json
import math
from pathlib import Path
from statistics import mean
from tempfile import NamedTemporaryFile


# Count magnitudes from the 27 November 2026 vertical encoder trials.
HOIST_TRIAL_DISTANCE_M = 2.0
HOIST_TRIAL_COUNTS = (93601, 93486, 93017, 92781, 93830, 93766, 93719, 92737, 93645, 94151)
HOIST_COUNTS_PER_M = mean(HOIST_TRIAL_COUNTS) / HOIST_TRIAL_DISTANCE_M
# A 60 mm wheel with 360 counts per turn and a 7% travel allowance.
LATERAL_WHEEL_MM_PER_COUNT = math.pi * 60.0 * 0.93 / 360
LATERAL_WHEEL_COUNTS_PER_M = 1000.0 / LATERAL_WHEEL_MM_PER_COUNT
CAPTURE_SAMPLES = 12


def hoist_distance_m(count_change):
    return count_change / HOIST_COUNTS_PER_M


def _counts_per_unit(references, count_changes):
    """Fit a proportional conversion with the measured origin held fixed."""
    largest = max(references)
    normalized = [reference / largest for reference in references]
    cross_product = math.fsum(reference * counts for reference, counts in zip(normalized, count_changes))
    sum_squares = math.fsum(reference * reference for reference in normalized)
    return (cross_product / sum_squares) / largest


class LoadCellCalibration:
    def __init__(self, scale=None):
        self.offset = None
        self.tare_span = 0
        self.scale = scale
        self.points = []

    def tare(self, samples):
        self.offset = mean(samples)
        self.tare_span = max(samples) - min(samples)
        self.points.clear()

    @property
    def mass_levels(self):
        return len({mass for mass, _ in self.points})

    def calibrate(self, samples, mass_kg):
        if self.offset is None:
            raise ValueError('Tare the unloaded cell first.')
        if not math.isfinite(mass_kg) or mass_kg <= 0:
            raise ValueError('Enter a positive reference mass in kg.')
        raw = mean(samples)
        change = raw - self.offset
        if abs(change) <= max(1, self.tare_span, max(samples)-min(samples)):
            raise ValueError('The reading changed by less than the sample spread. Check the cell and mass.')
        if any((earlier_raw > self.offset) != (change > 0) for _, earlier_raw in self.points):
            raise ValueError('The calibration masses changed the count in opposite directions. Check the setup and tare again.')
        masses, raw_counts = zip(*self.points, (mass_kg, raw))
        scale = _counts_per_unit(masses, (count - self.offset for count in raw_counts))
        if not math.isfinite(scale) or scale == 0:
            raise ValueError('The reference mass is outside the usable numeric range.')
        if (scale > 0) != (change > 0):
            raise ValueError('The new readings disagree with the calibration direction. Check the known masses.')
        self.scale = scale
        self.points.append((mass_kg, raw))

    def mass(self, count):
        if count is None or self.offset is None or self.scale is None:
            return None
        mass = (count-self.offset) / self.scale
        return mass if math.isfinite(mass) else None


class LateralTravelCalibration:
    def __init__(self, scale=None):
        self.using_wheel_estimate = scale is None
        self.scale = LATERAL_WHEEL_COUNTS_PER_M if scale is None else scale
        self.trials = []

    def add_trial(self, reference_m, count_change):
        if not math.isfinite(reference_m) or reference_m <= 0:
            raise ValueError('Enter the measured travel in metres.')
        if count_change == 0:
            raise ValueError('No count change. Check the encoder and move between the measured marks.')
        trials = [*self.trials, (reference_m, count_change)]
        distances, counts = zip(*trials)
        # The first recorded direction is positive. Reverse trials refine the magnitude.
        scale = math.copysign(_counts_per_unit(distances, (abs(count) for count in counts)), counts[0])
        if not math.isfinite(scale) or scale == 0:
            raise ValueError('The reference travel is outside the usable numeric range.')
        self.scale = scale
        self.using_wheel_estimate = False
        self.trials.append((reference_m, count_change))

    def metres(self, counts):
        """Convert counts or counts per second to metres or metres per second."""
        if counts is None:
            return None
        distance = counts / self.scale
        return distance if math.isfinite(distance) else None


def load_hx711_scale(path):
    return _load_scale(path, 'counts_per_kg')


def load_lateral_scale(path):
    return _load_scale(path, 'counts_per_m')


def _load_scale(path, key):
    try:
        calibration = path.read_text(encoding='utf-8')
    except FileNotFoundError:
        return None
    settings = json.loads(calibration)
    scale = settings.get(key) if isinstance(settings, dict) else None
    try:
        if type(scale) in (int, float) and scale != 0 and math.isfinite(scale):
            return float(scale)
    except OverflowError:
        pass
    raise ValueError(f'Expected a finite, nonzero {key}.')


def save_hx711_scale(path, calibration):
    if calibration.mass_levels < 2 or calibration.scale is None:
        raise ValueError('Capture at least two different known masses after taring.')
    settings = {
        'counts_per_kg': calibration.scale,
        'calibration_tare_count': calibration.offset,
        'known_mass_readings': [
            {'mass_kg': mass, 'mean_raw_count': raw} for mass, raw in calibration.points
        ],
    }
    _save_settings(path, settings)


def save_lateral_scale(path, calibration):
    if not calibration.trials:
        raise ValueError('Record at least one measured distance trial.')
    _save_settings(path, {
        'counts_per_m': calibration.scale,
        'distance_trials': [
            {'reference_m': distance, 'signed_counts': counts} for distance, counts in calibration.trials
        ],
    })


def _save_settings(path, settings):
    temporary = None
    try:
        with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, suffix='.tmp', delete=False) as file:
            temporary = Path(file.name)
            json.dump(settings, file, indent=2, allow_nan=False)
            file.write('\n')
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
