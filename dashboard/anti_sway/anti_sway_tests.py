"""Compile the C reference generator and test it without crane hardware."""

import argparse
import ctypes as ct
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from dashboard_core import (DashboardClient, load_config, motion_parameters,
                            shaped_reference, zvd_parameters)
from dashboard_transports import SimulationTransport


class Zvd(ct.Structure):
    _fields_ = [('weights', ct.c_double * 3), ('delays_s', ct.c_double * 3),
                ('length_m', ct.c_double), ('damping', ct.c_double)]

    @classmethod
    def from_message(cls, message):
        return cls((ct.c_double * 3)(*message['weights']),
                   (ct.c_double * 3)(*message['delays_s']),
                   message['length_m'], message['damping'])


class Profile(ct.Structure):
    _fields_ = [(name, ct.c_double) for name in (
        'start_m', 'target_m', 'distance_m', 'signed_acceleration_mps2',
        'signed_peak_speed_mps', 'ramp_time_s', 'decel_start_s',
        'base_duration_s', 'duration_s',
    )] + [('weights', ct.c_double * 3), ('delays_s', ct.c_double * 3),
          ('impulse_count', ct.c_uint)]


class Reference(ct.Structure):
    _fields_ = [('position_m', ct.c_double), ('velocity_mps', ct.c_double),
                ('acceleration_mps2', ct.c_double), ('reference_finished', ct.c_bool)]


class AntiSwayTests(unittest.TestCase):
    library_path = None

    @classmethod
    def setUpClass(cls):
        library = ct.CDLL(str(cls.library_path))
        cls.init = library.reii_lateral_profile_init
        cls.init.argtypes = [ct.POINTER(Profile), ct.c_double, ct.c_double,
                             ct.c_double, ct.c_double, ct.POINTER(Zvd)]
        cls.init.restype = ct.c_bool
        cls.sample = library.reii_lateral_profile_sample
        cls.sample.argtypes = [ct.POINTER(Profile), ct.c_double, ct.POINTER(Reference)]
        cls.sample.restype = ct.c_bool

    def profile(self, start, target, speed=0.3, acceleration=0.2, zvd=None):
        profile = Profile()
        self.assertTrue(self.init(profile, start, target, speed, acceleration, zvd))
        return profile

    def reference(self, profile, elapsed):
        reference = Reference()
        self.assertTrue(self.sample(profile, elapsed, reference))
        return reference

    def test_unshaped_trapezoid_at_phase_boundaries(self):
        profile = self.profile(0.5, 3.5, 0.5, 0.25)
        for t, x, v, a in ((0, 0.5, 0, 0.25), (1, 0.625, 0.25, 0.25),
                           (2, 1, 0.5, 0), (6, 3, 0.5, -0.25),
                           (7, 3.375, 0.25, -0.25), (8, 3.5, 0, 0)):
            with self.subTest(elapsed=t):
                ref = self.reference(profile, t)
                self.assertEqual((ref.position_m, ref.velocity_mps, ref.acceleration_mps2), (x, v, a))
                self.assertEqual(ref.reference_finished, t == 8)

    def test_matches_dashboard_reference_and_respects_limits(self):
        for requested_distance, length, damping in ((2.0, 1.0, 0.02), (-2.0, 0.75, 0.04),
                                                    (0.1, 1.2, 0.0), (-0.1, 1.0, 0.02)):
            for shape in (None, zvd_parameters(length, damping)):
                with self.subTest(distance=requested_distance, shaped=shape is not None):
                    start, target = 2.5, 2.5 + requested_distance
                    speed, acceleration = 0.3, 0.2
                    distance = target - start
                    profile = self.profile(start, target, speed, acceleration,
                                           Zvd.from_message(shape) if shape else None)
                    added_time = shape['delays_s'][-1] if shape else 0.0
                    base_time = motion_parameters(distance, speed, acceleration)[2]
                    self.assertAlmostEqual(profile.duration_s, base_time + added_time, places=12)
                    direction = math.copysign(1, distance)
                    last_position = start
                    for step in range(math.ceil(profile.duration_s / 0.005)):
                        t = step * 0.005
                        ref = self.reference(profile, t)
                        x, v, a = shaped_reference(t, distance, speed, acceleration, shape)
                        self.assertAlmostEqual(ref.position_m, start + x, places=12)
                        self.assertAlmostEqual(ref.velocity_mps, v, places=12)
                        self.assertAlmostEqual(ref.acceleration_mps2, a, places=12)
                        self.assertLessEqual(abs(ref.velocity_mps), speed + 1e-12)
                        self.assertLessEqual(abs(ref.acceleration_mps2), acceleration + 1e-12)
                        self.assertGreaterEqual(direction * (ref.position_m - last_position), -1e-12)
                        self.assertLessEqual(min(start, target), ref.position_m)
                        self.assertLessEqual(ref.position_m, max(start, target))
                        last_position = ref.position_m
                    end = self.reference(profile, profile.duration_s)
                    self.assertEqual((end.position_m, end.velocity_mps, end.acceleration_mps2),
                                     (target, 0, 0))

    def test_real_dashboard_move_parameters_are_accepted(self):
        config = load_config(HERE.parent / 'dashboard_config.json')
        app = DashboardClient(config, clock=lambda: 0.0)
        link = SimulationTransport(config)
        link.device.s, link.device.h = 0.5, 1.2
        link.device.refs = dict(lateral=True, hoist=True)
        app.connect(link, 'Simulation')
        app.pump()
        app.move('Trolley only', 2.5, 1.2, 0.3, 0.15)
        move = app.commands[app.active_id]['message']
        profile = self.profile(0.5, move['target_m'], move['speed_mps'], move['acceleration_mps2'],
                               Zvd.from_message(move['zvd']))
        self.assertEqual(move['axis'], 'lateral')
        self.assertAlmostEqual(move['zvd']['length_m'], 1.0)
        self.assertAlmostEqual(profile.duration_s, link.device.profile['duration'], places=12)

    def test_reference_finishes_after_the_shaper_tail(self):
        profile = self.profile(0.5, 2.5, zvd=Zvd.from_message(zvd_parameters(1.0, 0.02)))
        base_end = self.reference(profile, profile.base_duration_s)
        self.assertFalse(base_end.reference_finished)
        self.assertLess(base_end.position_m, 2.5)
        self.assertGreater(base_end.velocity_mps, 0.0)
        self.assertFalse(self.reference(profile, profile.duration_s - 1e-6).reference_finished)
        for elapsed in (profile.duration_s, profile.duration_s + 1):
            end = self.reference(profile, elapsed)
            self.assertTrue(end.reference_finished)
            self.assertEqual((end.position_m, end.velocity_mps, end.acceleration_mps2), (2.5, 0, 0))

    def test_stationary_move_finishes_immediately(self):
        for shape in (None, Zvd.from_message(zvd_parameters(1.0, 0.02))):
            profile = self.profile(0.5, 0.5, zvd=shape)
            self.assertEqual(profile.duration_s, 0.0)
            end = self.reference(profile, 0)
            self.assertTrue(end.reference_finished)
            self.assertEqual((end.position_m, end.velocity_mps, end.acceleration_mps2), (0.5, 0, 0))

    def test_rejects_invalid_motion_and_invalidates_previous_profile(self):
        normal = (0.5, 2.5, 0.3, 0.2)
        largest = sys.float_info.max
        for index, invalid in ((0, math.nan), (1, math.inf), (2, 0), (2, -0.3),
                               (2, math.inf), (3, 0), (3, -0.2), (3, math.nan),
                               (2, 1e-300)):
            with self.subTest(argument=index, value=invalid):
                args = list(normal)
                args[index] = invalid
                profile = self.profile(*normal)
                self.assertFalse(self.init(profile, *args, None))
                self.assertFalse(self.sample(profile, 1.0, Reference()))
        self.assertFalse(self.init(Profile(), -largest, largest, 0.3, 0.2, None))
        self.assertFalse(self.init(None, *normal, None))

    def test_rejects_invalid_shapers(self):
        base = zvd_parameters(1.0, 0.02)
        invalid = (
            {'weights': [1.0, 0, 0]}, {'weights': [-0.25, 1.0, 0.25]},
            {'weights': [math.nan, *base['weights'][1:]]},
            {'weights': list(reversed(base['weights']))},
            {'delays_s': [0, 0.9, 2.006468]}, {'delays_s': [0.01, *base['delays_s'][1:]]},
            {'delays_s': [0, 1.003234, math.inf]}, zvd_parameters(30.0, 0.02),
            {'length_m': 0.0}, {'length_m': 1.2}, {'length_m': math.inf},
            {'damping': 1.0}, {'damping': -0.02}, {'damping': 0.04}, {'damping': math.nan},
        )
        for change in invalid:
            with self.subTest(change=change):
                profile = self.profile(0.5, 2.5)
                shape = Zvd.from_message(base | change)
                self.assertFalse(self.init(profile, 0.5, 2.5, 0.3, 0.2, shape))
                self.assertFalse(self.sample(profile, 1.0, Reference()))

    def test_accepts_and_normalizes_rounded_payload(self):
        payload = zvd_parameters(1.0, 0.02)
        rounded = [round(weight, 7) for weight in payload['weights']]
        payload['weights'] = rounded
        payload['delays_s'] = [round(delay, 7) for delay in payload['delays_s']]
        profile = self.profile(0.5, 2.5, zvd=Zvd.from_message(payload))
        self.assertAlmostEqual(sum(profile.weights), 1.0, places=15)
        self.assertAlmostEqual(self.reference(profile, 0.0).acceleration_mps2,
                               0.2 * rounded[0] / sum(rounded), places=15)

    def test_rejects_invalid_elapsed_time_and_uninitialized_profile(self):
        profile = self.profile(0.5, 2.5)
        for elapsed in (-0.1, math.nan, math.inf, -math.inf):
            with self.subTest(elapsed=elapsed):
                self.assertFalse(self.sample(profile, elapsed, Reference()))
        self.assertFalse(self.sample(Profile(), 1.0, Reference()))
        self.assertFalse(self.sample(None, 1.0, Reference()))
        self.assertFalse(self.sample(profile, 1.0, None))
        profile.impulse_count = 4
        self.assertFalse(self.sample(profile, 1.0, Reference()))

    def pendulum_trial(self, profile, length, damping, initial_angle_deg):
        """Ideal tracking with acceleration held at each 5 ms sample."""
        dt = 0.005
        wn_squared = 9.81 / length
        decay = damping * math.sqrt(wn_squared)
        wd = math.sqrt(wn_squared - decay ** 2)
        exp_decay = math.exp(-decay * dt)
        cos_step, sin_step = math.cos(wd * dt), math.sin(wd * dt)
        angle, rate = math.radians(initial_angle_deg), 0.0

        def advance(acceleration):
            nonlocal angle, rate
            equilibrium = -acceleration / 9.81
            relative = angle - equilibrium
            # Exact solution of the linear pendulum over one held acceleration.
            angle = equilibrium + exp_decay * (relative * cos_step +
                                                (rate + decay * relative) * sin_step / wd)
            rate = exp_decay * (rate * cos_step - (decay * rate + wn_squared * relative) * sin_step / wd)

        for step in range(math.ceil(profile.duration_s / dt)):
            advance(self.reference(profile, step * dt).acceleration_mps2)

        envelope = math.hypot(angle, (rate + decay * angle) / wd)
        settling_s = math.log(max(1.0, envelope / math.radians(0.25))) / decay
        residual = abs(angle)
        for _ in range(math.floor(4 * math.pi / (wd * dt))):
            advance(0.0)
            residual = max(residual, abs(angle))
        return math.degrees(residual), settling_s

    def test_compiled_profile_reduces_motion_induced_sway_in_model(self):
        shape = Zvd.from_message(zvd_parameters(1.0, 0.02))
        cases = (
            ('Matched', 2.0, 1.0, 0.02, 0, 0.02),
            ('Length -20%', 2.0, 0.8, 0.02, 0, 0.07),
            ('Length +20%', 2.0, 1.2, 0.02, 0, 0.05),
            ('Different damping', 2.0, 1.0, 0.04, 0, 0.02),
            ('Existing 3 deg sway', 2.0, 1.0, 0.02, 3, None),
            ('Short move', 0.1, 1.0, 0.02, 0, 0.02),
            ('Reverse', -2.0, 1.0, 0.02, 0, 0.02),
        )
        print('\nLinear pendulum simulation with 5 ms command samples and ideal tracking.')
        print('Design length 1.00 m, damping 0.02, speed limit 0.30 m/s, acceleration limit 0.20 m/s^2.')
        print('Residual peak over two periods after each move. Settling to a 0.25 deg envelope.')
        print(f'{"Scenario":<20}{"Residual peak (deg)":>23}{"Command time (s)":>22}{"Settling after stop (s)":>25}')
        for name, distance, length, damping, angle, expected_limit in cases:
            with self.subTest(scenario=name):
                ordinary = self.profile(2.5, 2.5 + distance)
                shaped = self.profile(2.5, 2.5 + distance, zvd=shape)
                base_peak, base_settle = self.pendulum_trial(ordinary, length, damping, angle)
                zvd_peak, zvd_settle = self.pendulum_trial(shaped, length, damping, angle)
                print(f'{name:<20}{base_peak:10.4f} -> {zvd_peak:9.4f}'
                      f'{ordinary.duration_s:9.3f} -> {shaped.duration_s:9.3f}'
                      f'{base_settle:11.2f} -> {zvd_settle:10.2f}')
                self.assertAlmostEqual(shaped.duration_s - ordinary.duration_s, shape.delays_s[2], places=12)
                self.assertGreater(base_peak, 0.5)
                if expected_limit is None:
                    self.assertGreater(zvd_peak, 1.0)
                else:
                    self.assertLess(zvd_peak, expected_limit)
                    self.assertLess(zvd_peak, 0.10 * base_peak)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cc', default=os.environ.get('CC', 'gcc'), help='C compiler executable')
    parser.add_argument('--library', type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.library:
        AntiSwayTests.library_path = args.library
        result = unittest.main(argv=[sys.argv[0]], verbosity=2, exit=False).result
        return 0 if result.wasSuccessful() else 1

    # Load the DLL in a child so Windows releases it before temp directory cleanup.
    with tempfile.TemporaryDirectory(prefix='reii-anti-sway-') as build:
        extension = '.dll' if os.name == 'nt' else '.so'
        library = Path(build) / ('reii_lateral_profile' + extension)
        subprocess.run([args.cc, '-std=c99', '-O2', '-Wall', '-Wextra', '-Werror', '-pedantic',
                        '-shared', '-fPIC', str(HERE / 'reii_lateral_profile.c'), '-lm',
                        '-o', str(library)], check=True)
        return subprocess.run([sys.executable, '-B', str(__file__), '--library', str(library)]).returncode


if __name__ == '__main__':
    sys.exit(main())
