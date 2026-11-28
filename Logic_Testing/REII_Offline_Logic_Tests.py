"""Run with: py REII_Offline_Logic_Tests.py   (or python ...)

Standard-library-only tests of a PROPOSED OFFLINE REFERENCE MODEL.
No serial ports, radios, motors, real dashboard or actual firmware are used.
Passing here is NOT evidence that your hardware/firmware passes these tests.
Port these test cases to the actual implementation, then replay the PDF tests.

Policy examples: ACTIVE timeout 500 ms; separate JOG lease 250 ms; one axis at
a time; latched recovery; fresh command after reset. None are final ratings.
The JSON-line framer models PC/USB streaming ONLY. It is NOT an nRF24 payload
format. Final radio byte packing, CRC, addressing and fragmentation are open.
"""
import csv
import io
import json
import math
from pathlib import Path
import sys
import unittest

ACTIVE_TIMEOUT_MS = 500
JOG_LEASE_MS = 250


def finite_number(x):
    return type(x) in (int, float) and math.isfinite(x)


class JsonLineFramer:
    """Proposed bounded PC/USB stream parser; no hardware I/O."""
    def __init__(self, maximum_line_bytes=512):
        self.maximum_line_bytes = maximum_line_bytes
        self.buffer = bytearray()
        self.dropping = False
        self.errors = 0

    @staticmethod
    def reject_constant(value):
        raise ValueError('Non-finite JSON constant: ' + value)

    def feed(self, data):
        messages = []
        for b in data:
            if self.dropping:
                if b == 10:
                    self.dropping = False
                continue
            if b != 10:
                self.buffer.append(b)
                if len(self.buffer) > self.maximum_line_bytes:
                    self.errors += 1
                    self.buffer.clear()
                    self.dropping = True
                continue
            raw = bytes(self.buffer).strip()
            self.buffer.clear()
            if not raw:
                continue
            try:
                msg = json.loads(raw.decode('utf-8'), parse_constant=self.reject_constant)
                if not isinstance(msg, dict):
                    raise ValueError('Expected object')
                messages.append(msg)
            except (ValueError, UnicodeDecodeError):
                self.errors += 1
        return messages


class ReferenceController:
    """Command acceptance model, NOT a physical stopping/brake controller."""
    def __init__(self):
        self.session = None
        self.last_sequence = None
        self.last_valid_ms = None
        self.reference_valid = False
        self.external_fault_active = False
        self.hardware_reset_required = False
        self.latched_faults = set()
        self.motion_command_active = False
        self.active_kind = None
        self.active_axis = None
        self.active_direction = None
        self.stop_requested = False
        self.jog_deadline_ms = None
        self.accepted_moves = 0
        self.cache = {}  # Deliberately unbounded for this small offline model.
        self.position_limits = {'lateral': (0.0, 3.0), 'hoist': (0.2, 1.7)}
        self.speed_limits = {'lateral': 0.3, 'hoist': 0.2}

    def begin_session(self, identifier, now_ms=0):
        # A real session handshake must be specified before firmware use.
        self.session = identifier
        self.last_sequence = None
        self.last_valid_ms = now_ms
        self.motion_command_active = False
        self.active_kind = self.active_axis = self.active_direction = None
        self.stop_requested = True
        self.jog_deadline_ms = None
        self.cache.clear()
        # Session changes do not silently home or clear latched faults.

    def request_stop(self, reason=None):
        self.motion_command_active = False  # Logical permission, not measured speed.
        self.active_kind = self.active_axis = self.active_direction = None
        self.stop_requested = True
        self.jog_deadline_ms = None
        if reason:
            self.latched_faults.add(reason)

    def tick(self, now_ms):
        if self.external_fault_active:
            self.request_stop('EXTERNAL_FAULT')
        if self.hardware_reset_required:
            self.request_stop('HARDWARE_RESET_REQUIRED')
        if self.motion_command_active and self.active_kind in ('MOVE', 'JOG') and not self.reference_valid:
            self.request_stop('REFERENCE_LOST')
        if self.last_valid_ms is not None and now_ms-self.last_valid_ms >= ACTIVE_TIMEOUT_MS:
            self.request_stop('LINK_TIMEOUT')
        if self.jog_deadline_ms is not None and now_ms >= self.jog_deadline_ms:
            self.request_stop('JOG_EXPIRED')

    def receive(self, msg, now_ms):
        self.tick(now_ms)
        def reject(reason):
            return {'accepted': False, 'reason': reason}
        if not isinstance(msg, dict):
            return reject('FORMAT')
        kind = msg.get('type')
        if not isinstance(kind, str) or kind not in {'ACTIVE', 'MOVE', 'JOG', 'STOP', 'HOME', 'FAULT_RESET'}:
            return reject('TYPE')
        if self.session is None or msg.get('session') != self.session:
            return reject('SESSION')
        seq = msg.get('seq')
        if type(seq) is not int or not 0 <= seq <= 65535:
            return reject('SEQUENCE_FORMAT')
        if self.last_sequence is not None:
            delta = (seq-self.last_sequence) & 65535
            if not 0 < delta < 32768:
                return reject('OLD_OR_REPEATED_SEQUENCE')
        if kind != 'ACTIVE':
            command_id = msg.get('command_id')
            if type(command_id) is not int or command_id < 0:
                return reject('COMMAND_ID')
            key = (self.session, command_id)
            fingerprint = json.dumps({k:v for k,v in msg.items() if k not in ('seq',)}, sort_keys=True)
            if key in self.cache:
                old_fingerprint, reply = self.cache[key]
                if old_fingerprint != fingerprint:
                    return reject('COMMAND_ID_REUSED_WITH_DIFFERENT_DATA')
                self.last_valid_ms, self.last_sequence = now_ms, seq
                return dict(reply, duplicate=True)

        if kind in {'MOVE', 'JOG', 'HOME'}:
            axis = msg.get('axis')
            if not isinstance(axis, str) or axis not in self.position_limits:
                return reject('AXIS')
            if self.latched_faults or self.external_fault_active or self.hardware_reset_required:
                return reject('FAULT_OR_RECOVERY_REQUIRED')
            if self.motion_command_active:
                renewal = kind == self.active_kind == 'JOG' and axis == self.active_axis \
                    and msg.get('direction') == self.active_direction
                if not renewal:
                    return reject('BUSY_STOP_BEFORE_CHANGING_MOTION')
            if kind != 'HOME' and not self.reference_valid:
                return reject('UNREFERENCED')
            if kind in {'MOVE', 'JOG'}:
                speed = msg.get('speed')
                if not finite_number(speed) or not 0 < speed <= self.speed_limits[axis]:
                    return reject('SPEED')
            if kind == 'MOVE':
                target = msg.get('target')
                low, high = self.position_limits[axis]
                if not finite_number(target) or not low <= target <= high:
                    return reject('POSITION')
                self.accepted_moves += 1
            if kind == 'JOG':
                if type(msg.get('direction')) is not int or msg['direction'] not in (-1, 1):
                    return reject('DIRECTION')
                self.jog_deadline_ms = now_ms + JOG_LEASE_MS
            self.motion_command_active = True
            self.active_kind, self.active_axis = kind, axis
            self.active_direction = msg.get('direction') if kind == 'JOG' else None
            self.stop_requested = False
        elif kind == 'STOP':
            self.request_stop()
        elif kind == 'FAULT_RESET':
            if self.external_fault_active or self.hardware_reset_required:
                return reject('FAULT_CAUSE_OR_PHYSICAL_RESET')
            if self.motion_command_active:
                return reject('MOTION_ACTIVE')
            self.latched_faults.clear()
            self.stop_requested = False
            # Clearing a software latch does not start movement or home an axis.

        self.last_valid_ms, self.last_sequence = now_ms, seq
        reply = {'accepted': True, 'status': 'ACCEPTED', 'duplicate': False}
        if kind != 'ACTIVE':
            self.cache[key] = (fingerprint, reply)
        return reply


class TelemetryCache:
    def __init__(self):
        self.sample = None
        self.received_ms = None

    def update(self, value, now_ms, valid=True, simulated=False):
        self.sample = {'value': value, 'valid': valid, 'simulated': simulated}
        self.received_ms = now_ms

    def status(self, now_ms, maximum_age_ms=500):
        if self.sample is None:
            return 'MISSING'
        if not self.sample['valid'] or not finite_number(self.sample['value']):
            return 'INVALID'
        if now_ms-self.received_ms >= maximum_age_ms:
            return 'STALE'
        return 'SIMULATED' if self.sample['simulated'] else 'VALID'


class OfflineCases(unittest.TestCase):
    def setUp(self):
        self.c = ReferenceController()
        self.c.begin_session('bench-A')
        self.c.reference_valid = True  # Test fixture only; not a homing procedure.
        self.seq = 0

    def send(self, kind='MOVE', now=1, **changes):
        self.seq += 1
        msg = dict(type=kind, session='bench-A', seq=self.seq, command_id=self.seq,
                   axis='lateral', target=1.0, speed=0.2, direction=1)
        msg.update(changes)
        return self.c.receive(msg, now)

    def test_valid_move_is_accepted(self):
        self.assertTrue(self.send()['accepted'])
        self.assertEqual(self.c.accepted_moves, 1)

    def test_out_of_range_target_rejected(self):
        self.assertFalse(self.send(target=3.1)['accepted'])
        self.assertFalse(self.c.motion_command_active)

    def test_excess_speed_rejected(self):
        self.assertFalse(self.send(speed=0.31)['accepted'])

    def test_zero_or_negative_speed_rejected(self):
        self.assertFalse(self.send(speed=0)['accepted'])
        self.assertFalse(self.send(speed=-0.1)['accepted'])

    def test_nonfinite_command_rejected(self):
        self.assertFalse(self.send(target=float('nan'))['accepted'])
        self.assertFalse(self.send(speed=float('inf'))['accepted'])

    def test_bool_is_not_a_numeric_position(self):
        self.assertFalse(self.send(target=True)['accepted'])

    def test_unreferenced_move_rejected(self):
        self.c.reference_valid = False
        self.assertFalse(self.send()['accepted'])

    def test_active_fault_rejects_move(self):
        self.c.external_fault_active = True
        self.assertFalse(self.send()['accepted'])

    def test_fault_during_motion_requests_stop(self):
        self.send()
        self.c.external_fault_active = True
        self.c.tick(20)
        self.assertFalse(self.c.motion_command_active)
        self.assertIn('EXTERNAL_FAULT', self.c.latched_faults)

    def test_lost_reference_during_motion_requests_stop(self):
        self.send()
        self.c.reference_valid = False
        self.c.tick(20)
        self.assertTrue(self.c.stop_requested)
        self.assertIn('REFERENCE_LOST', self.c.latched_faults)

    def test_lost_ack_retry_does_not_execute_twice(self):
        self.send(command_id=90)
        reply = self.send(command_id=90, now=10)
        self.assertTrue(reply['duplicate'])
        self.assertEqual(self.c.accepted_moves, 1)

    def test_command_id_cannot_change_payload(self):
        self.send(command_id=90)
        self.assertFalse(self.send(command_id=90, target=2)['accepted'])

    def test_old_session_rejected(self):
        self.assertFalse(self.send(session='old-session')['accepted'])

    def test_repeated_sequence_cannot_refresh_link(self):
        self.send('ACTIVE', now=10, seq=5)
        self.send('ACTIVE', now=400, seq=5)
        self.c.tick(510)
        self.assertIn('LINK_TIMEOUT', self.c.latched_faults)

    def test_sequence_wrap_is_handled(self):
        self.assertTrue(self.send('ACTIVE', seq=65535)['accepted'])
        self.assertTrue(self.send('ACTIVE', seq=0, now=2)['accepted'])

    def test_backward_sequence_rejected(self):
        self.send('ACTIVE', seq=100)
        self.assertFalse(self.send('ACTIVE', seq=99)['accepted'])

    def test_link_timeout_requests_local_stop(self):
        self.send(now=10)
        self.c.tick(510)
        self.assertTrue(self.c.stop_requested)
        self.assertFalse(self.c.motion_command_active)

    def test_link_restoration_does_not_restart(self):
        self.send(now=10)
        self.c.tick(510)
        self.send('ACTIVE', now=520)
        self.assertFalse(self.c.motion_command_active)
        self.assertFalse(self.send(now=530)['accepted'])

    def test_jog_expires_even_while_active_messages_continue(self):
        self.send('JOG', now=10)
        self.send('ACTIVE', now=200)
        self.c.tick(260)
        self.assertIn('JOG_EXPIRED', self.c.latched_faults)
        self.assertTrue(self.c.stop_requested)

    def test_fresh_jog_renews_lease(self):
        self.send('JOG', now=10)
        self.send('JOG', now=200)
        self.c.tick(300)
        self.assertTrue(self.c.motion_command_active)

    def test_stop_accepted_despite_fault(self):
        self.c.external_fault_active = True
        self.assertTrue(self.send('STOP')['accepted'])
        self.assertTrue(self.c.stop_requested)

    def test_fault_reset_does_not_start_motion(self):
        self.c.latched_faults.add('EXAMPLE_FAULT')
        self.assertTrue(self.send('FAULT_RESET')['accepted'])
        self.assertFalse(self.c.motion_command_active)

    def test_fault_reset_cannot_clear_present_cause(self):
        self.c.external_fault_active = True
        self.assertFalse(self.send('FAULT_RESET')['accepted'])

    def test_software_reset_cannot_replace_physical_reset(self):
        self.c.hardware_reset_required = True
        self.assertFalse(self.send('FAULT_RESET')['accepted'])

    def test_new_session_flushes_pending_motion(self):
        self.send()
        self.c.begin_session('bench-B', 10)
        self.assertFalse(self.c.motion_command_active)
        self.assertFalse(self.send(now=11)['accepted'])

    def test_controller_reset_invalidates_session_and_reference(self):
        self.send()
        self.c.__init__()
        self.assertFalse(self.c.reference_valid)
        self.assertFalse(self.send(now=10)['accepted'])

    def test_unknown_or_missing_type_rejected(self):
        self.assertFalse(self.send('NOT_A_COMMAND')['accepted'])
        self.assertFalse(self.c.receive({}, 1)['accepted'])

    def test_malformed_field_types_are_rejected(self):
        self.assertFalse(self.send(axis=['lateral'])['accepted'])
        self.assertFalse(self.c.receive({'type': []}, 2)['accepted'])

    def test_jog_cannot_switch_axis_while_moving(self):
        self.send('JOG')
        self.assertFalse(self.send('JOG', axis='hoist', now=10)['accepted'])

    def test_jog_cannot_reverse_without_stopping(self):
        self.send('JOG')
        self.assertFalse(self.send('JOG', direction=-1, now=10)['accepted'])

    def test_home_acceptance_does_not_claim_home_complete(self):
        self.c.reference_valid = False
        self.assertTrue(self.send('HOME')['accepted'])
        self.assertFalse(self.c.reference_valid)

    def test_usb_fragmented_frame(self):
        f = JsonLineFramer()
        self.assertEqual(f.feed(b'{"type":"ACT'), [])
        self.assertEqual(f.feed(b'IVE"}\n'), [{'type': 'ACTIVE'}])

    def test_usb_multiple_frames_in_one_read(self):
        self.assertEqual(len(JsonLineFramer().feed(b'{}\n{}\r\n')), 2)

    def test_usb_corrupt_frame_recovers(self):
        f = JsonLineFramer()
        self.assertEqual(f.feed(b'not-json\n{"ok":1}\n'), [{'ok': 1}])
        self.assertEqual(f.errors, 1)

    def test_usb_oversize_frame_recovers(self):
        f = JsonLineFramer(32)
        self.assertEqual(f.feed(b'x'*100+b'\n{}\n'), [{}])
        self.assertLessEqual(len(f.buffer), 32)

    def test_usb_nonfinite_json_and_bad_encoding_rejected(self):
        f = JsonLineFramer()
        self.assertEqual(f.feed(b'{"x":NaN}\n\xff\n[]\n'), [])
        self.assertEqual(f.errors, 3)

    def test_telemetry_missing_invalid_stale_and_simulated(self):
        t = TelemetryCache()
        self.assertEqual(t.status(0), 'MISSING')
        t.update(1., 0, simulated=True)
        self.assertEqual(t.status(1), 'SIMULATED')
        self.assertEqual(t.status(500), 'STALE')
        t.update(1., 501, valid=False)
        self.assertEqual(t.status(502), 'INVALID')
        t.update(2., 503)
        self.assertEqual(t.status(504), 'VALID')


class RecordingResult(unittest.TextTestResult):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.records = []

    def addSuccess(self, test):
        super().addSuccess(test)
        self.records.append([test.id().split('.')[-1], 'PASS', 'OFFLINE_REFERENCE_ONLY'])

    def addFailure(self, test, err):
        super().addFailure(test, err)
        self.records.append([test.id().split('.')[-1], 'FAIL', 'OFFLINE_REFERENCE_ONLY'])

    def addError(self, test, err):
        super().addError(test, err)
        self.records.append([test.id().split('.')[-1], 'ERROR', 'OFFLINE_REFERENCE_ONLY'])


if __name__ == '__main__':
    print('OFFLINE REFERENCE MODEL - NO ACTUAL FIRMWARE/HARDWARE IS TESTED', flush=True)
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(OfflineCases)
    result = unittest.TextTestRunner(verbosity=2, resultclass=RecordingResult).run(suite)
    output = Path(__file__).resolve().parent/'Offline_Logic_Test_Results.csv'
    with output.open('w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['Test', 'Result', 'Scope'])
        writer.writerows(result.records)
    print('\nResults:', output)
    print('These results do not establish radio, dashboard or physical stopping performance.')
    sys.exit(0 if result.wasSuccessful() else 1)
