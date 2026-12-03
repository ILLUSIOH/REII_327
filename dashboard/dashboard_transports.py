"""Simulation, crane USB and bench transports."""
from collections import OrderedDict, deque
import json
import math
import re
import secrets
import time
from typing import NamedTuple
import uuid
from dashboard_core import (PROTOCOL, JsonLineParser, number,
    shaped_reference, motion_parameters, validate_shaper, route_clear)
from radio_bench.run_pwm_test import check_profile, read_spi_mode
from radio_bench.run_rf_test import exchange as radio_exchange, ping, read_config
from sensor_measurements import CAPTURE_SAMPLES, HOIST_COUNTS_PER_M, LoadCellCalibration, hoist_distance_m

LATERAL_OUTPUTS = {
    '1 R': ('Motor 1 RPWM', 'J7 IO4', 41),
    '1 L': ('Motor 1 LPWM', 'J7 IO6', 1),
    '2 R': ('Motor 2 RPWM', 'J7 IO5', 42),
    '2 L': ('Motor 2 LPWM', 'J7 RXD', 44),
}
LATERAL_DRIVE_DIRECTIONS = {'1 R': 'forward', '1 L': 'reverse'}
LATERAL_FIELDS = (
    'run_id', 'test', 'requested_outputs', 'output', 'pin', 'gpio', 'blocked_before', 'reported_hz', 'reported_duty_pct',
    'burst_limit_ms', 'active_reply', 'early_disable', 'idle_levels', 'blocked_after',
    'enable_on', 'enable_off', 'encoder_delta', 'outcome', 'detail',
    'transport', 'encoder_window_ms', 'encoder_counts_per_rev', 'encoder_rpm',
)
LATERAL_MOTOR_DUTY = range(10, 51)
LATERAL_MOTOR_RAMP_DUTY = range(10, 101)
LATERAL_MOTOR_DURATION_MS = range(100, 501)
LATERAL_WIRELESS_SCOPE_MS = 500
LATERAL_SCOPE_RAMP_MS = 3000
LATERAL_SCOPE_HOLD_SECONDS = 5
LATERAL_MOTOR_RAMP_HOLD_SECONDS = 8
LATERAL_MOTOR_RAMP_MS = 2 * LATERAL_SCOPE_RAMP_MS + 1000 * LATERAL_MOTOR_RAMP_HOLD_SECONDS
WIRELESS_LATERAL_MOVE_LIMIT_M = 4.0
SIM_CONNECTION_LOSS_S = .100
BRAKE_FAST_TEST_MS = 100
BRAKE_TEST_FEATURES = f'BRK_FEATURES,lease_ms={BRAKE_FAST_TEST_MS},isolated=1'


def _lateral_test_row(key, run_id, test, transport, count=1):
    output, pin, gpio = LATERAL_OUTPUTS[key]
    row = dict.fromkeys(LATERAL_FIELDS)
    row.update(run_id=run_id, test=test, transport=transport, requested_outputs=count,
               output=output, pin=pin, gpio=gpio)
    return row


def available_ports():
    try:
        from serial.tools import list_ports
        return [p.device for p in sorted(list_ports.comports(),key=lambda p:(p.vid is None,p))]
    except ImportError:
        return []


def open_serial_port(port, baud, timeout, write_timeout):
    try:
        import serial
    except ImportError as err:
        raise ValueError('USB needs pyserial installed in the Python that launches the dashboard.') from err
    connection = serial.Serial(port=None, baudrate=baud, timeout=timeout, write_timeout=write_timeout)
    connection.port = port
    connection.dtr = False
    connection.rts = False
    connection.open()
    return connection


class _UsbBenchConsole:
    def __init__(self, port, *, shared_serial=None):
        self.port = port
        self._owns_serial = shared_serial is None
        self.serial = (open_serial_port(port, 115200, timeout=.05, write_timeout=.3)
                       if self._owns_serial else shared_serial)
        self._fragment = bytearray()
        self._discard_line = False

    def _send_line(self, command):
        packet = (command + '\n').encode('ascii')
        if self.serial.write(packet) != len(packet):
            raise OSError(f'Partial USB write for {command}.')

    def _read_line(self):
        chunk = self.serial.read_until(b'\n', 512)
        if not self._discard_line:
            self._fragment.extend(chunk)
            if len(self._fragment) > 512:
                self._fragment.clear()
                self._discard_line = True
        if not chunk.endswith(b'\n'):
            return None
        line = None if self._discard_line else self._fragment.decode('ascii', errors='replace').strip()
        self._fragment.clear()
        self._discard_line = False
        return line

    def close(self):
        if self._owns_serial:
            self.serial.close()


class SerialTransport:
    """Crane controller telemetry and requests using REII-DASH-1."""
    def __init__(self,port,baud=115200):
        self.serial=open_serial_port(port,baud,timeout=0,write_timeout=.05)
        self.parser=JsonLineParser()

    def send(self,message,now):
        raw=(json.dumps(message,allow_nan=False,separators=(',',':'))+'\n').encode('utf-8')
        if len(raw)>8192:raise ValueError('USB frame exceeds 8192 bytes')
        if self.serial.write(raw)!=len(raw):raise OSError('Partial USB-serial write')

    def poll(self,now):
        size=min(self.serial.in_waiting,16384)
        return self.parser.feed(self.serial.read(size)) if size else []

    def close(self):
        if self.serial.is_open:self.serial.close()


class PwmBenchTransport:
    """Use the bench USB-UART firmware with the existing short PWM command."""
    def __init__(self, port):
        self.port = port
        self.serial = open_serial_port(port, 115200, timeout=.05, write_timeout=.5)
        try:
            time.sleep(.25)
            self.serial.reset_input_buffer()
            self.config = read_config(self.serial)
            self.spi = read_spi_mode(self.serial)
            result = ping(self.serial, self.new_run(), 1)
            if result['outcome'] != 'echo':
                raise OSError(f"STM32 responded, but the ESP32 PING returned {result['outcome']} ({result['ping_tx']}).")
            self.probe_ms = result['pc_elapsed_ms']
        except (OSError, ValueError):
            self.close()
            raise

    @staticmethod
    def new_run():
        return f'{secrets.randbelow(2**32 - 1) + 1:08x}'

    def run_profile(self, duty):
        run, seq = self.new_run(), 1
        result = check_profile(self.serial, run, seq, duty)
        return dict(run_id=run, seq=seq, stm32_spi=self.spi, channel=self.config['channel'],
                    rate_kbps=self.config['rate_kbps'], **result)

    def close(self):
        self.serial.close()


class EncoderBenchSample(NamedTuple):
    count: int
    a: int | None
    b: int | None


class SensorBenchSample(NamedTuple):
    device_us: int | None
    lateral: EncoderBenchSample | None
    hoist: EncoderBenchSample | None
    load_status: str
    raw_count: int | None


class SensorBenchTransport(_UsbBenchConsole):
    """Take fresh board samples over native USB. The encoders work independently of HX711."""

    def __init__(self, port):
        super().__init__(port)
        try:
            self.serial.reset_input_buffer()
            info = self._exchange('SENS INFO', 'SENS_INFO,')
            if info != 'SENS_INFO,v=1,load_gpa=4':
                raise ValueError(f'Unexpected sensor firmware identity. ESP32 replied {info}.')
            self.request = secrets.randbelow(999999999)
            self.last_device_us = None
        except (OSError, ValueError):
            self.close()
            raise

    def _exchange(self, command, prefix):
        self._send_line(command)
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            line = self._read_line()
            if not line:
                continue
            if line.startswith(prefix):
                return line
            if line.startswith('SENS_ERROR,'):
                raise ValueError(line)
            if prefix == 'SENS_INFO,' and line.startswith('ERR,expected_INFO_'):
                raise OSError(f'{self.port} is the STM32 radio bridge. Select Vertical encoder bench or '
                              'Lateral encoder bench for wireless counts. Sensor bench uses ESP32 USB.')
        raise OSError(f'No ESP32 sensor reply on {self.port}. Check the ESP32 USB connection and bench firmware.')

    def enable_load(self):
        reply = self._exchange('SENS LOAD 4', 'SENS_LOAD,')
        if reply != 'SENS_LOAD,gpa=4':
            raise ValueError(f'Unexpected HX711 setup reply. ESP32 replied {reply}.')

    def zero_encoder(self, axis):
        if axis not in ('L', 'H'):
            raise ValueError('Choose an encoder to zero.')
        reply = self._exchange(f'SENS ZERO {axis}', f'SENS_ZERO,{axis},')
        if reply != f'SENS_ZERO,{axis},ok':
            raise ValueError(f'The ESP32 could not zero this counter. {reply}')

    @staticmethod
    def _encoder_sample(field):
        if field == '-':
            return None
        parsed = re.fullmatch(r'(-?\d{1,10})/([01])/([01])', field)
        if not parsed:
            raise ValueError(f'Incomplete encoder sample. ESP32 returned {field}.')
        return EncoderBenchSample(*map(int, parsed.groups()))

    def read_sample(self):
        self.request = self.request % 999999999 + 1
        prefix = f'SENS,{self.request},'
        reply = self._exchange(f'SENS READ {self.request}', prefix)
        fields = reply[len(prefix):].split(',')
        if len(fields) != 5:
            raise ValueError(f'Incomplete sensor sample. ESP32 replied {reply}.')
        device_us, lateral, hoist, status, raw = fields
        if not device_us.isdecimal() or status not in {
                'unverified', 'waiting', 'busy', 'ok', 'saturated', 'io_error', 'data_low'}:
            raise ValueError(f'Invalid sensor sample. ESP32 replied {reply}.')
        if status in ('ok', 'saturated'):
            raw_count = int(raw)
            if not -8388608 <= raw_count <= 8388607:
                raise ValueError('The HX711 sample is outside the signed 24-bit range.')
            if (status == 'saturated') != (raw_count in (-8388608, 8388607)):
                raise ValueError('Inconsistent HX711 saturation status.')
        elif raw == '-':
            raw_count = None
        else:
            raise ValueError(f'Unexpected data for HX711 state {status}.')
        device_us = int(device_us)
        if self.last_device_us is not None and device_us <= self.last_device_us:
            raise ValueError('The ESP32 sample clock restarted. Reconnect and repeat the sensor calibration.')
        sample = SensorBenchSample(device_us, self._encoder_sample(lateral), self._encoder_sample(hoist),
                                   status, raw_count)
        self.last_device_us = device_us
        return sample


class _WirelessBenchTransport(_UsbBenchConsole):
    _INFO = 1
    _INFO_ATTEMPTS = 1
    _DEFAULT_ARG = 0

    def __init__(self, port, *, shared_serial=None):
        super().__init__(port, shared_serial=shared_serial)
        self.run = PwmBenchTransport.new_run()
        self.seq = 0
        try:
            self.serial.reset_input_buffer()
            for attempt in range(self._INFO_ATTEMPTS):
                reply = self._request(self._INFO, allow_missed=attempt < self._INFO_ATTEMPTS - 1)
                if reply is not None:
                    self._check_info(reply)
                    break
        except (OSError, ValueError):
            self.close()
            raise

    def _check_info(self, reply):
        if reply != self._IDENTITY:
            raise ValueError(f'Unexpected wireless {self._NAME} firmware identity. Load {self._BUILD} on the ESP32.')

    def _request(self, operation, arg=None, middle=0, high=0, *, allow_missed=False):
        self.seq = self.seq % 65535 + 1
        if arg is None:
            arg = self._DEFAULT_ARG
        command = f'{self._COMMAND} {self.run} {self.seq} {operation} {arg} {middle} {high}\n'.encode('ascii')
        prefix = f'{self._REPLY},{self.run},{self.seq},'
        try:
            fields, _ = radio_exchange(self.serial, command, prefix)
        except TimeoutError as err:
            raise OSError(f'No reply from the STM32 on {self.port}. Check its USB connection.') from err
        except OSError as err:
            if 'ERR,expected_INFO' in str(err):
                raise OSError(f'Update the STM32 wireless {self._NAME} firmware on {self.port} to '
                              f'{self._STM32_BUILD}. Use {self._BUILD} on the ESP32.') from err
            raise
        if len(fields) != 9:
            raise ValueError(f'Malformed wireless {self._NAME} reply.')
        tx, outcome = fields[3:5]
        if tx not in ('ack', 'max_rt', 'tx_timeout', 'io') or outcome not in ('echo', 'no_echo', 'radio_error'):
            raise ValueError(f'Invalid radio status in the {self._NAME} reply.')
        if outcome == 'no_echo' and allow_missed:
            return None
        if outcome != 'echo':
            raise OSError(f'No ESP32 {self._NAME} reply ({outcome}, {tx}). Check its power, radio and '
                          f'{self._BUILD} firmware.')
        values = tuple(map(int, fields[5:]))
        if any(not 0 <= value <= 255 for value in values):
            raise ValueError(f'Invalid bytes in the wireless {self._NAME} reply.')
        return values


class WirelessLoadBenchTransport(_WirelessBenchTransport):
    """Read fresh HX711 conversions through the STM32 and ESP32 radios."""

    _NAME = 'load-cell'
    _BUILD = 'build-wireless-load'
    _STM32_BUILD = _BUILD
    _COMMAND = 'L'
    _REPLY = 'LOAD_R'
    _IDENTITY = (0, 1, 4, 0)
    _START = 2
    _READ = 3
    _LOAD_STATES = {
        0: 'ok', 1: 'unverified', 2: 'waiting', 3: 'busy',
        4: 'saturated', 5: 'io_error', 6: 'data_low',
    }

    def __init__(self, port, *, shared_serial=None):
        super().__init__(port, shared_serial=shared_serial)
        self.started = False

    def enable_load(self):
        self.started = False
        result = self._request(self._START, 4)
        if result != (0, 4, 0, 0):
            raise ValueError('ESP32 could not start the HX711. Check DOUT to U4 GPA4 (pin 25) and GPIO43 clock.')
        self.started = True

    def read_sample(self):
        result = self._request(self._READ, allow_missed=True)
        if result is None:
            return SensorBenchSample(None, None, None, 'no_reply', None)
        code, *data = result
        status = self._LOAD_STATES.get(code)
        if status is None:
            raise ValueError(f'Unexpected wireless load-cell status {code}.')
        if status == 'unverified' and self.started:
            raise ValueError('The ESP32 load-cell session ended. Reconnect, start HX711 and repeat calibration.')
        raw = None
        if status in ('ok', 'saturated'):
            if not self.started:
                raise ValueError('Confirm HX711 DOUT to U4 GPA4 (pin 25) and start it before accepting load samples.')
            raw = int.from_bytes(bytes(data), 'little', signed=True)
            if (status == 'saturated') != (raw in (-8388608, 8388607)):
                raise ValueError('Inconsistent HX711 saturation status.')
        elif any(data):
            raise ValueError(f'Unexpected sample bytes for HX711 state {status}.')
        return SensorBenchSample(None, None, None, status, raw)


class WirelessEncoderReading(NamedTuple):
    status: str
    received_us: int | None
    raw_count: int | None
    encoder: EncoderBenchSample | None


class _WirelessEncoderBenchTransport(_WirelessBenchTransport):
    """Read one quadrature counter through the radio and keep the zero on the PC."""

    _COMMAND = 'E'
    _REPLY = 'ENC_R'
    _STM32_BUILD = 'build-wireless-encoder'
    _READ = 2

    def __init__(self, port, *, shared_serial=None):
        super().__init__(port, shared_serial=shared_serial)
        self.zero_origin = 0

    def read_sample(self):
        result = self._request(self._READ, allow_missed=True)
        if result is None:
            return WirelessEncoderReading('no_reply', None, None, None)
        received_us = time.monotonic_ns() // 1000
        status, *data = result
        if status in (0, 1, 2, 3):
            count = int.from_bytes(bytes(data), 'little', signed=True)
            encoder = EncoderBenchSample(count - self.zero_origin, status & 1, status >> 1)
            return WirelessEncoderReading('ok', received_us, count, encoder)
        if status == 0x82:
            raise ValueError(f'The ESP32 lost the {self._NAME.replace("-", " ")} session. Reconnect and '
                             f'zero the {self._ENCODER_NAME} again.')
        if status in (0x80, 0x81) and not any(data):
            quality = 'unavailable' if status == 0x80 else 'out_of_range'
            return WirelessEncoderReading(quality, received_us, None, None)
        raise ValueError(f'Unexpected wireless {self._NAME} status {status}.')

    def zero_encoder(self, axis):
        if axis != self._AXIS:
            raise ValueError(f'Select the {self._ENCODER_NAME} encoder.')
        sample = self.read_sample()
        if sample.raw_count is None:
            raise ValueError('Wait for a fresh wireless encoder sample before zeroing.')
        self.zero_origin = sample.raw_count


class WirelessVerticalEncoderBenchTransport(_WirelessEncoderBenchTransport):
    _NAME = 'vertical-encoder'
    _ENCODER_NAME = 'hoist'
    _BUILD = 'build-wireless-encoder'
    _AXIS = 'H'
    _IDENTITY = (0, 1, 18, 10)
    _FEATURES = 3

    def __init__(self, port):
        super().__init__(port)
        self._brake = _WirelessBrakeCommands(self, run=self.run)

    def activate_brake(self):
        self._brake.activate_brake()

    def deactivate_brake(self, activate_requested=None):
        if self._request(self._FEATURES, allow_missed=True) != (0, 1, 0, 0):
            raise VerticalBrakeReleaseUnavailable(
                'ESP32 did not confirm the brake test protocol. Load build-wireless-brake-timeout.')
        return self._brake.deactivate_brake(activate_requested)

    def keep_release(self, activate_requested):
        return self._brake.keep_release(activate_requested)


class WirelessLateralEncoderBenchTransport(_WirelessEncoderBenchTransport):
    _NAME = 'lateral-encoder'
    _ENCODER_NAME = 'lateral'
    _BUILD = 'build-wireless-lateral-encoder'
    _AXIS = 'L'
    _DEFAULT_ARG = 1
    _IDENTITY = (0, 1, 4, 21)


class WirelessMonitorTransport(WirelessVerticalEncoderBenchTransport):
    """Share the STM32 serial port between sensors, brake tests and lateral motion."""

    def __init__(self, port):
        super().__init__(port)
        self.load = None
        self.lateral = None
        self.motion = None
        self.retry_lateral_at = 0.0

    def enable_load(self):
        self.load = WirelessLoadBenchTransport(self.port, shared_serial=self.serial)
        self.load.enable_load()

    def read_monitor_sample(self, release_active):
        encoder = self.read_sample()
        if release_active or not self.load or not self.load.started:
            load = SensorBenchSample(None, None, None, 'busy' if release_active else 'unverified', None)
        else:
            load = self.load.read_sample()
        return encoder, load

    def read_dashboard_sample(self, release_active, capturing_load):
        hoist, load = self.read_monitor_sample(release_active)
        if release_active or capturing_load:
            status = 'paused_brake' if release_active else 'paused_load'
            lateral = WirelessEncoderReading(status, None, None, None)
        else:
            lateral = self._read_lateral_sample()
        return hoist, load, lateral

    def _read_lateral_sample(self):
        try:
            if self.lateral is None and time.monotonic() >= self.retry_lateral_at:
                self.lateral = WirelessLateralEncoderBenchTransport(self.port, shared_serial=self.serial)
            if self.lateral is not None:
                return self.lateral.read_sample()
        except (OSError, ValueError):
            # An optional lateral link failure must not take down the other controls.
            self.lateral = None
            self.motion = None
            self.retry_lateral_at = time.monotonic() + 2.0
        return WirelessEncoderReading('reconnecting', None, None, None)

    def zero_encoder(self, axis):
        if axis == 'L':
            if self.lateral is None:
                raise ValueError('Wait for a live lateral sample before zeroing.')
            self.disable_lateral_motion()
            self.lateral.zero_encoder(axis)
        else:
            super().zero_encoder(axis)

    def enable_lateral_motion(self, scale):
        if self.lateral is None or self.lateral.read_sample().raw_count is None:
            raise ValueError('Wait for a live lateral encoder reading.')
        motion = WirelessLateralMotionTransport(self.port, shared_serial=self.serial)
        motion.reference(self.lateral.zero_origin, scale)
        self.motion = motion

    def disable_lateral_motion(self):
        motion, self.motion = self.motion, None
        if motion is not None:
            motion.stop()

    def stop_lateral_motion(self):
        if self.motion is not None:
            try:
                self.motion.stop()
            except (OSError, ValueError):
                self.motion = None
                raise

    def run_lateral_motion(self, target_m, speed_mps, stop, report, *, relative=False, ui_responsive=None):
        if self.motion is None:
            raise ValueError('Enable lateral motion first.')
        if not relative:
            sample = self.lateral.read_sample()
            if sample.raw_count is None:
                raise ValueError('Wait for a fresh lateral encoder reading before moving to a position.')
            target_m -= (sample.raw_count - self.motion.origin) / self.motion.scale
        command = self.motion.move_payload(target_m, speed_mps)
        try:
            return self.motion.move(command, stop, report, ui_responsive=ui_responsive)
        except (OSError, ValueError):
            self.motion = None
            raise


class LateralBenchStopped(Exception):
    """The operator pressed Disable during a lateral bench run."""


class LateralEnableMappingLost(ValueError):
    """The ESP32 reports idle PWM and has lost its enable mapping."""


class LateralPwmBenchTransport(_UsbBenchConsole):
    """Run the four-pin bench check over the ESP32's native USB console."""

    _STATUS = ('LAT_IDLE', 'LAT_ARMED', 'LAT_ACTIVE')
    _LOW = '0/0/0/0'
    _HZ = 10000
    _DUTY = 50
    _LIMIT_MS = 4000
    _OBSERVE_SECONDS = 2

    def __init__(self, port):
        super().__init__(port)
        try:
            self.serial.reset_input_buffer()
            status = self._exchange('LAT STATUS', self._STATUS)
            if not status.startswith('LAT_IDLE,'):
                status = self._exchange('LAT DISABLE', ('LAT_DISABLED',))
            _, self.enable = self._zero_levels(status, ('0', 'unmapped'))
        except (OSError, ValueError):
            self.close()
            raise

    def _exchange(self, command, expected, stop=None, *, early=False):
        if stop is not None and stop.is_set():
            raise LateralBenchStopped()
        self._send_line(command)
        return self._wait_reply(command, expected, stop, early=early)

    def _wait_reply(self, command, expected, stop=None, *, early=False):
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            if stop is not None and stop.is_set():
                raise LateralBenchStopped()
            line = self._read_line()
            if line is None:
                continue
            event = line.split(',', 1)[0]
            if event in ('LAT_ERROR', 'LAT_BUSY'):
                raise OSError(line)
            if early and event in ('LAT_DONE', 'LAT_DISARMED'):
                raise OSError('The ESP32 timed out before the early disable check.')
            if event in expected:
                return line
        raise OSError(f'No matching ESP32 reply to {command}. Check {self.port} and load the lateral bench firmware.')

    def confirm_enable_mapping(self):
        reply = self._exchange('LAT MAP 3', ('LAT_IDLE',))
        _, self.enable = self._zero_levels(reply, ('0',))

    @classmethod
    def _zero_levels(cls, reply, allowed_enable):
        fields = reply.split(',')
        if len(fields) != 3 or fields[1] != f'levels={cls._LOW}':
            raise ValueError(f'Expected all four PWM pins low. ESP32 replied {reply}.')
        pin = fields[2].removeprefix('enable=')
        if fields[2] != f'enable={pin}' or pin not in allowed_enable:
            raise ValueError(f'Unexpected enable readback. ESP32 replied {reply}.')
        return cls._LOW, pin

    def _idle(self, stop=None):
        reply = self._exchange('LAT STATUS', self._STATUS, stop)
        if not reply.startswith('LAT_IDLE,'):
            raise ValueError(f'Expected the bench to be disabled. ESP32 replied {reply}.')
        return self._zero_levels(reply, (self.enable,))

    def _disable(self, stop=None, *, early=False):
        reply = self._exchange('LAT DISABLE', ('LAT_DISABLED',), stop, early=early)
        self._zero_levels(reply, (self.enable,))
        return self._idle(stop)

    def _blocked(self, command, stop):
        reply = self._exchange(command, ('LAT_BLOCKED', 'LAT_PWM'), stop)
        if reply != 'LAT_BLOCKED,disabled':
            raise ValueError(f'Expected a blocked PWM request. ESP32 replied {reply}.')

    def _test_output(self, key, row, stop, duty):
        command = f'LAT {key}' if duty == self._DUTY else f'LAT {key} {duty}'
        self._idle(stop)
        self._blocked(command, stop)
        row['blocked_before'] = True

        high = 'unmapped' if self.enable == 'unmapped' else '1'
        self._zero_levels(self._exchange('LAT ENABLE', ('LAT_ENABLED',), stop), (high,))
        row['enable_on'] = high
        reply = self._exchange(command, ('LAT_PWM', 'LAT_BLOCKED'), stop)
        expected = (
            f"LAT_PWM,{key},gpio={row['gpio']},hz={self._HZ},duty={duty},ms={self._LIMIT_MS}"
        )
        if reply != expected:
            raise ValueError(f'Unexpected PWM start reply. ESP32 replied {reply}.')
        row.update(reported_hz=self._HZ, reported_duty_pct=duty, burst_limit_ms=self._LIMIT_MS)

        if stop.wait(self._OBSERVE_SECONDS):
            raise LateralBenchStopped()
        reply = self._exchange('LAT STATUS', self._STATUS, stop, early=True)
        if reply != f"LAT_ACTIVE,gpio={row['gpio']},enable={high}":
            raise ValueError(f'Expected the selected pin to be active. ESP32 replied {reply}.')
        row['active_reply'] = True
        row['idle_levels'], row['enable_off'] = self._disable(stop, early=True)
        row['early_disable'] = True
        self._blocked(command, stop)
        row['blocked_after'] = True
        self._idle(stop)

    def _record_disable(self, row):
        try:
            row['idle_levels'], row['enable_off'] = self._disable()
        except (OSError, ValueError) as err:
            row.update(idle_levels=None, enable_off=None, outcome='fail')
            row['detail'] += f' Disable could not be confirmed. {err}'

    def run_outputs(self, keys, stop, duty=50):
        keys = tuple(keys)
        if not keys or any(key not in LATERAL_OUTPUTS for key in keys):
            raise ValueError('Select one or more lateral PWM outputs.')
        if type(duty) is not int or not 10<=duty<=90:
            raise ValueError('Scope duty must be a whole number from 10 to 90%.')
        run = uuid.uuid4().hex[:8]
        rows = []
        for key in keys:
            row = _lateral_test_row(key, run, 'scope', 'USB', len(keys))
            try:
                self._test_output(key, row, stop, duty)
                row['outcome'] = 'pass'
            except LateralBenchStopped:
                row.update(outcome='stopped', detail='Disabled from the dashboard.')
            except (OSError, ValueError) as err:
                row.update(outcome='fail', detail=str(err))
            rows.append(row)
            if row['outcome'] != 'pass':
                self._record_disable(row)
                break
        return rows

    def run_motor(self, key, duty, duration_ms, stop):
        if self.enable != '0':
            raise ValueError('Verify and configure the PA3 enable before a motor test.')
        if key not in LATERAL_DRIVE_DIRECTIONS:
            raise ValueError('Select Motor 1 RPWM or Motor 1 LPWM for the shared lateral drive.')
        if (type(duty) is not int or duty not in LATERAL_MOTOR_DUTY
                or type(duration_ms) is not int or duration_ms not in LATERAL_MOTOR_DURATION_MS):
            raise ValueError('Select one output. Use 10–50% duty and 100–500 ms.')
        row = _lateral_test_row(key, uuid.uuid4().hex[:8], 'motor', 'USB')
        try:
            self._idle(stop)
            armed = self._exchange('LAT ARM DRIVE', ('LAT_DRIVE_ARMED', 'LAT_BLOCKED'), stop)
            self._zero_levels(armed, ('0',))
            command = f'LAT JOG {key} {duty} {duration_ms}'
            start = self._exchange(command, ('LAT_JOG', 'LAT_BLOCKED'), stop)
            expected = f"LAT_JOG,{key},gpio={row['gpio']},hz={self._HZ},duty={duty},ms={duration_ms}"
            if start != expected:
                raise ValueError(f'Unexpected motor test start reply. ESP32 replied {start}.')
            row.update(reported_hz=self._HZ, reported_duty_pct=duty, burst_limit_ms=duration_ms,
                       enable_on='1', active_reply=True)
            done = self._wait_reply('motor test completion', ('LAT_JOG_DONE',), stop)
            levels, separator, delta = done.rpartition(',delta=')
            if not separator:
                raise ValueError(f'Missing motor test result. ESP32 replied {done}.')
            self._zero_levels(levels, ('0',))
            row['encoder_delta'] = None if delta == '-' else int(delta)
            row['idle_levels'], row['enable_off'] = self._idle(stop)
            row['outcome'] = 'complete'
        except LateralBenchStopped:
            row.update(outcome='stopped', detail='Disabled from the dashboard.')
            self._record_disable(row)
        except (OSError, ValueError) as err:
            row.update(outcome='fail', detail=str(err))
            self._record_disable(row)
        return [row]


class WirelessLateralPwmBenchTransport(_WirelessBenchTransport):
    """Run a bounded PWM test on the ESP32 and read its idle and measurement results."""

    _NAME = 'lateral PWM'
    _BUILD = _STM32_BUILD = 'build-wireless-lateral-pwm'
    _COMMAND = 'M'
    _REPLY = 'LAT_R'
    _VERSION = 1
    _INFO_ATTEMPTS = 3
    _MAP, _ARM, _START, _RESULT, _COUNT, _STOP, _ENABLE_TEST, _KEEP = range(2, 10)
    _OK, _ARMED, _RUNNING, _COMPLETE = range(4)
    _UNMAPPED = 6
    _NO_COUNT = 11
    _STATUS_MESSAGES = {
        4: 'The ESP32 stopped the pulse.',
        5: 'Another bench operation is active.',
        6: 'Confirm the PA3 enable mapping first.',
        7: 'The PWM outputs are unavailable or fail the idle check.',
        8: 'The arm expired or the ESP32 lost the pulse session.',
        9: 'The ESP32 rejected the command parameters.',
        10: 'The ESP32 could not confirm low outputs.',
        12: 'The ESP32 could not start the pulse.',
    }
    _PWM_LOW = 1
    _PWM_LOW_ENABLE_HIGH = 3
    _MAPPED_ENABLE_LOW = 7
    _LOW = '0/0/0/0'
    _HZ = 10000
    _SCOPE = 0x08
    _RAMP = 0x10
    _RAMP_ENABLE = 0x20
    _ENABLE_HOLD = 1
    _ENABLE_KEEP = 2
    _ENABLE_TIMEOUT_S = 10
    _ENABLE_REFRESH_S = 2.5
    _MOTOR_RAMP_REFRESH_S = .1

    def __init__(self, port, *, shared_serial=None):
        self.enable_mapping_confirmed = False
        super().__init__(port, shared_serial=shared_serial)

    def _require_status(self, reply, expected, action):
        if reply is None:
            raise OSError(f'No ESP32 reply while {action}.')
        status, *values = reply
        if status != expected:
            detail = self._STATUS_MESSAGES.get(status, f'Unexpected status {status}.')
            raise ValueError(f'Failed while {action}. {detail}')
        return tuple(values)

    def _check_info(self, reply):
        version, flags, reserved = self._require_status(reply, self._OK, 'checking the wireless bench')
        if version != self._VERSION or reserved != 0:
            raise ValueError(f'Unexpected wireless lateral PWM firmware identity. Load {self._BUILD} on the ESP32.')
        self._check_idle_flags(flags)

    def _check_idle_flags(self, flags):
        if flags not in (self._PWM_LOW, self._MAPPED_ENABLE_LOW):
            raise ValueError('The ESP32 did not confirm idle PWM and enable. Use the physical STOP and check the wiring.')
        self.enable = '0' if flags == self._MAPPED_ENABLE_LOW else 'unmapped'
        if self.enable == '0':
            self.enable_mapping_confirmed = True

    def confirm_enable_mapping(self):
        reply = self._request(self._MAP, 3)
        if self._require_status(reply, self._OK, 'confirming PA3') != (self._MAPPED_ENABLE_LOW, 0, 0):
            raise ValueError('The ESP32 did not confirm that the mapped PA3 and the PWM outputs are low.')
        self.enable = '0'
        self.enable_mapping_confirmed = True

    def _verify_idle(self, flags):
        expected = self._MAPPED_ENABLE_LOW if self.enable == '0' else self._PWM_LOW
        if flags != expected:
            raise ValueError('The ESP32 did not report the expected low PWM and enable state.')
        return self._LOW, self.enable

    def _stop_and_read_idle(self, *, require_enable_mapping=False):
        reply = None
        for attempt in range(2):
            try:
                reply = self._request(self._STOP, allow_missed=True)
            except OSError as err:
                if attempt or not isinstance(err.__cause__, TimeoutError):
                    raise
                continue
            if reply is not None:
                break
        flags, middle, high = self._require_status(reply, self._OK, 'disabling the lateral outputs')
        if middle or high:
            raise ValueError('Malformed stop reply.')
        if require_enable_mapping and flags == self._PWM_LOW:
            self.enable = 'unmapped'
            raise LateralEnableMappingLost(
                'PWM outputs read LOW. The ESP32 lost its GPA3 mapping. '
                'Tick the isolation box and select Confirm GPA3.')
        if flags == self._MAPPED_ENABLE_LOW and self.enable_mapping_confirmed:
            self.enable = '0'
        return self._verify_idle(flags)

    def _record_stop(self, row):
        try:
            row['idle_levels'], row['enable_off'] = self._stop_and_read_idle(require_enable_mapping=self.enable == '0')
        except LateralEnableMappingLost:
            raise
        except (OSError, ValueError) as err:
            row.update(outcome='fail', detail=f"{row['detail']} Stop could not be confirmed. {err}")

    def _verify_enable_high(self, reply):
        settings = self._require_status(reply, self._ARMED, 'holding GPA3 HIGH')
        if settings != (self._PWM_LOW_ENABLE_HIGH, self._ENABLE_TIMEOUT_S, 0):
            raise ValueError('Expected GPA3 HIGH and four PWM outputs LOW.')

    def run_enable_test(self, stop, high_readback):
        if self.enable != '0':
            raise ValueError('Confirm GPA3 (U4 pin 24) before testing the enable output.')
        if stop.is_set():
            return 'Enable test cancelled. GPA3 was already LOW.'
        try:
            reply = self._request(self._ENABLE_TEST, self._ENABLE_HOLD, allow_missed=True)
            if reply == (9, 0, 0, 0):
                return 'Install build-lateral-enable-hold on the ESP32 to hold the enable pin HIGH.'
            self._verify_enable_high(reply)
            high_readback.set()
            last_reply = time.monotonic()
            while not stop.wait(self._ENABLE_REFRESH_S):
                reply = self._request(self._ENABLE_TEST, self._ENABLE_KEEP, allow_missed=True)
                if reply is not None:
                    self._verify_enable_high(reply)
                    last_reply = time.monotonic()
                elif time.monotonic() - last_reply >= self._ENABLE_TIMEOUT_S:
                    raise OSError('The ESP32 stopped replying to the enable hold.')
        except (OSError, ValueError) as err:
            return f'Enable hold ended. {err} GPA3 read back LOW.'
        finally:
            self._stop_and_read_idle(require_enable_mapping=True)
        return 'GPA3 read back HIGH, then LOW. All four PWM outputs read back LOW.'

    def set_enable_low(self):
        if self.enable != '0':
            raise ValueError('Confirm GPA3 (U4 pin 24) before testing the enable output.')
        self._stop_and_read_idle(require_enable_mapping=True)
        return 'GPA3 and all four PWM outputs read back LOW.'

    def _read_completion(self, token, stop):
        for _ in range(3):
            if stop.is_set():
                raise LateralBenchStopped()
            reply = self._request(self._RESULT, *token, allow_missed=True)
            if reply is not None and reply[0] != self._RUNNING:
                return self._require_status(reply, self._COMPLETE, 'reading pulse completion')
        raise OSError('The ESP32 did not confirm pulse completion.')

    def _wait_for_motor_ramp(self, token, duration_ms, stop):
        end = time.monotonic() + duration_ms / 1000
        while (remaining := end - time.monotonic()) > 0:
            if stop.wait(min(remaining, self._MOTOR_RAMP_REFRESH_S)):
                raise LateralBenchStopped()
            reply = self._request(self._KEEP, *token, allow_missed=True)
            if reply is None or reply[0] != self._RUNNING:
                return self._require_status(reply, self._COMPLETE, 'maintaining the powered ramp')
        return self._read_completion(token, stop)

    def _read_speed(self, row, token):
        try:
            reply = self._request(self._COUNT, *token, allow_missed=True)
            if reply is None or reply == (self._NO_COUNT, 0, 0, 0):
                row['detail'] = 'Encoder count unavailable. PWM and PA3 read back low.'
                return
            data = self._require_status(reply, self._OK, 'reading the encoder count')
            delta = int.from_bytes(bytes(data), 'little', signed=True)
            row['encoder_delta'] = delta
            counts_per_rev = row['encoder_counts_per_rev']
            if counts_per_rev is not None:
                row['encoder_rpm'] = 60000 * delta / (counts_per_rev * row['encoder_window_ms'])
        except (OSError, ValueError) as err:
            row['detail'] = f'Encoder reading unavailable. {err} PWM and PA3 read back low.'

    def _run_pulse(self, key, duty, duration_ms, row, stop, *, ramp_enable=False):
        motor_ramp = row['test'] == 'motor ramp'
        powered = motor_ramp or row['test'] == 'motor'
        ramp = ramp_enable or row['test'] == 'scope ramp'
        try:
            if stop.is_set():
                raise LateralBenchStopped()
            if motor_ramp:
                packet_duration = LATERAL_MOTOR_RAMP_HOLD_SECONDS
            else:
                packet_duration = LATERAL_SCOPE_HOLD_SECONDS if ramp else duration_ms
            settings = tuple(LATERAL_OUTPUTS).index(key) | ((packet_duration >> 8) << 2)
            if not powered:
                settings |= self._SCOPE
            if ramp:
                settings |= self._RAMP
            if ramp_enable:
                settings |= self._RAMP_ENABLE
            pulse = (settings, duty, packet_duration & 0xff)
            arm = self._request(self._ARM, *pulse)
            if ramp_enable and not powered and arm == (self._UNMAPPED, 0, 0, 0):
                self.enable = 'unmapped'
                if stop.is_set():
                    raise LateralBenchStopped()
                self.confirm_enable_mapping()
                if stop.is_set():
                    raise LateralBenchStopped()
                arm = self._request(self._ARM, *pulse)
            if ramp and arm == (9, 0, 0, 0):
                if motor_ramp:
                    raise ValueError('Install build-lat-motor-ramp on the ESP32 to run the powered ramp.')
                if ramp_enable:
                    raise ValueError('Install build-lat-ramp-enable on the ESP32 to ramp with GPA3 HIGH.')
                raise ValueError('Update build-wireless-lateral-ramp on the ESP32 to run the five-second hold.')
            token = self._require_status(arm, self._ARMED, 'arming one pulse')
            if not any(token):
                raise ValueError('The ESP32 returned an empty arm token.')
            if ramp_enable:
                self.enable = '0'
            if stop.is_set():
                raise LateralBenchStopped()
            # A lost start reply can follow an executed pulse. Send STOP and leave start unrepeated.
            started = self._require_status(self._request(self._START, *token, allow_missed=True),
                                           self._RUNNING, 'starting the pulse')
            if started != pulse:
                raise ValueError('The ESP32 reported different pulse settings.')
            enable_on = self.enable if (ramp and not ramp_enable) or self.enable == 'unmapped' else '1'
            row.update(reported_hz=self._HZ, reported_duty_pct=duty, burst_limit_ms=duration_ms,
                       enable_on=enable_on, active_reply=True)
            if motor_ramp:
                flags, low, high = self._wait_for_motor_ramp(token, duration_ms, stop)
            else:
                if stop.wait(duration_ms / 1000):
                    raise LateralBenchStopped()
                flags, low, high = self._read_completion(token, stop)
            elapsed_ms = low | high << 8
            if elapsed_ms < duration_ms:
                raise ValueError('The ESP32 reported a short or unavailable timing window.')
            row['idle_levels'], row['enable_off'] = self._verify_idle(flags)
            row['outcome'] = 'complete' if powered else 'pass'
            if powered:
                row['encoder_window_ms'] = elapsed_ms
                self._read_speed(row, token)
        except LateralBenchStopped:
            row.update(outcome='stopped', early_disable=True, detail='Disabled from the dashboard.')
            self._record_stop(row)
        except (OSError, ValueError) as err:
            row.update(outcome='fail', detail=str(err))
            self._record_stop(row)
        return row

    def run_outputs(self, keys, stop, duty=50):
        keys = tuple(keys)
        if not keys or any(key not in LATERAL_OUTPUTS for key in keys):
            raise ValueError('Select one or more lateral PWM outputs.')
        if type(duty) is not int or not 10 <= duty <= 90:
            raise ValueError('Scope duty must be a whole number from 10 to 90%.')
        run = uuid.uuid4().hex[:8]
        rows = []
        for key in keys:
            row = _lateral_test_row(key, run, 'scope', 'nRF24', len(keys))
            rows.append(self._run_pulse(key, duty, LATERAL_WIRELESS_SCOPE_MS, row, stop))
            if row['outcome'] != 'pass':
                break
        return rows

    def run_motor(self, key, duty, duration_ms, stop, counts_per_rev=None, *, ramp=False):
        if self.enable != '0':
            raise ValueError('Verify and configure the PA3 enable before a motor test.')
        if key not in LATERAL_DRIVE_DIRECTIONS:
            raise ValueError('Select Motor 1 RPWM or Motor 1 LPWM for the shared lateral drive.')
        duty_range = LATERAL_MOTOR_RAMP_DUTY if ramp else LATERAL_MOTOR_DUTY
        if type(duty) is not int or duty not in duty_range:
            raise ValueError(f'Select one output and use a whole duty from {duty_range.start} to {duty_range.stop - 1}%.')
        if ramp:
            duration_ms = LATERAL_MOTOR_RAMP_MS
        elif type(duration_ms) is not int or duration_ms not in LATERAL_MOTOR_DURATION_MS:
            raise ValueError('Use a pulse duration from 100 to 500 ms.')
        if counts_per_rev is not None and (type(counts_per_rev) is not int or counts_per_rev <= 0):
            raise ValueError('Use positive encoder counts per revolution.')
        row = _lateral_test_row(key, uuid.uuid4().hex[:8], 'motor ramp' if ramp else 'motor', 'nRF24')
        row['encoder_counts_per_rev'] = counts_per_rev
        return [self._run_pulse(key, duty, duration_ms, row, stop, ramp_enable=ramp)]

    def run_scope_ramp(self, key, stop, duty=50, *, enable_high=False):
        if enable_high and not self.enable_mapping_confirmed:
            raise ValueError('Confirm GPA3 (U4 pin 24) before running a ramp with enable HIGH.')
        if key not in LATERAL_OUTPUTS or type(duty) is not int or not 10 <= duty <= 90:
            raise ValueError('Select one output and enter a whole peak duty from 10 to 90%.')
        test = 'scope ramp + enable' if enable_high else 'scope ramp'
        row = _lateral_test_row(key, uuid.uuid4().hex[:8], test, 'nRF24')
        duration_ms = 2 * LATERAL_SCOPE_RAMP_MS + 1000 * LATERAL_SCOPE_HOLD_SECONDS
        return [self._run_pulse(key, duty, duration_ms, row, stop, ramp_enable=enable_high)]


class WirelessLateralMotionTransport(WirelessLateralPwmBenchTransport):
    """Send one bounded displacement and renew it until completion or a stop request."""

    _NAME = 'lateral motion'
    _BUILD = 'build-wireless-lateral-100ms'
    _INFO, _ARM_MOTION, _REVERSE, _FORWARD, _TICK = range(10, 15)
    _KEEP_INTERVAL_S = .075  # Delay after a reply on version 2.
    _FAST_RENEWAL_PERIOD_S = .040  # Target interval between sends on version 3.
    _RATE_STEP = 4
    _STATUS_MESSAGES = {
        **WirelessLateralPwmBenchTransport._STATUS_MESSAGES,
        4: 'The controller stopped the move because the link or motion time limit expired.',
        11: 'The lateral encoder is unavailable.',
        12: 'The ESP32 could not initialize or update lateral PWM.',
        13: 'The move exceeds the controller distance or encoder limit.',
        14: 'The encoder showed no forward progress.',
        15: 'The encoder moved opposite the commanded direction.',
        16: 'GPA3 did not read back HIGH at the start of lateral motion.',
        17: 'The ESP32 expired the link renewal. Enable transmission-loss protection again.',
    }

    def _check_info(self, reply):
        if reply is not None and reply[0] == 9:
            raise ValueError('Install the current wireless lateral motion firmware on the ESP32.')
        version, flags, timeout_ms = self._require_status(reply, self._OK, 'checking lateral motion')
        if (version, timeout_ms) not in ((2, 0), (3, 100)):
            raise ValueError('Install the current wireless lateral motion firmware on the ESP32.')
        self._check_idle_flags(flags)
        self.link_loss_timeout_ms = 350 if version == 2 else timeout_ms

    def reference(self, origin, scale):
        limit_counts = WIRELESS_LATERAL_MOVE_LIMIT_M * abs(scale)
        if not 1 <= limit_counts < 65536 or not -8388608 <= origin <= 8388607:
            raise ValueError('The lateral reference or 4 m move limit exceeds the controller format.')
        limit = int(limit_counts)
        if self.enable != '0':
            self.confirm_enable_mapping()
        if self._require_status(self._request(self._ARM_MOTION, limit & 0xff, limit >> 8, int(scale < 0)),
                                self._OK, 'arming the lateral drive') != (0, 0, 0):
            raise ValueError('Unexpected lateral arming reply.')
        self.origin, self.scale, self.limit = origin, scale, limit

    def move_payload(self, distance_m, speed_mps):
        if not math.isfinite(distance_m) or abs(distance_m) > WIRELESS_LATERAL_MOVE_LIMIT_M:
            raise ValueError(f'A lateral move can travel at most {WIRELESS_LATERAL_MOVE_LIMIT_M:g} m.')
        rate = speed_mps * abs(self.scale) / self._RATE_STEP
        if not math.isfinite(rate) or not 1 <= rate < 256:
            raise ValueError('The lateral speed is outside the controller range.')
        distance = min(self.limit, round(abs(distance_m) * abs(self.scale)))
        operation = self._FORWARD if distance_m >= 0 else self._REVERSE
        return operation, distance & 0xff, distance >> 8, int(rate)

    def stop(self):
        try:
            self._stop_and_read_idle(require_enable_mapping=True)
        except LateralEnableMappingLost as err:
            raise OSError(str(err)) from err

    def move(self, command, stop, report, *, ui_responsive=None):
        operation, *arguments = command
        fast_renewal = self.link_loss_timeout_ms == 100
        try:
            while not stop.is_set():
                if ui_responsive is not None and not ui_responsive():
                    raise OSError('The dashboard stopped processing input during lateral motion.')
                sent_at = time.monotonic()
                reply = self._request(operation, *arguments, allow_missed=True)
                if reply is None or reply[0] not in (self._RUNNING, self._COMPLETE):
                    self._require_status(reply, self._RUNNING, 'running lateral motion')
                status, *data = reply
                raw = int.from_bytes(bytes(data), 'little', signed=True)
                reading = EncoderBenchSample(raw - self.origin, None, None)
                report(WirelessEncoderReading('ok', time.monotonic_ns() // 1000, raw, reading))
                if status == self._COMPLETE:
                    return 'Lateral target reached. PWM and enable read back LOW.'
                delay = self._KEEP_INTERVAL_S
                if fast_renewal:
                    delay = max(0., sent_at + self._FAST_RENEWAL_PERIOD_S - time.monotonic())
                if stop.wait(delay):
                    break
                operation, arguments = self._TICK, ()
            return 'Lateral motion stopped. PWM and enable read back LOW.'
        finally:
            self.stop()


class BrakeActivationRequested(Exception):
    """The operator asked to clear the brake release test."""


class BrakeReleaseInterrupted(OSError):
    """A keepalive failed and the controller confirmed both brake requests LOW."""


class Stm32BrakeBridgeDetected(OSError):
    """The STM32 bridge answered a direct USB brake command."""


class VerticalBrakeReleaseUnavailable(ValueError):
    """The encoder session did not confirm support for reads during release."""


class BrakeBenchStatus(NamedTuple):
    upper: int
    simulated: bool
    magnet: bool
    latch: bool


class _BrakeBenchCommands:
    def activate_brake(self, *, allow_unconfigured=False):
        events = ('BRK_STOPPED', 'BRK_DISARMED') if allow_unconfigured else ('BRK_STOPPED',)
        reply = self._exchange('BRK STOP', *events)
        if reply == 'BRK_STOPPED,magnet=0,latch=0':
            return
        if allow_unconfigured and reply in ('BRK_DISARMED,magnet=0,latch=0', 'BRK_DISARMED,outputs=unconfigured'):
            return
        raise ValueError(f'Expected both brake outputs low. ESP32 reported {reply}.')

    def read_status(self, command='BRK STATUS', *, activate_requested=None):
        reply = self._exchange(command, 'BRK_STATUS', activate_requested=activate_requested)
        if not reply.endswith(',latch_ms=1500'):
            raise ValueError('Flash the updated build-brake firmware for the 1.5-second latch test.')
        fields = re.fullmatch(
            r'BRK_STATUS,upper=([01]),simulated=([01]),magnet=([01]),latch=([01]),armed=0,latch_ms=1500', reply)
        if fields is None:
            raise ValueError(f'Unexpected brake status. ESP32 reported {reply}.')
        status = BrakeBenchStatus(int(fields[1]), fields[2] == '1', fields[3] == '1', fields[4] == '1')
        if (status.latch and not status.magnet) or ((status.magnet or status.latch) and (status.upper or status.simulated)):
            raise ValueError(f'Unexpected brake output levels. ESP32 reported {reply}.')
        return status

    def keep_release(self, activate_requested):
        try:
            return self.read_status('BRK KEEP', activate_requested=activate_requested)
        except BrakeActivationRequested:
            self.activate_brake()
            return None
        except (OSError, ValueError) as err:
            try:
                self.activate_brake()
            except (OSError, ValueError) as stop_err:
                raise OSError(f'{err} Brake stop could not be confirmed. {stop_err}') from err
            raise BrakeReleaseInterrupted(str(err)) from err

    def set_simulated_upper(self, high):
        level = int(high)
        reply = self._exchange(f'BRK HOME {level}', 'BRK_HOME')
        if reply != f'BRK_HOME,simulated={level},magnet=0,latch=0':
            raise ValueError(f'Expected both brake outputs low. ESP32 reported {reply}.')
        return high

    def deactivate_brake(self, activate_requested=None):
        try:
            reply = self._exchange('BRK FEATURES', 'BRK_FEATURES', activate_requested=activate_requested)
            if reply != BRAKE_TEST_FEATURES:
                raise ValueError('Unexpected isolated brake capability.')
        except BrakeActivationRequested:
            return False
        except (OSError, ValueError) as err:
            raise VerticalBrakeReleaseUnavailable(
                f'Load build-wireless-brake-timeout for the {BRAKE_FAST_TEST_MS} ms isolated test. {err}') from err
        try:
            reply = self._exchange('BRK ARM 5 2 1', 'BRK_ARMED', 'BRK_BLOCKED',
                                   activate_requested=activate_requested)
            if reply == 'BRK_BLOCKED,home_inhibit':
                self.activate_brake()
                return False
            if reply != 'BRK_ARMED,magnet=0,latch=0,pulse_ms=250,arm_ms=10000':
                raise ValueError(f'Unexpected brake arm reply. ESP32 reported {reply}.')
            reply = self._exchange('BRK RELEASE', 'BRK_RELEASE', 'BRK_HOME_STOP', 'BRK_BLOCKED',
                                   activate_requested=activate_requested)
            if reply == 'BRK_HOME_STOP,magnet=0,latch=0':
                return False
            if reply == 'BRK_BLOCKED,home_inhibit':
                self.activate_brake()
                return False
            if reply != 'BRK_RELEASE,magnet=1,latch=1':
                raise ValueError(f'Expected both brake outputs high at release. ESP32 reported {reply}.')
            return True
        except BrakeActivationRequested:
            self.activate_brake()
            return False
        except (OSError, ValueError) as err:
            try:
                self.activate_brake()
            except (OSError, ValueError) as stop_err:
                raise OSError(f'Release test failed. {err} Stop could not be confirmed. {stop_err}') from err
            raise OSError(f'Release test failed. {err}') from err


class BrakeBenchTransport(_UsbBenchConsole, _BrakeBenchCommands):
    """Check the PB2 inhibit and hold the brake release signals for scope testing."""

    def __init__(self, port):
        super().__init__(port)
        try:
            self.serial.reset_input_buffer()
            self.activate_brake(allow_unconfigured=True)
            status = self.read_status()
            if status.simulated:
                self.set_simulated_upper(False)
                status = self.read_status()
            if status.simulated or status.magnet or status.latch:
                raise ValueError('Expected the simulated switch released and both brake outputs low at connect.')
            self.status_at_connect = status
        except (OSError, ValueError):
            self.close()
            raise

    def _exchange(self, command, *events, activate_requested=None):
        if activate_requested is not None and activate_requested.is_set():
            raise BrakeActivationRequested()
        self._send_line(command)
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            if activate_requested is not None and activate_requested.is_set():
                raise BrakeActivationRequested()
            line = self._read_line()
            if line is None:
                continue
            event = line.split(',', 1)[0]
            if event in events:
                return line
            if event in ('BRK_ERROR', 'BRK_BLOCKED'):
                raise OSError(line)
            if line.startswith('ERR,expected_INFO_'):
                raise Stm32BrakeBridgeDetected(f'{self.port} is the STM32 radio bridge. '
                                               f'Select Wireless brake bench on {self.port}.')
        raise OSError(f'No ESP32 reply to {command} on {self.port}. Check the ESP32 USB port and brake bench firmware.')


class _WirelessBrakeCommands(_BrakeBenchCommands):
    """Use an already open STM32 console for brake requests."""

    _COMMANDS = {
        'BRK STOP': (1, 0, 0, 0),
        'BRK STATUS': (2, 0, 0, 0),
        'BRK HOME 0': (3, 0, 0, 0),
        'BRK HOME 1': (3, 1, 0, 0),
        'BRK ARM 5 2 1': (4, 5, 2, 1),
        'BRK RELEASE': (5, 0, 0, 0),
        'BRK KEEP': (6, 0, 0, 0),
        'BRK FEATURES': (7, 0, 0, 0),
    }
    _FAILURES = {
        2: 'BRK_BLOCKED,home_inhibit',
        3: 'BRK_BLOCKED,bench_active',
        4: 'BRK_BLOCKED,verify_u4_mapping',
        5: 'BRK_BLOCKED,port_a_conflict',
        6: 'BRK_ERROR,output_setup',
        7: 'BRK_BLOCKED,disarmed',
        8: 'BRK_ERROR,upper_read',
        9: 'BRK_ERROR,output_read',
        10: 'BRK_ERROR,release_readback,magnet=0,latch=0',
        11: 'BRK_ERROR,outputs_low_unconfirmed',
        12: 'BRK_ERROR,invalid_radio_command',
    }

    def __init__(self, console, *, run=None):
        self._console = console
        self._run = PwmBenchTransport.new_run() if run is None else run
        self._seq = 0
        self._arm_token = (0, 0, 0)

    def _exchange(self, command, *events, activate_requested=None):
        if activate_requested is not None and activate_requested.is_set():
            raise BrakeActivationRequested()
        operation, *args = self._COMMANDS[command]
        if command in ('BRK RELEASE', 'BRK KEEP'):
            args = self._arm_token
        self._seq = self._seq % 65535 + 1
        data = ' '.join(str(value) for value in (operation, *args))
        self._console._send_line(f'B {self._run} {self._seq} {data}')
        identity = ['BRK_R', self._run, str(self._seq)]
        deadline = time.monotonic() + .6
        # The STM32 finishes one radio request before it reads the next USB command.
        while time.monotonic() < deadline:
            line = self._console._read_line()
            if line is None:
                continue
            fields = line.split(',')
            if fields[:3] != identity and fields[0] != 'ERR':
                continue
            if activate_requested is not None and activate_requested.is_set():
                raise BrakeActivationRequested()
            if fields[0] == 'ERR':
                if line == 'ERR,expected_INFO_P_or_PWM':
                    raise OSError('Flash the STM32 wireless brake bench firmware.')
                raise OSError(f'STM32 {self._console.port}: {line}')
            if len(fields) != 9:
                raise ValueError(f'Malformed wireless brake reply: {line}')
            if fields[4] != 'echo':
                raise OSError(f'No wireless reply to {command} ({fields[4]}, {fields[3]}). '
                              'Check the ESP32 radio link and wireless brake firmware.')
            values = tuple(int(value) for value in fields[5:])
            if not all(0 <= value <= 255 for value in values):
                raise ValueError(f'Invalid wireless brake values: {line}')
            reply = self._brake_reply(command, values)
            if reply.split(',', 1)[0] in events:
                return reply
            raise OSError(reply)
        if activate_requested is not None and activate_requested.is_set():
            raise BrakeActivationRequested()
        raise OSError(f'No STM32 reply on {self._console.port}. Select the STM32 port and check its firmware.')

    def _brake_reply(self, command, values):
        code, first, second, third = values
        upper, simulated, magnet, latch, armed = (int(bool(first & (1 << bit))) for bit in range(5))
        if code == 1:
            if command == 'BRK STOP':
                return 'BRK_DISARMED,outputs=unconfigured'
            if command in ('BRK STATUS', 'BRK KEEP'):
                return (f'BRK_STATUS,upper={upper},simulated={simulated},outputs=unconfigured,'
                        f'latch_ms={second | (third << 8)}')
            return 'BRK_ERROR,output_setup'
        if code != 0:
            return self._FAILURES.get(code, f'BRK_ERROR,wireless_status_{code}')
        if command == 'BRK FEATURES':
            if (first, second, third) == (BRAKE_FAST_TEST_MS, 1, 0):
                return BRAKE_TEST_FEATURES
            raise ValueError('Unexpected ESP32 fast brake test capability.')
        if command == 'BRK ARM 5 2 1':
            self._arm_token = (first, second, third)
            if not any(self._arm_token):
                raise ValueError('ESP32 returned an empty brake arm token.')
            return 'BRK_ARMED,magnet=0,latch=0,pulse_ms=250,arm_ms=10000'
        if first & ~0x1f:
            raise ValueError('ESP32 returned unsupported brake status flags.')
        outputs = f'magnet={magnet},latch={latch}'
        if command in ('BRK STATUS', 'BRK KEEP'):
            return (f'BRK_STATUS,upper={upper},simulated={simulated},{outputs},armed={armed},'
                    f'latch_ms={second | (third << 8)}')
        if command == 'BRK RELEASE':
            return f'BRK_RELEASE,{outputs}'
        self._arm_token = (0, 0, 0)
        if command == 'BRK STOP':
            return f'BRK_STOPPED,{outputs}'
        return f'BRK_HOME,simulated={simulated},{outputs}'


class WirelessBrakeBenchTransport(BrakeBenchTransport):
    """Use the existing brake bench checks through the STM32 radio bridge."""

    def __init__(self, port):
        self._brake = _WirelessBrakeCommands(self)
        super().__init__(port)

    def _exchange(self, command, *events, activate_requested=None):
        return self._brake._exchange(command, *events, activate_requested=activate_requested)


def connect_brake_bench(port):
    try:
        return BrakeBenchTransport(port)
    except Stm32BrakeBridgeDetected:
        pass
    return WirelessBrakeBenchTransport(port)


class SimulatedDevice:
    """Illustrative controller/plant, not validated motor/brake firmware.

    The trolley ideally tracks profiles; sway is a simple point-payload
    pendulum. Current/load are synthetic. Physical brake delays are omitted.
    """
    def __init__(self,cfg,now=0.):
        self.c=cfg;self.now=now;self.boot=uuid.uuid4().hex[:12];self.session=None
        self.last_sequence=None;self.last_active=now;self.last_telemetry=now-.2
        self.high_id=0;self.cache=OrderedDict();self.outbox=deque();self.sample=0
        self.s=.3;self.h=.45;self.vs=0.;self.vh=0.;self.theta=0.;self.omega=0.
        self.refs={'lateral':False,'hoist':False};self.state='IDLE';self.faults=set()
        self.fault_source=False;self.profile=None;self.jog=None;self.jog_expiry=None
        self.stop_id=None;self.manual_brake_release=False
        self.connection_loss_fault_enabled = False
        self.radio_lost_at = None
        self.power_lost_at = None
        self.h_sensor_origin_m = self.h
        self.load_calibration = LoadCellCalibration()
        self.load_calibration.tare([120000] * CAPTURE_SAMPLES)
        self.load_calibration.calibrate([138000] * CAPTURE_SAMPLES, 1.0)

    @property
    def brake(self):
        hoist_moving = abs(self.vh) > 1e-7 or (self.profile and self.profile['axis'] == 'hoist')
        return 'RELEASE REQUESTED' if hoist_moving or self.manual_brake_release else 'HOLD REQUESTED'

    def emit(self,m):
        self.outbox.append(dict(m,protocol=PROTOCOL,session=self.session,boot_id=self.boot))

    def status(self,cid,status,reason=''):
        m=dict(type='COMMAND_STATUS',command_id=cid,status=status,reason=reason)
        if cid in self.cache:self.cache[cid]['reply']=m
        self.emit(m)

    def telemetry(self):
        self.sample+=1
        count_change = round((self.h - self.h_sensor_origin_m) * HOIST_COUNTS_PER_M)
        modeled_mass = self.c['simulation_load_kg'] * (1 + .003 * math.sin(self.now * 2))
        modeled_hx711 = self.load_calibration.offset + modeled_mass * self.load_calibration.scale
        load = self.load_calibration.mass(round(modeled_hx711)) if -8388608 < modeled_hx711 < 8388607 else None
        valid = dict.fromkeys(('s', 'h', 'current', 'speed_s', 'speed_h', 'hoist_distance'), True)
        self.emit(dict(type='TELEMETRY',sample_id=self.sample,simulated=True,
            s_m=self.s,h_m=self.h,hoist_distance_m=hoist_distance_m(count_change),load_kg=load,
            current_a=(.1+1.5*abs(self.vs)+2*abs(self.vh)) if self.state in ('MOVING','JOGGING','HOMING','STOPPING') else 0.,
            speed_s_mps=self.vs,speed_h_mps=self.vh,sway_deg=math.degrees(self.theta),
            valid=dict(valid, load=load is not None),referenced=dict(self.refs),
            state=self.state,faults=sorted(self.faults),brake_requested=self.brake))

    def _interrupt(self,reason=None):
        if self.profile:
            self.status(self.profile['id'],'FAILED',reason or 'STOP requested')
        self.profile=None;self.jog=None;self.jog_expiry=None
        self.manual_brake_release=False
        if reason:self.faults.add(reason)
        self.state='STOPPING' if abs(self.vs)+abs(self.vh)>1e-7 else ('FAULT' if self.faults else 'IDLE')

    def set_fault_source(self,active):
        self.fault_source=bool(active)
        if active:self._interrupt('SIMULATED_DRIVE_FAULT')
        self.telemetry()

    def receive(self,m,now):
        self.advance(now)
        if not isinstance(m,dict) or m.get('protocol')!=PROTOCOL:return
        kind=m.get('type')
        if kind=='HELLO':
            sid=m.get('session')
            if not isinstance(sid,str) or not 1<=len(sid)<=64:return
            if self.session!=sid:
                self._interrupt();self.cache.clear();self.high_id=0;self.last_sequence=None
            self.session=sid;self.last_active=self.now
            self.emit(dict(type='HELLO_ACK',controller='ESP32-S3',
                capabilities={'zvd':True,'command_status':True,'local_watchdog':True,'jog_lease':True,
                              'manual_brake':True}))
            self.telemetry();return
        if m.get('session')!=self.session or self.session is None:return
        seq=m.get('seq')
        if type(seq) is not int or not 0<=seq<=65535:return
        if self.last_sequence is not None and not 0<((seq-self.last_sequence)&65535)<32768:return
        if kind=='ACTIVE':
            self.last_sequence=seq;self.last_active=self.now;return
        cid=m.get('command_id')
        if type(cid) is not int or cid<1:return
        fingerprint=json.dumps({k:v for k,v in m.items() if k!='seq'},sort_keys=True,allow_nan=False)
        if cid in self.cache:
            self.last_sequence=seq
            if self.cache[cid]['fingerprint']==fingerprint:self.emit(self.cache[cid]['reply'])
            else:self.emit(dict(type='COMMAND_STATUS',command_id=cid,status='REJECTED',reason='ID reused with different data'))
            return
        if cid<=self.high_id:
            self.emit(dict(type='COMMAND_STATUS',command_id=cid,status='REJECTED',reason='Stale command ID'));return
        self.high_id=cid;self.last_sequence=seq
        self.cache[cid]={'fingerprint':fingerprint,'reply':{}}
        while len(self.cache)>512:self.cache.popitem(last=False)
        try:
            if kind=='STOP' or (kind=='BRAKE' and m.get('request')=='hold'):
                self._interrupt();self.stop_id=cid;self.status(cid,'ACCEPTED')
                if self.state in ('IDLE','FAULT'):
                    self.status(cid,'COMPLETED');self.stop_id=None
                self.telemetry()
            elif kind=='BRAKE':
                if m.get('request') != 'release':
                    raise ValueError('Use hold or release for BRAKE')
                if self.state != 'IDLE' or self.faults or self.fault_source:
                    raise ValueError('Brake release requires a stationary, fault-free controller')
                self.manual_brake_release=True
                self.status(cid,'COMPLETED');self.telemetry()
            elif kind=='FAULT_RESET':
                if self.fault_source:raise ValueError('Fault source still active')
                if abs(self.vs)+abs(self.vh)>1e-5:raise ValueError('Wait until stopping has completed')
                if 'fault_id' in m:
                    fault = m['fault_id']
                    if not isinstance(fault, str) or fault not in self.faults:
                        raise ValueError('The specified fault is no longer latched')
                    self.faults.remove(fault)
                else:
                    self.faults.clear()
                self.state='FAULT' if self.faults else 'IDLE'
                self.status(cid,'COMPLETED')
            elif kind in ('MOVE','HOME'):
                axis=m.get('axis')
                if axis not in ('lateral','hoist'):raise ValueError('Unknown axis')
                if self.faults or self.fault_source:raise ValueError('Fault/recovery required')
                if self.state!='IDLE':raise ValueError('Busy')
                if kind=='MOVE' and not all(self.refs.values()):raise ValueError('Unreferenced')
                target=self.c['home_s_m' if axis=='lateral' else 'home_h_m'] if kind=='HOME' else number(m.get('target_m'))
                speed=min(.15,self.c['max_speed_mps'][axis]) if kind=='HOME' else number(m.get('speed_mps'))
                accel=self.c['acceleration_mps2'][axis] if kind=='HOME' else number(m.get('acceleration_mps2'))
                if not 0<speed<=self.c['max_speed_mps'][axis] or not 0<accel<=self.c['acceleration_mps2'][axis]:raise ValueError('Speed/acceleration limit')
                goal=[target,self.h] if axis=='lateral' else [self.s,target]
                clear,why=route_clear([[self.s,self.h],goal],self.c)
                if not clear:raise ValueError(why)
                shape=m.get('zvd') if kind=='MOVE' else None
                if axis!='lateral' and shape is not None:raise ValueError('ZVD applies to lateral movement only')
                validate_shaper(shape)
                start=self.s if axis=='lateral' else self.h
                duration=motion_parameters(target-start,speed,accel)[2]+(shape['delays_s'][-1] if shape else 0)
                self.profile=dict(id=cid,kind=kind,axis=axis,start=start,target=target,
                                  speed=speed,accel=accel,shape=shape,began=self.now,duration=duration)
                self.manual_brake_release=False
                if kind=='HOME':self.refs[axis]=False
                self.state='HOMING' if kind=='HOME' else 'MOVING'
                self.status(cid,'ACCEPTED');self.status(cid,'EXECUTING')
            elif kind=='JOG':
                axis=m.get('axis');direction=m.get('direction')
                if axis not in ('lateral','hoist') or type(direction) is not int or direction not in (-1,1):raise ValueError('Invalid JOG')
                if self.faults or self.fault_source or not all(self.refs.values()):raise ValueError('Fault or unreferenced')
                if self.state not in ('IDLE','JOGGING'):raise ValueError('Busy')
                if self.jog and (axis,direction)!=self.jog[:2]:raise ValueError('STOP before reversing/changing axis')
                speed=number(m.get('speed_mps'));lease=number(m.get('lease_ms'))/1000
                if not 0<speed<=self.c['max_speed_mps'][axis] or not 0<lease<=self.c['jog_lease_s']:raise ValueError('JOG limit')
                self.jog=(axis,direction,speed);self.jog_expiry=self.now+lease
                self.manual_brake_release=False
                self.state='JOGGING';self.status(cid,'ACCEPTED')
            else:raise ValueError('Unsupported command')
        except (ValueError,TypeError,KeyError) as err:
            self.status(cid,'REJECTED',str(err))

    @staticmethod
    def approach(v,target,change):
        return min(target,v+change) if v<target else max(target,v-change)

    def _check_connection_loss(self):
        if self.connection_loss_fault_enabled:
            # The power-cut input models a stop path outside the ESP32.
            for since, fault in ((self.radio_lost_at, 'LINK_TIMEOUT'), (self.power_lost_at, 'ESP32_POWER_LOSS')):
                if since is not None and self.now >= since + SIM_CONNECTION_LOSS_S and fault not in self.faults:
                    self._interrupt(fault)
        if (self.power_lost_at is None and self.session and self.now-self.last_active >= self.c['link_timeout_s']
                and 'LINK_TIMEOUT' not in self.faults):
            self._interrupt('LINK_TIMEOUT')

    def advance(self,now):
        if now<self.now:return
        while self.now+1e-9<now:
            dt=min(.02,now-self.now);self.now+=dt
            self._check_connection_loss()
            if self.power_lost_at is None and self.jog_expiry is not None and self.now>=self.jog_expiry:
                self._interrupt('JOG_EXPIRED')
            old_vs=self.vs
            if self.profile:
                p=self.profile;elapsed=self.now-p['began']
                x,v,_=shaped_reference(elapsed,p['target']-p['start'],p['speed'],p['accel'],p['shape'])
                if p['axis']=='lateral':self.s=p['start']+x;self.vs=v;self.vh=0.
                else:self.h=p['start']+x;self.vh=v;self.vs=0.
                if elapsed>=p['duration']:
                    self.vs=self.vh=0.;self.state='IDLE';self.profile=None
                    if p['kind']=='HOME':self.refs[p['axis']]=True
                    self.status(p['id'],'COMPLETED')
            elif self.jog:
                axis,direction,speed=self.jog
                vs_target=direction*speed if axis=='lateral' else 0.
                vh_target=direction*speed if axis=='hoist' else 0.
                self.vs=self.approach(self.vs,vs_target,self.c['acceleration_mps2']['lateral']*dt)
                self.vh=self.approach(self.vh,vh_target,self.c['acceleration_mps2']['hoist']*dt)
                reserve=speed*self.c['link_timeout_s']+speed*speed/(2*self.c['acceleration_mps2'][axis])+self.c['position_uncertainty_m']
                ahead=[self.s,self.h];ahead[0 if axis=='lateral' else 1]+=direction*reserve
                if not route_clear([[self.s,self.h],ahead],self.c)[0]:self._interrupt('LIMIT_OR_CLEARANCE')
                self.s+=self.vs*dt;self.h+=self.vh*dt
            elif self.state=='STOPPING':
                self.vs=self.approach(self.vs,0.,self.c['acceleration_mps2']['lateral']*dt)
                self.vh=self.approach(self.vh,0.,self.c['acceleration_mps2']['hoist']*dt)
                self.s+=self.vs*dt;self.h+=self.vh*dt
                if abs(self.vs)+abs(self.vh)<1e-7:
                    self.state='FAULT' if self.faults else 'IDLE'
                    if self.stop_id:self.status(self.stop_id,'COMPLETED');self.stop_id=None
            # Illustrative variable-length, nonlinear point-pendulum update.
            length=max(.1,self.c['rail_height_m']-self.h);wn=math.sqrt(9.81/length)
            acc_s=(self.vs-old_vs)/dt
            theta_dd=(-2*self.c['design_damping_ratio']*wn+2*self.vh/length)*self.omega \
                     -9.81/length*math.sin(self.theta)-acc_s/length*math.cos(self.theta)
            self.omega+=theta_dd*dt;self.theta+=self.omega*dt
            if self.now-self.last_telemetry>=.1:
                self.telemetry();self.last_telemetry=self.now


class SimulationTransport:
    def __init__(self,cfg,now=0.):
        self.device=SimulatedDevice(cfg,now);self.closed=False

    @property
    def paused(self):
        return self.device.radio_lost_at is not None

    @paused.setter
    def paused(self, paused):
        if paused != self.paused:
            self.device.radio_lost_at = self.device.now if paused else None

    def set_power_loss(self, active, now):
        self.device.advance(now)
        if active and self.device.power_lost_at is None:
            self.device.power_lost_at = self.device.now
        elif not active and self.device.power_lost_at is not None:
            self.device.power_lost_at = None
            self.device.last_active = self.device.now

    @property
    def _link_available(self):
        return not self.paused and self.device.power_lost_at is None

    def send(self,message,now):
        if self.closed:raise OSError('Simulation is closed')
        self.device.advance(now)
        if self._link_available:self.device.receive(dict(message),now)

    def poll(self,now):
        if self.closed:return []
        self.device.advance(now)
        out=list(self.device.outbox);self.device.outbox.clear()
        return out if self._link_available else []

    def close(self):
        self.closed=True
