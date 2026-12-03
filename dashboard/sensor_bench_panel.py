"""Live encoder and HX711 bench controls and calibration."""

from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
import math
from statistics import mean
import time
import tkinter as tk
from tkinter import ttk
import uuid

from sensor_measurements import (
    CAPTURE_SAMPLES, HOIST_COUNTS_PER_M, HOIST_TRIAL_COUNTS, HOIST_TRIAL_DISTANCE_M, LATERAL_WHEEL_MM_PER_COUNT,
    LateralTravelCalibration, LoadCellCalibration, hoist_distance_m, load_hx711_scale, load_lateral_scale,
    save_hx711_scale, save_lateral_scale,
)

ENCODERS = (
    ('L', 'Lateral', 'J7 IOC / IOD', 'lateral'),
    ('H', 'Hoist', 'J7 IOA / IOB', 'hoist'),
)
WIRELESS_ENCODER_AXES = {'vertical': ('H', 'hoist'), 'lateral': ('L', 'lateral')}
HOIST_RATIOS = {'107 : 20': (107, 20), '20 : 107': (20, 107)}
UNCONFIRMED_HOIST_RATIO = 'Confirm direction'
LATERAL_ENCODER_FIELDS = (
    'lateral_count', 'lateral_a', 'lateral_b', 'lateral_counts_per_s', 'lateral_counts_per_rev', 'lateral_rpm',
)
HOIST_ENCODER_FIELDS = (
    'hoist_count', 'hoist_a', 'hoist_b', 'hoist_counts_per_s', 'hoist_counts_per_rev', 'hoist_rpm',
)
HOIST_GEOMETRY_FIELDS = (
    'hoist_pulley_diameter_mm', 'hoist_encoder_turns', 'hoist_pulley_turns',
    'hoist_counts_per_pulley_rev', 'hoist_mm_per_count', 'hoist_rope_travel_mm',
)
SAMPLE_FIELDS = (
    'run_id', 'event', 'transport', 'device_us',
    *LATERAL_ENCODER_FIELDS, *HOIST_ENCODER_FIELDS,
    'load_status', 'raw_count', 'tare_count', 'counts_per_kg', 'mass_kg', 'expected_kg', 'error_kg',
    'sample_count', 'span_counts', *HOIST_GEOMETRY_FIELDS,
)
WIRELESS_ENCODER_SAMPLE_FIELDS = ('run_id', 'event', 'transport', 'received_us', 'encoder_status')
VERTICAL_ENCODER_FIELDS = (
    *WIRELESS_ENCODER_SAMPLE_FIELDS, 'hoist_raw_count', 'hoist_count', 'hoist_a', 'hoist_b',
    'hoist_distance_m', 'hoist_counts_per_m',
)
LATERAL_TRAVEL_FIELDS = (
    'lateral_distance_m', 'lateral_speed_mps', 'lateral_counts_per_m', 'lateral_reference_m', 'lateral_error_m',
)
WIRELESS_LATERAL_ENCODER_FIELDS = (
    *WIRELESS_ENCODER_SAMPLE_FIELDS, 'lateral_raw_count', *LATERAL_ENCODER_FIELDS, *LATERAL_TRAVEL_FIELDS,
)
MONITOR_FIELDS = (
    *VERTICAL_ENCODER_FIELDS, 'device_us', 'load_status', 'raw_count', 'tare_count', 'counts_per_kg', 'mass_kg',
    'expected_kg', 'error_kg', 'sample_count', 'span_counts', 'lateral_received_us', 'lateral_status',
    'lateral_raw_count', *LATERAL_ENCODER_FIELDS, *LATERAL_TRAVEL_FIELDS,
)
LOAD_STATUS = {
    'unverified': 'Verify HX711 DOUT to U4 GPA4 (pin 25) and start the HX711.',
    'waiting': 'Waiting for HX711 conversion.',
    'busy': 'HX711 paused while the outputs are active.',
    'ok': 'HX711 sample received.',
    'saturated': 'HX711 saturated. Check the bridge and load.',
    'io_error': 'Could not read GPA4 over I²C.',
    'data_low': 'DOUT stayed low after the read. Check the HX711 wiring.',
    'no_reply': 'Wireless sample missed. Waiting for the ESP32.',
}
WIRELESS_ENCODER_STATUS = {
    'ok': 'Live wireless sample.',
    'no_reply': 'Wireless sample missed. Waiting for the ESP32.',
    'unavailable': 'The selected ESP32 encoder counter is unavailable.',
    'out_of_range': 'The count exceeds the wireless range. Zero this encoder from Sensor bench over ESP32 USB.',
    'paused_brake': 'Lateral sampling paused during the brake release test.',
    'paused_load': 'Lateral sampling paused during load capture.',
    'reconnecting': 'Waiting for the lateral encoder to reply.',
}
CAPTURE_SECONDS = 6
LOAD_CAPTURE_STATES = ('ok', 'waiting', 'no_reply')


def hoist_pulley_scale(counts_per_encoder_rev: int, diameter_mm: float,
                      encoder_turns: int, pulley_turns: int) -> tuple[float, float]:
    """Return counts per pulley revolution and nominal rope mm per count."""
    if any(not math.isfinite(value) or value <= 0
           for value in (counts_per_encoder_rev, diameter_mm, encoder_turns, pulley_turns)):
        raise ValueError('Use positive counts/rev, pulley diameter and turn counts.')
    counts_per_turn = counts_per_encoder_rev * encoder_turns / pulley_turns
    if not math.isfinite(counts_per_turn) or counts_per_turn <= 0:
        raise ValueError('Encoder ratio is outside the usable numeric range.')
    mm_per_count = math.pi * diameter_mm / counts_per_turn
    if not math.isfinite(mm_per_count) or mm_per_count <= 0:
        raise ValueError('Pulley diameter is outside the usable numeric range.')
    return counts_per_turn, mm_per_count


@dataclass
class LoadCapture:
    action: str
    expected_kg: float | None
    deadline: float
    counts: list[int] = field(default_factory=list)
    missed_replies: int = 0


class SensorBenchPanel(ttk.Frame):
    def __init__(self, parent, send, *, calibration_path=None, lateral_calibration_path=None, view='usb'):
        monitor = view == 'monitor'
        super().__init__(parent, padding=0 if monitor else 18)
        self.send = send
        self.calibration_path = calibration_path
        self.lateral_calibration_path = lateral_calibration_path
        self.rows = deque(maxlen=100000)
        self.wireless_rows = {view: deque(maxlen=100000) for view in WIRELESS_ENCODER_AXES}
        self.port = None
        self.view = view
        self.ready = False
        self.capture = None
        self.calibration = LoadCellCalibration()
        self.previous = {}
        self.hoist_zeroed = False
        self.lateral_zeroed = False
        self.lateral_trial_ready = False
        self.lateral_dirty = False
        self.lateral_calibration = LateralTravelCalibration()
        self.raw_window = deque(maxlen=CAPTURE_SAMPLES)
        self.last_valid_load = None
        self.waiting_since = None
        self.load_quality = 'unverified'
        self.link = tk.StringVar(value=self.connection_prompt)
        self.status = tk.StringVar()
        self.heading = tk.StringVar(value='Load cell and encoder bench')
        heading_label = ttk.Label(self, textvariable=self.heading, style='Header.TLabel')
        heading_label.grid(row=0, column=0, sticky='w')
        link_label = ttk.Label(self, textvariable=self.link, style='Muted.TLabel', wraplength=880)
        link_label.grid(row=1, column=0, sticky='w', pady=(4, 10))
        self.header_widgets = (heading_label, link_label)

        table = ttk.Frame(self)
        table.grid(row=2, column=0, sticky='w')
        for col, title in enumerate(('Encoder', 'A / B pins', 'A / B', 'Signed counts', 'Counts/s', 'Counts/rev', 'RPM', '')):
            ttk.Label(table, text=title, style='Header.TLabel').grid(row=0, column=col, sticky='w', padx=(0, 22), pady=4)
        self.encoder_values = {}
        self.encoder_cpr = {}
        self.encoder_zero = {}
        for row, (axis, name, pins, _) in enumerate(ENCODERS, start=1):
            ttk.Label(table, text=name).grid(row=row, column=0, sticky='w')
            ttk.Label(table, text=pins).grid(row=row, column=1, sticky='w')
            values = self.encoder_values[axis] = [tk.StringVar(value='—') for _ in range(4)]
            for col, value in zip((2, 3, 4, 6), values):
                ttk.Label(table, textvariable=value, width=12).grid(row=row, column=col, sticky='w')
            cpr = self.encoder_cpr[axis] = tk.StringVar()
            ttk.Entry(table, width=10, textvariable=cpr).grid(row=row, column=5, sticky='w')
            zero = self.encoder_zero[axis] = ttk.Button(table, text='Zero', command=lambda a=axis: send('zero', a))
            zero.grid(row=row, column=7, sticky='w', pady=2)
        self.encoder_rows = {axis: tuple(table.grid_slaves(row=row))
                             for row, (axis, _, _, _) in enumerate(ENCODERS, start=1)}
        encoder_hint = ttk.Label(self, text='Mark the shaft, zero it, turn one revolution and turn back to the mark.',
                                 style='Muted.TLabel')
        encoder_hint.grid(row=3, column=0, sticky='w', pady=(4, 10))

        pulley = ttk.Frame(self)
        pulley.grid(row=4, column=0, sticky='w')
        ttk.Label(pulley, text='Hoist pulley', style='Header.TLabel').pack(side='left', padx=(0, 14))
        ttk.Label(pulley, text='Diameter (mm)').pack(side='left', padx=(0, 5))
        self.hoist_diameter = tk.StringVar(value='50')
        ttk.Entry(pulley, width=7, textvariable=self.hoist_diameter).pack(side='left', padx=(0, 14))
        ttk.Label(pulley, text='Encoder : pulley turns').pack(side='left', padx=(0, 5))
        self.hoist_ratio = tk.StringVar(value=UNCONFIRMED_HOIST_RATIO)
        ttk.Combobox(pulley, textvariable=self.hoist_ratio, width=19, state='readonly',
                     values=(UNCONFIRMED_HOIST_RATIO, *HOIST_RATIOS)).pack(side='left')
        self.hoist_travel = tk.StringVar()
        travel_label = ttk.Label(self, textvariable=self.hoist_travel, style='Muted.TLabel', wraplength=880)
        travel_label.grid(row=5, column=0, sticky='w', pady=(4, 12))
        self.encoder_widgets = (table, encoder_hint)
        self.hoist_widgets = (pulley, travel_label)
        for setting in (self.hoist_diameter, self.hoist_ratio, self.encoder_cpr['H']):
            setting.trace_add('write', lambda *_: self._render_hoist_travel())
        self._render_hoist_travel()

        self.vertical_panel = ttk.Frame(self)
        self.vertical_panel.grid(row=2, column=0, sticky='w', pady=(0, 10))
        self.hoist_distance = tk.StringVar(value='—')
        self.build_vertical_panel()
        self.vertical_panel.grid_remove()

        self.build_lateral_travel_panel()
        self.encoder_quality = tk.StringVar()
        self.encoder_caption = ttk.Label(self, textvariable=self.encoder_quality, wraplength=880)
        self.encoder_caption.grid(row=5, column=0, sticky='w', pady=(0, 8))
        self.encoder_caption.grid_remove()
        load_heading = ttk.Label(self, text='Load cell · HX711 Channel A', style='Header.TLabel')
        load_heading.grid(row=6, column=0, sticky='w')
        wiring = self.load_wiring = ttk.Frame(self)
        wiring.grid(row=7, column=0, sticky='w', pady=(4, 4))
        self.monitor_zero = {}
        if monitor:
            for axis, name in (('H', 'hoist'), ('L', 'lateral')):
                zero = ttk.Button(wiring, text=f'Zero {name}', command=lambda a=axis: send('zero', a))
                zero.pack(side='left', padx=(0, 8))
                self.monitor_zero[axis] = zero
        self.load_confirmed = tk.BooleanVar(value=False)
        self.load_check = ttk.Checkbutton(wiring, text='DOUT → U4 GPA4 (pin 25) verified',
                                         variable=self.load_confirmed, command=self.update_controls)
        self.load_check.pack(side='left', padx=(0, 12))
        self.load_start = ttk.Button(wiring, text='Start HX711', command=lambda: send('load'))
        self.load_start.pack(side='left')
        self.load_text = tk.StringVar(value='—')
        load_readout = ttk.Label(self, textvariable=self.load_text, wraplength=880)
        load_readout.grid(row=8, column=0, sticky='w', pady=(4, 6))

        calibration = ttk.Frame(self)
        calibration.grid(row=9, column=0, sticky='w')
        self.tare = ttk.Button(wiring if monitor else calibration, text='Tare empty',
                               command=lambda: self.start_capture('tare'))
        self.tare.pack(side='left', padx=(8, 0) if monitor else (0, 14))
        ttk.Label(calibration, text='Known mass (kg)').pack(side='left', padx=(0, 6))
        self.reference = tk.StringVar()
        ttk.Entry(calibration, textvariable=self.reference, width=9).pack(side='left', padx=(0, 8))
        self.calibrate = ttk.Button(calibration, text='Add known mass', command=lambda:self.start_capture('calibration'))
        self.calibrate.pack(side='left', padx=(0, 8))
        self.verify = ttk.Button(calibration, text='Check known mass', command=lambda:self.start_capture('check'))
        self.verify.pack(side='left', padx=(0, 8))
        self.save_calibration_button = ttk.Button(calibration, text='Save calibration', command=self.save_calibration)
        self.save_calibration_button.pack(side='left')
        self.load_widgets = (load_heading, load_readout, calibration)
        ttk.Label(self, textvariable=self.status, wraplength=880).grid(
            row=10, column=0, sticky='w', pady=(0, 0) if monitor else (9, 0))
        self.set_view(view)
        self.update_controls()

    def build_lateral_travel_panel(self):
        panel = self.lateral_travel_panel = ttk.Frame(self)
        panel.grid(row=4, column=0, sticky='w', pady=(0, 8))
        ttk.Label(panel, text='Lateral encoder', style='Header.TLabel').grid(row=0, column=0, sticky='w', padx=(0, 12))
        self.lateral_readout = tk.StringVar(value='Travel — m   |   Speed — m/s')
        ttk.Label(panel, textvariable=self.lateral_readout).grid(row=0, column=1, sticky='w', padx=(0, 12))
        self.lateral_quality = tk.StringVar()
        ttk.Label(panel, textvariable=self.lateral_quality, style='Muted.TLabel', wraplength=680).grid(
            row=0, column=2, sticky='w')

        controls = ttk.Frame(panel)
        controls.grid(row=1, column=0, columnspan=3, sticky='w', pady=(6, 0))
        ttk.Label(controls, text='Reference travel (m)').pack(side='left', padx=(0, 6))
        self.lateral_reference = tk.StringVar()
        ttk.Entry(controls, textvariable=self.lateral_reference, width=8).pack(side='left', padx=(0, 8))
        self.lateral_add = ttk.Button(controls, text='Add distance trial',
                                      command=lambda: self.request_lateral_capture('lateral_trial'))
        self.lateral_add.pack(side='left', padx=(0, 8))
        self.lateral_verify = ttk.Button(controls, text='Check distance',
                                         command=lambda: self.request_lateral_capture('lateral_check'))
        self.lateral_verify.pack(side='left', padx=(0, 8))
        self.lateral_save = ttk.Button(controls, text='Save lateral calibration', command=self.save_lateral_calibration)
        self.lateral_save.pack(side='left')
        instructions = ttk.Label(
            panel, text='Mark a measured 1 or 2 m path. Click Zero at the start and capture at the far mark.',
            style='Muted.TLabel', wraplength=850)
        instructions.grid(row=2, column=0, columnspan=3, sticky='w', pady=(5, 0))
        self.lateral_travel_panel.grid_remove()

    def build_vertical_panel(self):
        panel = self.vertical_panel
        for col, title in enumerate(('Encoder', 'A / B pins', 'A / B', 'Signed counts', 'Distance from zero (m)')):
            ttk.Label(panel, text=title, style='Header.TLabel').grid(row=0, column=col, sticky='w', padx=(0, 22), pady=4)
        ttk.Label(panel, text='Hoist').grid(row=1, column=0, sticky='w')
        ttk.Label(panel, text='J7 IOA / IOB').grid(row=1, column=1, sticky='w')
        for col, value in enumerate((*self.encoder_values['H'][:2], self.hoist_distance), start=2):
            ttk.Label(panel, textvariable=value, width=12).grid(row=1, column=col, sticky='w')
        self.vertical_zero = ttk.Button(panel, text='Zero', command=lambda: self.send('zero', 'H'))
        self.vertical_zero.grid(row=1, column=5, sticky='w', pady=2)
        ttk.Label(panel, text=(f'{HOIST_COUNTS_PER_M:,.2f} counts/m from {len(HOIST_TRIAL_COUNTS)} '
                               f'trials of {HOIST_TRIAL_DISTANCE_M:.2f} m. Click Zero at the start position.'),
                  style='Muted.TLabel').grid(row=2, column=0, columnspan=6, sticky='w', pady=(4, 14))

    @property
    def connection_prompt(self):
        board = 'ESP32' if self.view == 'usb' else 'STM32'
        return f'Select the {board} USB port and connect.'

    def set_view(self, view):
        self.view = view
        self.heading.set({'usb': 'Load cell and encoder bench', 'load': 'Wireless load cell bench',
                          'vertical': 'Vertical encoder bench', 'lateral': 'Lateral encoder bench',
                          'monitor': 'Wireless sensors'}[view])
        self.link.set(self.connection_prompt)
        groups = (
            (self.header_widgets, view != 'monitor'),
            (self.encoder_widgets, view in ('usb', 'lateral')),
            (self.encoder_rows['L'], view in ('usb', 'lateral')),
            (self.encoder_rows['H'], view == 'usb'),
            (self.hoist_widgets, view == 'usb'),
            ((self.vertical_panel, self.encoder_caption), view == 'vertical'),
            ((self.lateral_travel_panel,), view == 'lateral'),
            ((self.load_wiring,), view in ('usb', 'load', 'monitor')),
            (self.load_widgets, view in ('usb', 'load')),
        )
        for widgets, visible in groups:
            for widget in widgets:
                if visible:
                    widget.grid()
                else:
                    widget.grid_remove()

    def connect(self, port):
        self.reset()
        self.port = port
        self.run_id = uuid.uuid4().hex[:8]
        self.link.set(f'ESP32 {port} · Live USB samples' if self.view == 'usb' else f'STM32 {port} · ESP32 via nRF24')

    def reset(self):
        self.port = None
        self.capture = None
        self.previous.clear()
        self.hoist_zeroed = False
        self.hoist_distance.set('—')
        self.encoder_quality.set('')
        self._render_hoist_travel()
        self.load_confirmed.set(False)
        self.reset_load()
        self.reset_lateral()
        for values in self.encoder_values.values():
            for value in values:
                value.set('—')

    def reset_load(self):
        scale = None
        notice = ''
        if self.calibration_path is not None:
            try:
                scale = load_hx711_scale(self.calibration_path)
            except (OSError, ValueError) as err:
                notice = f'Could not read the saved HX711 calibration. {err}'
        self.calibration = LoadCellCalibration(scale)
        self.raw_window.clear()
        self.capture = None
        self.last_valid_load = None
        self.waiting_since = None
        self.load_quality = 'unverified'
        self.status.set(notice)
        self.load_text.set(LOAD_STATUS[self.load_quality])

    def reset_lateral(self):
        scale = None
        if self.lateral_calibration_path is not None:
            try:
                scale = load_lateral_scale(self.lateral_calibration_path)
            except (OSError, ValueError) as err:
                if self.view in ('lateral', 'monitor'):
                    self.status.set(f'Could not read the saved lateral calibration. {err}')
        self.lateral_calibration = LateralTravelCalibration(scale)
        self.lateral_zeroed = False
        self.lateral_trial_ready = False
        self.lateral_dirty = False
        self.lateral_quality.set('')
        self._render_lateral_readout(None, None)

    def update_controls(self, ready=None):
        if ready is not None:
            self.ready = ready
        for axis, button in self.encoder_zero.items():
            button.state(['!disabled' if self.ready and axis in self.previous else 'disabled'])
        for axis, button in self.monitor_zero.items():
            button.state(['!disabled' if self.ready and axis in self.previous else 'disabled'])
        vertical_ready = self.ready and self.view == 'vertical'
        self.vertical_zero.state(['!disabled' if vertical_ready and 'H' in self.previous else 'disabled'])
        lateral_ready = self.ready and 'L' in self.previous
        can_record = lateral_ready and self.view == 'lateral' and self.lateral_trial_ready
        self.lateral_add.state(['!disabled' if can_record else 'disabled'])
        self.lateral_verify.state(['!disabled' if can_record else 'disabled'])
        can_save_lateral = self.ready and self.lateral_calibration_path is not None and self.lateral_dirty
        self.lateral_save.state(['!disabled' if can_save_lateral else 'disabled'])
        load_ready = self.ready and self.view in ('usb', 'load', 'monitor')
        self.load_check.state(['!disabled' if load_ready and not self.capture else 'disabled'])
        start_allowed = load_ready and self.load_confirmed.get() and not self.capture
        self.load_start.state(['!disabled' if start_allowed else 'disabled'])
        fresh = self.last_valid_load is not None and time.monotonic()-self.last_valid_load < 1
        can_capture = load_ready and fresh and self.load_quality in LOAD_CAPTURE_STATES and not self.capture
        self.tare.state(['!disabled' if can_capture else 'disabled'])
        self.calibrate.state(['!disabled' if can_capture and self.calibration.offset is not None else 'disabled'])
        can_check = can_capture and self.calibration.scale is not None and self.calibration.offset is not None
        self.verify.state(['!disabled' if can_check else 'disabled'])
        can_save = (load_ready and not self.capture and self.calibration_path is not None
                    and self.calibration.mass_levels >= 2)
        self.save_calibration_button.state(['!disabled' if can_save else 'disabled'])

    def start_capture(self, action):
        self.update_controls()
        button = {'tare': self.tare, 'calibration': self.calibrate, 'check': self.verify}[action]
        if button.instate(['disabled']):
            return
        expected = None
        if action!='tare':
            try:
                expected = float(self.reference.get())
                if not math.isfinite(expected) or expected < 0 or (expected == 0 and action=='calibration'):
                    raise ValueError
            except ValueError:
                self.status.set('Enter a positive reference mass in kg.' if action=='calibration' else
                                'Enter the known mass in kg (zero is allowed for the unloaded check).')
                return
        self.capture = LoadCapture(action, expected, time.monotonic() + CAPTURE_SECONDS)
        self.status.set(f'Hold the load still. Collecting {CAPTURE_SAMPLES} valid conversions…')
        self.update_controls()

    def save_calibration(self):
        if self.save_calibration_button.instate(['disabled']):
            return
        try:
            save_hx711_scale(self.calibration_path, self.calibration)
        except (OSError, ValueError) as err:
            self.status.set(f'Could not save the HX711 calibration. {err}')
            return
        scale = self.calibration.scale
        self._append(event='save_calibration', tare_count=self.calibration.offset, counts_per_kg=scale)
        self.status.set(f'Saved {scale:.3f} counts/kg. Tare the unloaded cell after reconnecting.')

    def request_lateral_capture(self, action):
        self.update_controls()
        button = self.lateral_add if action == 'lateral_trial' else self.lateral_verify
        if button.instate(['disabled']):
            return
        try:
            reference = float(self.lateral_reference.get())
            if not math.isfinite(reference) or reference <= 0:
                raise ValueError
        except ValueError:
            self.status.set('Enter the measured travel in metres.')
            return
        self.send(action, reference)

    def finish_lateral_capture(self, sample, action, reference):
        if not self.lateral_trial_ready:
            return
        if sample.encoder is None:
            self.status.set(f'Hold at the end mark and retry. {WIRELESS_ENCODER_STATUS[sample.status]}')
            return
        counts = sample.encoder.count
        error = None
        if action == 'lateral_trial':
            try:
                self.lateral_calibration.add_trial(reference, counts)
            except ValueError as err:
                self.status.set(str(err))
                return
            self.lateral_dirty = True
        distance = self.lateral_calibration.metres(counts)
        if action == 'lateral_check':
            if distance is None:
                self.status.set('The check is outside the usable distance range.')
                return
            error = abs(distance) - reference
            self.status.set(f'Reference {reference:g} m · measured {abs(distance):.3f} m · error {error:+.3f} m.')
        else:
            total = len(self.lateral_calibration.trials)
            self.status.set(f'Trial {total} · {reference:g} m · {counts:+,} counts · '
                            f'fit {self.lateral_calibration.scale:+,.2f} counts/m.')
        self.lateral_trial_ready = False
        self._append(event=action, received_us=sample.received_us, encoder_status=sample.status,
                     lateral_count=counts, lateral_raw_count=sample.raw_count, lateral_reference_m=reference,
                     lateral_counts_per_m=self.lateral_calibration.scale, lateral_error_m=error,
                     lateral_distance_m=distance)

    def save_lateral_calibration(self):
        if self.lateral_save.instate(['disabled']):
            return
        try:
            save_lateral_scale(self.lateral_calibration_path, self.lateral_calibration)
        except (OSError, ValueError) as err:
            self.status.set(f'Could not save the lateral calibration. {err}')
            return
        self.lateral_dirty = False
        scale = self.lateral_calibration.scale
        self._append(event='save_lateral_calibration', lateral_counts_per_m=scale)
        self.status.set(f'Saved {scale:+,.2f} counts/m for Wireless dashboard. Set zero at the start of each run.')
        self.update_controls()

    def _append(self, **fields):
        rows = self.wireless_rows.get(self.view, self.rows)
        rows.append(dict(time=datetime.now().astimezone().isoformat(timespec='milliseconds'),
                         port=self.port, run_id=self.run_id, transport='USB' if self.view == 'usb' else 'nRF24',
                         **fields))

    def zeroed(self, axis):
        self.previous.pop(axis, None)
        if axis=='H':
            self.hoist_zeroed = True
            if self.view in ('vertical', 'monitor'):
                self.encoder_values['H'][1].set('0')
                self.hoist_distance.set('0.000')
            else:
                self._render_hoist_travel()
        elif self.view in ('lateral', 'monitor'):
            self.lateral_zeroed = True
            self.lateral_trial_ready = True
            self.encoder_values['L'][1].set('0')
            self._render_lateral_readout(self.lateral_calibration.metres(0), None)
        if self.view in WIRELESS_ENCODER_AXES or self.view == 'monitor':
            name = 'Hoist' if axis == 'H' else 'Lateral'
            follow_up = ' Move to the end mark to capture a trial.' if self.view == 'lateral' else ''
            self.status.set(f'{name} zero set.{follow_up}')
        self._append(event='zero_lateral' if axis=='L' else 'zero_hoist')

    def counts_per_rev(self, axis):
        text = self.encoder_cpr[axis].get().strip()
        if len(text)<=9 and text.isascii() and text.isdecimal():
            return int(text) or None
        return None

    def _render_hoist_travel(self):
        try:
            diameter = float(self.hoist_diameter.get())
            if not math.isfinite(diameter) or diameter <= 0:
                raise ValueError
        except ValueError:
            self.hoist_travel.set('Enter the effective pulley diameter in mm.')
            return {}

        fields = dict(hoist_pulley_diameter_mm=diameter)
        cpr = self.counts_per_rev('H')
        turns = HOIST_RATIOS.get(self.hoist_ratio.get())
        if turns:
            fields.update(hoist_encoder_turns=turns[0], hoist_pulley_turns=turns[1])
        if cpr is None:
            self.hoist_travel.set('Enter measured Hoist counts/rev to calculate rope travel.')
            return fields
        if turns is None:
            estimates = ' or '.join(f'{cpr * (e / p):,.0f} counts ({label})'
                                    for label, (e, p) in HOIST_RATIOS.items())
            self.hoist_travel.set(
                f'One pulley turn should give about {estimates}. Select the ratio that matches.')
            return fields

        try:
            counts, scale = hoist_pulley_scale(cpr, diameter, *turns)
        except ValueError as err:
            self.hoist_travel.set(str(err))
            return fields
        fields.update(hoist_counts_per_pulley_rev=counts, hoist_mm_per_count=scale)
        if self.hoist_zeroed and 'H' in self.previous:
            travel = self.previous['H'][1] * scale
            if math.isfinite(travel):
                fields['hoist_rope_travel_mm'] = travel
                self.hoist_travel.set(f'Nominal rope travel from zero {travel:+.3f} mm · {scale:.5g} mm/count')
                return fields
        instruction = 'Waiting for Hoist count.' if self.hoist_zeroed else 'Zero Hoist to show relative travel.'
        self.hoist_travel.set(f'{scale:.5g} mm/count · about {counts:,.0f} counts per pulley turn. {instruction}')
        return fields

    def _render_encoder(self, axis, key, reading, device_us, *, show_speed=True):
        display = self.encoder_values[axis]
        if reading is None:
            self.previous.pop(axis, None)
            for value in display:
                value.set('—')
            return {}
        previous = self.previous.get(axis)
        self.previous[axis] = (device_us, reading.count)
        display[0].set(f'{reading.a} / {reading.b}' if reading.a is not None and reading.b is not None else '—')
        display[1].set(str(reading.count))
        fields = {f'{key}_count': reading.count, f'{key}_a': reading.a, f'{key}_b': reading.b}
        if not show_speed:
            return fields
        cps = None
        if previous is not None:
            previous_us, count = previous
            if device_us > previous_us:
                cps = (reading.count-count) * 1000000 / (device_us-previous_us)
        cpr = self.counts_per_rev(axis)
        rpm = 60*cps/cpr if cpr and cps is not None else None
        display[2].set(f'{cps:.0f}' if cps is not None else '—')
        display[3].set(f'{rpm:.2f}' if rpm is not None else '—')
        fields.update({f'{key}_counts_per_s': cps, f'{key}_counts_per_rev': cpr, f'{key}_rpm': rpm})
        return fields

    def render_sample(self, sample, **encoders):
        now = time.monotonic()
        if self.view == 'usb':
            for axis, _, _, key in ENCODERS:
                encoders.update(self._render_encoder(axis, key, getattr(sample, key), sample.device_us))
            encoders.update(self._render_hoist_travel())
        self.load_quality = sample.load_status
        caption = LOAD_STATUS[sample.load_status]
        mass = None
        if sample.load_status == 'ok':
            self.last_valid_load = now
            self.raw_window.append(sample.raw_count)
            mass = self.calibration.mass(sample.raw_count)
            caption = f'Raw {sample.raw_count:+d} counts   |   Mass {mass:.4f} kg' if mass is not None else f'Raw {sample.raw_count:+d} counts   |   Mass —'
            caption += f'   |   Last {len(self.raw_window)} span {max(self.raw_window)-min(self.raw_window)} counts'
        elif sample.load_status not in LOAD_CAPTURE_STATES:
            self.raw_window.clear()
            self.last_valid_load = None
            if sample.load_status == 'saturated':
                caption += f' ({sample.raw_count:+d} counts)'
        if sample.load_status == 'waiting':
            if self.waiting_since is None:
                self.waiting_since = now
            elif now - self.waiting_since >= 1:
                caption = 'HX711 still waiting. Check power, common ground and DOUT to U4 pin 25.'
        else:
            self.waiting_since = None
        self.load_text.set(caption)
        self._append(event='sample', device_us=sample.device_us, load_status=sample.load_status, raw_count=sample.raw_count,
                     tare_count=self.calibration.offset, counts_per_kg=self.calibration.scale, mass_kg=mass, **encoders)
        if self.capture:
            self._update_capture(sample, now)
        self.update_controls()

    def render_wireless_encoder_sample(self, sample):
        self._append(event='sample', **self._wireless_encoder_fields(self.view, sample))
        self.update_controls()

    def render_monitor_sample(self, encoder, load, lateral):
        fields = self._wireless_encoder_fields('vertical', encoder)
        lateral_fields = self._wireless_encoder_fields('lateral', lateral)
        fields.update(lateral_received_us=lateral_fields.pop('received_us'),
                      lateral_status=lateral_fields.pop('encoder_status'), **lateral_fields)
        self.render_sample(load, **fields)
        mass = self.calibration.mass(load.raw_count) if load.load_status == 'ok' else None
        return fields['hoist_distance_m'], mass, fields['lateral_distance_m'], fields['lateral_speed_mps']

    def render_motion_sample(self, sample):
        fields = self._wireless_encoder_fields('lateral', sample)
        self._append(event='motion_sample', lateral_received_us=fields.pop('received_us'),
                     lateral_status=fields.pop('encoder_status'), **fields)
        return fields['lateral_distance_m'], fields['lateral_speed_mps']

    def _render_lateral_readout(self, distance, speed):
        travel = f'{distance:+.3f}' if distance is not None else '—'
        rate = f'{speed:+.3f}' if speed is not None else '—'
        self.lateral_readout.set(f'Travel {travel} m   |   Speed {rate} m/s')

    def _wireless_encoder_fields(self, view, sample):
        axis, key = WIRELESS_ENCODER_AXES[view]
        fields = self._render_encoder(axis, key, sample.encoder, sample.received_us, show_speed=axis != 'H')
        fields[f'{key}_raw_count'] = sample.raw_count
        caption = WIRELESS_ENCODER_STATUS[sample.status]
        if axis == 'H':
            distance = hoist_distance_m(sample.encoder.count) if sample.encoder and self.hoist_zeroed else None
            self.hoist_distance.set('—' if distance is None else f'{distance:.3f}')
            fields.update(hoist_distance_m=distance, hoist_counts_per_m=HOIST_COUNTS_PER_M)
            self.encoder_quality.set(caption)
        else:
            if sample.status == 'reconnecting':
                self.lateral_zeroed = False
                self.lateral_trial_ready = False
            distance = self.lateral_calibration.metres(sample.encoder.count) if sample.encoder and self.lateral_zeroed else None
            speed = self.lateral_calibration.metres(fields.get('lateral_counts_per_s'))
            scale = self.lateral_calibration.scale
            fields.update(lateral_distance_m=distance, lateral_speed_mps=speed, lateral_counts_per_m=scale)
            self._render_lateral_readout(distance, speed)
            if sample.status == 'ok':
                if self.lateral_calibration.using_wheel_estimate:
                    caption = f'Wheel estimate {LATERAL_WHEEL_MM_PER_COUNT:.6f} mm/count. Speed uses PC receipt times.'
                else:
                    saved = ' · unsaved' if self.lateral_dirty else ''
                    caption = f'{scale:+,.2f} counts/m{saved}. Speed uses PC receipt times.'
            self.lateral_quality.set(caption)
        return dict(fields, received_us=sample.received_us, encoder_status=sample.status)

    def _update_capture(self, sample, now):
        capture = self.capture
        quality = sample.load_status
        progress = f'{len(capture.counts)}/{CAPTURE_SAMPLES} valid conversions'
        if quality not in LOAD_CAPTURE_STATES:
            self.capture = None
            self.status.set(f'Capture stopped at {progress}. {LOAD_STATUS[quality]}')
            return
        if quality == 'no_reply':
            capture.missed_replies += 1
        if now >= capture.deadline:
            self.capture = None
            detail = (f' Missed {capture.missed_replies} wireless replies.' if capture.missed_replies
                      else ' Check that the HX711 is returning fresh readings.')
            self.status.set(f'Capture timed out at {progress}.{detail}')
            return
        if quality != 'ok':
            self.status.set(f'Hold the load still. {progress}. {LOAD_STATUS[quality]}')
            return
        capture.counts.append(sample.raw_count)
        if len(capture.counts) < CAPTURE_SAMPLES:
            self.status.set(f'Hold the load still. {len(capture.counts)}/{CAPTURE_SAMPLES} valid conversions.')
            return

        self.capture = None
        raw = mean(capture.counts)
        span = max(capture.counts) - min(capture.counts)
        try:
            if capture.action == 'tare':
                self.calibration.tare(capture.counts)
                scale = self.calibration.scale
                detail = 'Apply a known mass to calibrate.' if scale is None else f'Using {scale:.3f} counts/kg.'
                self.status.set(f'Tare set to {raw:.1f} counts. {detail}')
            elif capture.action == 'calibration':
                self.calibration.calibrate(capture.counts, capture.expected_kg)
                levels = self.calibration.mass_levels
                self.status.set(f'Reference {capture.expected_kg:g} kg · mean raw {raw:+,.1f} counts · span {span:,} counts. '
                                f'Fit {self.calibration.scale:,.3f} counts/kg from {levels} mass '
                                f'{"level" if levels == 1 else "levels"}.')
            else:
                measured = self.calibration.mass(raw)
                if measured is None or not math.isfinite(measured-capture.expected_kg):
                    raise ValueError('The calibrated reading is outside the usable numeric range.')
                error = measured - capture.expected_kg
                self.status.set(f'Reference {capture.expected_kg:g} kg · mean raw {raw:+,.1f} counts · '
                                f'measured {measured:.4f} kg · error {error:+.4f} kg.')
            mass = self.calibration.mass(raw)
            self._append(event=capture.action, device_us=sample.device_us, load_status='ok', raw_count=raw,
                         tare_count=self.calibration.offset, counts_per_kg=self.calibration.scale, mass_kg=mass,
                         expected_kg=capture.expected_kg, error_kg=mass-capture.expected_kg if capture.action=='check' else None,
                         sample_count=CAPTURE_SAMPLES, span_counts=span)
        except ValueError as err:
            self.status.set(str(err))
