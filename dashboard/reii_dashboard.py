"""REII crane dashboard. Start with START_DASHBOARD.bat."""
from argparse import ArgumentParser
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import csv
from datetime import datetime
import math
from pathlib import Path
from queue import Empty, SimpleQueue
import sys
from threading import Event
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from dashboard_core import DashboardClient, MEASUREMENTS, expanded_obstacles, load_config
from dashboard_transports import (LATERAL_DRIVE_DIRECTIONS, LATERAL_FIELDS, LATERAL_MOTOR_DURATION_MS, LATERAL_MOTOR_DUTY, LATERAL_MOTOR_RAMP_DUTY,
    LATERAL_SCOPE_HOLD_SECONDS, LATERAL_SCOPE_RAMP_MS,
    BRAKE_FAST_TEST_MS, BrakeReleaseInterrupted, SIM_CONNECTION_LOSS_S,
    LATERAL_WIRELESS_SCOPE_MS, WIRELESS_LATERAL_MOVE_LIMIT_M,
    LATERAL_OUTPUTS, LateralEnableMappingLost, LateralPwmBenchTransport, PwmBenchTransport,
    SensorBenchTransport, SerialTransport, SimulationTransport, VerticalBrakeReleaseUnavailable,
    WirelessBrakeBenchTransport, WirelessLateralEncoderBenchTransport, WirelessLateralPwmBenchTransport, WirelessLoadBenchTransport,
    WirelessMonitorTransport, WirelessVerticalEncoderBenchTransport, available_ports, connect_brake_bench)
from radio_bench.run_pwm_test import BENCH_CARRIER_HZ, FIELDS as PWM_FIELDS
from sensor_bench_panel import MONITOR_FIELDS, SAMPLE_FIELDS, VERTICAL_ENCODER_FIELDS, WIRELESS_LATERAL_ENCODER_FIELDS, SensorBenchPanel

ROOT=Path(__file__).resolve().parent
BG='#edf3f6';WHITE='#ffffff';INK='#183447';MUTED='#657c8b';TEAL='#087f83'
BLUE='#2365a3';ORANGE='#e68d35';RED='#b93540';BORDER='#d7e2e8'
PWM_OUTPUTS = (('u','J7 IO1','GPIO38'), ('v','J7 IO2','GPIO39'), ('w','J7 IO3','GPIO40'))
LATERAL_BENCH = 'USB lateral PWM bench'
WIRELESS_LATERAL_BENCH = 'Wireless lateral PWM bench'
LATERAL_MODES = (LATERAL_BENCH, WIRELESS_LATERAL_BENCH)
SENSOR_BENCH = 'Sensor bench'
WIRELESS_LOAD_BENCH = 'Wireless load cell bench'
VERTICAL_ENCODER_BENCH = 'Vertical encoder bench'
LATERAL_ENCODER_BENCH = 'Lateral encoder bench'
BRAKE_BENCH = 'Brake bench'
WIRELESS_BRAKE_BENCH = 'Wireless brake bench'
WIRELESS_MONITOR = 'Wireless dashboard'
BRAKE_MODES = (BRAKE_BENCH, WIRELESS_BRAKE_BENCH)
BRAKE_CONTROL_MODES = (*BRAKE_MODES, VERTICAL_ENCODER_BENCH, WIRELESS_MONITOR)
BRAKE_ISOLATION_TEXT = 'Both brake pads verified, driver signal leads unplugged, and brake and drive power off'
SENSOR_MODES = {
    SENSOR_BENCH: ('usb', SensorBenchTransport),
    WIRELESS_LOAD_BENCH: ('load', WirelessLoadBenchTransport),
    VERTICAL_ENCODER_BENCH: ('vertical', WirelessVerticalEncoderBenchTransport),
    LATERAL_ENCODER_BENCH: ('lateral', WirelessLateralEncoderBenchTransport),
}
WIRELESS_ENCODER_MODES = {
    VERTICAL_ENCODER_BENCH: VERTICAL_ENCODER_FIELDS,
    LATERAL_ENCODER_BENCH: WIRELESS_LATERAL_ENCODER_FIELDS,
}
BENCH_MODES = ('PWM bench', *LATERAL_MODES, *SENSOR_MODES, *BRAKE_MODES)
BENCH_REFRESH_TASKS = ('keep_brake_release', 'sample_sensors')
WIRELESS_MOTION_TASKS = ('enable_wireless_motion', 'disable_wireless_motion', 'run_wireless_motion', 'stop_wireless_motion')
WIRELESS_MOTION_UI_TIMEOUT_S = .25
WIRELESS_ENABLE_LABEL = 'Enable transmission-loss protection'
LATERAL_RUN_TASKS = ('run_lateral', 'run_lateral_motor', 'test_lateral_enable')
LATERAL_ENABLE_TASKS = ('test_lateral_enable', 'set_lateral_enable_low')
BRAKE_KEEP_INTERVAL_S = .025
SENSOR_SAMPLE_INTERVAL_S = .15
HOME_AXES = {'Both': 'both', 'Trolley': 'lateral', 'Hoist': 'hoist'}
DIRECTION_KEYS = {'Up': ('hoist', 1), 'Left': ('lateral', -1),
                  'Right': ('lateral', 1), 'Down': ('hoist', -1)}


class Dashboard:
    def __init__(self,root,cfg,*,calibration_path=ROOT/'hx711_calibration.json',
                 lateral_calibration_path=ROOT/'lateral_encoder_calibration.json',
                 start_wireless=False):
        self.root=root;self.cfg=cfg;self.client=DashboardClient(cfg)
        self.calibration_path = calibration_path
        self.lateral_calibration_path = lateral_calibration_path
        self.root.title('REII - Crane dashboard')
        width=min(1360,self.root.winfo_screenwidth()-50)
        height=min(880,self.root.winfo_screenheight()-75)
        self.root.geometry('{}x{}+20+20'.format(width,height));self.root.minsize(1050,675)
        self.root.configure(bg=BG);self.root.protocol('WM_DELETE_WINDOW',self.close)
        self.history=deque(maxlen=600);self.last_sample=-1;self.last_render=0.;self.last_signature=None;self.last_event=None
        self.held_key=None;self.mouse_jog=False;self.closing=False
        self.step_keys_down = set()
        self.bench_visible = False
        self.bench_mode = None
        self.bench = None
        self.bench_task = None
        self.bench_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='bench')
        self.close_after_bench = False
        self.bench_rows = []
        self.lateral_rows = []
        self.wireless_lateral_rows = []
        self.lateral_stop_requested = Event()
        self.lateral_enable_high_readback = Event()
        self.motion_samples = SimpleQueue()
        self.motion_status = tk.StringVar()
        self.last_motion_ui_tick = time.monotonic()
        self.saved_motion_selectors = None
        self.brake_activation_requested = Event()
        self.brake_confirmed = tk.BooleanVar(value=False)
        self.fast_brake_test = tk.BooleanVar(value=False)
        self.brake_result = tk.StringVar()
        self.bench_action_after_refresh = None
        self.sensor_sample_due = 0.
        self.brake_status = None
        self.brake_released = False
        self.brake_keep_due = 0.
        self.mode=tk.StringVar(value='Simulation');self.port=tk.StringVar(value='')
        self.move_mode=tk.StringVar(value='Planned route');self.s_target=tk.StringVar(value='2.70')
        self.home_axis = tk.StringVar(value='Both')
        self.h_target=tk.StringVar(value='0.45');self.s_speed=tk.StringVar(value='0.20');self.h_speed=tk.StringVar(value='0.15')
        self.manual_mode = tk.StringVar(value='jog')
        self.step_distance = tk.StringVar(value='0.10')
        self.connection_loss_armed = tk.BooleanVar(value=False)
        self.demo_power_loss = tk.BooleanVar(value=False)
        self.connection_loss_status = tk.StringVar()
        self.use_zvd=tk.BooleanVar(value=True);self.pause=tk.BooleanVar(value=False)
        self.status=tk.StringVar(value='Simulation starts automatically. HOME both axes, then MOVE.')
        self.state_line=tk.StringVar(value='Waiting for controller telemetry')
        self.badge=tk.StringVar(value='SIMULATION')
        self.styles();self.build();self.bind_keys()
        if start_wireless:
            self.mode.set(WIRELESS_MONITOR)
            self.show_bench(WIRELESS_MONITOR)
            self.status.set('Select the STM32 COM port and click Connect. For offline review, select Simulation and click Connect.')
            self.tick()
        else:
            self.root.after(100, self.connect)
            self.root.after(30, self.tick)

    def styles(self):
        style=ttk.Style(self.root);style.theme_use('clam')
        style.configure('.',font=('Segoe UI',10),background=WHITE,foreground=INK)
        style.configure('TFrame',background=WHITE)
        style.configure('TLabel',background=WHITE,foreground=INK)
        style.configure('Muted.TLabel',foreground=MUTED,font=('Segoe UI',9))
        style.configure('Title.TLabel',font=('Segoe UI',23,'bold'),background=BG)
        style.configure('Header.TLabel',font=('Segoe UI',11,'bold'))
        style.configure('TButton',padding=(9,6),background='#e9f0f4',bordercolor=BORDER)
        style.map('TButton',background=[('active','#dbe9ee')])
        style.configure('Primary.TButton',background=TEAL,foreground=WHITE,font=('Segoe UI',10,'bold'))
        style.map('Primary.TButton',background=[('active','#086a6e'),('disabled','#bccdd1')])
        style.configure('Stop.TButton',background=RED,foreground=WHITE,font=('Segoe UI',12,'bold'),padding=(10,7))
        style.map('Stop.TButton',background=[('disabled','#bccdd1'),('active','#922632')])
        style.configure('TNotebook',background=BG,borderwidth=0)
        style.configure('TNotebook.Tab',padding=(14,9),font=('Segoe UI',10))
        style.configure('Treeview',rowheight=27,font=('Segoe UI',9),fieldbackground=WHITE)
        style.configure('Treeview.Heading',font=('Segoe UI',9,'bold'),background='#e7eff4')

    def build(self):
        self.root.columnconfigure(0,weight=1);self.root.rowconfigure(3,weight=1)
        head=tk.Frame(self.root,bg=BG);head.grid(row=0,column=0,sticky='ew',padx=18,pady=(12,6))
        tk.Label(head,text='Crane dashboard',font=('Segoe UI',23,'bold'),bg=BG,fg=INK).pack(side='left')
        tk.Label(head,textvariable=self.badge,font=('Segoe UI',10,'bold'),bg='#dceff2',fg=TEAL,padx=14,pady=7).pack(side='right')

        bar=ttk.Frame(self.root,padding=(10,4));bar.grid(row=1,column=0,sticky='ew',padx=18,pady=4)
        ttk.Label(bar,text='Connection',style='Header.TLabel').pack(side='left',padx=(0,8))
        self.mode_box=ttk.Combobox(bar,textvariable=self.mode,
                                  values=['Simulation','USB serial',WIRELESS_MONITOR,*BENCH_MODES],
                                  state='readonly',width=21)
        self.mode_box.pack(side='left',padx=4)
        self.port_box=ttk.Combobox(bar,textvariable=self.port,width=11,postcommand=self.refresh_ports)
        self.port_box.pack(side='left',padx=4)
        self.ports_button=ttk.Button(bar,text='Ports',command=self.refresh_ports);self.ports_button.pack(side='left',padx=3)
        self.connect_button=ttk.Button(bar,text='Connect',command=self.connect);self.connect_button.pack(side='left',padx=3)
        self.disconnect_button=ttk.Button(bar,text='Disconnect',command=lambda:self.guard(self.disconnect))
        self.disconnect_button.pack(side='left',padx=3)
        self.export_button = ttk.Button(bar,text='Export CSV',command=self.export)
        self.export_button.pack(side='right',padx=(8,0))
        self.fault_button=ttk.Button(bar,text='Inject demo fault',command=self.demo_fault);self.fault_button.pack(side='right',padx=5)
        self.pause_check=ttk.Checkbutton(bar,text='Pause link',variable=self.pause,command=self.pause_link);self.pause_check.pack(side='right',padx=4)

        metrics=ttk.Frame(self.root,padding=8);metrics.grid(row=2,column=0,sticky='ew',padx=18,pady=5)
        self.metrics=metrics
        self.cards={}
        self.trolley_position_title = tk.StringVar(value='Trolley position')
        channels = [('Trolley position','s','m'),('Payload height','h','m'),
                    ('Hoist travel from zero','hoist_distance','m'),
                    ('Trolley velocity','speed_s','m/s'),('Hoist velocity','speed_h','m/s'),
                    ('Load','load','kg'),('Motor current','current','A')]
        for i,(name,key,unit) in enumerate(channels):
            metrics.columnconfigure(i,weight=1)
            card=ttk.Frame(metrics,padding=(12,2));card.grid(row=0,column=i,sticky='ew')
            title = ttk.Label(card,text=name,style='Muted.TLabel')
            if key == 's':
                title.configure(textvariable=self.trolley_position_title)
            title.pack(anchor='w')
            var=tk.StringVar(value='-- '+unit)
            label=ttk.Label(card,textvariable=var,font=('Segoe UI',18,'bold'));label.pack(anchor='w')
            quality=tk.StringVar(value='Waiting')
            ttk.Label(card,textvariable=quality,style='Muted.TLabel').pack(anchor='w')
            self.cards[key]=(var,label,unit,quality)
        state_label=ttk.Label(metrics,textvariable=self.state_line,style='Muted.TLabel')
        state_label.grid(row=1,column=0,columnspan=len(channels),sticky='w',padx=12,pady=(5,0))
        metrics.bind('<Configure>',lambda event:state_label.configure(wraplength=max(180,event.width-42)))
        self.build_main_brake_controls(metrics, len(channels))
        self.monitor_panel = SensorBenchPanel(
            metrics, self.sensor_command, calibration_path=self.calibration_path,
            lateral_calibration_path=self.lateral_calibration_path, view='monitor')
        self.monitor_panel.grid(row=5, column=0, columnspan=len(channels), sticky='w', padx=12, pady=(4, 0))
        self.monitor_panel.grid_remove()

        body=tk.Frame(self.root,bg=BG);body.grid(row=3,column=0,sticky='nsew',padx=18,pady=5)
        self.body=body
        body.columnconfigure(1,weight=1);body.rowconfigure(0,weight=1)
        self.build_movement_controls(body)
        body.bind('<Configure>', lambda event: self.layout_movement_controls(event.height))

        notebook=self.notebook=ttk.Notebook(body);notebook.grid(row=0,column=1,sticky='nsew')
        course=ttk.Frame(notebook);trend=ttk.Frame(notebook);commands=ttk.Frame(notebook);events=ttk.Frame(notebook)
        for frame,title in [(course,'Course view'),(trend,'Live trend'),(commands,'Commands'),(events,'Events')]:notebook.add(frame,text=title)
        for frame in [course,trend,commands,events]:frame.rowconfigure(0,weight=1);frame.columnconfigure(0,weight=1)
        self.canvas=tk.Canvas(course,bg=WHITE,highlightthickness=0);self.canvas.grid(row=0,column=0,sticky='nsew')
        self.canvas.bind('<Button-1>',lambda e:self.canvas.focus_set())
        self.trend=tk.Canvas(trend,bg=WHITE,highlightthickness=0);self.trend.grid(row=0,column=0,sticky='nsew')
        self.trend.bind('<Button-1>',lambda e:self.trend.focus_set())
        self.tree=ttk.Treeview(commands,columns=('id','kind','axis','status','detail'),show='headings')
        for name,width in [('id',52),('kind',90),('axis',75),('status',110),('detail',340)]:
            self.tree.heading(name,text=name.upper());self.tree.column(name,width=width,minwidth=40,stretch=name=='detail')
        self.tree.grid(row=0,column=0,sticky='nsew');scroll=ttk.Scrollbar(commands,orient='vertical',command=self.tree.yview);scroll.grid(row=0,column=1,sticky='ns');self.tree.configure(yscrollcommand=scroll.set)
        self.event_text=tk.Text(events,font=('Consolas',9),wrap='word',bg=WHITE,fg=INK,borderwidth=0,padx=10,pady=10,state='disabled')
        self.event_text.grid(row=0,column=0,sticky='nsew');es=ttk.Scrollbar(events,orient='vertical',command=self.event_text.yview);es.grid(row=0,column=1,sticky='ns');self.event_text.configure(yscrollcommand=es.set)
        footer=ttk.Frame(self.root,padding=(10,7));footer.grid(row=4,column=0,sticky='ew',padx=18,pady=(4,10));footer.columnconfigure(0,weight=1)
        footer_label=ttk.Label(footer,textvariable=self.status,font=('Segoe UI',9))
        footer_label.grid(row=0,column=0,sticky='w')
        footer.bind('<Configure>',lambda event:footer_label.configure(wraplength=max(180,event.width-24)))
        self.build_bench_panel()
        self.build_lateral_panel()
        self.build_brake_panel()
        self.sensor_panel = SensorBenchPanel(
            self.root, self.sensor_command, calibration_path=self.calibration_path,
            lateral_calibration_path=self.lateral_calibration_path)
        self.build_vertical_brake_controls()
        self.lateral_cpr_entry.configure(textvariable=self.sensor_panel.encoder_cpr['L'])

    def build_movement_controls(self, parent):
        controls = self.movement_controls = ttk.Frame(parent, padding=9)
        controls.grid(row=0, column=0, sticky='nsew', padx=(0, 10))
        controls.columnconfigure(0, weight=1)

        request = self.move_request = ttk.Frame(controls)
        request.grid(row=0, column=0, sticky='ew')
        request.columnconfigure(0, weight=1)
        request.columnconfigure(1, weight=1)
        ttk.Label(request, text='Move to position', style='Header.TLabel').grid(
            row=0, column=0, columnspan=2, sticky='w', pady=(0, 4))
        self.move_selector = ttk.Combobox(request, textvariable=self.move_mode,
                                          values=['Planned route', 'Trolley only', 'Hoist only'],
                                          state='readonly', width=28)
        self.move_selector.grid(row=1, column=0, columnspan=2, sticky='ew', pady=(0, 6))
        self.move_selector.bind('<<ComboboxSelected>>', lambda event: self.update_move_fields())
        fields = [('Trolley target (m)', self.s_target), ('Trolley speed (m/s)', self.s_speed),
                  ('Payload height (m)', self.h_target), ('Hoist speed (m/s)', self.h_speed)]
        self.move_entries = []
        for index, (label, variable) in enumerate(fields):
            row = 2 + (index // 2) * 2
            col = index % 2
            ttk.Label(request, text=label, style='Muted.TLabel').grid(row=row, column=col, sticky='w', padx=(0, 7))
            entry = ttk.Entry(request, textvariable=variable, width=15)
            entry.grid(row=row + 1, column=col, sticky='ew', padx=(0, 7), pady=(1, 2))
            self.move_entries.append(entry)
        self.zvd_check = ttk.Checkbutton(request, text='Lateral ZVD', variable=self.use_zvd)
        self.zvd_check.grid(row=6, column=0, sticky='w', pady=3)
        self.move_button = ttk.Button(request, text='MOVE', style='Primary.TButton',
                                      command=lambda: self.guard(self.move))
        self.move_button.grid(row=6, column=1, sticky='ew', padx=(0, 7), pady=3)

        manual = self.manual_controls = ttk.Frame(controls)
        manual.grid(row=1, column=0, sticky='new')
        manual.columnconfigure(1, weight=1)
        pad = ttk.Frame(manual)
        pad.grid(row=0, column=0, sticky='nw', pady=(2, 0))
        self.jog_buttons = []
        for key, row, column in (('Up', 0, 1), ('Left', 1, 0), ('Right', 1, 2), ('Down', 2, 1)):
            axis, direction = DIRECTION_KEYS[key]
            button = ttk.Button(pad, text=key.upper(), width=5,
                                command=lambda a=axis, d=direction: self.start_direction_step(a, d))
            button.grid(row=row, column=column, sticky='nsew', padx=2, pady=2)
            button.bind('<ButtonPress-1>', lambda event, a=axis, d=direction: self.mouse_start(a, d))
            button.bind('<Leave>', lambda event: self.end_jog())
            button.bind('<space>', self.key_press)
            self.jog_buttons.append(button)
        self.stop_button = ttk.Button(pad, text='STOP', width=5, style='Stop.TButton', command=self.stop)
        self.stop_button.grid(row=1, column=1, sticky='nsew', padx=2, pady=2)

        options = ttk.Frame(manual)
        options.grid(row=0, column=1, sticky='nw', padx=(8, 0), pady=(8, 0))
        self.manual_mode_buttons = []
        for column, (label, value) in enumerate((('Jog', 'jog'), ('Distance step', 'step'))):
            mode_button = ttk.Radiobutton(options, text=label, variable=self.manual_mode, value=value,
                                          command=self.change_manual_mode)
            mode_button.grid(row=0, column=column, sticky='w', padx=(0, 6))
            self.manual_mode_buttons.append(mode_button)
        ttk.Label(options, text='Step distance (m)', style='Muted.TLabel').grid(
            row=1, column=0, columnspan=2, sticky='w', pady=(6, 2))
        self.step_entry = ttk.Entry(options, textvariable=self.step_distance, width=9)
        self.step_entry.grid(row=2, column=0, columnspan=2, sticky='w')
        self.manual_hint = tk.StringVar()
        ttk.Label(options, textvariable=self.manual_hint, style='Muted.TLabel').grid(
            row=3, column=0, columnspan=2, sticky='w', pady=(5, 0))
        speeds = self.cfg['jog_speed_mps']
        ttk.Label(options, text=f"Trolley {speeds['lateral']:.2f} / Hoist {speeds['hoist']:.2f} m/s",
                  style='Muted.TLabel').grid(row=4, column=0, columnspan=2, sticky='w')
        self.update_manual_fields()

        utilities = ttk.Frame(manual)
        utilities.grid(row=1, column=0, columnspan=2, sticky='ew', pady=(3, 0))
        home = ttk.Frame(utilities)
        home.pack(side='left', padx=(0, 8))
        home.columnconfigure(1, weight=1)
        self.home_button = ttk.Button(home, text='HOME', command=lambda: self.guard(self.home))
        self.home_button.grid(row=0, column=0, sticky='ew')
        self.home_selector = ttk.Combobox(home, textvariable=self.home_axis, values=list(HOME_AXES),
                                          state='readonly', width=6)
        self.home_selector.grid(row=0, column=1, sticky='ew', padx=(4, 0))
        self.reset_button = ttk.Button(utilities, text='FAULT_RESET', command=lambda: self.guard(self.client.fault_reset))
        self.reset_button.pack(side='left')

    def layout_movement_controls(self, height):
        stacked_height = self.move_request.winfo_reqheight() + self.manual_controls.winfo_reqheight() + 18
        compact = self.bench_mode == WIRELESS_MONITOR or height < stacked_height
        column = 1 if compact else 0
        if self.manual_controls.grid_info().get('column') != column:
            self.manual_controls.grid_configure(row=0 if compact else 1, column=column,
                                                padx=(18, 0) if compact else 0)

    def build_bench_panel(self):
        panel = self.bench_panel = ttk.Frame(self.root, padding=22)
        panel.columnconfigure(0, weight=1)
        ttk.Label(panel, text='Hoist PWM bench', style='Header.TLabel').grid(row=0, column=0, sticky='w')
        self.bench_link = tk.StringVar(value='Select the STM32 CP210x port and connect.')
        ttk.Label(panel, textvariable=self.bench_link, style='Muted.TLabel', wraplength=850).grid(
            row=1, column=0, sticky='w', pady=(5,12))
        ttk.Label(panel, text='20 pulses per output at 10 kHz. Probe the J7 output relative to the shared logic ground at J4 lower GND.').grid(
            row=2,column=0,sticky='w',pady=(0,10))

        table = ttk.Frame(panel)
        table.grid(row=3, column=0, sticky='w')
        for col, label in enumerate(('Channel', 'ESP32-S3 output', 'Duty (%)', 'Measured duty', 'Count / period', 'Idle level')):
            ttk.Label(table, text=label, style='Header.TLabel').grid(row=0,column=col,sticky='w',padx=(0,20),pady=4)
        self.duties = []
        self.bench_cells = []
        for row, (phase, pad, gpio) in enumerate(PWM_OUTPUTS, start=1):
            ttk.Label(table,text=phase.upper()).grid(row=row,column=0,sticky='w')
            ttk.Label(table,text=f'{pad} / {gpio}').grid(row=row,column=1,sticky='w')
            duty = tk.StringVar(value='50')
            self.duties.append(duty)
            ttk.Entry(table,textvariable=duty,width=7).grid(row=row,column=2,sticky='w',pady=4)
            cells = [tk.StringVar(value='—') for _ in range(3)]
            self.bench_cells.append(cells)
            for col, var in enumerate(cells, start=3):
                ttk.Label(table,textvariable=var).grid(row=row,column=col,sticky='w',padx=(0,20))

        self.bench_confirmed = tk.BooleanVar(value=False)
        self.bench_check = ttk.Checkbutton(
            panel, text='Drive, motors and brake are disconnected', variable=self.bench_confirmed,
            command=self.update_bench_controls,
        )
        self.bench_check.grid(row=4,column=0,sticky='w',pady=(18,6))
        self.bench_run = ttk.Button(panel,text='Run 20-pulse test',style='Primary.TButton',command=self.run_bench)
        self.bench_run.grid(row=5,column=0,sticky='w')
        self.bench_result = tk.StringVar(value='')
        ttk.Label(panel,textvariable=self.bench_result,wraplength=800).grid(row=6,column=0,sticky='w',pady=(12,0))

    def build_lateral_panel(self):
        panel = self.lateral_panel = ttk.Frame(self.root, padding=22)
        self.lateral_title = tk.StringVar(value=LATERAL_BENCH)
        ttk.Label(panel, textvariable=self.lateral_title, style='Header.TLabel').grid(row=0, column=0, sticky='w')
        self.lateral_link = tk.StringVar(value='Select the ESP32 USB port and connect.')
        ttk.Label(panel, textvariable=self.lateral_link, style='Muted.TLabel', wraplength=850).grid(
            row=1, column=0, sticky='w', pady=(5,12))
        self.lateral_hint = tk.StringVar()
        ttk.Label(panel, textvariable=self.lateral_hint, wraplength=880).grid(
            row=2, column=0, sticky='w', pady=(0,10))

        table = ttk.Frame(panel)
        table.grid(row=3, column=0, sticky='w')
        for col, name in enumerate(('Output', 'Probe point', 'PWM reported', 'Disable check', 'GPA3', 'Result')):
            ttk.Label(table, text=name, style='Header.TLabel').grid(row=0, column=col, sticky='w', padx=(0,22), pady=4)
        self.lateral_cells = {}
        for row, (key, (name, pin, gpio)) in enumerate(LATERAL_OUTPUTS.items(), start=1):
            direction = LATERAL_DRIVE_DIRECTIONS.get(key)
            output_label = f'{name} · {direction}' if direction else name
            ttk.Label(table, text=output_label).grid(row=row, column=0, sticky='w', padx=(0,18), pady=4)
            ttk.Label(table, text=f'{pin} / GPIO{gpio}').grid(row=row, column=1, sticky='w', padx=(0,22))
            cells = [tk.StringVar(value='—') for _ in range(4)]
            self.lateral_cells[name] = cells
            for col, var in enumerate(cells, start=2):
                ttk.Label(table, textvariable=var).grid(row=row, column=col, sticky='w', padx=(0,22))

        self.lateral_confirmed = tk.BooleanVar(value=False)
        isolation = ttk.Frame(panel)
        isolation.grid(row=4, column=0, sticky='w', pady=(18,6))
        self.lateral_check = ttk.Checkbutton(
            isolation, text='Motor driver signal leads disconnected and motor power off',
            variable=self.lateral_confirmed, command=self.update_bench_controls, state='disabled')
        self.lateral_check.pack(side='left')
        self.lateral_enable_high = ttk.Button(
            isolation, text='Set enable HIGH', command=self.start_lateral_enable_test, state='disabled')
        self.lateral_enable_low = ttk.Button(
            isolation, text='Set enable LOW', command=self.set_lateral_enable_low, state='disabled')
        self.lateral_ramp_enable = ttk.Button(
            isolation, text='Run 3 s ramp + HIGH', style='Primary.TButton',
            command=lambda: self.run_lateral(ramp=True, enable_high=True), state='disabled')
        controls = ttk.Frame(panel)
        controls.grid(row=5, column=0, sticky='w')
        self.lateral_select = ttk.Combobox(
            controls, values=[info[0] for info in LATERAL_OUTPUTS.values()], state='readonly', width=18)
        self.lateral_select.current(0)
        self.lateral_select.pack(side='left', padx=(0,8))
        ttk.Label(controls, text='Scope duty (%)').pack(side='left', padx=(0,4))
        self.lateral_scope_duty = tk.StringVar(value='50')
        ttk.Entry(controls, textvariable=self.lateral_scope_duty, width=5).pack(side='left', padx=(0,8))
        self.lateral_run = ttk.Button(controls, text='Run selected', style='Primary.TButton',
                                      command=self.run_lateral, state='disabled')
        self.lateral_run.pack(side='left', padx=(0,8))
        self.lateral_all = ttk.Button(controls, text='Run all four',
                                      command=lambda:self.run_lateral(all_outputs=True), state='disabled')
        self.lateral_all.pack(side='left', padx=(0,8))
        self.lateral_ramp = ttk.Button(controls, text='Run 3 s ramp',
                                       command=lambda:self.run_lateral(ramp=True), state='disabled')
        self.lateral_map = ttk.Button(controls, text='Confirm GPA3 (U4 pin 24)', command=self.map_lateral_enable)
        self.lateral_map.pack(side='left', padx=(0,8))
        self.lateral_disable = ttk.Button(controls, text='Disable [Esc]', style='Stop.TButton',
                                          command=self.stop_lateral, state='disabled')
        self.lateral_disable.pack(side='left')
        ttk.Label(panel, text='Powered bench · shared lateral drive', style='Header.TLabel').grid(
            row=6, column=0, sticky='w', pady=(18, 4))
        self.lateral_motor_confirmed = tk.BooleanVar(value=False)
        self.lateral_motor_check = ttk.Checkbutton(
            panel, text='Connected motors secured and unloaded, supply current-limited, physical STOP tested',
            variable=self.lateral_motor_confirmed, command=self.update_bench_controls)
        self.lateral_motor_check.grid(row=7, column=0, sticky='w')
        motor = ttk.Frame(panel)
        motor.grid(row=8, column=0, sticky='w', pady=(6, 0))
        self.lateral_motor_duty = tk.StringVar(value='20')
        self.lateral_motor_ms = tk.StringVar(value='200')
        for title, value in (('Duty (%)', self.lateral_motor_duty), ('Pulse (ms)', self.lateral_motor_ms)):
            ttk.Label(motor, text=title).pack(side='left', padx=(0,4))
            ttk.Entry(motor, textvariable=value, width=6).pack(side='left', padx=(0,10))
        self.lateral_cpr_label = ttk.Label(motor, text='Encoder counts/rev')
        self.lateral_cpr_entry = ttk.Entry(motor, width=8)
        self.lateral_motor_run = ttk.Button(motor, text='Pulse lateral drive', command=self.run_lateral_motor)
        self.lateral_motor_run.pack(side='left')
        self.lateral_motor_ramp = ttk.Button(motor, text='Run motor ramp',
                                             command=lambda: self.run_lateral_motor(ramp=True), state='disabled')
        self.lateral_result = tk.StringVar(value='')
        ttk.Label(panel, textvariable=self.lateral_result, wraplength=880).grid(
            row=9, column=0, sticky='w', pady=(10,0))

    def build_brake_panel(self):
        panel = self.brake_panel = ttk.Frame(self.root, padding=22)
        ttk.Label(panel, text=BRAKE_BENCH, style='Header.TLabel').grid(row=0, column=0, sticky='w')
        self.brake_link = tk.StringVar(value='Select the STM32 bridge or ESP32 USB port and connect.')
        ttk.Label(panel, textvariable=self.brake_link, style='Muted.TLabel', wraplength=850).grid(
            row=1, column=0, sticky='w', pady=(5,12))

        switch = ttk.Frame(panel)
        switch.grid(row=2, column=0, sticky='w')
        self.brake_read = ttk.Button(switch, text='Read PB2', command=self.read_brake_switch, state='disabled')
        self.brake_read.pack(side='left', padx=(0,12))
        ttk.Label(switch, text='Physical J4 PB2').pack(side='left', padx=(0,8))
        self.brake_upper = tk.StringVar(value='—')
        ttk.Label(switch, textvariable=self.brake_upper, style='Header.TLabel').pack(side='left')
        ttk.Label(panel, text='PB2 reads LOW at GND and HIGH at 3.3 V. A real or simulated press clears both brake requests.').grid(
            row=3, column=0, sticky='w', pady=(4,16))

        ttk.Label(panel, text=(
            'Count along J3 from the radio CE pad toward the four signal pads. '
            'Probe the 2nd pad past CE for the magnet (GPA5) and the 5th for the latch (GPA2). '
            'Ground the scope at J4 lower GND. During release, the magnet stays high and the latch goes low after 1.5 s.'
        ), wraplength=850).grid(row=4, column=0, sticky='w')
        self.brake_check = ttk.Checkbutton(
            panel, text=BRAKE_ISOLATION_TEXT,
            variable=self.brake_confirmed, command=self.update_bench_controls, state='disabled')
        self.brake_check.grid(row=5, column=0, sticky='w', pady=(10,10))

        controls = ttk.Frame(panel)
        controls.grid(row=6, column=0, sticky='w')
        self.brake_run = ttk.Button(controls, text='Deactivate brake (test)', style='Primary.TButton',
                                    command=self.deactivate_brake, state='disabled')
        self.brake_run.pack(side='left', padx=(0,12))
        self.brake_activate = ttk.Button(controls, text='Activate brake', style='Stop.TButton',
                                         command=self.activate_brake, state='disabled')
        self.brake_activate.pack(side='left', padx=(0,12))
        self.brake_simulate = ttk.Button(controls, text='Simulate upper switch',
                                         command=self.toggle_simulated_upper, state='disabled')
        self.brake_simulate.pack(side='left', padx=(0,12))
        self.brake_simulated_high = False
        self.brake_simulated = tk.StringVar(value='Simulated switch —')
        ttk.Label(controls, textvariable=self.brake_simulated).pack(side='left')
        ttk.Label(panel, textvariable=self.brake_result, wraplength=850).grid(
            row=7, column=0, sticky='w', pady=(12,0))

    def build_main_brake_controls(self, parent, columns):
        controls = ttk.Frame(parent)
        controls.grid(row=2, column=0, columnspan=columns, sticky='ew', padx=12, pady=(7, 2))
        self.main_brake_heading = ttk.Label(controls, text='Hoist brake', style='Header.TLabel')
        self.main_brake_heading.pack(side='left', padx=(0, 12))
        self.main_brake_activate = ttk.Button(
            controls, text='Activate brake', style='Stop.TButton',
            command=lambda: self.request_main_brake(True), state='disabled')
        self.main_brake_activate.pack(side='left', padx=(0, 8))
        self.main_brake_run = ttk.Button(
            controls, text='Deactivate brake', style='Primary.TButton',
            command=lambda: self.request_main_brake(False), state='disabled')
        self.main_brake_run.pack(side='left', padx=(0, 12))
        ttk.Label(controls, textvariable=self.brake_result, wraplength=650).pack(side='left')
        self.main_brake_check = ttk.Checkbutton(
            parent, text=BRAKE_ISOLATION_TEXT, variable=self.brake_confirmed,
            command=self.update_bench_controls, state='disabled')
        self.main_brake_check.grid(row=3, column=0, columnspan=columns, sticky='w', padx=12, pady=(2, 0))
        self.main_brake_check.grid_remove()
        enables = self.wireless_drive_enables = ttk.Frame(parent)
        enables.grid(row=4, column=0, columnspan=columns, sticky='ew', padx=12, pady=(4, 0))
        self.wireless_enable_button = ttk.Button(enables, text=WIRELESS_ENABLE_LABEL, state='disabled',
                                                  command=lambda: self.guard(self.toggle_wireless_motion))
        self.wireless_enable_button.pack(side='left', padx=(0, 8))
        self.vertical_demo_button = ttk.Button(
            enables, command=lambda: self.set_vertical_demo(not self.vertical_demo_active))
        self.vertical_demo_button.pack(side='left', padx=(0, 8))
        self.set_vertical_demo(False)
        ttk.Label(enables, textvariable=self.motion_status,
                  style='Muted.TLabel', wraplength=270).pack(side='left', padx=(4, 0))
        self.main_brake_fast = ttk.Checkbutton(enables, text=f'{BRAKE_FAST_TEST_MS} ms radio-loss test',
                                               variable=self.fast_brake_test, command=self.update_bench_controls,
                                               state='disabled')
        self.main_brake_fast.pack(side='left', padx=(14, 0))
        enables.grid_remove()

        sim_faults = self.sim_loss_controls = ttk.Frame(parent)
        sim_faults.grid(row=4, column=0, columnspan=columns, sticky='ew', padx=12, pady=(4, 0))
        fault_label = f'Connection loss fault ({SIM_CONNECTION_LOSS_S * 1000:.0f} ms)'
        self.sim_loss_check = ttk.Checkbutton(sim_faults, text=fault_label, variable=self.connection_loss_armed,
                                             command=self.set_demo_connection_fault, state='disabled')
        self.sim_loss_check.pack(side='left', padx=(0, 10))
        self.sim_power_check = ttk.Checkbutton(sim_faults, text='Simulate ESP32 power loss',
                                              variable=self.demo_power_loss, command=self.set_demo_power_loss,
                                              state='disabled')
        self.sim_power_check.pack(side='left', padx=(0, 10))
        ttk.Label(sim_faults, textvariable=self.connection_loss_status, style='Muted.TLabel').pack(side='left')
        sim_faults.grid_remove()

    def set_vertical_demo(self, active):
        self.vertical_demo_active = active
        self.vertical_demo_button.configure(
            text='Disable vertical (demo)' if active else 'Enable vertical (demo)',
            style='Primary.TButton' if active else 'TButton')

    def build_vertical_brake_controls(self):
        panel = self.sensor_panel.vertical_panel
        self.vertical_brake_check = ttk.Checkbutton(
            panel, text=BRAKE_ISOLATION_TEXT, variable=self.brake_confirmed,
            command=self.update_bench_controls, state='disabled')
        self.vertical_brake_check.grid(row=3, column=0, columnspan=6, sticky='w', pady=(0, 8))
        controls = ttk.Frame(panel)
        controls.grid(row=4, column=0, columnspan=6, sticky='w')
        self.vertical_brake_run = ttk.Button(controls, text='Deactivate brake (test)', style='Primary.TButton',
                                             command=self.deactivate_brake, state='disabled')
        self.vertical_brake_run.pack(side='left', padx=(0, 12))
        self.vertical_brake_activate = ttk.Button(controls, text='Activate brake', style='Stop.TButton',
                                                  command=self.activate_brake, state='disabled')
        self.vertical_brake_activate.pack(side='left')
        ttk.Label(panel, textvariable=self.brake_result, wraplength=850).grid(
            row=5, column=0, columnspan=6, sticky='w', pady=(8, 0))

    def bind_keys(self):
        self.root.bind('<KeyPress>',self.key_press)
        self.root.bind('<KeyRelease>',self.key_release)
        self.root.bind_all('<ButtonRelease-1>',lambda e:self.end_jog())
        self.root.bind('<FocusOut>',lambda e:self.root.after(40,self.focus_check))

    def guard(self,fn):
        try:return fn()
        except (ValueError,OSError) as err:
            self.client.notice=str(err);self.client.event('Request blocked: '+str(err));self.status.set(str(err))

    def refresh_ports(self):
        ports=available_ports();self.port_box.configure(values=ports)
        if ports and not self.port.get():self.port.set(ports[0])
        if not ports:
            notice='No listed COM ports. Check pyserial and the USB connection, or enter the port manually.'
            self.client.notice=notice
            self.status.set(notice)

    def connect(self):
        if self.defer_during_bench_refresh(self.connect):
            return
        def action():
            if self.bench_task:
                return
            mode=self.mode.get()
            port=self.port.get().strip()
            if mode!='Simulation' and not port:
                if mode == BRAKE_BENCH:
                    raise ValueError('Select or enter the STM32 or ESP32 COM port.')
                board='ESP32' if mode in (SENSOR_BENCH, LATERAL_BENCH) else 'STM32'
                raise ValueError(f'Select or enter the {board} COM port.')
            self.close_bench()
            if self.client.transport:self.client.disconnect()
            self.held_key=None;self.mouse_jog=False;self.history.clear();self.last_sample=-1;self.pause.set(False)
            self.step_keys_down.clear()
            self.connection_loss_armed.set(False)
            self.demo_power_loss.set(False)
            self.connection_loss_status.set('')
            self.show_bench(mode if mode in BENCH_MODES or mode == WIRELESS_MONITOR else None)
            if mode == WIRELESS_MONITOR:
                self.monitor_panel.link.set(f'Checking the STM32 radio bridge on {port}…')
                self.status.set('Checking the wireless sensor link.')
                self.submit_bench('connect_sensors', WirelessMonitorTransport, port)
                return
            if mode in SENSOR_MODES:
                _, transport = SENSOR_MODES[mode]
                connection = 'ESP32 sensor firmware' if mode == SENSOR_BENCH else 'ESP32 via the STM32 radio bridge'
                self.sensor_panel.link.set(f'Checking {connection} on {port}…')
                self.submit_bench('connect_sensors', transport, port)
                return
            if mode in BRAKE_MODES:
                wireless = mode == WIRELESS_BRAKE_BENCH
                transport = WirelessBrakeBenchTransport if wireless else connect_brake_bench
                connection = 'ESP32 via the STM32 radio bridge' if wireless else 'brake bench'
                self.brake_result.set('')
                self.brake_link.set(f'Checking the {connection} on {port}…')
                self.status.set(f'Checking the {connection}.')
                self.submit_bench('connect_brake',transport,port)
                return
            if mode in LATERAL_MODES:
                self.clear_lateral_result()
                self.lateral_result.set('')
                wireless = mode==WIRELESS_LATERAL_BENCH
                connection = 'ESP32 via the STM32 radio bridge' if wireless else 'ESP32 USB link'
                self.lateral_link.set(f'Checking the {connection} on {port}…')
                self.status.set(f'Checking the {connection}.')
                transport = WirelessLateralPwmBenchTransport if wireless else LateralPwmBenchTransport
                self.submit_bench('connect_lateral', transport, port)
                return
            if mode=='PWM bench':
                self.clear_bench_result()
                self.bench_result.set('')
                self.bench_link.set(f'Checking STM32 on {port} and the ESP32 radio reply…')
                self.status.set('Checking the link to the ESP32.')
                self.submit_bench('connect',PwmBenchTransport,port)
                return
            if mode=='Simulation':
                transport=SimulationTransport(self.cfg,time.monotonic())
            else:
                transport=SerialTransport(port,self.cfg['serial_baud'])
            self.client.connect(transport,mode)
        self.guard(action)

    def disconnect(self):
        if self.defer_during_bench_refresh(self.disconnect) or self.bench_task:
            return
        self.held_key=None;self.mouse_jog=False
        self.step_keys_down.clear()
        self.connection_loss_armed.set(False)
        self.demo_power_loss.set(False)
        self.connection_loss_status.set('')
        if self.bench_visible:
            self.close_bench()
            if self.bench_mode==WIRELESS_BRAKE_BENCH:
                self.brake_link.set('Select the STM32 USB port and connect.')
            elif self.bench_mode==WIRELESS_MONITOR:
                self.monitor_panel.link.set(self.monitor_panel.connection_prompt)
            elif self.bench_mode==BRAKE_BENCH:
                self.brake_link.set('Select the STM32 bridge or ESP32 USB port and connect.')
            elif self.bench_mode in LATERAL_MODES:
                board = 'STM32' if self.bench_mode==WIRELESS_LATERAL_BENCH else 'ESP32'
                self.lateral_link.set(f'Select the {board} USB port and connect.')
            elif self.bench_mode in SENSOR_MODES:
                self.sensor_panel.link.set(self.sensor_panel.connection_prompt)
            else:
                self.bench_link.set('Bench disconnected. Select the STM32 CP210x port and connect.')
            self.status.set(f'{self.bench_mode} disconnected.')
        else:
            self.client.disconnect()

    def show_bench(self, mode):
        if mode == WIRELESS_MONITOR and self.bench_mode != WIRELESS_MONITOR:
            self.saved_motion_selectors = self.move_mode.get(), self.home_axis.get()
            self.move_mode.set('Trolley only')
            self.home_axis.set('Trolley')
        elif mode != WIRELESS_MONITOR and self.saved_motion_selectors is not None:
            move_mode, home_axis = self.saved_motion_selectors
            self.move_mode.set(move_mode)
            self.home_axis.set(home_axis)
            self.saved_motion_selectors = None
        self.bench_mode = mode
        self.bench_visible = mode is not None
        self.bench_panel.grid_remove()
        self.lateral_panel.grid_remove()
        self.brake_panel.grid_remove()
        self.sensor_panel.grid_remove()
        self.sim_loss_controls.grid_remove()
        self.trolley_position_title.set('Lateral travel from zero' if mode == WIRELESS_MONITOR else 'Trolley position')
        self.export_button.configure(state='disabled' if mode in BRAKE_MODES else 'normal')
        if mode == WIRELESS_MONITOR:
            self.metrics.grid()
            self.body.grid()
            self.movement_controls.grid(sticky='nw', padx=0)
            self.layout_movement_controls(self.body.winfo_height())
            self.notebook.grid_remove()
            self.pause_check.pack_forget()
            self.fault_button.pack_forget()
            self.monitor_panel.grid()
            self.main_brake_check.grid()
            self.wireless_drive_enables.grid()
            self.main_brake_heading.configure(text='Isolated brake test')
            self.main_brake_activate.configure(text='Activate brake (test)')
            self.main_brake_run.configure(text='Deactivate brake (test)')
            self.move_selector.configure(state='disabled')
            self.home_selector.configure(state='disabled')
            self.update_move_fields()
            self.update_manual_fields()
            for button in (self.move_button, self.home_button, self.reset_button, self.stop_button, *self.jog_buttons):
                button.configure(state='disabled')
            self.render_monitor_measurements()
            return
        self.monitor_panel.grid_remove()
        self.main_brake_check.grid_remove()
        self.wireless_drive_enables.grid_remove()
        self.main_brake_heading.configure(text='Hoist brake')
        self.main_brake_activate.configure(text='Activate brake')
        self.main_brake_run.configure(text='Deactivate brake')
        if self.bench_visible:
            self.metrics.grid_remove()
            self.body.grid_remove()
            self.pause_check.pack_forget()
            self.fault_button.pack_forget()
            if mode in SENSOR_MODES:
                panel = self.sensor_panel
                panel.set_view(SENSOR_MODES[mode][0])
            elif mode in BRAKE_MODES:
                panel = self.brake_panel
            elif mode in LATERAL_MODES:
                panel = self.lateral_panel
                self.lateral_title.set(mode)
                if mode==WIRELESS_LATERAL_BENCH:
                    ramp_s = LATERAL_SCOPE_RAMP_MS / 1000
                    self.lateral_hint.set(f'Probe J7 against J4 lower GND. Scope bursts last {LATERAL_WIRELESS_SCOPE_MS} ms. '
                                          f'The ramp rises in {ramp_s:g} s, holds the scope duty for {LATERAL_SCOPE_HOLD_SECONDS} s, '
                                          f'and falls to zero in {ramp_s:g} s. Probe the enable at J3 printed PA4 (GPA3).')
                    self.lateral_enable_high.pack(side='left', padx=(12,0))
                    self.lateral_enable_low.pack(side='left', padx=(6,0))
                    self.lateral_ramp_enable.pack(side='left', padx=(6,0))
                    self.lateral_ramp.pack(side='left', padx=(0,8), after=self.lateral_all)
                    self.lateral_cpr_label.pack(side='left', padx=(0,4), before=self.lateral_motor_run)
                    self.lateral_cpr_entry.pack(side='left', padx=(0,10), before=self.lateral_motor_run)
                    self.lateral_motor_ramp.pack(side='left', padx=(8,0))
                else:
                    self.lateral_hint.set('Probe the selected J7 pin against J4 lower GND. Use Run selected for a meter or scope reading.')
                    self.lateral_enable_high.pack_forget()
                    self.lateral_enable_low.pack_forget()
                    self.lateral_ramp_enable.pack_forget()
                    self.lateral_ramp.pack_forget()
                    self.lateral_cpr_label.pack_forget()
                    self.lateral_cpr_entry.pack_forget()
                    self.lateral_motor_ramp.pack_forget()
            else:
                panel = self.bench_panel
            panel.grid(row=2, column=0, rowspan=2, sticky='nsew', padx=18, pady=5)
        else:
            self.metrics.grid()
            self.body.grid()
            self.movement_controls.grid(sticky='nsew', padx=(0, 10))
            self.layout_movement_controls(self.body.winfo_height())
            self.notebook.grid()
            self.move_selector.configure(state='readonly')
            self.home_selector.configure(state='readonly')
            self.stop_button.configure(state='normal')
            self.update_move_fields()
            self.update_manual_fields()
            if self.mode.get() == 'Simulation':
                self.sim_loss_controls.grid()
            self.fault_button.pack(side='right',padx=5)
            self.pause_check.pack(side='right',padx=4)

    def close_bench(self):
        bench, self.bench = self.bench, None
        released, self.brake_released = self.brake_released, False
        self.bench_confirmed.set(False)
        self.lateral_confirmed.set(False)
        self.lateral_motor_confirmed.set(False)
        self.set_vertical_demo(False)
        self.sensor_panel.reset()
        self.monitor_panel.reset()
        self.brake_confirmed.set(False)
        self.fast_brake_test.set(False)
        self.brake_activation_requested.clear()
        self.brake_result.set('')
        self.brake_upper.set('—')
        self.brake_status = None
        self.brake_simulated_high = False
        self.brake_simulated.set('Simulated switch —')
        self.brake_simulate.configure(text='Simulate upper switch')
        self.update_bench_controls()
        if self.bench_mode == WIRELESS_MONITOR:
            self.render_monitor_measurements()
        if bench:
            try:
                if isinstance(bench, WirelessMonitorTransport):
                    bench.disable_lateral_motion()
                if released:
                    bench.activate_brake()
            finally:
                bench.close()

    def update_bench_controls(self):
        task = self.bench_task[0] if self.bench_task else None
        busy = task is not None and (task not in BENCH_REFRESH_TASKS or self.bench_action_after_refresh is not None
                                     or (task=='keep_brake_release' and self.brake_activation_requested.is_set()))
        ready = self.bench is not None and not busy
        self.sensor_panel.update_controls(ready and self.bench_mode in SENSOR_MODES)
        self.monitor_panel.update_controls(ready and self.bench_mode == WIRELESS_MONITOR)
        hoist_ready = ready and self.bench_mode=='PWM bench'
        self.bench_check.configure(state='normal' if hoist_ready else 'disabled')
        self.bench_run.configure(state='normal' if hoist_ready and self.bench_confirmed.get() else 'disabled')
        lateral_ready = ready and self.bench_mode in LATERAL_MODES
        self.lateral_check.configure(state='normal' if lateral_ready else 'disabled')
        self.lateral_select.configure(state='readonly' if lateral_ready else 'disabled')
        for button in (self.lateral_run,self.lateral_all):
            button.configure(state='normal' if lateral_ready and self.lateral_confirmed.get() else 'disabled')
        ramp_ready = lateral_ready and self.bench_mode == WIRELESS_LATERAL_BENCH and self.lateral_confirmed.get()
        self.lateral_ramp.configure(state='normal' if ramp_ready else 'disabled')
        can_map = lateral_ready and self.lateral_confirmed.get() and self.bench.enable=='unmapped'
        self.lateral_map.configure(state='normal' if can_map else 'disabled')
        motor_ready = lateral_ready and self.bench.enable=='0'
        can_test_enable = self.can_test_lateral_enable()
        can_end_enable_test = task == 'test_lateral_enable' and not self.lateral_stop_requested.is_set()
        self.lateral_enable_high.configure(state='normal' if can_test_enable else 'disabled')
        self.lateral_enable_low.configure(state='normal' if can_test_enable or can_end_enable_test else 'disabled')
        ramp_enable_ready = ramp_ready and self.bench.enable_mapping_confirmed
        self.lateral_ramp_enable.configure(state='normal' if ramp_enable_ready else 'disabled')
        self.lateral_motor_check.configure(state='normal' if motor_ready else 'disabled')
        can_pulse = motor_ready and self.lateral_motor_confirmed.get() and not self.lateral_confirmed.get()
        self.lateral_motor_run.configure(state='normal' if can_pulse else 'disabled')
        self.lateral_motor_ramp.configure(state='normal' if can_pulse and self.bench_mode == WIRELESS_LATERAL_BENCH
                                          else 'disabled')
        can_disable = task in LATERAL_RUN_TASKS and not self.lateral_stop_requested.is_set()
        self.lateral_disable.configure(state='normal' if can_disable else 'disabled')
        brake_ready = ready and self.bench_mode in BRAKE_CONTROL_MODES and not self.wireless_motion_armed()
        standalone_brake_ready = brake_ready and self.bench_mode in BRAKE_MODES
        self.brake_read.configure(state='normal' if standalone_brake_ready else 'disabled')
        self.brake_simulate.configure(state='normal' if standalone_brake_ready else 'disabled')
        can_test_brake = (brake_ready and self.brake_confirmed.get()
                          and not self.brake_simulated_high and not self.brake_released)
        encoder_exchange = self.bench_mode in (VERTICAL_ENCODER_BENCH, WIRELESS_MONITOR) and task in (
            'sample_sensors', 'zero_encoder')
        brake_exchange = task in ('deactivate_brake', 'keep_brake_release', 'read_brake') or encoder_exchange
        can_activate = brake_ready or (brake_exchange and not self.brake_activation_requested.is_set())
        for check in (self.brake_check, self.vertical_brake_check):
            check.configure(state='normal' if brake_ready and not self.brake_released else 'disabled')
        for run in (self.brake_run, self.vertical_brake_run):
            run.configure(state='normal' if can_test_brake else 'disabled')
        for activate in (self.brake_activate, self.vertical_brake_activate):
            activate.configure(state='normal' if can_activate else 'disabled')
        if self.bench_mode == WIRELESS_MONITOR:
            self.main_brake_check.configure(state='normal' if brake_ready and not self.brake_released else 'disabled')
            self.main_brake_run.configure(state='normal' if can_test_brake and self.fast_brake_test.get() else 'disabled')
            self.main_brake_fast.configure(state='normal' if can_test_brake else 'disabled')
            self.main_brake_activate.configure(
                state='normal' if can_activate and self.isolated_main_brake_test(task) else 'disabled')
            self.update_wireless_motion_controls()
        for button in (self.connect_button,self.disconnect_button,self.ports_button):
            button.configure(state='disabled' if busy else 'normal')
        self.mode_box.configure(state='disabled' if busy else 'readonly')
        self.port_box.configure(state='disabled' if busy else 'normal')

    def submit_bench(self, action, fn, *args, **kwargs):
        self.bench_task = (action,self.bench_pool.submit(fn,*args,**kwargs))
        if action not in BENCH_REFRESH_TASKS:
            self.update_bench_controls()

    def defer_during_bench_refresh(self, action):
        task = self.bench_task[0] if self.bench_task else None
        if task not in BENCH_REFRESH_TASKS:
            return False
        if self.bench_action_after_refresh is None and not (task=='keep_brake_release' and self.brake_activation_requested.is_set()):
            self.bench_action_after_refresh = action
            self.update_bench_controls()
        return True

    def run_bench(self):
        if self.bench_mode!='PWM bench' or not self.bench or self.bench_task or not self.bench_confirmed.get():
            return
        try:
            duty=tuple(int(var.get()) for var in self.duties)
        except ValueError:
            duty=()
        if len(duty)!=len(PWM_OUTPUTS) or not all(10<=value<=90 for value in duty):
            self.bench_result.set('Enter a whole number from 10 to 90 for each duty.')
            return
        self.bench_confirmed.set(False)
        self.clear_bench_result()
        self.bench_result.set('Waiting for the ESP32 pad measurements…')
        self.submit_bench('run',self.bench.run_profile,duty)

    def clear_bench_result(self):
        for cells in self.bench_cells:
            for cell in cells:
                cell.set('—')

    def clear_lateral_result(self):
        for cells in self.lateral_cells.values():
            for cell in cells:
                cell.set('—')

    def sensor_command(self, command, value=None):
        monitoring = self.bench_mode == WIRELESS_MONITOR
        if (self.bench_mode not in SENSOR_MODES and not monitoring) or not self.bench:
            return
        if self.defer_during_bench_refresh(lambda: self.sensor_command(command, value)) or self.bench_task:
            return
        panel = self.monitor_panel if monitoring else self.sensor_panel
        if command=='load' and self.bench_mode in (SENSOR_BENCH, WIRELESS_LOAD_BENCH, WIRELESS_MONITOR) and panel.load_confirmed.get():
            if monitoring and self.brake_released:
                panel.status.set('Activate the brake before starting the HX711.')
                return
            panel.reset_load()
            self.submit_bench('start_load', self.bench.enable_load)
        elif command=='zero' and (monitoring or self.bench_mode==SENSOR_BENCH or self.bench_mode in WIRELESS_ENCODER_MODES):
            if monitoring and value == 'L' and (self.brake_released or panel.capture):
                panel.status.set('Wait for lateral sampling to resume before zeroing.')
                return
            if self.bench_mode == LATERAL_ENCODER_BENCH:
                panel.lateral_trial_ready = False
            self.submit_bench('zero_encoder', self.sensor_zero, self.bench, value)
        elif command in ('lateral_trial', 'lateral_check') and self.bench_mode == LATERAL_ENCODER_BENCH:
            self.submit_bench('capture_lateral', self.read_lateral_trial, self.bench, command, value)

    @staticmethod
    def sensor_zero(bench, axis):
        bench.zero_encoder(axis)
        return axis

    @staticmethod
    def read_lateral_trial(bench, action, reference):
        return bench.read_sample(), action, reference

    def run_lateral(self, *, all_outputs=False, ramp=False, enable_high=False):
        if self.bench_mode not in LATERAL_MODES or not self.bench or self.bench_task or not self.lateral_confirmed.get():
            return
        if ramp and self.bench_mode != WIRELESS_LATERAL_BENCH:
            return
        if enable_high and (not ramp or not self.bench.enable_mapping_confirmed):
            return
        keys = tuple(LATERAL_OUTPUTS)
        if not all_outputs:
            choice = self.lateral_select.current()
            if choice < 0:
                return
            keys = (keys[choice],)
        try:
            duty = int(self.lateral_scope_duty.get())
            if not 10 <= duty <= 90:
                raise ValueError
        except ValueError:
            self.lateral_result.set('Enter a whole scope duty from 10 to 90%.')
            return
        self.lateral_confirmed.set(False)
        self.lateral_motor_confirmed.set(False)
        for key in keys:
            for cell in self.lateral_cells[LATERAL_OUTPUTS[key][0]]:
                cell.set('—')
        self.lateral_stop_requested.clear()
        if ramp:
            enable_message = ' with GPA3 HIGH' if enable_high else ''
            self.lateral_result.set(f'Running scope ramp on {LATERAL_OUTPUTS[keys[0]][0]}{enable_message}…')
            self.submit_bench('run_lateral', self.bench.run_scope_ramp, keys[0], self.lateral_stop_requested, duty,
                              enable_high=enable_high)
            return
        self.lateral_result.set('Checking all four outputs in turn…' if all_outputs
                                else f'Checking {LATERAL_OUTPUTS[keys[0]][0]}…')
        self.submit_bench('run_lateral', self.bench.run_outputs, keys, self.lateral_stop_requested, duty)

    def map_lateral_enable(self):
        if self.bench_mode in LATERAL_MODES and self.bench and not self.bench_task and self.lateral_confirmed.get():
            self.lateral_result.set('Checking GPA3 low after configuring U4 pin 24…')
            self.submit_bench('map_lateral', self.bench.confirm_enable_mapping)

    def can_test_lateral_enable(self):
        return (self.bench_mode == WIRELESS_LATERAL_BENCH and self.bench and not self.bench_task
                and self.bench.enable == '0' and self.lateral_confirmed.get())

    def start_lateral_enable_test(self):
        if not self.can_test_lateral_enable():
            return
        self.lateral_motor_confirmed.set(False)
        self.lateral_stop_requested.clear()
        self.lateral_enable_high_readback.clear()
        self.lateral_result.set('Requesting enable HIGH. Probe J3 printed PA4 against J4 lower GND.')
        self.submit_bench('test_lateral_enable', self.bench.run_enable_test, self.lateral_stop_requested,
                          self.lateral_enable_high_readback)

    def set_lateral_enable_low(self):
        if self.bench_task and self.bench_task[0] == 'test_lateral_enable':
            self.stop_lateral()
        elif self.can_test_lateral_enable():
            self.lateral_motor_confirmed.set(False)
            self.lateral_result.set('Requesting enable LOW…')
            self.submit_bench('set_lateral_enable_low', self.bench.set_enable_low)

    def run_lateral_motor(self, *, ramp=False):
        if (self.bench_mode not in LATERAL_MODES or not self.bench or self.bench_task or self.bench.enable!='0'
                or self.lateral_confirmed.get() or not self.lateral_motor_confirmed.get()):
            return
        if ramp and self.bench_mode != WIRELESS_LATERAL_BENCH:
            return
        choice = self.lateral_select.current()
        if choice < 0:
            return
        key = tuple(LATERAL_OUTPUTS)[choice]
        if key not in LATERAL_DRIVE_DIRECTIONS:
            self.lateral_result.set('Select Motor 1 RPWM or Motor 1 LPWM for the shared lateral drive.')
            return
        duty_range = LATERAL_MOTOR_RAMP_DUTY if ramp else LATERAL_MOTOR_DUTY
        try:
            duty = int(self.lateral_motor_duty.get())
            ms = None if ramp else int(self.lateral_motor_ms.get())
            if duty not in duty_range or (not ramp and ms not in LATERAL_MOTOR_DURATION_MS):
                raise ValueError
        except ValueError:
            self.lateral_result.set('Enter 10–100% peak duty.' if ramp else 'Enter 10–50% duty and a 100–500 ms pulse.')
            return
        arguments = ()
        if self.bench_mode==WIRELESS_LATERAL_BENCH:
            cpr = self.sensor_panel.counts_per_rev('L')
            if cpr is None and self.sensor_panel.encoder_cpr['L'].get().strip():
                self.lateral_result.set('Enter positive encoder counts per revolution.')
                return
            arguments = (cpr,)
        self.lateral_motor_confirmed.set(False)
        self.lateral_stop_requested.clear()
        self.clear_lateral_result()
        output = f'{LATERAL_OUTPUTS[key][0]} ({LATERAL_DRIVE_DIRECTIONS[key]})'
        if ramp:
            self.lateral_result.set(f'{output} · Ramp up 3 s, hold 8 s, ramp down 3 s…')
            self.submit_bench('run_lateral_motor', self.bench.run_motor, key, duty, ms, self.lateral_stop_requested,
                              *arguments, ramp=True)
        else:
            self.lateral_result.set(f'Requesting one {ms} ms pulse on {output}…')
            self.submit_bench('run_lateral_motor', self.bench.run_motor, key, duty, ms, self.lateral_stop_requested, *arguments)

    def stop_lateral(self):
        if self.bench_task and self.bench_task[0] in LATERAL_RUN_TASKS:
            self.lateral_stop_requested.set()
            self.lateral_result.set('Disabling the lateral outputs…')
            self.update_bench_controls()

    def require_lateral_reconnect(self, message=None):
        if message is None:
            message = ('Stop could not be confirmed. Use the physical STOP, then check the radio link and reconnect.'
                       if self.bench_mode==WIRELESS_LATERAL_BENCH
                       else 'Disable could not be confirmed. Check the ESP32 USB connection and click Connect.')
        try:
            self.close_bench()
        except OSError as err:
            message += f' {err}'
        self.lateral_link.set(message)
        self.status.set(message)

    def read_brake_switch(self):
        if self.defer_during_bench_refresh(self.read_brake_switch):
            return
        if self.bench_mode in BRAKE_MODES and self.bench and not self.bench_task:
            self.brake_upper.set('…')
            self.submit_bench('read_brake', self.bench.read_status)

    def show_simulated_upper(self, high):
        self.brake_simulated_high = high
        self.brake_simulated.set('Simulated switch pressed (1)' if high else 'Simulated switch released (0)')
        self.brake_simulate.configure(text='Release simulated switch' if high else 'Simulate upper switch')

    def toggle_simulated_upper(self):
        if self.defer_during_bench_refresh(self.toggle_simulated_upper):
            return
        if self.bench_mode in BRAKE_MODES and self.bench and not self.bench_task:
            self.brake_confirmed.set(False)
            self.brake_result.set('Checking both outputs low…')
            self.submit_bench('simulate_brake', self.bench.set_simulated_upper, not self.brake_simulated_high)

    def deactivate_brake(self):
        if (self.bench_mode not in BRAKE_CONTROL_MODES or not self.bench
                or not self.brake_confirmed.get() or self.brake_simulated_high or self.brake_released):
            return
        if self.bench_mode == WIRELESS_MONITOR and not self.fast_brake_test.get():
            return
        if self.defer_during_bench_refresh(self.deactivate_brake) or self.bench_task:
            return
        self.brake_confirmed.set(False)
        self.brake_activation_requested.clear()
        self.brake_result.set(f'Checking the {BRAKE_FAST_TEST_MS} ms scope-test firmware…')
        self.submit_bench('deactivate_brake', self.bench.deactivate_brake, self.brake_activation_requested)

    def isolated_main_brake_test(self, task):
        return self.brake_confirmed.get() or self.brake_released or task == 'deactivate_brake'

    def activate_brake(self):
        if self.bench_mode not in BRAKE_CONTROL_MODES or self.bench is None:
            return
        task = self.bench_task[0] if self.bench_task else None
        if self.bench_mode == WIRELESS_MONITOR and not self.isolated_main_brake_test(task):
            return
        if task in ('sample_sensors', 'zero_encoder'):
            self.bench_action_after_refresh = self.activate_brake
            self.brake_activation_requested.set()
            self.update_bench_controls()
        elif task in ('deactivate_brake', 'keep_brake_release', 'read_brake'):
            self.bench_action_after_refresh = None
            self.brake_activation_requested.set()
            self.update_bench_controls()
        elif task is None:
            self.brake_confirmed.set(False)
            self.submit_bench('activate_brake', self.bench.activate_brake)
        else:
            return
        self.brake_result.set('Clearing both brake requests…')

    def request_main_brake(self, hold):
        if self.bench_mode == WIRELESS_MONITOR:
            if hold:
                self.activate_brake()
            else:
                self.deactivate_brake()
        else:
            self.guard(lambda: self.client.request_brake(hold))

    def show_brake_status(self, status):
        self.brake_status = status
        was_released = self.brake_released
        self.brake_released = status.magnet
        self.brake_upper.set('1 (HIGH)' if status.upper else '0 (LOW)')
        self.status.set('Physical PB2 is HIGH and inhibits brake release.' if status.upper else 'Physical PB2 is LOW.')
        self.show_simulated_upper(status.simulated)
        if status.magnet:
            self.brake_result.set('Release test active. Magnet HIGH. Latch ' + ('HIGH.' if status.latch else 'LOW.'))
        elif was_released:
            self.brake_result.set('Release test ended. Both outputs read low.')

    def poll_bench(self):
        if not self.bench_task:
            return
        action, future = self.bench_task
        if action == 'run_wireless_motion':
            while True:
                try:
                    sample = self.motion_samples.get_nowait()
                except Empty:
                    break
                distance, speed = self.monitor_panel.render_motion_sample(sample)
                self.render_monitor_measurements(lateral_distance=distance, lateral_speed=speed, motion=True)
        if not future.done():
            if action == 'test_lateral_enable' and self.lateral_enable_high_readback.is_set():
                self.lateral_enable_high_readback.clear()
                if not self.lateral_stop_requested.is_set():
                    self.update_lateral_link(enable_high=True)
                    self.lateral_result.set('GPA3 read back HIGH. Select Set enable LOW or press Esc to end the hold.')
            return
        self.bench_task = None
        after_refresh, self.bench_action_after_refresh = self.bench_action_after_refresh, None
        monitoring = self.bench_mode == WIRELESS_MONITOR
        panel = self.monitor_panel if monitoring else self.sensor_panel
        try:
            result = future.result()
        except LateralEnableMappingLost as err:
            self.lateral_confirmed.set(False)
            self.lateral_motor_confirmed.set(False)
            self.update_lateral_link()
            if action != 'run_lateral_motor' and self.bench.enable_mapping_confirmed:
                self.lateral_result.set('PWM outputs read LOW. Tick isolation again. Run 3 s ramp + HIGH will restore GPA3.')
            else:
                self.lateral_result.set(str(err))
        except BrakeReleaseInterrupted as err:
            self.brake_released = False
            self.brake_status = None
            self.brake_confirmed.set(False)
            self.brake_activation_requested.clear()
            self.brake_result.set(f'Brake test ended. Both outputs read LOW. {err}')
            self.status.set('Brake outputs read LOW. Bench connection ready.')
        except (OSError,ValueError) as err:
            if action in ('connect','connect_lateral','connect_brake','connect_sensors'):
                link = {'connect': self.bench_link, 'connect_lateral': self.lateral_link,
                        'connect_brake': self.brake_link, 'connect_sensors': panel.link}[action]
                message = str(err)
                if action == 'connect_lateral' and 'Access is denied' in message:
                    message = (f'Windows denied access to {self.port.get()}. Use the connected bench window '
                               'or release the port in the other dashboard or serial monitor.')
                link.set(f'Bench link check failed. {message}')
                self.status.set(message)
            elif action in LATERAL_ENABLE_TASKS:
                self.lateral_result.set(f'GPA3 LOW could not be confirmed. {err}')
                self.require_lateral_reconnect('Check GPA3 at the isolated enable probe, then reconnect.')
            elif action in LATERAL_RUN_TASKS:
                self.lateral_result.set(f'Test result unavailable. {err}')
                self.require_lateral_reconnect()
            elif action=='map_lateral':
                self.lateral_result.set(f'GPA3 setup failed. {err}')
            elif action in WIRELESS_MOTION_TASKS:
                self.status.set(str(err))
            elif action in ('start_load', 'zero_encoder', 'sample_sensors', 'capture_lateral'):
                message = str(err)
                if action in ('sample_sensors', 'capture_lateral') or isinstance(err, OSError):
                    try:
                        self.close_bench()
                    except (OSError, ValueError) as close_err:
                        message += f' Closing the bench failed. {close_err}'
                    panel.link.set(f'Sensor stream interrupted. {panel.connection_prompt}')
                panel.status.set(message)
            elif isinstance(err, VerticalBrakeReleaseUnavailable):
                self.brake_activation_requested.clear()
                self.brake_result.set(str(err))
            elif (action=='activate_brake' and self.bench_mode in (VERTICAL_ENCODER_BENCH, WIRELESS_MONITOR)
                  and not self.brake_released):
                self.brake_activation_requested.clear()
                self.brake_result.set(f'Brake stop unconfirmed. {err}')
            elif action in ('read_brake','deactivate_brake','simulate_brake','activate_brake','keep_brake_release'):
                message = str(err)
                try:
                    self.close_bench()
                except (OSError, ValueError) as close_err:
                    message += f' {close_err}'
                self.brake_result.set(message)
                connection = 'ESP32 USB link' if self.bench_mode==BRAKE_BENCH else 'STM32 USB and ESP32 radio link'
                link = panel.link if monitoring or self.bench_mode==VERTICAL_ENCODER_BENCH else self.brake_link
                link.set(f'Check the {connection} and click Connect.')
                self.status.set(link.get())
            else:
                self.bench_result.set(f'Test result unavailable. {err}')
        else:
            if action=='connect':
                self.bench = result
                self.bench_link.set(
                    f"STM32 {result.port} · ESP32 PONG {result.probe_ms:.1f} ms · "
                    f"RF channel {result.config['channel']} / {result.config['rate_kbps']} kbps"
                )
                self.status.set('STM32 bench link checked. Arm the scope before running a test.')
            elif action=='connect_lateral':
                self.bench = result
                self.update_lateral_link()
                self.status.set('ESP32 bench link checked. Prepare the probe before running a test.')
            elif action=='map_lateral':
                self.lateral_confirmed.set(False)
                self.update_lateral_link()
                self.lateral_result.set('GPA3 read back low. Verify the high-to-low enable and physical STOP before powering a motor.')
            elif action=='connect_sensors':
                self.bench = result
                panel.connect(result.port)
                self.sensor_sample_due = 0.
                self.status.set(f'{self.bench_mode} connected.')
            elif action=='sample_sensors':
                if monitoring:
                    self.render_monitor_measurements(*panel.render_monitor_sample(*result))
                    self.update_wireless_motion_controls()
                elif self.bench_mode in WIRELESS_ENCODER_MODES:
                    panel.render_wireless_encoder_sample(result)
                else:
                    panel.render_sample(result)
            elif action=='start_load':
                panel.status.set('HX711 started. Allow the reading to settle before taring.')
            elif action=='zero_encoder':
                panel.zeroed(result)
            elif action in WIRELESS_MOTION_TASKS:
                message = {
                    'enable_wireless_motion': 'Lateral motion armed with the ESP32 transmission-loss watchdog.',
                    'disable_wireless_motion': 'Lateral motion disabled. PWM and enable read back LOW.',
                    'stop_wireless_motion': 'Lateral motion stopped. PWM and enable read back LOW.',
                }.get(action, result)
                self.status.set(message)
                self.sensor_sample_due = 0.
            elif action=='capture_lateral':
                panel.finish_lateral_capture(*result)
            elif action=='connect_brake':
                self.bench = result
                if self.bench_mode == BRAKE_BENCH and isinstance(result, WirelessBrakeBenchTransport):
                    self.mode.set(WIRELESS_BRAKE_BENCH)
                    self.show_bench(WIRELESS_BRAKE_BENCH)
                self.show_brake_status(result.status_at_connect)
                connection = (f'STM32 {result.port} · ESP32 via nRF24' if self.bench_mode==WIRELESS_BRAKE_BENCH
                              else f'ESP32 {result.port}')
                self.brake_link.set(f'{connection} · Brake bench ready')
            elif action in ('read_brake','keep_brake_release') and result is not None:
                if action == 'read_brake' or result != self.brake_status:
                    self.show_brake_status(result)
            elif action=='simulate_brake':
                self.brake_released = False
                self.show_simulated_upper(result)
                self.brake_result.set('Upper switch simulated HIGH. Both outputs read low.' if result else
                                      'Simulated switch released. Both outputs read low.')
            elif action in ('activate_brake','keep_brake_release'):
                self.brake_released = False
                self.brake_activation_requested.clear()
                self.brake_result.set('Both brake release outputs read LOW.')
            elif action=='deactivate_brake':
                self.brake_status = None
                self.brake_released = result
                if result:
                    self.brake_keep_due = time.monotonic() + BRAKE_KEEP_INTERVAL_S
                    if monitoring:
                        self.render_monitor_measurements()
                    elif self.bench_mode == VERTICAL_ENCODER_BENCH:
                        panel.encoder_quality.set('Sensor polling paused during the isolated timing test.')
                    self.brake_result.set(f'{BRAKE_FAST_TEST_MS} ms release test active. Scope the isolated outputs.')
                elif self.brake_activation_requested.is_set():
                    self.brake_activation_requested.clear()
                    self.brake_result.set('Both brake release outputs read LOW.')
                else:
                    self.brake_result.set('Upper switch inhibited the release. Both outputs read low. Check PB2.')
            elif action in LATERAL_ENABLE_TASKS:
                self.update_lateral_link()
                self.lateral_result.set(result)
            elif action in LATERAL_RUN_TASKS:
                self.show_lateral_result(result)
                if result[-1]['idle_levels'] is None:
                    self.require_lateral_reconnect()
                elif self.bench_mode == WIRELESS_LATERAL_BENCH:
                    self.update_lateral_link()
            else:
                self.show_bench_result(result)
            if self.brake_released and self.brake_activation_requested.is_set():
                self.activate_brake()
        if self.close_after_bench:
            self.close()
            return
        if after_refresh is not None and not self.bench_task:
            after_refresh()
        if action not in BENCH_REFRESH_TASKS or after_refresh is not None or self.bench is None or (
                action=='keep_brake_release' and not self.brake_released):
            self.update_bench_controls()

    def show_bench_result(self, result):
        timestamp=datetime.now().astimezone().isoformat(timespec='milliseconds')
        self.bench_rows.append(dict(time=timestamp,port=self.bench.port,**result))
        if result['carrier_hz'] is not None:
            for index, (phase, _, _) in enumerate(PWM_OUTPUTS):
                duty, period, idle = self.bench_cells[index]
                duty.set(f"{result[f'measured_{phase}']}%")
                if result['carrier_hz'] != BENCH_CARRIER_HZ:
                    period.set(f"{result['carrier_hz'] / 1000:g} kHz reported")
                else:
                    period.set('In range' if result['period_ok_mask'] & (1<<index) else 'Out of range')
                idle.set('Low' if result['idle_low_mask'] & (1<<index) else 'High')
            status='PASS' if result['pass'] else 'FAIL'
            detail = f"{result['carrier_hz'] / 1000:g} kHz · ESP32 reply in {result['pc_ms']:.1f} ms"
            if result['carrier_hz'] != BENCH_CARRIER_HZ:
                detail += ' · Load the 10 kHz ESP32 bench firmware.'
            self.bench_result.set(f"{status} · Run {result['run_id']} · {detail}")
        else:
            self.bench_result.set(f"FAIL · Run {result['run_id']} · ESP32 measurements unavailable ({result['reply']})")

    def show_lateral_result(self, rows):
        timestamp=datetime.now().astimezone().isoformat(timespec='milliseconds')
        log = self.wireless_lateral_rows if self.bench_mode==WIRELESS_LATERAL_BENCH else self.lateral_rows
        log.extend(dict(time=timestamp,port=self.bench.port,**row) for row in rows)
        for row in rows:
            pulse, disable, enable, result = self.lateral_cells[row['output']]
            if row['reported_hz'] is not None:
                duty = row['reported_duty_pct']
                ramp = row['test'] in ('scope ramp', 'scope ramp + enable', 'motor ramp')
                duty_text = f'0 → {duty} → 0%' if ramp else f'{duty}%'
                pulse.set(f"{row['reported_hz']/1000:g} kHz / {duty_text}")
            if row['idle_levels']:
                disable.set('Low / restart blocked' if row['blocked_after'] else 'Low')
            if row['enable_off'] == 'unmapped':
                enable.set('Unmapped')
            elif row['enable_off'] == '0':
                enable.set('High → low' if row['enable_on']=='1' else 'Low')
            result.set(row['outcome'].upper())
        last = rows[-1]
        if last['test'] in ('motor', 'motor ramp'):
            delta = last['encoder_delta']
            counts = 'Encoder change unavailable' if delta is None else f'Lateral encoder change {delta:+d} counts'
            if last['encoder_rpm'] is not None:
                counts += f" · Average encoder {last['encoder_rpm']:+.2f} RPM over {last['encoder_window_ms']} ms"
            elif last['transport']=='nRF24' and delta is not None:
                counts += ' · Enter counts/rev to measure RPM on the next test'
            detail = last['detail'] or f"{counts} · GPA3 and PWM read back low"
            self.lateral_result.set(f"{last['outcome'].upper()} · {last['output']} · {detail}")
            return
        passed = sum(row['outcome']=='pass' for row in rows)
        detail = last['detail'] or 'PWM settings reported by the ESP32. Check the waveform at the probe.'
        self.lateral_result.set(f"{passed}/{last['requested_outputs']} checks passed · Run {last['run_id']} · {detail}")

    def update_lateral_link(self, enable_high=False):
        pin = 'GPA3'
        if enable_high:
            enable = f'{pin} read back HIGH'
        elif self.bench.enable == '0':
            enable = f'{pin} read back low'
        elif self.bench_mode == WIRELESS_LATERAL_BENCH and self.bench.enable_mapping_confirmed:
            enable = f'{pin} will be restored when you run the ramp'
        else:
            enable = f'{pin} unmapped'
        connection = (f'STM32 {self.bench.port} · ESP32 via nRF24' if self.bench_mode==WIRELESS_LATERAL_BENCH
                      else f'ESP32 {self.bench.port}')
        self.lateral_link.set(f'{connection} · {enable}')

    def wireless_motion_armed(self):
        return self.bench_mode == WIRELESS_MONITOR and getattr(self.bench, 'motion', None) is not None

    def wireless_motion_ready(self):
        if (not self.bench or self.brake_released or self.brake_confirmed.get() or self.monitor_panel.capture
                or not self.monitor_panel.lateral_zeroed or self.bench_action_after_refresh is not None):
            return False
        if self.bench_task and self.bench_task[0] != 'sample_sensors':
            return False
        previous = self.monitor_panel.previous.get('L')
        return previous is not None and time.monotonic_ns() / 1000 - previous[0] <= 1e6 * self.cfg['telemetry_stale_s']

    def update_wireless_motion_controls(self):
        motion = getattr(self.bench, 'motion', None) if self.bench_mode == WIRELESS_MONITOR else None
        armed = motion is not None
        ready = self.wireless_motion_ready()
        task = self.bench_task[0] if self.bench_task else None
        moving = task == 'run_wireless_motion'
        can_disable = armed and task in (None, 'sample_sensors') and self.bench_action_after_refresh is None
        self.wireless_enable_button.configure(text='Disable lateral' if armed else WIRELESS_ENABLE_LABEL,
                                              state='normal' if (can_disable if armed else ready) else 'disabled')
        self.move_button.configure(state='normal' if armed and ready else 'disabled')
        self.home_button.configure(state='normal' if armed and ready else 'disabled')
        self.stop_button.configure(state='normal' if armed or moving else 'disabled')
        for index, button in enumerate(self.jog_buttons):
            button.configure(state='normal' if armed and ready and index in (1, 2) else 'disabled')
        if moving and armed:
            message = f'Lateral motion active. {motion.link_loss_timeout_ms} ms ESP32 watchdog.'
        elif moving:
            message = 'Checking the lateral stop.'
        elif armed:
            message = (f'Lateral ready. {motion.link_loss_timeout_ms} ms ESP32 watchdog armed.' if ready else
                       'Lateral motion armed. Waiting for live encoder data.')
        elif task == 'enable_wireless_motion':
            message = 'Checking the ESP32 firmware, encoder and idle outputs.'
        elif not self.bench:
            message = 'Connect to the STM32.'
        elif not self.monitor_panel.lateral_zeroed:
            message = 'Click Zero lateral to set the position reference.'
        elif not ready:
            message = 'Finish any active test and wait for a live lateral reading.'
        else:
            message = f'Arms lateral motion. {WIRELESS_LATERAL_MOVE_LIMIT_M:g} m max per move.'
        self.motion_status.set(message)
        self.update_move_fields()
        self.update_manual_fields()

    def toggle_wireless_motion(self):
        if self.bench_mode != WIRELESS_MONITOR or not self.bench:
            return
        if self.defer_during_bench_refresh(lambda: self.guard(self.toggle_wireless_motion)) or self.bench_task:
            return
        if self.wireless_motion_armed():
            self.submit_bench('disable_wireless_motion', self.bench.disable_lateral_motion)
        elif self.wireless_motion_ready():
            self.submit_bench('enable_wireless_motion', self.bench.enable_lateral_motion,
                              self.monitor_panel.lateral_calibration.scale)

    def request_wireless_move(self, target_m, speed_mps, *, relative=False):
        if not self.wireless_motion_armed() or not self.wireless_motion_ready():
            raise ValueError(f'Use {WIRELESS_ENABLE_LABEL} and wait for a fresh lateral encoder sample.')
        if not math.isfinite(target_m) or not 0 < speed_mps <= self.cfg['max_speed_mps']['lateral']:
            raise ValueError('Enter a finite lateral target and a speed within the configured limit.')
        self.lateral_stop_requested.clear()

        def start():
            if self.lateral_stop_requested.is_set() or not self.wireless_motion_armed():
                return
            if not self.wireless_motion_ready():
                self.status.set('Lateral encoder data expired before the move. Try again with a live sample.')
                self.held_key = None
                self.mouse_jog = False
                return
            self.status.set('Sending the lateral move to the ESP32…')
            self.last_motion_ui_tick = time.monotonic()
            self.submit_bench('run_wireless_motion', self.bench.run_lateral_motion, target_m, speed_mps,
                              self.lateral_stop_requested, self.motion_samples.put, relative=relative,
                              ui_responsive=self.wireless_motion_ui_responsive)

        if not self.defer_during_bench_refresh(start):
            start()
        return True

    def wireless_motion_ui_responsive(self):
        return time.monotonic() - self.last_motion_ui_tick <= WIRELESS_MOTION_UI_TIMEOUT_S

    def start_wireless_jog(self, direction):
        return self.request_wireless_move(direction * WIRELESS_LATERAL_MOVE_LIMIT_M,
                                          self.cfg['jog_speed_mps']['lateral'], relative=True)

    def update_move_fields(self):
        mode=self.move_mode.get()
        wireless = self.bench_mode == WIRELESS_MONITOR
        moving = wireless and self.bench_task and self.bench_task[0] == 'run_wireless_motion'
        for index, entry in enumerate(self.move_entries):
            unused = mode==('Hoist only' if index<2 else 'Trolley only')
            entry.configure(state='disabled' if unused or moving else 'normal')
        self.zvd_check.configure(state='disabled' if wireless or mode=='Hoist only' else 'normal')

    def update_manual_fields(self):
        moving = self.bench_mode == WIRELESS_MONITOR and self.bench_task and self.bench_task[0] == 'run_wireless_motion'
        stepping = self.manual_mode.get() == 'step'
        for button in self.manual_mode_buttons:
            button.configure(state='disabled' if moving else 'normal')
        self.step_entry.configure(state='normal' if not moving and stepping else 'disabled')
        self.manual_hint.set('Press a direction once' if stepping else 'Hold a direction to jog')

    def change_manual_mode(self):
        self.end_jog()
        self.update_manual_fields()

    def move(self):
        if self.bench_mode == WIRELESS_MONITOR:
            try:
                target, speed = float(self.s_target.get()), float(self.s_speed.get())
            except ValueError as err:
                raise ValueError('Enter a numeric lateral target and speed.') from err
            self.request_wireless_move(target, speed)
            return
        mode=self.move_mode.get()
        use_s,use_h=mode!='Hoist only',mode!='Trolley only'
        try:
            s,speed_s=(float(self.s_target.get()),float(self.s_speed.get())) if use_s else (None,None)
            h,speed_h=(float(self.h_target.get()),float(self.h_speed.get())) if use_h else (None,None)
        except ValueError as err:
            raise ValueError('Enter numeric targets and speeds for the selected movement.') from err
        self.client.move(mode,s,h,speed_s,speed_h,self.use_zvd.get())

    def home(self):
        if self.bench_mode == WIRELESS_MONITOR:
            self.request_wireless_move(0., self.cfg['jog_speed_mps']['lateral'])
        else:
            self.client.home(HOME_AXES[self.home_axis.get()])

    def stop(self):
        self.held_key=None;self.mouse_jog=False
        if self.bench_mode == WIRELESS_MONITOR:
            self.lateral_stop_requested.set()
            if self.bench_task and self.bench_task[0] == 'run_wireless_motion':
                self.status.set('Stopping lateral motion…')
            elif self.wireless_motion_armed() and not self.defer_during_bench_refresh(self.stop) and not self.bench_task:
                self.submit_bench('stop_wireless_motion', self.bench.stop_lateral_motion)
        else:
            self.guard(self.client.stop)

    def start_direction_step(self, axis, direction):
        wireless = self.bench_mode == WIRELESS_MONITOR
        if (self.bench_visible and not wireless) or (wireless and axis != 'lateral') or self.manual_mode.get() != 'step':
            return

        def step():
            try:
                distance = float(self.step_distance.get())
            except ValueError as err:
                raise ValueError('Enter the step distance in metres.') from err
            if wireless:
                if not math.isfinite(distance) or distance <= 0:
                    raise ValueError('Enter a positive step distance.')
                self.request_wireless_move(direction * distance, self.cfg['jog_speed_mps']['lateral'], relative=True)
            else:
                self.client.move_step(axis, direction, distance, self.use_zvd.get())

        self.guard(step)

    def mouse_start(self,axis,direction):
        if self.bench_mode == WIRELESS_MONITOR:
            if axis != 'lateral':
                return 'break'
            if self.manual_mode.get() == 'step':
                return None
            if not self.mouse_jog and self.held_key is None:
                self.mouse_jog = bool(self.guard(lambda: self.start_wireless_jog(direction)))
            return 'break'
        if self.bench_visible:
            return 'break'
        if self.manual_mode.get() == 'step':
            return None
        if not self.client.jog:
            self.guard(lambda:self.client.start_jog(axis,direction))
            self.mouse_jog=self.client.jog is not None
        return 'break'

    def end_jog(self):
        if self.bench_mode == WIRELESS_MONITOR:
            if self.mouse_jog or self.held_key:
                self.stop()
            return
        if self.mouse_jog or self.held_key or self.client.jog:
            self.mouse_jog=False;self.held_key=None;self.guard(lambda:self.client.stop('Direction released / focus left'))

    def key_press(self,event):
        wireless = self.bench_mode == WIRELESS_MONITOR
        if self.bench_visible:
            if self.bench_mode in LATERAL_MODES and event.keysym=='Escape':
                self.stop_lateral()
                return 'break'
            if wireless and event.keysym=='Escape':
                if self.wireless_motion_armed():
                    self.stop()
                else:
                    self.activate_brake()
                return 'break'
            if not wireless:
                return
        if not wireless and event.keysym in ('space','Escape'):
            self.stop();return 'break'
        direction = DIRECTION_KEYS.get(event.keysym)
        if direction is None or (wireless and direction[0] != 'lateral'):return
        focused=self.root.focus_get()
        if isinstance(focused,(ttk.Entry,tk.Entry,ttk.Combobox,tk.Text)):return
        if event.keysym in self.step_keys_down:
            return 'break'
        if self.manual_mode.get() == 'step':
            self.step_keys_down.add(event.keysym)
            self.start_direction_step(*direction)
        elif wireless:
            if self.held_key is None and not self.mouse_jog and self.guard(lambda: self.start_wireless_jog(direction[1])):
                self.held_key = event.keysym
        elif self.held_key is None and not self.client.jog:
            self.guard(lambda:self.client.start_jog(*direction))
            if self.client.jog:self.held_key=event.keysym
        return 'break'

    def key_release(self,event):
        self.step_keys_down.discard(event.keysym)
        if event.keysym==self.held_key:self.end_jog();return 'break'

    def focus_check(self):
        if self.closing:
            return
        # A ttk dropdown can focus a widget created directly by Tk.
        focused = self.root.tk.call('focus', '-displayof', str(self.root))
        if not focused or focused == 'none':
            self.step_keys_down.clear()
            self.end_jog()
            if self.bench_task and self.bench_task[0]=='run_lateral_motor':
                self.stop_lateral()

    def pause_link(self):
        if isinstance(self.client.transport,SimulationTransport):
            self.client.transport.device.advance(self.client.clock())
            self.client.transport.paused=self.pause.get()
            self.client.event('Demo link '+('paused' if self.pause.get() else 'restored; reset/recover before motion'))
        else:self.pause.set(False)

    def set_demo_connection_fault(self):
        transport = self.client.transport
        if isinstance(transport, SimulationTransport) and transport.device.power_lost_at is None:
            transport.device.advance(self.client.clock())
            transport.device.connection_loss_fault_enabled = self.connection_loss_armed.get()
            state = 'armed' if self.connection_loss_armed.get() else 'disarmed'
            self.client.event(f'Simulated connection loss fault {state}.')

    def set_demo_power_loss(self):
        transport = self.client.transport
        if isinstance(transport, SimulationTransport) and transport.device.connection_loss_fault_enabled:
            active = self.demo_power_loss.get()
            transport.set_power_loss(active, self.client.clock())
            state = 'cut' if active else 'restored'
            self.client.event(f'Simulated ESP32 power {state}.')

    def show_simulated_connection_fault(self, transport):
        if not isinstance(transport, SimulationTransport):
            self.sim_loss_check.configure(state='disabled')
            self.sim_power_check.configure(state='disabled')
            self.connection_loss_status.set('')
            return
        device = transport.device
        self.sim_loss_check.configure(state='normal' if device.power_lost_at is None else 'disabled')
        self.sim_power_check.configure(state='normal' if device.connection_loss_fault_enabled else 'disabled')
        if device.faults.intersection(('LINK_TIMEOUT', 'ESP32_POWER_LOSS')):
            fault = 'Power loss' if 'ESP32_POWER_LOSS' in device.faults else 'Link loss'
            self.connection_loss_status.set(f'{fault} latched · {device.state.lower()} · brake {device.brake.lower()}')
        else:
            self.connection_loss_status.set('Armed' if device.connection_loss_fault_enabled else '')

    def demo_fault(self):
        transport=self.client.transport
        if isinstance(transport,SimulationTransport):
            transport.device.set_fault_source(not transport.device.fault_source)
            self.client.event('Demo fault source '+('active' if transport.device.fault_source else 'cleared; FAULT_RESET still required'))

    def export(self):
        prefix='REII_dashboard_'
        if self.bench_visible:
            if self.bench_mode==WIRELESS_MONITOR:
                rows, fields, prefix = self.monitor_panel.rows, MONITOR_FIELDS, 'REII_wireless_monitor_'
            elif self.bench_mode==WIRELESS_LATERAL_BENCH:
                rows, fields, prefix = self.wireless_lateral_rows, LATERAL_FIELDS, 'REII_wireless_lateral_pwm_bench_'
            elif self.bench_mode==LATERAL_BENCH:
                rows, fields, prefix = self.lateral_rows, LATERAL_FIELDS, 'REII_lateral_pwm_bench_'
            elif self.bench_mode in WIRELESS_ENCODER_MODES:
                view, _ = SENSOR_MODES[self.bench_mode]
                rows = self.sensor_panel.wireless_rows[view]
                fields, prefix = WIRELESS_ENCODER_MODES[self.bench_mode], f'REII_{view}_encoder_bench_'
            elif self.bench_mode in SENSOR_MODES:
                rows, fields, prefix = self.sensor_panel.rows, SAMPLE_FIELDS, 'REII_sensor_bench_'
            else:
                rows, fields, prefix = self.bench_rows, PWM_FIELDS, 'REII_pwm_bench_'
            if not rows:
                self.status.set('Collect bench readings before exporting.')
                return
        path=filedialog.asksaveasfilename(parent=self.root,defaultextension='.csv',filetypes=[('CSV log','*.csv')],
            initialfile=prefix+datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv')
        if not path:
            return
        try:
            if self.bench_visible:
                with Path(path).open('w',newline='',encoding='utf-8-sig') as stream:
                    writer=csv.DictWriter(stream,fieldnames=['time','port',*fields])
                    writer.writeheader()
                    writer.writerows(rows)
            else:
                self.client.export_csv(path)
            notice=f'Log saved to {path}'
        except (ValueError,OSError) as err:
            notice=f'Export failed. {err}'
        self.status.set(notice)
        if not self.bench_visible:self.client.notice=notice

    def draw_course(self):
        canvas=self.canvas;canvas.delete('all');w=max(400,canvas.winfo_width());h=max(250,canvas.winfo_height())
        pad_l,pad_r,pad_t,pad_b=70,28,66,54
        lo,hi=self.cfg['s_limits_m'];max_h=self.cfg['rail_height_m']+.3
        x=lambda s:pad_l+(s-lo)/(hi-lo)*(w-pad_l-pad_r)
        y=lambda z:h-pad_b-z/max_h*(h-pad_t-pad_b)
        canvas.create_text(18,20,anchor='w',text='Distance along rail and payload height',font=('Segoe UI',11,'bold'),fill=INK)
        map_caption='Example map' if self.client.mode=='Simulation' else ('Configured course map' if self.cfg['hardware_map_verified'] else 'Unverified map - hardware motion disabled')
        canvas.create_text(18,40,anchor='w',text=map_caption,font=('Segoe UI',9),fill=MUTED)
        for i in range(7):
            s=lo+(hi-lo)*i/6
            canvas.create_line(x(s),y(0),x(s),y(self.cfg['rail_height_m']),fill='#eef3f6')
            canvas.create_text(x(s),h-pad_b+18,text='{:.1f}'.format(s),font=('Segoe UI',9),fill=MUTED)
        for i in range(5):
            z=self.cfg['rail_height_m']*i/4
            canvas.create_line(x(lo),y(z),x(hi),y(z),fill='#eef3f6')
            canvas.create_text(pad_l-10,y(z),anchor='e',text='{:.1f}'.format(z),font=('Segoe UI',9),fill=MUTED)
        canvas.create_text(w/2,h-10,text='Rail distance s (m)',font=('Segoe UI',9),fill=MUTED)
        canvas.create_text(9,h/2,anchor='w',text='Height\n(m)',font=('Segoe UI',9),fill=MUTED)
        for r in expanded_obstacles(self.cfg):
            canvas.create_rectangle(x(max(lo,r[0])),y(r[3]),x(min(hi,r[1])),y(max(0,r[2])),fill='#fff0df',outline=ORANGE,dash=(5,3))
        for r in self.cfg['obstacles_sh_m']:
            canvas.create_rectangle(x(r[0]),y(r[3]),x(r[1]),y(r[2]),fill='#95a9b5',outline='#6e8796')
        if self.client.route:
            points=[]
            for p in self.client.route:points.extend((x(p[0]),y(p[1])))
            if len(points)>=4:canvas.create_line(*points,fill=BLUE,width=2,dash=(5,4))
        rail_y=y(self.cfg['rail_height_m'])
        canvas.create_line(x(lo),rail_y,x(hi),rail_y,fill=INK,width=4)
        t=self.client.telemetry
        if t and t['valid']['s'] and t['valid']['h']:
            s,z=t['s_m'],t['h_m']
            color=TEAL if self.client.fresh() else '#aab6bf'
            length=self.cfg['rail_height_m']-z
            sway_deg=t.get('sway_deg')
            sway=math.radians(sway_deg) if sway_deg is not None else 0.
            bob_s=s+length*math.sin(sway);bob_h=self.cfg['rail_height_m']-length*math.cos(sway)
            canvas.create_line(x(s),rail_y,x(bob_s),y(bob_h),width=2,fill=color)
            canvas.create_rectangle(x(s)-18,rail_y-10,x(s)+18,rail_y+10,fill=color,outline=color)
            hw=self.cfg['payload_half_width_m']*(w-pad_l-pad_r)/(hi-lo)
            hh=self.cfg['payload_half_height_m']*(h-pad_t-pad_b)/max_h
            canvas.create_rectangle(x(bob_s)-hw,y(bob_h)-hh,x(bob_s)+hw,y(bob_h)+hh,fill=color,outline=WHITE,width=2)
            if sway_deg is not None:
                caption='Simulated sway {:.2f}°'.format(sway_deg)
                canvas.create_text(w-20,40,anchor='e',text=caption,font=('Segoe UI',9),fill=MUTED)
        canvas.create_text(18,56,anchor='w',text='Orange shows the assumed clearance envelope',font=('Segoe UI',9),fill='#ae6420')

    def draw_trend(self):
        c=self.trend;c.delete('all');w=max(450,c.winfo_width());h=max(260,c.winfo_height())
        c.create_text(18,22,anchor='w',text='RECENT TELEMETRY',font=('Segoe UI',12,'bold'),fill=INK)
        if len(self.history)<2:
            c.create_text(w/2,h/2,text='Waiting for telemetry...',fill=MUTED,font=('Segoe UI',12));return
        sway_label='Simulated sway (deg)' if self.client.mode=='Simulation' else 'Sway (deg)'
        series=[('Trolley position (m)',1,TEAL),('Payload height (m)',2,BLUE),(sway_label,3,ORANGE)]
        tmax=self.history[-1][0];tmin=max(self.history[0][0],tmax-25)
        recent=[p for p in self.history if p[0]>=tmin];span=max(.1,tmax-tmin)
        for row,(label,index,color) in enumerate(series):
            top=60+row*(h-90)/3;bottom=top+(h-90)/3-32
            vals=[p[index] for p in recent if p[index] is not None]
            c.create_text(18,top-10,anchor='w',text=label,font=('Segoe UI',9,'bold'),fill=color)
            if len(vals)<2:
                c.create_text(w/2,(top+bottom)/2,text='Unavailable',fill=MUTED);continue
            low,high=min(vals),max(vals);margin=max(.02,(high-low)*.15);low-=margin;high+=margin
            c.create_line(65,bottom,w-22,bottom,fill=BORDER)
            pts=[]
            for p in recent:
                if p[index] is None:
                    if len(pts)>=4:c.create_line(*pts,fill=color,width=2)
                    pts=[]
                else:
                    pts.extend((65+(p[0]-tmin)/span*(w-90),bottom-(p[index]-low)/(high-low)*(bottom-top)))
            if len(pts)>=4:c.create_line(*pts,fill=color,width=2)
            c.create_text(58,top,anchor='e',text='{:.2f}'.format(high),font=('Segoe UI',8),fill=MUTED)
            c.create_text(58,bottom,anchor='e',text='{:.2f}'.format(low),font=('Segoe UI',8),fill=MUTED)
        c.create_text(w/2,h-15,text='Last 25 seconds | PC receipt time',font=('Segoe UI',9),fill=MUTED)

    def refresh_logs(self):
        records=list(self.client.commands.values())[-160:]
        verifying=self.client.active_id if self.client.confirm else None
        signature=(verifying,tuple((r['id'],r['status'],r['detail']) for r in records))
        if signature!=self.last_signature:
            for item in self.tree.get_children():self.tree.delete(item)
            for rec in records:
                status='VERIFYING' if rec['id']==verifying else rec['status']
                self.tree.insert('',tk.END,values=(rec['id'],rec['kind'],rec['message'].get('axis','all'),status,rec['detail']))
            self.last_signature=signature
            children=self.tree.get_children()
            if children:self.tree.see(children[-1])
        latest=self.client.events[-1] if self.client.events else None
        if latest!=self.last_event:
            self.event_text.configure(state='normal');self.event_text.delete('1.0',tk.END)
            for stamp,text in self.client.events:self.event_text.insert(tk.END,stamp+'  '+text+'\n')
            self.event_text.configure(state='disabled');self.event_text.see(tk.END);self.last_event=latest

    def render_monitor_measurements(self, distance=None, mass=None, lateral_distance=None, lateral_speed=None, *, motion=False):
        values = {'hoist_distance': distance, 'load': mass, 's': lateral_distance, 'speed_s': lateral_speed}
        for key, (var, label, unit, quality) in self.cards.items():
            value = values.get(key)
            var.set(f'{value:.3f} {unit}' if value is not None else f'— {unit}')
            label.configure(foreground=INK if value is not None else MUTED)
            if value is not None:
                wheel_estimate = (key in ('s', 'speed_s') and self.monitor_panel.lateral_calibration.using_wheel_estimate)
                quality.set('Live · wheel estimate' if wheel_estimate else 'Live')
            elif motion and key in ('hoist_distance', 'load'):
                quality.set('Paused during lateral motion')
            elif key not in values or self.bench is None:
                quality.set('Unavailable')
            elif key == 'hoist_distance' and not self.monitor_panel.hoist_zeroed:
                quality.set('Set zero')
            elif key in ('s', 'speed_s') and self.brake_released:
                quality.set('Paused during release')
            elif key == 's' and not self.monitor_panel.lateral_zeroed:
                quality.set('Set zero')
            elif key == 'load' and self.brake_released:
                quality.set('Paused during release')
            elif key == 'load' and self.monitor_panel.load_quality == 'unverified':
                quality.set('Start HX711')
            elif key == 'load' and self.monitor_panel.calibration.offset is None:
                quality.set('Tare empty')
            elif key == 'load' and self.monitor_panel.calibration.scale is None:
                quality.set('Calibration needed')
            else:
                quality.set('Waiting for sample')
        self.state_line.set('Isolated radio timing test active. Sensor polling paused.'
                            if self.brake_released
                            else 'Travel is relative to each encoder zero. Powered braking requires drive-stop feedback.')

    def tick(self):
        if self.closing:return
        self.last_motion_ui_tick = time.monotonic()
        self.poll_bench()
        if self.closing:return
        if self.bench_visible:
            now = time.monotonic()
            brake_test_active = self.brake_released or (self.bench_task and self.bench_task[0] == 'deactivate_brake')
            if self.brake_released and not self.bench_task and now >= self.brake_keep_due:
                self.brake_keep_due = now + BRAKE_KEEP_INTERVAL_S
                self.submit_bench('keep_brake_release', self.bench.keep_release, self.brake_activation_requested)
            if ((self.bench_mode in SENSOR_MODES or self.bench_mode==WIRELESS_MONITOR)
                    and self.bench and not self.bench_task and not brake_test_active and now >= self.sensor_sample_due):
                self.sensor_sample_due = now + SENSOR_SAMPLE_INTERVAL_S
                if self.bench_mode==WIRELESS_MONITOR:
                    self.submit_bench('sample_sensors', self.bench.read_dashboard_sample, self.brake_released,
                                      self.monitor_panel.capture is not None)
                else:
                    self.submit_bench('sample_sensors', self.bench.read_sample)
            checking = self.bench_task and self.bench_task[0] not in BENCH_REFRESH_TASKS
            if self.bench_mode == WIRELESS_LATERAL_BENCH and self.bench:
                checking = False
            state='CHECKING' if checking else ('CONNECTED' if self.bench else 'DISCONNECTED')
            title=self.bench_mode.upper()
            badge = f'{title}  |  {state}'
            if self.badge.get() != badge:
                self.badge.set(badge)
            self.root.after(10 if brake_test_active else 30, self.tick)
            return

        self.client.pump();now=time.monotonic();t=self.client.telemetry;fresh=self.client.fresh()
        if t and self.client.sample_id!=self.last_sample:
            self.history.append((now,t['s_m'] if t['valid'].get('s') else None,t['h_m'] if t['valid'].get('h') else None,t.get('sway_deg') if t.get('simulated') else None));self.last_sample=self.client.sample_id
        for key,(var,label,unit,quality) in self.cards.items():
            good=t is not None and t['valid'][key]
            var.set('{:.3f} {}'.format(t[MEASUREMENTS[key]],unit) if good else '— '+unit)
            label.configure(foreground=INK if good and fresh else MUTED)
            if t is None:
                quality.set('Waiting' if self.client.transport else 'Unavailable')
            elif not fresh:
                quality.set('Stale')
            elif good:
                quality.set('Simulated' if t['simulated'] else 'Live')
            else:
                quality.set('Unavailable' if t['available'].get(key) is False else 'Invalid')
        mode=self.client.mode
        origin='SIMULATION' if mode=='Simulation' else mode.upper()+(' / SIMULATED DATA' if t and t.get('simulated') else '')
        if mode=='Disconnected':
            self.badge.set('DISCONNECTED')
        else:
            self.badge.set(origin+'  |  '+('LIVE' if fresh else ('STALE' if t else 'WAITING')))
        if t:
            refs=t.get('referenced',{})
            old='' if fresh else 'Last reported  |  '
            brake=(t['brake_requested'] or 'Unavailable').removesuffix(' REQUESTED')
            self.state_line.set(
                f"{old}{t['state']}  |  Reference  Trolley {'valid' if refs.get('lateral') else 'needed'} / "
                f"Hoist {'valid' if refs.get('hoist') else 'needed'}  |  Brake request  {brake}  |  "
                f"Faults  {', '.join(t['faults']) or 'None'}"
            )
        else:self.state_line.set('Waiting for controller telemetry' if self.client.transport else 'Controller disconnected')
        hardware_block=mode=='USB serial' and (not self.cfg['hardware_motion_enabled'] or not self.cfg['hardware_map_verified'])
        enabled=fresh and not hardware_block and (mode!='USB serial' or not t['simulated'])
        for btn in [self.move_button,self.home_button,self.reset_button,*self.jog_buttons]:btn.configure(state='normal' if enabled else 'disabled')
        brake_supported = self.client.ready and self.client.capabilities.get('manual_brake') is True
        self.main_brake_activate.configure(state='normal' if brake_supported else 'disabled')
        can_release = brake_supported and enabled and self.client.idle() and not self.client.tripped
        self.main_brake_run.configure(state='normal' if can_release else 'disabled')
        is_sim=isinstance(self.client.transport,SimulationTransport)
        self.show_simulated_connection_fault(self.client.transport)
        self.pause_check.configure(state='normal' if is_sim else 'disabled');self.fault_button.configure(state='normal' if is_sim else 'disabled')
        if is_sim:self.fault_button.configure(text='Clear demo fault source' if self.client.transport.device.fault_source else 'Inject demo fault')
        notice=self.client.notice or 'Ready'
        if hardware_block and fresh:notice+='  |  USB monitoring only. Hardware motion is disabled.'
        self.status.set(notice)
        if now-self.last_render>.15:
            self.draw_course();self.draw_trend();self.refresh_logs();self.last_render=now
        self.root.after(30,self.tick)

    def close(self):
        if self.closing:return
        if self.bench_task:
            self.close_after_bench=True
            if self.bench_task[0] == 'run_wireless_motion':
                self.stop()
            else:
                self.stop_lateral()
                self.activate_brake()
            return
        self.closing=True
        try:self.close_bench()
        except (ValueError,OSError):pass
        try:self.client.disconnect()
        except (ValueError,OSError):pass
        self.bench_pool.shutdown(wait=False)
        self.root.destroy()


def main():
    parser = ArgumentParser(description='Run the REII crane dashboard.')
    parser.add_argument('--wireless', action='store_true',
                        help='open the Wireless dashboard in a disconnected state')
    args = parser.parse_args()
    try:
        cfg=load_config(ROOT/'dashboard_config.json')
    except (ValueError,OSError,KeyError,TypeError) as err:
        print('Configuration error:',err);return 1
    try:
        root=tk.Tk()
    except tk.TclError as err:
        print('Tkinter could not open a display:',err)
        print('Check Tkinter with: py -m tkinter');return 1
    Dashboard(root, cfg, start_wireless=args.wireless)
    root.mainloop()
    return 0


if __name__=='__main__':
    sys.exit(main())
