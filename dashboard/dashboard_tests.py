"""Tests of the ACTUAL dashboard client/simulator code; no real hardware/Tk GUI."""
import copy
import csv
import io
import json
import math
from pathlib import Path
import tempfile
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from dashboard_core import (DashboardClient,PROTOCOL,load_config,validate_config,
    route_clear,plan_route,zvd_parameters,shaped_reference,motion_parameters,JsonLineParser)
from dashboard_transports import (LATERAL_OUTPUTS, BrakeBenchTransport, BrakeReleaseInterrupted, LateralEnableMappingLost, LateralPwmBenchTransport,
    PwmBenchTransport, SensorBenchSample, SensorBenchTransport, SimulationTransport, WirelessBrakeBenchTransport,
    WirelessLateralEncoderBenchTransport, WirelessLateralMotionTransport, WirelessLateralPwmBenchTransport, WirelessLoadBenchTransport,
    VerticalBrakeReleaseUnavailable, WirelessMonitorTransport, WirelessVerticalEncoderBenchTransport, connect_brake_bench)
from sensor_bench_panel import CAPTURE_SAMPLES, LoadCapture, LoadCellCalibration, SensorBenchPanel, hoist_pulley_scale
from sensor_measurements import (
    LateralTravelCalibration, load_hx711_scale, load_lateral_scale, save_hx711_scale, save_lateral_scale,
)

ROOT=Path(__file__).resolve().parent


class Clock:
    def __init__(self):self.now=0.
    def __call__(self):return self.now


class DashboardTests(unittest.TestCase):
    def setUp(self):
        self.c=load_config(ROOT/'dashboard_config.json');self.clock=Clock()
        self.app=DashboardClient(self.c,self.clock)
        self.link=SimulationTransport(self.c,self.clock())
        self.app.connect(self.link,'Simulation');self.app.pump()

    def advance(self,seconds):
        end=self.clock.now+seconds
        while self.clock.now<end-1e-9:
            self.clock.now=min(end,self.clock.now+.02);self.app.pump()

    def test_main_brake_requests_hold_release_and_safe_link_loss(self):
        release = self.app.request_brake(False)
        self.app.pump()
        self.assertEqual(self.app.commands[release]['status'], 'COMPLETED')
        self.assertEqual(self.app.telemetry['brake_requested'], 'RELEASE REQUESTED')
        hold = self.app.request_brake(True)
        self.app.pump()
        self.assertEqual(self.app.commands[hold]['status'], 'COMPLETED')
        self.assertEqual(self.app.telemetry['brake_requested'], 'HOLD REQUESTED')
        self.app.request_brake(False)
        self.app.pump()
        self.link.paused = True
        self.advance(1.0)
        self.assertEqual(self.link.device.brake, 'HOLD REQUESTED')
        self.assertTrue(self.app.tripped)

    def test_main_brake_requires_controller_support_and_keeps_hardware_release_gated(self):
        self.app.capabilities.pop('manual_brake')
        with self.assertRaisesRegex(ValueError, 'advertise manual brake'):
            self.app.request_brake(True)
        self.app.capabilities['manual_brake'] = True
        self.app.mode = 'USB serial'
        self.app.telemetry['simulated'] = False
        with self.assertRaisesRegex(ValueError, 'Hardware motion is disabled'):
            self.app.request_brake(False)

    def test_main_brake_hold_interrupts_the_active_route_and_confirms_after_stopping(self):
        self.app.home('both')
        self.advance(.4)
        motion = self.app.active_id
        self.assertGreater(self.link.device.vh, 0)
        hold = self.app.request_brake(True)
        self.app.pump()
        self.assertEqual(self.app.commands[motion]['status'], 'CANCELLED')
        self.assertEqual(self.app.commands[hold]['status'], 'ACCEPTED')
        self.assertFalse(self.app.queue)
        self.advance(1)
        self.assertEqual(self.app.commands[hold]['status'], 'COMPLETED')
        self.assertEqual(self.app.telemetry['brake_requested'], 'HOLD REQUESTED')

    def home(self):
        self.app.home_both();self.advance(18)
        self.assertTrue(self.app.idle());self.assertTrue(all(self.app.telemetry['referenced'].values()))
        self.assertIsNone(self.app.active_id);self.assertFalse(self.app.queue)

    def test_handshake_and_simulated_labels(self):
        self.assertTrue(self.app.ready);self.assertTrue(self.app.fresh())
        self.assertTrue(self.app.telemetry['simulated'])

    def test_homing_is_needed_before_move(self):
        with self.assertRaises(ValueError):self.app.move('Planned route',2.7,.45,.2,.15)

    def test_home_both_uses_feedback_confirmed_sequence(self):
        self.home()
        homes=[r for r in self.app.commands.values() if r['kind']=='HOME']
        self.assertEqual([r['message']['axis'] for r in homes],['hoist','lateral'])
        self.assertTrue(all(r['status']=='COMPLETED' for r in homes))

    def test_home_one_axis_can_begin_without_valid_position(self):
        packet=copy.deepcopy(self.app.telemetry)
        packet.update(sample_id=packet['sample_id']+1, h_m=None)
        packet['valid']['h']=False
        self.app._process(packet)
        self.app.home('hoist')
        self.advance(12)
        self.assertEqual(self.app.telemetry['referenced'],{'hoist':True,'lateral':False})
        self.assertEqual([r['message']['axis'] for r in self.app.commands.values()],['hoist'])

    def test_complete_planned_route(self):
        self.home();self.app.move('Planned route',2.7,.45,.2,.15)
        self.advance(38)
        self.assertTrue(self.app.idle());self.assertFalse(self.app.queue);self.assertIsNone(self.app.active_id)
        self.assertAlmostEqual(self.app.telemetry['s_m'],2.7,places=6)
        self.assertAlmostEqual(self.app.telemetry['h_m'],.45,places=6)

    def test_return_route_raises_before_crossing_obstacle(self):
        self.home();self.app.move('Planned route',2.7,.45,.2,.15);self.advance(38)
        self.app.move('Planned route',.3,.45,.2,.15)
        commands=list(self.app.commands.values())
        self.assertEqual(commands[-1]['message']['axis'],'hoist')
        self.assertGreater(commands[-1]['message']['target_m'],.9)
        self.advance(40);self.assertTrue(self.app.idle());self.assertAlmostEqual(self.app.telemetry['s_m'],.3,places=6)

    def test_invalid_speed_and_nan_are_rejected(self):
        self.home()
        with self.assertRaises(ValueError):self.app.move('Trolley only',1.0,1.45,.31,.15)
        with self.assertRaises(ValueError):self.app.move('Trolley only',float('nan'),1.45,.2,.15)

    def test_single_axis_move_uses_only_its_target_and_speed(self):
        self.home()
        self.app.move('Trolley only',1.0,None,.2,None)
        self.advance(15)
        self.assertAlmostEqual(self.app.telemetry['s_m'],1.0)

    def test_distance_steps_use_the_latest_position_and_the_axis_jog_speed(self):
        self.home()
        for axis, direction, distance in (('lateral', 1, .4), ('lateral', -1, .1),
                                          ('hoist', -1, .15), ('hoist', 1, .1)):
            position = 's_m' if axis == 'lateral' else 'h_m'
            other = 'h_m' if axis == 'lateral' else 's_m'
            target = self.app.telemetry[position] + direction * distance
            other_position = self.app.telemetry[other]
            self.app.move_step(axis, direction, distance)
            command = self.app.commands[self.app.active_id]['message']
            self.assertEqual((command['type'], command['axis']), ('MOVE', axis))
            self.assertAlmostEqual(command['target_m'], target)
            self.assertEqual(command['speed_mps'], self.c['jog_speed_mps'][axis])
            self.advance(10)
            self.assertIsNone(self.app.active_id)
            self.assertAlmostEqual(self.app.telemetry[position], target)
            self.assertAlmostEqual(self.app.telemetry[other], other_position)

    def test_distance_steps_keep_reference_limit_and_obstacle_checks(self):
        with self.assertRaisesRegex(ValueError, 'HOME both axes'):
            self.app.move_step('lateral', 1, .1)
        self.home()
        with self.assertRaisesRegex(ValueError, 'Outside permitted travel'):
            self.app.move_step('lateral', -1, .1)
        for distance in (0, -.1, float('nan')):
            with self.subTest(distance=distance), self.assertRaises(ValueError):
                self.app.move_step('lateral', 1, distance)
        self.app.move('Hoist only', None, .45, None, .15)
        self.advance(12)
        command_count = len(self.app.commands)
        with self.assertRaisesRegex(ValueError, 'expanded obstacle'):
            self.app.move_step('lateral', 1, 2)
        self.assertEqual(len(self.app.commands), command_count)

    def test_stop_cancels_pending_motion_retries(self):
        self.home();self.link.paused=True
        self.app.move('Trolley only',2.0,1.45,.2,.15)
        cid=self.app.active_id;self.app.stop();self.advance(.3)
        self.assertEqual(self.app.commands[cid]['status'],'CANCELLED')
        self.assertEqual(self.app.commands[cid]['attempts'],1)
        self.assertFalse(self.app.queue)

    def test_focus_release_equivalent_stop(self):
        self.home();self.app.start_jog('lateral',1);self.advance(.25)
        self.app.stop('Direction released');self.advance(1)
        self.assertAlmostEqual(self.link.device.vs,0.,places=6);self.assertIsNone(self.app.jog)

    def test_held_jog_renews_then_release_stops(self):
        self.home();self.app.start_jog('lateral',1);self.advance(.9)
        self.assertEqual(self.link.device.state,'JOGGING')
        self.app.stop();self.advance(1)
        self.assertTrue(self.app.idle())

    def test_link_pause_does_not_resume_motion(self):
        self.home();self.app.start_jog('lateral',1);self.advance(.3)
        self.link.paused=True;self.advance(1.1)
        self.assertFalse(self.app.fresh());self.assertTrue(self.app.tripped)
        self.link.paused=False;self.advance(.3)
        self.assertIn('LINK_TIMEOUT',self.app.telemetry['faults'])
        self.assertAlmostEqual(self.link.device.vs,0.,places=6)
        self.assertIsNone(self.app.jog);self.assertFalse(self.app.queue)
        self.app.fault_reset();self.advance(.3)
        self.assertFalse(self.app.tripped);self.assertTrue(self.app.idle())

    def test_armed_link_loss_starts_a_controlled_stop_at_100_ms(self):
        self.home()
        device = self.link.device
        device.connection_loss_fault_enabled = True
        self.app.move_step('lateral', 1, .8, zvd=False)
        self.advance(1)
        self.link.paused = True
        start = device.radio_lost_at
        self.clock.now = start + .099
        self.app.pump()
        speed_before_stop = device.vs
        self.assertEqual(device.state, 'MOVING')
        self.assertNotIn('LINK_TIMEOUT', device.faults)
        self.clock.now = start + .100
        self.app.pump()
        self.assertEqual(device.state, 'STOPPING')
        self.assertIn('LINK_TIMEOUT', device.faults)
        self.assertEqual(device.brake, 'HOLD REQUESTED')
        self.assertGreater(device.vs, 0)
        self.assertLess(device.vs, speed_before_stop)

        self.link.paused = False
        self.advance(1)
        self.assertEqual(device.state, 'FAULT')
        self.assertEqual(device.vs, 0)
        self.assertIsNone(device.profile)
        self.assertIn('LINK_TIMEOUT', device.faults)
        self.app.fault_reset()
        self.advance(.3)
        self.assertTrue(self.app.idle())
        self.assertIsNone(device.profile)

    def test_simulated_power_cut_clears_brake_release_and_requires_reset_after_restoration(self):
        device = self.link.device
        device.connection_loss_fault_enabled = True
        self.app.request_brake(False)
        self.app.pump()
        self.assertEqual(device.brake, 'RELEASE REQUESTED')

        self.link.set_power_loss(True, self.clock())
        self.advance(.09)
        self.assertEqual(device.brake, 'RELEASE REQUESTED')
        self.link.set_power_loss(False, self.clock())
        self.advance(.1)
        self.assertNotIn('ESP32_POWER_LOSS', device.faults)

        self.link.set_power_loss(True, self.clock())
        self.advance(.101)
        self.assertEqual(device.brake, 'HOLD REQUESTED')
        self.assertIn('ESP32_POWER_LOSS', device.faults)
        self.link.set_power_loss(False, self.clock())
        self.advance(.3)
        self.assertEqual(device.faults, {'ESP32_POWER_LOSS'})
        self.assertEqual(self.app.telemetry['state'], 'FAULT')
        self.app.fault_reset()
        self.advance(.3)
        self.assertTrue(self.app.idle())
        self.assertEqual(device.brake, 'HOLD REQUESTED')

    def test_return_link_loss_withholds_active_even_when_stop_is_lost(self):
        self.home()
        self.app.move('Trolley only',2.7,None,.2,None)
        self.advance(.2)
        original_send=self.link.send
        original_poll=self.link.poll

        def send_without_stop(message, now):
            if message['type']!='STOP':
                original_send(message,now)

        def drop_replies(now):
            original_poll(now)
            return []

        with patch.object(self.link,'poll',side_effect=drop_replies), patch.object(self.link,'send',side_effect=send_without_stop):
            self.advance(2.0)
        self.assertIn('LINK_TIMEOUT',self.link.device.faults)
        self.assertAlmostEqual(self.link.device.vs,0.0)
        self.assertTrue(self.app.tripped)

    def test_demo_drive_fault_requires_cause_clear_and_reset(self):
        self.home();self.link.device.set_fault_source(True);self.advance(.2)
        self.app.fault_reset();self.advance(.2)
        self.assertTrue(self.app.telemetry['faults'])
        self.link.device.set_fault_source(False);self.app.fault_reset();self.advance(.3)
        self.assertFalse(self.app.telemetry['faults']);self.assertFalse(self.link.device.profile)

    def test_reconnect_does_not_replay_old_queue(self):
        self.home();self.app.move('Trolley only',2.0,1.45,.2,.15);self.advance(.2)
        old=self.app.session;self.app.disconnect()
        link=SimulationTransport(self.c,self.clock());self.app.connect(link,'Simulation');self.advance(.2)
        self.assertNotEqual(old,self.app.session);self.assertFalse(self.app.queue);self.assertIsNone(self.app.active_id)
        self.assertFalse(all(self.app.telemetry['referenced'].values()))

    def test_reconnect_discards_pending_stop_and_reset(self):
        self.link.paused=True
        self.app.fault_reset()
        self.app.disconnect()
        link=SimulationTransport(self.c,self.clock())
        with patch.object(link,'send',wraps=link.send) as send:
            self.app.connect(link,'Simulation')
            self.advance(1.5)
        self.assertEqual({call.args[0]['type'] for call in send.call_args_list},{'HELLO','ACTIVE'})

    def test_hardware_motion_is_disabled_by_default(self):
        self.home();self.app.mode='USB serial';self.app.telemetry['simulated']=False
        with self.assertRaisesRegex(ValueError,'disabled'):self.app.move('Trolley only',1.0,1.45,.2,.15)

    def test_hardware_map_gate(self):
        self.home();self.app.mode='USB serial';self.app.telemetry['simulated']=False;self.c['hardware_motion_enabled']=True
        with self.assertRaisesRegex(ValueError,'map'):self.app.move('Trolley only',1.0,1.45,.2,.15)

    def test_simulated_usb_data_cannot_authorise_motion(self):
        self.home();self.app.mode='USB serial';self.c['hardware_motion_enabled']=True;self.c['hardware_map_verified']=True
        with self.assertRaisesRegex(ValueError,'Simulated'):self.app.move('Trolley only',1.,1.45,.2,.15)

    def test_handshake_requires_separate_jog_lease(self):
        app=DashboardClient(self.c,self.clock);link=SimulationTransport(self.c,self.clock())
        app.connect(link,'Simulation');link.device.outbox.clear()
        app._process(dict(type='HELLO_ACK',protocol=PROTOCOL,session=app.session,boot_id='x',controller='ESP32-S3',capabilities={'command_status':True,'local_watchdog':True,'jog_lease':False}))
        self.assertFalse(app.ready)

    def test_duplicate_telemetry_cannot_keep_data_fresh(self):
        packet=copy.deepcopy(self.app.telemetry)
        self.clock.now+=.8;self.app._process(packet)
        self.assertFalse(self.app.fresh())

    def test_invalid_null_channel_is_displayable_but_blocks_motion(self):
        self.home();packet=copy.deepcopy(self.app.telemetry)
        packet['sample_id']+=1;packet['load_kg']=None;packet['valid']['load']=False
        self.app._process(packet)
        self.assertIsNone(self.app.telemetry['load_kg']);self.assertTrue(self.app.fresh())
        with self.assertRaisesRegex(ValueError,'measurement'):self.app.move('Trolley only',1.0,1.45,.2,.15)

    def test_optional_speed_and_unavailable_telemetry_are_recorded(self):
        packet=copy.deepcopy(self.app.telemetry)
        packet.update(sample_id=packet['sample_id']+1, simulated=False, load_kg=None, current_a=None,
                      speed_s_mps=-.13, available={'load':False})
        packet.pop('speed_h_mps')
        packet['valid'].pop('speed_s')
        packet['valid'].pop('speed_h')
        packet['valid'].update(load=False,current=False)
        self.app._process(packet)
        sample=self.app.telemetry
        self.assertTrue(self.app.fresh())
        self.assertFalse(sample['available']['load'])
        self.assertIsNone(sample['available'].get('current'))
        self.assertTrue(sample['valid']['speed_s'])
        self.assertFalse(sample['available']['speed_h'])
        self.assertEqual(self.app.rows[-1]['speed_s_mps'],-.13)

    def test_reference_loss_cancels_running_move(self):
        self.home();self.app.move('Trolley only',2.,1.45,.2,.15)
        packet=copy.deepcopy(self.app.telemetry);packet['sample_id']+=1;packet['referenced']['lateral']=False
        self.app._process(packet)
        self.assertTrue(self.app.tripped);self.assertIsNone(self.app.active_id);self.assertFalse(self.app.queue)

    def test_boolean_reference_fields_are_required(self):
        packet=copy.deepcopy(self.app.telemetry);packet['sample_id']+=1
        packet['referenced']['lateral']='false'
        old=self.app.sample_id;self.app._process(packet);self.assertEqual(self.app.sample_id,old)

    def test_wrong_session_telemetry_is_ignored(self):
        packet=copy.deepcopy(self.app.telemetry);packet['session']='wrong';packet['sample_id']+=1;packet['s_m']=99.
        self.app._process(packet);self.assertNotEqual(self.app.telemetry['s_m'],99)

    def test_new_controller_boot_requires_reconnect(self):
        packet=copy.deepcopy(self.app.telemetry);packet['boot_id']='new-boot'
        self.app._process(packet);self.assertFalse(self.app.ready);self.assertTrue(self.app.tripped)

    def test_acceptance_is_not_completion(self):
        self.home();self.app.move('Trolley only',2.,1.45,.2,.15);self.advance(.2)
        self.assertIsNotNone(self.app.active_id);self.assertIsNone(self.app.confirm)

    def test_completion_needs_new_position_confirmation(self):
        self.home();self.app.move('Trolley only',2.,1.45,.2,.15)
        cid=self.app.active_id
        self.app._process(dict(type='COMMAND_STATUS',protocol=PROTOCOL,session=self.app.session,boot_id=self.app.boot,command_id=cid,status='COMPLETED'))
        self.assertIsNotNone(self.app.confirm);self.assertEqual(self.app.active_id,cid)
        self.assertFalse(self.app.telemetry['s_m']==2.)

    def test_duplicate_completion_does_not_restart_confirmation_clock(self):
        self.home();self.app.move('Trolley only',2.,1.45,.2,.15)
        status=dict(type='COMMAND_STATUS',protocol=PROTOCOL,session=self.app.session,boot_id=self.app.boot,
                    command_id=self.app.active_id,status='COMPLETED')
        self.app._process(status)
        first=self.app.confirm.copy()
        self.advance(.2)
        self.app._process(status)
        self.assertEqual(self.app.confirm,first)

    def test_next_stage_rechecks_clearance_from_confirmed_position(self):
        self.home()
        self.app.move('Hoist only',None,.45,None,.15)
        self.advance(14)
        self.c.update(minimum_travel_height_m=.85, extra_height_m=.001)
        self.app.move('Planned route',2.7,.45,.2,.15)
        lift=self.app.commands[self.app.active_id]['message']
        self.assertEqual(lift['axis'],'hoist')
        self.app._process(dict(type='COMMAND_STATUS',protocol=PROTOCOL,session=self.app.session,boot_id=self.app.boot,
                               command_id=self.app.active_id,status='COMPLETED'))
        packet=copy.deepcopy(self.app.telemetry)
        packet.update(sample_id=packet['sample_id']+1,h_m=lift['target_m']-.004)
        self.app._process(packet)
        self.app._next()
        self.assertIn('expanded obstacle region',self.app.notice)
        self.assertFalse(self.app.queue)
        self.assertFalse(any(r['message'].get('axis')=='lateral' and r['kind']=='MOVE' for r in self.app.commands.values()))

    def test_device_duplicate_command_not_executed_twice(self):
        self.home();self.app.move('Trolley only',1.,1.45,.2,.15)
        cid=self.app.active_id;msg=self.app.commands[cid]['message'];began=self.link.device.profile['began']
        self.advance(.2);self.app._tx(msg)
        self.assertEqual(self.link.device.profile['began'],began)

    def test_device_jog_lease_expires_with_active_still_running(self):
        self.home();self.app.start_jog('lateral',1)
        # Disable PC renewals only, while pump continues sending ACTIVE.
        self.app.jog=None;self.advance(1)
        self.assertIn('JOG_EXPIRED',self.link.device.faults)
        self.assertAlmostEqual(self.link.device.vs,0.,places=6)

    def test_clear_endpoints_blocked_segment(self):
        self.assertFalse(route_clear([[.3,.45],[2.7,.45]],self.c)[0])

    def test_obstacle_route_and_boundary(self):
        route=plan_route([.3,.45],[2.7,.45],self.c)
        self.assertTrue(route_clear(route,self.c)[0])
        self.assertFalse(route_clear([[-.1,1.2],[.3,1.2]],self.c)[0])

    def test_zvd_gain_distance_and_delay(self):
        z=zvd_parameters(1.,.02);self.assertAlmostEqual(sum(z['weights']),1.)
        duration=motion_parameters(2.,.3,.2)[2]+z['delays_s'][-1]
        x,v,a=shaped_reference(duration+1,2.,.3,.2,z)
        self.assertAlmostEqual(x,2.);self.assertAlmostEqual(v,0.);self.assertAlmostEqual(a,0.)

    def test_parser_fragmented_and_multiple_messages(self):
        p=JsonLineParser();self.assertFalse(p.feed(b'{"x":'))
        self.assertEqual(p.feed(b'1}\n{}\n'),[{'x':1},{}])

    def test_parser_corrupt_oversize_and_nan_recovery(self):
        p=JsonLineParser(32)
        self.assertEqual(p.feed(b'x'*100+b'\n{"x":NaN}\n{}\n'),[{}]);self.assertEqual(p.errors,2)

    def test_csv_export(self):
        self.app.home('hoist')
        self.advance(.2)
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'log.csv';self.app.export_csv(path)
            with path.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
            self.assertTrue(any(r['kind']=='TELEMETRY' for r in rows))
            statuses=[json.loads(row['detail'])['status'] for row in rows if row['kind']=='COMMAND_STATUS']
            self.assertEqual(statuses,['ACCEPTED','EXECUTING'])

    def test_bad_configuration_rejected(self):
        c=copy.deepcopy(self.c);c['jog_lease_s']=.01
        with self.assertRaises(ValueError):validate_config(c)


class BenchTests(unittest.TestCase):
    def setUp(self):
        self.port=FakeBenchPort()

    def connect(self):
        with patch('dashboard_transports.open_serial_port',return_value=self.port), patch('dashboard_transports.time.sleep'):
            return PwmBenchTransport('COM5')

    def test_connect_only_checks_stm32_and_radio(self):
        bench=self.connect()
        self.addCleanup(bench.close)
        self.assertEqual([command[0] for command in self.port.commands],['INFO','SPIMODE','P'])

    def test_short_profile_uses_measured_reply_and_never_retries(self):
        bench=self.connect()
        self.addCleanup(bench.close)
        row=bench.run_profile((25,50,75))
        self.assertTrue(row['pass'])
        self.assertEqual((row['measured_u'],row['measured_v'],row['measured_w']),(25,50,75))
        self.assertEqual(self.port.commands[-1][2:],['1','25','50','75'])
        self.assertEqual(sum(command[0]=='PWM' for command in self.port.commands),1)
        with self.assertRaisesRegex(ValueError,'10 to 90'):
            bench.run_profile((25,50,100))
        self.assertEqual(sum(command[0]=='PWM' for command in self.port.commands),1)

    def test_no_echo_keeps_measurements_blank(self):
        bench=self.connect()
        self.addCleanup(bench.close)
        self.port.has_echo=False
        result=bench.run_profile((50,50,50))
        self.assertFalse(result['pass'])
        self.assertIsNone(result['measured_u'])
        self.assertIsNone(result['idle_low_mask'])
        self.assertEqual(sum(command[0]=='PWM' for command in self.port.commands),1)

    def test_legacy_carrier_cannot_pass_the_10_khz_check(self):
        bench=self.connect()
        self.addCleanup(bench.close)
        self.port.pwm_flags=63
        result=bench.run_profile((50,50,50))
        self.assertEqual(result['carrier_hz'],1000)
        self.assertFalse(result['pass'])

    def test_pwm_setup_failure_keeps_measurements_blank(self):
        bench=self.connect()
        self.addCleanup(bench.close)
        self.port.pwm_flags=0
        result=bench.run_profile((50,50,50))
        self.assertEqual(result['reply'],'echo')
        self.assertIsNone(result['carrier_hz'])
        self.assertIsNone(result['measured_u'])
        self.assertFalse(result['pass'])

    def test_failed_rf_probe_closes_the_port(self):
        self.port.has_echo=False
        with self.assertRaisesRegex(OSError,'ESP32 PING returned no_echo'):
            self.connect()
        self.assertTrue(self.port.closed)


class LateralBenchTests(unittest.TestCase):
    def setUp(self):
        self.port = FakeLateralPort()
        self.stop = Event()

    def connect(self):
        with patch('dashboard_transports.open_serial_port', return_value=self.port):
            bench = LateralPwmBenchTransport('COM9')
        self.addCleanup(bench.close)
        return bench

    def run_checks(self, bench, keys=('1 R',)):
        with patch.object(self.stop, 'wait', side_effect=lambda unused: self.stop.is_set()):
            return bench.run_outputs(keys, self.stop)

    def test_all_four_check_disable_and_preserve_unmapped_enable(self):
        rows = self.run_checks(self.connect(), LATERAL_OUTPUTS)
        self.assertEqual([row['gpio'] for row in rows], [41,1,42,44])
        self.assertEqual(len({row['run_id'] for row in rows}), 1)
        for row in rows:
            self.assertEqual(row['outcome'], 'pass')
            self.assertTrue(row['blocked_before'] and row['early_disable'] and row['blocked_after'])
            self.assertEqual(row['idle_levels'], '0/0/0/0')
            self.assertEqual((row['enable_on'],row['enable_off']), ('unmapped','unmapped'))
        self.assertEqual(self.port.started, ['1 R','1 L','2 R','2 L'])
        self.assertEqual(self.port.state, 'idle')

    def test_mapped_enable_readback_changes_high_to_low(self):
        self.port.mapped = True
        row, = self.run_checks(self.connect(), ('2 L',))
        self.assertEqual((row['enable_on'],row['enable_off']), ('1','0'))
        self.assertEqual(row['outcome'], 'pass')

    def test_disable_button_cancels_the_remaining_outputs(self):
        bench = self.connect()
        with patch.object(self.stop, 'wait', side_effect=lambda unused: self.stop.set() or True):
            row, = bench.run_outputs(LATERAL_OUTPUTS, self.stop)
        self.assertEqual(row['outcome'], 'stopped')
        self.assertEqual(row['idle_levels'], '0/0/0/0')
        self.assertEqual(self.port.started, ['1 R'])
        self.assertEqual(self.port.state, 'idle')

    def test_high_pin_after_disable_cannot_pass(self):
        bench = self.connect()
        self.port.stuck_pin = True
        row, = self.run_checks(bench, LATERAL_OUTPUTS)
        self.assertEqual(row['outcome'], 'fail')
        self.assertIsNone(row['idle_levels'])
        self.assertIn('Disable could not be confirmed', row['detail'])
        self.assertEqual(self.port.started, ['1 R'])

    def test_expired_burst_is_not_an_early_disable_pass(self):
        self.port.expire_before_disable = True
        row, = self.run_checks(self.connect())
        self.assertEqual(row['outcome'], 'fail')
        self.assertIsNone(row['early_disable'])
        self.assertIn('timed out', row['detail'])
        self.assertEqual(self.port.state, 'idle')

    def test_missing_lateral_console_closes_the_port(self):
        self.port.reply_enabled = False
        with patch('dashboard_transports.time.monotonic', side_effect=[0,2]):
            with self.assertRaisesRegex(OSError, 'Check COM9'):
                self.connect()
        self.assertTrue(self.port.closed)

    def test_scope_uses_requested_duty(self):
        bench = self.connect()
        with patch.object(self.stop, 'wait', return_value=False):
            row, = bench.run_outputs(('1 L',), self.stop, 27)
        self.assertEqual((row['reported_duty_pct'], row['outcome']), (27, 'pass'))

    def test_motor_stays_blocked_until_mapping_and_valid_parameters(self):
        bench = self.connect()
        with self.assertRaisesRegex(ValueError, 'PA3'):
            bench.run_motor('1 R', 20, 200, self.stop)
        bench.confirm_enable_mapping()
        with self.assertRaisesRegex(ValueError, 'shared lateral drive'):
            bench.run_motor('2 R', 20, 200, self.stop)
        for duty, ms in ((9,200), (51,200), (20,501)):
            with self.assertRaisesRegex(ValueError, '10–50%'):
                bench.run_motor('1 R', duty, ms, self.stop)
        self.assertEqual(self.port.commands, ['LAT STATUS', 'LAT MAP 3'])

    def test_motor_uses_one_bounded_request_and_logs_encoder_delta(self):
        bench = self.connect()
        bench.confirm_enable_mapping()
        row, = bench.run_motor('1 R', 20, 200, self.stop)
        self.assertEqual(self.port.commands[-4:],
                         ['LAT STATUS', 'LAT ARM DRIVE', 'LAT JOG 1 R 20 200', 'LAT STATUS'])
        self.assertEqual((row['test'], row['outcome'], row['enable_off'], row['encoder_delta']),
                         ('motor', 'complete', '0', -82))
        self.assertEqual(self.port.state, 'idle')

    def test_cancelled_motor_run_sends_disable_and_checks_low(self):
        bench = self.connect()
        bench.confirm_enable_mapping()
        write = self.port.write

        def write_then_stop(data):
            sent = write(data)
            if data.startswith(b'LAT JOG '):
                self.stop.set()
            return sent

        with patch.object(self.port, 'write', side_effect=write_then_stop):
            row, = bench.run_motor('1 R', 20, 100, self.stop)
        self.assertEqual((row['outcome'], row['idle_levels'], row['enable_off']), ('stopped','0/0/0/0','0'))
        self.assertEqual(self.port.commands[-2:], ['LAT DISABLE', 'LAT STATUS'])


class SensorBenchTests(unittest.TestCase):
    @staticmethod
    def connect(*steps):
        port = FakeBrakePort(('SENS INFO', 'SENS_INFO,v=1,load_gpa=4'), *steps)
        with patch('dashboard_transports.open_serial_port', return_value=port), patch(
                'dashboard_transports.secrets.randbelow', return_value=42):
            return SensorBenchTransport('COM9'), port

    def test_direct_sensor_mode_identifies_stm32_and_suggests_vertical_mode(self):
        port = FakeBrakePort(('SENS INFO', 'ERR,expected_INFO_P_PWM_B_or_L'))
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                self.assertRaisesRegex(OSError, 'COM5 is the STM32 radio bridge.*Vertical encoder bench.*ESP32 USB'):
            SensorBenchTransport('COM5')
        self.assertTrue(port.closed)

    def test_load_and_encoders_read_independently(self):
        bench, port = self.connect(
            ('SENS READ 43', 'SENS,43,10000,48/1/0,-39/0/1,unverified,-'),
            ('SENS ZERO H', 'SENS_ZERO,H,ok'),
            ('SENS LOAD 4', 'SENS_LOAD,gpa=4'),
            ('SENS READ 44', 'SENS,44,151000,60/1/0,0/0/1,ok,-28728'))
        self.addCleanup(bench.close)
        first = bench.read_sample()
        self.assertEqual((first.lateral.count, first.hoist.count, first.raw_count), (48, -39, None))
        bench.zero_encoder('H')
        bench.enable_load()
        second = bench.read_sample()
        self.assertEqual((second.hoist.count, second.raw_count), (0, -28728))
        self.assertIn('SENS LOAD 4', port.commands)

    def test_discards_mismatched_reply_and_keeps_unavailable_fields_blank(self):
        bench, _ = self.connect(
            ('SENS READ 43', 'SENS,42,1000,0/0/0,1/0/1,ok,12\r\nSENS,43,2000,-,0/1/1,waiting,-'))
        self.addCleanup(bench.close)
        sample = bench.read_sample()
        self.assertEqual((sample.lateral, sample.hoist.count, sample.raw_count, sample.load_status),
                         (None, 0, None, 'waiting'))

    def test_saturation_and_controller_clock_reset(self):
        bench, _ = self.connect(
            ('SENS READ 43', 'SENS,43,10000,0/1/1,-,saturated,-8388608'),
            ('SENS READ 44', 'SENS,44,9000,1/0/1,-,ok,12'))
        self.addCleanup(bench.close)
        self.assertEqual(bench.read_sample().load_status, 'saturated')
        with self.assertRaisesRegex(ValueError, 'clock restarted'):
            bench.read_sample()

    def test_calibration_handles_negative_scale_and_separate_known_mass(self):
        cell = LoadCellCalibration()
        self.assertIsNone(cell.mass(32000))
        cell.tare([32000, 32004, 31996])
        cell.calibrate([-18000, -18004, -17996], 0.5)
        self.assertEqual(cell.scale, -100000)
        self.assertAlmostEqual(cell.mass(7000), .25)

    def test_calibration_rejects_zero_mass_and_nonresponsive_cell(self):
        cell = LoadCellCalibration()
        cell.tare([32000, 32006, 31994])
        for samples, mass in (([22000]*3,0), ([32000,32001,31999],0.25)):
            with self.assertRaises(ValueError):
                cell.calibrate(samples, mass)
        self.assertIsNone(cell.scale)

    def test_multi_mass_calibration_saves_signed_fit_and_uses_fresh_tare(self):
        cell = LoadCellCalibration()
        cell.tare([1000] * CAPTURE_SAMPLES)
        for mass, raw in ((1, 900), (2, 790), (3, 700)):
            cell.calibrate([raw] * CAPTURE_SAMPLES, mass)
        self.assertAlmostEqual(cell.scale, -1420 / 14)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'hx711_calibration.json'
            self.assertIsNone(load_hx711_scale(path))
            save_hx711_scale(path, cell)
            saved = json.loads(path.read_text(encoding='utf-8'))
            self.assertEqual(len(saved['known_mass_readings']), 3)
            restored = LoadCellCalibration(load_hx711_scale(path))
            self.assertIsNone(restored.mass(898))
            restored.tare([1100] * CAPTURE_SAMPLES)
            self.assertEqual(restored.mass(1100), 0.0)
            self.assertAlmostEqual(restored.mass(898), 202 * 14 / 1420)

    def test_saving_requires_distinct_masses_without_replacing_saved_calibration(self):
        cell = LoadCellCalibration()
        cell.tare([1000] * CAPTURE_SAMPLES)
        cell.calibrate([1100] * CAPTURE_SAMPLES, 1)
        cell.calibrate([1101] * CAPTURE_SAMPLES, 1)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'hx711_calibration.json'
            path.write_text('{"counts_per_kg": 120}', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'two different known masses'):
                save_hx711_scale(path, cell)
            self.assertEqual(load_hx711_scale(path), 120.0)

    def test_hoist_pulley_scale_uses_encoder_to_pulley_turns(self):
        counts, scale = hoist_pulley_scale(1440, 50, 107, 20)
        self.assertEqual(counts, 7704)
        self.assertAlmostEqual(7704 * scale, 50 * math.pi)
        reverse_counts, reverse_scale = hoist_pulley_scale(1440, 50, 20, 107)
        self.assertAlmostEqual(reverse_counts, 269.1588785)
        self.assertAlmostEqual(reverse_counts * reverse_scale, 50 * math.pi)
        self.assertGreater(reverse_scale, scale)

    def test_hoist_pulley_scale_rejects_invalid_geometry(self):
        for args in ((0, 50, 107, 20), (1440, -50, 107, 20),
                     (1440, float('inf'), 107, 20), (1440, 50, 107, 0)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                hoist_pulley_scale(*args)


class LateralTravelCalibrationTests(unittest.TestCase):
    def test_wheel_scale_converts_signed_counts_and_count_rate_with_slip_allowance(self):
        calibration = LateralTravelCalibration()
        self.assertTrue(calibration.using_wheel_estimate)
        self.assertAlmostEqual(calibration.metres(360), .17530087007031045)
        self.assertAlmostEqual(calibration.metres(-720.0), -.3506017401406209)
        self.assertIsNone(calibration.metres(None))

    def test_measured_legs_fit_one_signed_factor_for_distance_and_count_rate(self):
        calibration = LateralTravelCalibration()
        calibration.add_trial(1.0, -1004)
        calibration.add_trial(2.0, 1998)
        self.assertFalse(calibration.using_wheel_estimate)
        self.assertAlmostEqual(calibration.scale, -1000.0)
        self.assertAlmostEqual(calibration.metres(-1250), 1.25)
        self.assertAlmostEqual(calibration.metres(250), -.25)
        self.assertAlmostEqual(calibration.metres(-400.0), .4)

    def test_invalid_trials_preserve_factor_and_saved_fit_keeps_trial_data(self):
        calibration = LateralTravelCalibration()
        calibration.add_trial(2.0, 2020)
        for distance, count in ((1, 0), (0, 100), (float('nan'), 100)):
            with self.subTest(distance=distance, count=count), self.assertRaises(ValueError):
                calibration.add_trial(distance, count)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'lateral_encoder_calibration.json'
            self.assertIsNone(load_lateral_scale(path))
            save_lateral_scale(path, calibration)
            saved = json.loads(path.read_text(encoding='utf-8'))
            self.assertEqual(saved['distance_trials'], [{'reference_m': 2.0, 'signed_counts': 2020}])
            restored = LateralTravelCalibration(load_lateral_scale(path))
            self.assertFalse(restored.using_wheel_estimate)
            self.assertEqual(restored.metres(2020), 2.0)
            self.assertAlmostEqual(restored.metres(-1010), -1.0)


class LoadCaptureTests(unittest.TestCase):
    def setUp(self):
        calibration = LoadCellCalibration()
        calibration.tare([1000] * CAPTURE_SAMPLES)
        self.panel = SimpleNamespace(capture=LoadCapture('calibration', 2.0, deadline=6.0),
                                     calibration=calibration, status=Mock(), _append=Mock())

    def sample(self, quality, raw=None, *, now=1.0):
        sample = SensorBenchSample(None, None, None, quality, raw)
        SensorBenchPanel._update_capture(self.panel, sample, now)

    def test_missed_wireless_reply_and_waiting_keep_fresh_samples(self):
        self.sample('ok', 3800)
        self.sample('no_reply')
        self.sample('waiting')
        for _ in range(CAPTURE_SAMPLES - 2):
            self.sample('ok', 4000)
        self.assertEqual(len(self.panel.capture.counts), CAPTURE_SAMPLES - 1)
        self.assertIsNone(self.panel.calibration.scale)
        self.sample('ok', 4200)
        self.assertIsNone(self.panel.capture)
        self.assertEqual(self.panel.calibration.scale, 1500)
        self.assertEqual(self.panel._append.call_args.kwargs['sample_count'], CAPTURE_SAMPLES)

    def test_deadline_reports_progress_and_missed_replies(self):
        self.sample('ok', 4000)
        self.sample('no_reply', now=4.0)
        self.sample('no_reply', now=6.0)
        self.assertIsNone(self.panel.capture)
        self.assertIsNone(self.panel.calibration.scale)
        message = self.panel.status.set.call_args.args[0]
        self.assertIn('timed out at 1/12', message)
        self.assertIn('Missed 2 wireless replies', message)
        self.panel._append.assert_not_called()

    def test_sensor_fault_stops_capture_with_specific_reason(self):
        self.sample('ok', 4000)
        self.sample('data_low')
        self.assertIsNone(self.panel.capture)
        self.assertIsNone(self.panel.calibration.scale)
        message = self.panel.status.set.call_args.args[0]
        self.assertIn('stopped at 1/12', message)
        self.assertIn('DOUT stayed low', message)
        self.panel._append.assert_not_called()


class BrakeBenchTests(unittest.TestCase):
    STOP = ('BRK STOP', 'BRK_STOPPED,magnet=0,latch=0')
    FEATURES = ('BRK FEATURES', 'BRK_FEATURES,lease_ms=100,isolated=1')
    ARM = ('BRK ARM 5 2 1', 'BRK_ARMED,magnet=0,latch=0,pulse_ms=250,arm_ms=10000')
    RELEASE = ('BRK RELEASE', 'BRK_RELEASE,magnet=1,latch=1')

    @staticmethod
    def status(upper=0, simulated=0, magnet=0, latch=0, command='BRK STATUS'):
        return (command, f'BRK_STATUS,upper={upper},simulated={simulated},magnet={magnet},latch={latch},armed=0,latch_ms=1500')

    def connect(self, *steps):
        port = FakeBrakePort(self.STOP, self.status(), *steps)
        with patch('dashboard_transports.open_serial_port', return_value=port):
            bench = connect_brake_bench('COM9')
        self.addCleanup(bench.close)
        return bench, port

    def test_switch_read_is_a_physical_sample_without_a_pulse(self):
        bench, port = self.connect(self.status(upper=1), self.status())
        self.assertEqual((bench.status_at_connect, bench.read_status(), bench.read_status()),
                         ((0, False, False, False), (1, False, False, False), (0, False, False, False)))
        self.assertEqual(port.commands, ['BRK STOP', 'BRK STATUS', 'BRK STATUS', 'BRK STATUS'])

    def test_direct_brake_mode_points_stm32_to_wireless_mode(self):
        port = FakeBrakePort(('BRK STOP', 'ERR,expected_INFO_P_PWM_B_L_E_or_M'))
        with patch('dashboard_transports.open_serial_port', return_value=port):
            with self.assertRaisesRegex(OSError, 'Select Wireless brake bench on COM5'):
                BrakeBenchTransport('COM5')
        self.assertEqual(port.commands, ['BRK STOP'])
        self.assertTrue(port.closed)

    def test_brake_fault_does_not_trigger_wireless_fallback(self):
        port = FakeBrakePort(('BRK STOP', 'BRK_ERROR,outputs_low_unconfirmed'))
        with patch('dashboard_transports.open_serial_port', return_value=port) as open_port:
            with self.assertRaisesRegex(OSError, 'outputs_low_unconfirmed'):
                connect_brake_bench('COM9')
        open_port.assert_called_once()
        self.assertTrue(port.closed)

    def test_connect_releases_simulation_and_preserves_physical_high(self):
        port = FakeBrakePort(self.STOP, self.status(upper=1, simulated=1),
                             ('BRK HOME 0', 'BRK_HOME,simulated=0,magnet=0,latch=0'),
                             self.status(upper=1), self.FEATURES,
                             ('BRK ARM 5 2 1', 'BRK_BLOCKED,home_inhibit'), self.STOP)
        with patch('dashboard_transports.open_serial_port', return_value=port):
            bench = BrakeBenchTransport('COM9')
        self.addCleanup(bench.close)
        self.assertEqual(bench.status_at_connect, (1, False, False, False))
        self.assertFalse(bench.deactivate_brake())
        self.assertEqual(port.commands, ['BRK STOP', 'BRK STATUS', 'BRK HOME 0', 'BRK STATUS',
                                         'BRK FEATURES', 'BRK ARM 5 2 1', 'BRK STOP'])

    def test_simulated_upper_press_and_release_both_confirm_low(self):
        bench, port = self.connect(('BRK HOME 1', 'BRK_HOME,simulated=1,magnet=0,latch=0'),
                                   self.status(simulated=1),
                                   ('BRK HOME 0', 'BRK_HOME,simulated=0,magnet=0,latch=0'))
        self.assertTrue(bench.set_simulated_upper(True))
        self.assertEqual(bench.read_status(), (0, True, False, False))
        self.assertFalse(bench.set_simulated_upper(False))
        self.assertEqual(port.commands[2:], ['BRK HOME 1', 'BRK STATUS', 'BRK HOME 0'])

    def test_deactivation_starts_once_and_keeps_magnet_on_after_latch_ends(self):
        bench, port = self.connect(self.FEATURES, self.ARM, self.RELEASE,
                                   self.status(magnet=1, latch=1, command='BRK KEEP'),
                                   self.status(magnet=1, latch=0, command='BRK KEEP'))
        activate_requested = Event()
        self.assertTrue(bench.deactivate_brake(activate_requested))
        self.assertEqual(bench.keep_release(activate_requested), (0, False, True, True))
        self.assertEqual(bench.keep_release(activate_requested), (0, False, True, False))
        self.assertEqual(port.commands[2:], ['BRK FEATURES', 'BRK ARM 5 2 1', 'BRK RELEASE', 'BRK KEEP', 'BRK KEEP'])

    def test_activate_brake_sends_stop(self):
        bench, port = self.connect(self.STOP)
        bench.activate_brake()
        self.assertEqual(port.commands[2:], ['BRK STOP'])

    def test_activate_checks_its_own_stop_readback(self):
        bench, _ = self.connect(('BRK STOP', 'BRK_DISARMED,magnet=0,latch=0\r\nBRK_STOPPED,magnet=0,latch=1'))
        with self.assertRaisesRegex(ValueError, 'Expected both brake outputs low'):
            bench.activate_brake()

    def test_activate_during_release_start_clears_outputs(self):
        bench, port = self.connect(self.FEATURES, self.ARM, self.RELEASE, self.STOP)
        activate_requested = Event()
        write = port.write

        def write_then_activate(data):
            written = write(data)
            if data == b'BRK RELEASE\n':
                activate_requested.set()
            return written

        with patch.object(port, 'write', side_effect=write_then_activate):
            self.assertFalse(bench.deactivate_brake(activate_requested))
        self.assertEqual(port.commands[2:], ['BRK FEATURES', 'BRK ARM 5 2 1', 'BRK RELEASE', 'BRK STOP'])

    def test_pending_activate_stops_instead_of_renewing_release(self):
        bench, port = self.connect(self.FEATURES, self.ARM, self.RELEASE, self.STOP)
        activate_requested = Event()
        self.assertTrue(bench.deactivate_brake(activate_requested))
        activate_requested.set()
        self.assertIsNone(bench.keep_release(activate_requested))
        self.assertEqual(port.commands[2:], ['BRK FEATURES', 'BRK ARM 5 2 1', 'BRK RELEASE', 'BRK STOP'])

    def test_upper_switch_blocks_arm_without_starting_a_pulse(self):
        bench, port = self.connect(self.FEATURES, ('BRK ARM 5 2 1', 'BRK_BLOCKED,home_inhibit'), self.STOP)
        self.assertFalse(bench.deactivate_brake())
        self.assertEqual(port.commands[2:], ['BRK FEATURES', 'BRK ARM 5 2 1', 'BRK STOP'])

    def test_upper_switch_during_release_reports_both_outputs_low(self):
        _, status = self.status(upper=1)
        bench, port = self.connect(self.FEATURES, self.ARM, self.RELEASE,
                                   ('BRK KEEP', f'BRK_HOME_STOP,magnet=0,latch=0\r\n{status}'))
        self.assertTrue(bench.deactivate_brake())
        self.assertEqual(bench.keep_release(Event()), (1, False, False, False))
        self.assertEqual(port.commands[2:], ['BRK FEATURES', 'BRK ARM 5 2 1', 'BRK RELEASE', 'BRK KEEP'])

    def test_bad_release_readback_attempts_stop(self):
        bench, port = self.connect(self.FEATURES, self.ARM, ('BRK RELEASE', 'BRK_RELEASE,magnet=1,latch=0'), self.STOP)
        with self.assertRaisesRegex(OSError, 'Release test failed.*both brake outputs high'):
            bench.deactivate_brake()
        self.assertEqual(port.commands[2:], ['BRK FEATURES', 'BRK ARM 5 2 1', 'BRK RELEASE', 'BRK STOP'])

    def test_unconfirmed_stop_is_reported(self):
        bench, _ = self.connect(self.FEATURES, self.ARM, ('BRK RELEASE', 'BRK_ERROR,pulse_unconfirmed'),
                                ('BRK STOP', 'BRK_ERROR,outputs_low_unconfirmed'))
        with self.assertRaisesRegex(OSError, 'Stop could not be confirmed'):
            bench.deactivate_brake()

    def test_direct_firmware_capability_check_prevents_legacy_release(self):
        bench, port = self.connect(('BRK FEATURES', 'BRK_ERROR,unknown_command'))
        with self.assertRaisesRegex(VerticalBrakeReleaseUnavailable, '100 ms isolated test'):
            bench.deactivate_brake()
        self.assertEqual(port.commands[2:], ['BRK FEATURES'])

    def test_old_firmware_is_rejected_before_enabling_pulse_controls(self):
        port = FakeBrakePort(self.STOP, ('BRK STATUS', 'BRK_STATUS,upper=0,simulated=0,magnet=0,latch=0,armed=0'))
        with patch('dashboard_transports.open_serial_port', return_value=port):
            with self.assertRaisesRegex(ValueError, 'Flash the updated build-brake firmware'):
                BrakeBenchTransport('COM9')
        self.assertTrue(port.closed)
        self.assertEqual(port.commands, ['BRK STOP', 'BRK STATUS'])


class FakeBrakePort:
    def __init__(self, *steps):
        self.steps = iter(steps)
        self.commands = []
        self.closed = False
        self.reset_input_buffer()

    def reset_input_buffer(self):
        self.response = io.BytesIO()

    def write(self, data):
        command = data.decode('ascii').strip()
        self.commands.append(command)
        expected, reply = next(self.steps)
        if command != expected:
            raise AssertionError(f'Expected {expected}, got {command}')
        self.response = io.BytesIO(reply.encode('ascii') + b'\r\n')
        return len(data)

    def read_until(self, delimiter, size):
        return self.response.readline(min(size, 7))

    def close(self):
        self.closed = True


class WirelessLoadBenchTests(unittest.TestCase):
    RUN = '01234567'

    def step(self, sequence, request, values, outcome='ack,echo'):
        command = f'L {self.RUN} {sequence} {request}'
        data = ','.join(map(str, values))
        return command, f'LOAD_R,{self.RUN},{sequence},{outcome},{data}'

    def connect(self, *steps):
        info = self.step(1, '1 0 0 0', (0, 1, 4, 0))
        port = FakeBrakePort(info, *steps)
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN):
            return WirelessLoadBenchTransport('COM5'), port

    def test_confirmed_setup_and_fresh_signed_samples(self):
        negative = (-28728).to_bytes(3, 'little', signed=True)
        result = self.step(4, '3 0 0 0', (0, *negative), 'max_rt,echo')
        stale = self.step(3, '3 0 0 0', (0, 12, 0, 0))[1]
        bench, _ = self.connect(
            self.step(2, '3 0 0 0', (1, 0, 0, 0)),
            self.step(3, '2 4 0 0', (0, 4, 0, 0)),
            (result[0], stale + '\r\n' + result[1]),
        )
        self.assertEqual(bench.read_sample().load_status, 'unverified')
        bench.enable_load()
        sample = bench.read_sample()
        self.assertEqual((sample.load_status, sample.raw_count), ('ok', -28728))
        self.assertIsNone(sample.device_us)
        self.assertIsNone(sample.lateral)

    def test_radio_dropout_yields_a_gap_and_next_sample_recovers(self):
        bench, _ = self.connect(
            self.step(2, '2 4 0 0', (0, 4, 0, 0)),
            self.step(3, '3 0 0 0', (0, 0, 0, 0), 'max_rt,no_echo'),
            self.step(4, '3 0 0 0', (0, 21, 0, 0)),
        )
        bench.enable_load()
        missed = bench.read_sample()
        self.assertEqual(missed.load_status, 'no_reply')
        self.assertIsNone(missed.raw_count)
        self.assertEqual(bench.read_sample().raw_count, 21)

    def test_restarted_controller_requires_a_new_calibration(self):
        bench, _ = self.connect(
            self.step(2, '2 4 0 0', (0, 4, 0, 0)),
            self.step(3, '3 0 0 0', (1, 0, 0, 0)),
        )
        bench.enable_load()
        with self.assertRaisesRegex(ValueError, 'repeat calibration'):
            bench.read_sample()

    def test_old_stm32_is_rejected_at_connect(self):
        port = FakeBrakePort((f'L {self.RUN} 1 1 0 0 0', 'ERR,expected_INFO_P_PWM_or_B'))
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN), \
                self.assertRaisesRegex(OSError, 'STM32 wireless load-cell firmware'):
            WirelessLoadBenchTransport('COM5')
        self.assertTrue(port.closed)


class WirelessLateralPwmBenchTests(unittest.TestCase):
    RUN = '01234567'
    TOKEN = '11 22 33'

    def step(self, seq, request, data, outcome='ack,echo'):
        return (f'M {self.RUN} {seq} {request}', f'LAT_R,{self.RUN},{seq},{outcome},{data}')

    def connect(self, *steps, flags=7):
        port = FakeBrakePort(self.step(1, '1 0 0 0', f'0,1,{flags},0'), *steps)
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN):
            bench = WirelessLateralPwmBenchTransport('COM5')
        self.addCleanup(bench.close)
        return bench, port

    @staticmethod
    def stop_event(*, during_wait=False):
        return Mock(spec=Event, **{'is_set.return_value': False, 'wait.return_value': during_wait})

    def test_reverse_rpm_uses_signed_counts_and_esp32_elapsed_time(self):
        delta = ','.join(map(str, (-612).to_bytes(3, 'little', signed=True)))
        bench, _ = self.connect(
            self.step(2, '3 4 20 49', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '2,4,20,49'),
            self.step(4, f'5 {self.TOKEN}', '3,7,50,1'),
            self.step(5, f'6 {self.TOKEN}', f'0,{delta}'),
        )
        row, = bench.run_motor('1 R', 20, 305, self.stop_event(), 2400)
        self.assertEqual(row['gpio'], 41)
        self.assertEqual((row['outcome'], row['encoder_delta'], row['encoder_window_ms']), ('complete', -612, 306))
        self.assertEqual((row['encoder_rpm'], row['enable_off']), (-50.0, '0'))

    def test_powered_ramp_at_full_duty_uses_eight_second_hold_and_renews_the_link(self):
        bench, _ = self.connect(
            self.step(2, '3 49 100 8', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '2,49,100,8'),
            self.step(4, f'9 {self.TOKEN}', '2,0,0,0'),
            self.step(5, f'9 {self.TOKEN}', '3,7,176,54'),
            self.step(6, f'6 {self.TOKEN}', '0,16,0,0'),
        )
        row, = bench.run_motor('1 L', 100, None, self.stop_event(), ramp=True)
        self.assertEqual(row['gpio'], 1)
        self.assertEqual((row['test'], row['outcome'], row['encoder_window_ms']), ('motor ramp', 'complete', 14000))
        self.assertEqual(row['reported_duty_pct'], 100)
        self.assertEqual((row['enable_on'], row['enable_off'], row['encoder_delta']), ('1', '0', 16))

    def test_full_duty_requires_a_ramp_and_peaks_are_bounded(self):
        bench, port = self.connect()
        with self.assertRaisesRegex(ValueError, '10 to 50%'):
            bench.run_motor('1 L', 100, 200, self.stop_event())
        with self.assertRaisesRegex(ValueError, '10 to 100%'):
            bench.run_motor('1 L', 101, None, self.stop_event(), ramp=True)
        self.assertEqual(len(port.commands), 1)

    def test_powered_commands_reject_the_unused_pwm_pair(self):
        bench, port = self.connect()
        for key, ramp in (('2 L', False), ('2 R', True)):
            with self.subTest(key=key, ramp=ramp), self.assertRaisesRegex(ValueError, 'shared lateral drive'):
                bench.run_motor(key, 20, 200, self.stop_event(), ramp=ramp)
        self.assertEqual(len(port.commands), 1)

    def test_powered_ramp_ends_on_a_missing_keepalive(self):
        bench, port = self.connect(
            self.step(2, '3 48 35 8', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '2,48,35,8'),
            self.step(4, f'9 {self.TOKEN}', '0,0,0,0', 'max_rt,no_echo'),
            self.step(5, '7 0 0 0', '0,7,0,0'),
        )
        row, = bench.run_motor('1 R', 35, None, self.stop_event(), ramp=True)
        self.assertEqual((row['outcome'], row['idle_levels'], row['enable_off']), ('fail', '0/0/0/0', '0'))
        self.assertFalse(port.closed)

    def test_lost_start_reply_sends_stop_and_leaves_start_unrepeated(self):
        bench, port = self.connect(
            self.step(2, '3 0 20 200', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '0,0,0,0', 'max_rt,no_echo'),
            self.step(4, '7 0 0 0', '0,0,0,0', 'max_rt,no_echo'),
            self.step(5, '7 0 0 0', '0,7,0,0'),
        )
        row, = bench.run_motor('1 R', 20, 200, self.stop_event(), 2400)
        self.assertEqual((row['outcome'], row['idle_levels'], row['encoder_rpm']), ('fail', '0/0/0/0', None))
        self.assertEqual([command.split()[3] for command in port.commands], ['1', '3', '4', '7', '7'])

    def test_disable_uses_radio_stop_and_checks_low_flags(self):
        bench, _ = self.connect(
            self.step(2, '3 1 20 200', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '2,1,20,200'),
            self.step(4, '7 0 0 0', '0,7,0,0'),
        )
        row, = bench.run_motor('1 L', 20, 200, self.stop_event(during_wait=True))
        self.assertEqual((row['outcome'], row['early_disable'], row['enable_off']), ('stopped', True, '0'))

    def test_scope_uses_fixed_bounded_pulse_without_pa3_mapping(self):
        bench, _ = self.connect(
            self.step(2, '3 14 75 244', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '2,14,75,244'),
            self.step(4, f'5 {self.TOKEN}', '3,1,244,1'),
            flags=1,
        )
        with self.assertRaisesRegex(ValueError, 'PA3'):
            bench.run_motor('2 R', 20, 200, self.stop_event())
        row, = bench.run_outputs(('2 R',), self.stop_event(), duty=75)
        self.assertEqual((row['outcome'], row['burst_limit_ms'], row['enable_off']), ('pass', 500, 'unmapped'))

    def test_connect_retries_only_the_missed_info_requests(self):
        port = FakeBrakePort(
            self.step(1, '1 0 0 0', '0,0,0,0', 'max_rt,no_echo'),
            self.step(2, '1 0 0 0', '0,0,0,0', 'ack,no_echo'),
            self.step(3, '1 0 0 0', '0,1,1,0', 'max_rt,echo'),
        )
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN):
            bench = WirelessLateralPwmBenchTransport('COM5')
        self.addCleanup(bench.close)
        self.assertEqual(bench.enable, 'unmapped')
        self.assertEqual(len(port.commands), 3)

    def test_scope_ramp_includes_five_second_hold_and_reports_enable_low(self):
        bench, _ = self.connect(
            self.step(2, '3 24 50 5', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '2,24,50,5'),
            self.step(4, f'5 {self.TOKEN}', '3,7,248,42'),
        )
        stop = self.stop_event()
        row, = bench.run_scope_ramp('1 R', stop, duty=50)
        stop.wait.assert_called_once_with(11.0)
        self.assertEqual((row['test'], row['outcome'], row['reported_duty_pct']), ('scope ramp', 'pass', 50))
        self.assertEqual((row['burst_limit_ms'], row['enable_on'], row['enable_off']), (11000, '0', '0'))

    def test_scope_ramp_disable_requests_stop_without_another_start(self):
        bench, port = self.connect(
            self.step(2, '3 25 55 5', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '2,25,55,5'),
            self.step(4, '7 0 0 0', '0,1,0,0'),
            flags=1,
        )
        row, = bench.run_scope_ramp('1 L', self.stop_event(during_wait=True), duty=55)
        self.assertEqual((row['outcome'], row['early_disable'], row['idle_levels']), ('stopped', True, '0/0/0/0'))
        self.assertEqual([command.split()[3] for command in port.commands], ['1', '3', '4', '7'])

    def test_scope_ramp_with_enable_raises_and_clears_the_mapped_pin(self):
        bench, _ = self.connect(
            self.step(2, '3 58 50 5', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '2,58,50,5'),
            self.step(4, f'5 {self.TOKEN}', '3,7,248,42'),
        )
        stop = self.stop_event()
        row, = bench.run_scope_ramp('2 R', stop, enable_high=True)
        stop.wait.assert_called_once_with(11.0)
        self.assertEqual((row['outcome'], row['enable_on'], row['enable_off']), ('pass', '1', '0'))

    def test_ramp_with_enable_requires_the_mapping(self):
        bench, port = self.connect(flags=1)
        with self.assertRaisesRegex(ValueError, 'Confirm GPA3'):
            bench.run_scope_ramp('1 R', self.stop_event(), enable_high=True)
        self.assertEqual(len(port.commands), 1)

    def test_ramp_restores_verified_gpa3_before_start_after_controller_restart(self):
        bench, port = self.connect(
            self.step(2, '3 56 50 5', '6,0,0,0'),
            self.step(3, '2 3 0 0', '0,7,0,0'),
            self.step(4, '3 56 50 5', '1,11,22,33'),
            self.step(5, f'4 {self.TOKEN}', '2,56,50,5'),
            self.step(6, f'5 {self.TOKEN}', '3,7,248,42'),
        )
        bench.enable = 'unmapped'  # The current controller state can clear after verification.
        row, = bench.run_scope_ramp('1 R', self.stop_event(), enable_high=True)
        self.assertEqual((row['outcome'], row['enable_on'], row['enable_off']), ('pass', '1', '0'))
        self.assertEqual([command.split()[3] for command in port.commands], ['1', '3', '2', '3', '4', '5'])
        self.assertFalse(port.closed)

    def test_cancelled_ramp_retries_stop_after_missing_stm32_reply(self):
        bench, port = self.connect(
            self.step(2, '3 56 50 5', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '2,56,50,5'),
            (f'M {self.RUN} 4 7 0 0 0', ''),
            self.step(5, '7 0 0 0', '0,7,0,0'),
        )
        row, = bench.run_scope_ramp('1 R', self.stop_event(during_wait=True), enable_high=True)
        self.assertEqual((row['outcome'], row['idle_levels'], row['enable_off']), ('stopped', '0/0/0/0', '0'))
        self.assertFalse(port.closed)

    def test_enable_test_checks_both_levels_without_starting_pwm(self):
        bench, port = self.connect(
            self.step(2, '8 1 0 0', '1,3,10,0'),
            self.step(3, '7 0 0 0', '0,7,0,0'),
        )
        stop = self.stop_event(during_wait=True)
        high = Event()
        result = bench.run_enable_test(stop, high)
        self.assertTrue(high.is_set())
        stop.wait.assert_called_once_with(2.5)
        self.assertIn('HIGH, then LOW', result)
        self.assertEqual([command.split()[3] for command in port.commands], ['1', '8', '7'])

    def test_enable_hold_stays_high_past_ten_seconds_until_low(self):
        bench, _ = self.connect(
            self.step(2, '8 1 0 0', '1,3,10,0'),
            self.step(3, '8 2 0 0', '1,3,10,0'),
            self.step(4, '8 2 0 0', '0,0,0,0', 'max_rt,no_echo'),
            *(self.step(seq, '8 2 0 0', '1,3,10,0') for seq in range(5, 8)),
            self.step(8, '7 0 0 0', '0,7,0,0'),
        )
        stop = self.stop_event()
        stop.wait.side_effect = [False] * 5 + [True]
        high = Event()
        self.assertIn('HIGH, then LOW', bench.run_enable_test(stop, high))
        self.assertTrue(high.is_set())
        held_time = sum(call.args[0] for call in stop.wait.call_args_list[:-1])
        self.assertGreater(held_time, 10)

    def test_enable_hold_stops_after_missing_refresh_replies(self):
        bench, port = self.connect(
            self.step(2, '8 1 0 0', '1,3,10,0'),
            *(self.step(seq, '8 2 0 0', '0,0,0,0', 'max_rt,no_echo') for seq in range(3, 7)),
            self.step(7, '7 0 0 0', '0,7,0,0'),
        )
        with patch('dashboard_transports.time.monotonic', side_effect=(0, 2.5, 5, 7.5, 10)):
            result = bench.run_enable_test(self.stop_event(), Event())
        self.assertIn('stopped replying', result)
        self.assertIn('GPA3 read back LOW', result)
        self.assertEqual([command.split()[3:] for command in port.commands].count(['8', '1', '0', '0']), 1)

    def test_set_enable_low_has_its_own_readback(self):
        bench, _ = self.connect(self.step(2, '7 0 0 0', '0,7,0,0'))
        self.assertEqual(bench.set_enable_low(), 'GPA3 and all four PWM outputs read back LOW.')

    def test_enable_hold_can_remap_after_esp32_reset_without_reconnecting(self):
        bench, port = self.connect(
            self.step(2, '8 1 0 0', '6,0,0,0'),
            self.step(3, '7 0 0 0', '0,1,0,0'),
            self.step(4, '2 3 0 0', '0,7,0,0'),
        )
        high = Event()
        with self.assertRaisesRegex(LateralEnableMappingLost, 'lost its GPA3 mapping'):
            bench.run_enable_test(self.stop_event(), high)
        self.assertFalse(high.is_set())
        self.assertFalse(port.closed)
        self.assertEqual(bench.enable, 'unmapped')
        bench.confirm_enable_mapping()
        self.assertEqual(bench.enable, '0')

    def test_unconfirmed_low_does_not_turn_into_a_mapping_prompt(self):
        bench, _ = self.connect(self.step(2, '7 0 0 0', '0,3,0,0'))
        with self.assertRaisesRegex(ValueError, 'expected low PWM and enable state'):
            bench.set_enable_low()
        self.assertEqual(bench.enable, '0')

    def test_enable_test_missed_high_reply_goes_directly_to_stop(self):
        bench, port = self.connect(
            self.step(2, '8 1 0 0', '0,0,0,0', 'max_rt,no_echo'),
            self.step(3, '7 0 0 0', '0,7,0,0'),
        )
        stop = self.stop_event()
        high = Event()
        result = bench.run_enable_test(stop, high)
        self.assertFalse(high.is_set())
        stop.wait.assert_not_called()
        self.assertIn('GPA3 read back LOW', result)
        self.assertEqual([command.split()[3] for command in port.commands], ['1', '8', '7'])

    def test_enable_test_requires_mapping_and_reports_old_firmware(self):
        unmapped, port = self.connect(flags=1)
        with self.assertRaisesRegex(ValueError, 'U4 pin 24'):
            unmapped.run_enable_test(self.stop_event(), Event())
        self.assertEqual(len(port.commands), 1)

        old, _ = self.connect(
            self.step(2, '8 1 0 0', '9,0,0,0'),
            self.step(3, '7 0 0 0', '0,7,0,0'),
        )
        high = Event()
        self.assertIn('build-lateral-enable-hold', old.run_enable_test(self.stop_event(), high))
        self.assertFalse(high.is_set())

    def test_failed_idle_readback_keeps_stop_unconfirmed(self):
        bench, _ = self.connect(
            self.step(2, '3 0 20 200', '1,11,22,33'),
            self.step(3, f'4 {self.TOKEN}', '2,0,20,200'),
            self.step(4, f'5 {self.TOKEN}', '3,3,200,0'),
            self.step(5, '7 0 0 0', '10,0,0,0'),
        )
        row, = bench.run_motor('1 R', 20, 200, self.stop_event())
        self.assertEqual((row['outcome'], row['idle_levels']), ('fail', None))
        self.assertIn('Stop could not be confirmed', row['detail'])

    def test_bridge_and_mapping_checks(self):
        bench, _ = self.connect(self.step(2, '2 3 0 0', '0,7,0,0'), flags=1)
        bench.confirm_enable_mapping()
        self.assertEqual(bench.enable, '0')
        old = FakeBrakePort((f'M {self.RUN} 1 1 0 0 0', 'ERR,expected_INFO_P_PWM_B_L_or_E'))
        with patch('dashboard_transports.open_serial_port', return_value=old), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN), \
                self.assertRaisesRegex(OSError, 'STM32.*build-wireless-lateral-pwm'):
            WirelessLateralPwmBenchTransport('COM5')
        self.assertTrue(old.closed)


class WirelessLateralMotionTests(unittest.TestCase):
    RUN = '01234567'

    def step(self, seq, request, result, outcome='ack,echo'):
        return (f'M {self.RUN} {seq} {request}', f'LAT_R,{self.RUN},{seq},{outcome},{result}')

    def connect(self, *steps, version=2, timeout=0):
        port = FakeBrakePort(self.step(1, '10 0 0 0', f'0,{version},7,{timeout}'),
                             self.step(2, '11 160 15 0', '0,0,0,0'), *steps)
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN):
            motion = WirelessLateralMotionTransport('COM5')
        self.addCleanup(motion.close)
        motion.reference(-5, 1000.)
        return motion

    def test_move_reports_encoder_updates_from_zero_and_checks_stop(self):
        motion = self.connect(self.step(3, '13 200 0 25', '2,251,255,255'),
                              self.step(4, '14 0 0 0', '2,95,0,0'),
                              self.step(5, '14 0 0 0', '3,195,0,0'),
                              self.step(6, '7 0 0 0', '0,7,0,0'))
        samples = []
        stop = Mock(spec=Event, **{'is_set.return_value': False, 'wait.return_value': False})
        result = motion.move(motion.move_payload(.2, .1), stop, samples.append)
        self.assertIn('target reached', result)
        self.assertEqual([sample.encoder.count for sample in samples], [0, 100, 200])
        self.assertEqual(motion.link_loss_timeout_ms, 350)
        stop.wait.assert_called_with(.075)

    def test_fast_watchdog_schedules_renewals_from_send_time(self):
        motion = self.connect(self.step(3, '13 200 0 25', '2,251,255,255'),
                              self.step(4, '14 0 0 0', '2,95,0,0'),
                              self.step(5, '14 0 0 0', '3,195,0,0'),
                              self.step(6, '7 0 0 0', '0,7,0,0'), version=3, timeout=100)
        stop = Mock(spec=Event, **{'is_set.return_value': False, 'wait.return_value': False})
        with patch('dashboard_transports.time.monotonic', side_effect=[1., 1.03, 1.04, 1.09, 1.09]):
            self.assertIn('target reached', motion.move(motion.move_payload(.2, .1), stop, Mock()))
        self.assertEqual(motion.link_loss_timeout_ms, 100)
        first, second = stop.wait.call_args_list
        self.assertAlmostEqual(first.args[0], .010)
        self.assertEqual(second.args[0], 0.)

    def test_expired_fast_watchdog_requires_rearming(self):
        motion = self.connect(self.step(3, '13 200 0 25', '2,251,255,255'),
                              self.step(4, '14 0 0 0', '17,95,0,0'),
                              self.step(5, '7 0 0 0', '0,7,0,0'), version=3, timeout=100)
        monitor = WirelessMonitorTransport.__new__(WirelessMonitorTransport)
        monitor.motion = motion
        stop = Mock(spec=Event, **{'is_set.return_value': False, 'wait.return_value': False})
        with self.assertRaisesRegex(ValueError, 'expired the link renewal'):
            monitor.run_lateral_motion(.2, .1, stop, Mock(), relative=True)
        self.assertIsNone(monitor.motion)

    def test_released_jog_sends_stop_without_renewing(self):
        motion = self.connect(self.step(3, '12 160 15 25', '2,251,255,255'),
                              self.step(4, '7 0 0 0', '0,7,0,0'))
        stop = Mock(spec=Event, **{'is_set.return_value': False, 'wait.return_value': True})
        self.assertIn('stopped', motion.move(motion.move_payload(-4., .1), stop, Mock()))

    def test_unacknowledged_motion_sends_stop_without_resending_start(self):
        motion = self.connect(self.step(3, '13 200 0 25', '0,0,0,0', 'ack,no_echo'),
                              self.step(4, '7 0 0 0', '0,7,0,0'))
        with self.assertRaisesRegex(OSError, 'No ESP32 reply'):
            motion.move(motion.move_payload(.2, .1), Event(), Mock())

    def test_failed_enable_readback_reports_gpa3_and_stops(self):
        motion = self.connect(self.step(3, '13 200 0 25', '16,0,0,0'),
                              self.step(4, '7 0 0 0', '0,7,0,0'))
        with self.assertRaisesRegex(ValueError, 'GPA3 did not read back HIGH'):
            motion.move(motion.move_payload(.2, .1), Event(), Mock())

    def test_ui_input_timeout_stops_the_controller_before_another_renewal(self):
        motion = self.connect(self.step(3, '13 200 0 25', '2,251,255,255'),
                              self.step(4, '7 0 0 0', '0,7,0,0'))
        responsive = Mock(side_effect=[True, False])
        stop = Mock(spec=Event, **{'is_set.return_value': False, 'wait.return_value': False})
        with self.assertRaisesRegex(OSError, 'stopped processing input'):
            motion.move(motion.move_payload(.2, .1), stop, Mock(), ui_responsive=responsive)

    def test_limits_apply_in_both_directions(self):
        motion = self.connect()
        self.assertEqual(motion.move_payload(4., .1), (13, 160, 15, 25))
        self.assertEqual(motion.move_payload(-4., .1), (12, 160, 15, 25))
        for distance, speed in ((-4.01, .1), (4.01, .1), (.2, 0.), (.2, math.nan)):
            with self.subTest(distance=distance, speed=speed), self.assertRaises(ValueError):
                motion.move_payload(distance, speed)

    def test_absolute_move_uses_the_distance_from_current_position(self):
        motion = self.connect(self.step(3, '13 200 0 25', '3,75,20,0'),
                              self.step(4, '7 0 0 0', '0,7,0,0'))
        monitor = WirelessMonitorTransport.__new__(WirelessMonitorTransport)
        monitor.motion = motion
        monitor.lateral = Mock()
        monitor.lateral.read_sample.return_value.raw_count = 4995
        with self.assertRaisesRegex(ValueError, 'at most 4 m'):
            monitor.run_lateral_motion(0., .1, Event(), Mock())
        self.assertIs(monitor.motion, motion)
        samples = []
        monitor.run_lateral_motion(5.2, .1, Event(), samples.append)
        self.assertEqual(samples[0].encoder.count, 5200)

    def test_older_motion_firmware_is_rejected_before_arming(self):
        port = FakeBrakePort(self.step(1, '10 0 0 0', '0,1,7,0'))
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN):
            with self.assertRaisesRegex(ValueError, 'Install the current wireless lateral motion firmware'):
                WirelessLateralMotionTransport('COM5')
        self.assertTrue(port.closed)

    def test_fast_firmware_with_wrong_timeout_is_rejected_before_arming(self):
        port = FakeBrakePort(self.step(1, '10 0 0 0', '0,3,7,125'))
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN):
            with self.assertRaisesRegex(ValueError, 'Install the current wireless lateral motion firmware'):
                WirelessLateralMotionTransport('COM5')
        self.assertTrue(port.closed)


class WirelessEncoderBenchTests(unittest.TestCase):
    RUN = '01234567'

    def step(self, seq, operation, status=0, count=0, outcome='ack,echo', *, axis=0):
        command = f'E {self.RUN} {seq} {operation} {axis} 0 0'
        if operation == 1:
            data = (1, 4, 21) if axis == 1 else (1, 18, 10)
        else:
            data = count.to_bytes(3, 'little', signed=True)
        payload = ','.join(map(str, (status, *data)))
        return command, f'ENC_R,{self.RUN},{seq},{outcome},{payload}'

    def connect(self, *steps, axis=0):
        port = FakeBrakePort(self.step(1, 1, axis=axis), *steps)
        transport = WirelessLateralEncoderBenchTransport if axis == 1 else WirelessVerticalEncoderBenchTransport
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN):
            bench = transport('COM5')
        self.addCleanup(bench.close)
        return bench, port

    def test_signed_count_and_ab_ignore_stale_reply(self):
        command, latest = self.step(2, 2, 2, -850)
        stale = self.step(1, 2, 1, 77)[1]
        bench, _ = self.connect((command, stale + '\r\n' + latest))
        reading = bench.read_sample()
        self.assertEqual((reading.status, reading.raw_count, reading.encoder), ('ok', -850, (-850, 0, 1)))
        self.assertIsNotNone(reading.received_us)

    def test_zero_uses_fresh_count_locally(self):
        bench, port = self.connect(self.step(2, 2, 0, 1000), self.step(3, 2, 3, 920))
        bench.zero_encoder('H')
        sample = bench.read_sample()
        self.assertEqual((sample.raw_count, sample.encoder), (920, (-80, 1, 1)))
        self.assertEqual(port.commands, [self.step(1, 1)[0], self.step(2, 2)[0], self.step(3, 2)[0]])

    def test_vertical_brake_stop_shares_encoder_port_and_preserves_zero(self):
        stop = f'B {self.RUN} 1 1 0 0 0'
        moved = self.step(3, 2, 3, 94473)
        bench, port = self.connect(
            self.step(2, 2, 0, 1000),
            (stop, f'BRK_R,{self.RUN},1,ack,echo,0,0,0,0'),
            moved,
        )
        bench.zero_encoder('H')
        bench.activate_brake()
        self.assertEqual(bench.read_sample().encoder, (93473, 1, 1))
        self.assertEqual(port.commands[-2:], [stop, moved[0]])

    def test_vertical_distance_reads_between_brake_release_and_keep(self):
        arm = f'B {self.RUN} 2 4 5 2 1'
        release = f'B {self.RUN} 3 5 171 205 27'
        keep = f'B {self.RUN} 4 6 171 205 27'
        stop = f'B {self.RUN} 5 1 0 0 0'
        moved = self.step(4, 2, 3, 94473)
        bench, port = self.connect(
            self.step(2, 2, 0, 1000),
            self.step(3, 3, 0, 1),
            (f'B {self.RUN} 1 7 0 0 0', f'BRK_R,{self.RUN},1,ack,echo,0,100,1,0'),
            (arm, f'BRK_R,{self.RUN},2,ack,echo,0,171,205,27'),
            (release, f'BRK_R,{self.RUN},3,ack,echo,0,12,0,0'),
            moved,
            (keep, f'BRK_R,{self.RUN},4,ack,echo,0,4,220,5'),
            (stop, f'BRK_R,{self.RUN},5,ack,echo,0,0,0,0'),
        )
        bench.zero_encoder('H')
        self.assertTrue(bench.deactivate_brake(Event()))
        self.assertEqual(bench.read_sample().encoder.count, 93473)
        self.assertEqual(bench.keep_release(Event()), (0, False, True, False))
        bench.activate_brake()
        self.assertEqual(port.commands[-5:], [arm, release, moved[0], keep, stop])

    def test_vertical_release_requires_confirmed_firmware_capability(self):
        bench, port = self.connect(self.step(2, 3, 0x83), self.step(3, 2, 3, 100))
        with self.assertRaisesRegex(VerticalBrakeReleaseUnavailable, 'build-wireless-brake-timeout'):
            bench.deactivate_brake(Event())
        self.assertEqual(bench.read_sample().encoder.count, 100)
        self.assertTrue(all(command.startswith('E ') for command in port.commands))

    def test_wireless_fast_brake_test_arms_the_short_lease_and_observes_expiry(self):
        run = self.RUN
        bench, port = self.connect(
            self.step(2, 3, 0, 1),
            (f'B {run} 1 7 0 0 0', f'BRK_R,{run},1,ack,echo,0,100,1,0'),
            (f'B {run} 2 4 5 2 1', f'BRK_R,{run},2,ack,echo,0,171,205,27'),
            (f'B {run} 3 5 171 205 27', f'BRK_R,{run},3,ack,echo,0,12,0,0'),
            (f'B {run} 4 6 171 205 27', f'BRK_R,{run},4,ack,echo,0,0,220,5'),
        )
        self.assertTrue(bench.deactivate_brake(Event()))
        self.assertEqual(bench.keep_release(Event()), (0, False, False, False))
        self.assertEqual(len(port.commands), 6)

    def test_old_esp32_refuses_fast_test_before_sending_brake_outputs(self):
        run = self.RUN
        features = f'B {run} 1 7 0 0 0'
        for reply in ('12,0,0,0', '0,100,0,0'):
            bench, port = self.connect(
                self.step(2, 3, 0, 1),
                (features, f'BRK_R,{run},1,ack,echo,{reply}'),
            )
            with self.subTest(reply=reply), self.assertRaisesRegex(VerticalBrakeReleaseUnavailable, '100 ms isolated test'):
                bench.deactivate_brake(Event())
            self.assertEqual(port.commands, [self.step(1, 1)[0], self.step(2, 3, 0, 1)[0], features])

    def test_main_wireless_monitor_shares_the_serial_port_and_pauses_load_reads_during_release(self):
        run = self.RUN
        port = FakeBrakePort(
            self.step(1, 1),
            (f'L {run} 1 1 0 0 0', f'LOAD_R,{run},1,ack,echo,0,1,4,0'),
            (f'L {run} 2 2 4 0 0', f'LOAD_R,{run},2,ack,echo,0,4,0,0'),
            self.step(2, 2, 1, 93473),
            (f'L {run} 3 3 0 0 0', f'LOAD_R,{run},3,ack,echo,0,35,1,0'),
            self.step(3, 2, 2, 94000),
        )
        with (
            patch('dashboard_transports.open_serial_port', return_value=port) as serial_open,
            patch.object(PwmBenchTransport, 'new_run', return_value=run),
        ):
            monitor = WirelessMonitorTransport('COM5')
            self.addCleanup(monitor.close)
            monitor.enable_load()
            encoder, load = monitor.read_monitor_sample(False)
            self.assertEqual((encoder.encoder.count, load.load_status, load.raw_count), (93473, 'ok', 291))
            encoder, load = monitor.read_monitor_sample(True)
            self.assertEqual((encoder.encoder.count, load.load_status), (94000, 'busy'))
        serial_open.assert_called_once()

    def test_wireless_dashboard_reads_both_axes_and_pauses_lateral_for_brake_and_load_capture(self):
        port = FakeBrakePort(
            self.step(1, 1), self.step(2, 2, 1, 246),
            self.step(1, 1, axis=1), self.step(2, 2, 2, 550, axis=1),
            self.step(3, 2, 3, 560, axis=1),
            self.step(3, 2, 1, 247), self.step(4, 2, 2, 1602, axis=1),
            self.step(4, 2, 1, 248), self.step(5, 2, 1, 249),
        )
        with patch('dashboard_transports.open_serial_port', return_value=port) as serial_open, \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN):
            monitor = WirelessMonitorTransport('COM5')
            self.addCleanup(monitor.close)
            hoist, load, lateral = monitor.read_dashboard_sample(False, False)
            self.assertEqual((hoist.encoder.count, load.load_status, lateral.encoder.count), (246, 'unverified', 550))
            monitor.zero_encoder('L')
            hoist, _, lateral = monitor.read_dashboard_sample(False, False)
            self.assertEqual((hoist.encoder.count, lateral.encoder.count), (247, 1042))
            _, _, lateral = monitor.read_dashboard_sample(False, True)
            self.assertEqual((lateral.status, lateral.encoder), ('paused_load', None))
            hoist, load, lateral = monitor.read_dashboard_sample(True, False)
            self.assertEqual((hoist.encoder.count, load.load_status, lateral.status), (249, 'busy', 'paused_brake'))
        serial_open.assert_called_once()

    def test_missing_lateral_identity_keeps_wireless_hoist_live(self):
        port = FakeBrakePort(
            self.step(1, 1), self.step(2, 2, count=60),
            self.step(1, 1, outcome='max_rt,no_echo', axis=1),
            self.step(3, 2, count=61),
        )
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN):
            monitor = WirelessMonitorTransport('COM5')
            self.addCleanup(monitor.close)
            for count in (60, 61):
                hoist, _, lateral = monitor.read_dashboard_sample(False, False)
                self.assertEqual((hoist.encoder.count, lateral.status), (count, 'reconnecting'))
        self.assertFalse(port.closed)

    def test_missing_radio_sample_preserves_zero_origin(self):
        bench, _ = self.connect(
            self.step(2, 2, 0, 550),
            self.step(3, 2, outcome='max_rt,no_echo'),
            self.step(4, 2, outcome='max_rt,no_echo'),
            self.step(5, 2, 0, 566),
        )
        bench.zero_encoder('H')
        with self.assertRaisesRegex(ValueError, 'fresh wireless encoder sample'):
            bench.zero_encoder('H')
        reading = bench.read_sample()
        self.assertEqual((reading.status, reading.encoder, reading.received_us), ('no_reply', None, None))
        self.assertEqual(bench.read_sample().encoder.count, 16)

    def test_unavailable_range_and_session_loss_are_explicit(self):
        bench, _ = self.connect(self.step(2, 2, 0x80), self.step(3, 2, 0x81), self.step(4, 2, 0x82))
        self.assertEqual(bench.read_sample().status, 'unavailable')
        self.assertEqual(bench.read_sample().status, 'out_of_range')
        with self.assertRaisesRegex(ValueError, 'lost the vertical encoder session'):
            bench.read_sample()

    def test_old_bridge_image_closes_on_connect(self):
        port = FakeBrakePort((self.step(1, 1)[0], 'ERR,expected_INFO_P_PWM_B_or_L'))
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN), \
                self.assertRaisesRegex(OSError, 'STM32 .* on COM5 to build-wireless-encoder'):
            WirelessVerticalEncoderBenchTransport('COM5')
        self.assertTrue(port.closed)

    def test_missing_esp32_handshake_names_required_image(self):
        command, _ = self.step(1, 1)
        port = FakeBrakePort((command, f'ENC_R,{self.RUN},1,max_rt,no_echo,0,0,0,0'))
        with patch('dashboard_transports.open_serial_port', return_value=port), \
                patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN), \
                self.assertRaisesRegex(OSError, 'No ESP32 .* reply .* build-wireless-encoder firmware'):
            WirelessVerticalEncoderBenchTransport('COM5')
        self.assertTrue(port.closed)

    def test_lateral_selects_ioc_iod_and_zeros_on_the_pc(self):
        bench, port = self.connect(
            self.step(2, 2, 2, -125, axis=1),
            self.step(3, 2, 1, -90, axis=1),
            axis=1,
        )
        with self.assertRaisesRegex(ValueError, 'lateral encoder'):
            bench.zero_encoder('H')
        bench.zero_encoder('L')
        sample = bench.read_sample()
        self.assertEqual((sample.raw_count, sample.encoder), (-90, (35, 1, 0)))
        self.assertEqual(port.commands, [
            f'E {self.RUN} 1 1 1 0 0',
            f'E {self.RUN} 2 2 1 0 0',
            f'E {self.RUN} 3 2 1 0 0',
        ])

    def test_lateral_keeps_zero_through_gaps_and_reports_session_loss(self):
        bench, _ = self.connect(
            self.step(2, 2, 0, 200, axis=1),
            self.step(3, 2, outcome='max_rt,no_echo', axis=1),
            self.step(4, 2, 3, 195, axis=1),
            self.step(5, 2, 0x82, axis=1),
            axis=1,
        )
        bench.zero_encoder('L')
        missed = bench.read_sample()
        self.assertEqual((missed.status, missed.encoder, missed.received_us), ('no_reply', None, None))
        self.assertEqual(bench.read_sample().encoder.count, -5)
        with self.assertRaisesRegex(ValueError, 'lost the lateral encoder session'):
            bench.read_sample()

    def test_lateral_rejects_hoist_identity_and_old_responder(self):
        command, _ = self.step(1, 1, axis=1)
        for data in ('0,1,18,10', '131,0,0,0'):
            port = FakeBrakePort((command, f'ENC_R,{self.RUN},1,ack,echo,{data}'))
            with self.subTest(data=data), patch('dashboard_transports.open_serial_port', return_value=port), \
                    patch.object(PwmBenchTransport, 'new_run', return_value=self.RUN), \
                    self.assertRaisesRegex(ValueError, 'build-wireless-lateral-encoder on the ESP32'):
                WirelessLateralEncoderBenchTransport('COM5')
            self.assertTrue(port.closed)


class WirelessBrakeBenchTests(unittest.TestCase):
    RUN = '01234567'

    def step(self, sequence, request, result, outcome='ack,echo'):
        command = f'B {self.RUN} {sequence} {request}'
        return command, f'BRK_R,{self.RUN},{sequence},{outcome},{result}'

    def connect(self, *steps):
        port = FakeBrakePort(self.step(1, '1 0 0 0', '0,0,0,0'),
                             self.step(2, '2 0 0 0', '0,0,220,5'), *steps)
        with patch('dashboard_transports.PwmBenchTransport.new_run', return_value=self.RUN):
            with patch('dashboard_transports.open_serial_port', return_value=port):
                bench = WirelessBrakeBenchTransport('COM5')
        self.addCleanup(bench.close)
        return bench, port

    def test_brake_bench_uses_wireless_after_stm32_identifies_itself(self):
        direct = FakeBrakePort(('BRK STOP', 'ERR,expected_INFO_P_PWM_B_L_E_or_M'))
        stop = self.step(1, '1 0 0 0', '0,0,0,0')
        status = self.step(2, '2 0 0 0', '0,0,220,5')
        wireless = FakeBrakePort(stop, status)

        def open_port(port, *args, **kwargs):
            self.assertEqual(port, 'COM5')
            return wireless if direct.closed else direct

        with (
            patch('dashboard_transports.open_serial_port', side_effect=open_port),
            patch('dashboard_transports.PwmBenchTransport.new_run', return_value=self.RUN),
        ):
            bench = connect_brake_bench('COM5')
        self.addCleanup(bench.close)
        self.assertIsInstance(bench, WirelessBrakeBenchTransport)
        self.assertEqual(wireless.commands, [stop[0], status[0]])
        self.assertEqual(bench.status_at_connect, (0, False, False, False))

    def test_arm_token_is_required_for_release_and_keep(self):
        bench, _ = self.connect(self.step(3, '7 0 0 0', '0,100,1,0'),
                                self.step(4, '4 5 2 1', '0,171,205,27'),
                                self.step(5, '5 171 205 27', '0,12,0,0'),
                                self.step(6, '6 171 205 27', '0,4,220,5'),
                                self.step(7, '6 171 205 27', '0,1,220,5'),
                                self.step(8, '3 1 0 0', '0,2,0,0'),
                                self.step(9, '3 0 0 0', '0,0,0,0'))
        self.assertEqual(bench.status_at_connect, (0, False, False, False))
        self.assertTrue(bench.deactivate_brake())
        self.assertEqual(bench.keep_release(Event()), (0, False, True, False))
        self.assertEqual(bench.keep_release(Event()), (1, False, False, False))
        self.assertTrue(bench.set_simulated_upper(True))
        self.assertFalse(bench.set_simulated_upper(False))

    def test_activate_waits_until_the_stm32_finishes_the_request(self):
        bench, port = self.connect(self.step(3, '7 0 0 0', '0,100,1,0'),
                                   self.step(4, '4 5 2 1', '0,171,205,27'),
                                   self.step(5, '5 171 205 27', '0,12,0,0'),
                                   self.step(6, '1 0 0 0', '0,0,0,0'))
        activate = Event()
        write = port.write

        def write_then_activate(data):
            if data.endswith(b'6 1 0 0 0\n'):
                self.assertEqual(port.response.tell(), len(port.response.getvalue()))
            written = write(data)
            if data.endswith(b'5 5 171 205 27\n'):
                activate.set()
            return written

        with patch.object(port, 'write', side_effect=write_then_activate):
            self.assertFalse(bench.deactivate_brake(activate))

    def test_lost_release_reply_sends_stop_without_resending_release(self):
        release = self.step(5, '5 171 205 27', '0,0,0,0', 'max_rt,no_echo')
        stop = self.step(6, '1 0 0 0', '0,0,0,0')
        bench, port = self.connect(self.step(3, '7 0 0 0', '0,100,1,0'),
                                   self.step(4, '4 5 2 1', '0,171,205,27'), release, stop)
        with self.assertRaisesRegex(OSError, 'No wireless reply to BRK RELEASE'):
            bench.deactivate_brake()
        self.assertEqual(port.commands[-2:], [release[0], stop[0]])

    def test_lost_keepalive_confirms_stop_on_same_port(self):
        missed = self.step(6, '6 171 205 27', '0,0,0,0', 'ack,no_echo')
        stop = self.step(7, '1 0 0 0', '0,0,0,0')
        bench, port = self.connect(self.step(3, '7 0 0 0', '0,100,1,0'),
                                   self.step(4, '4 5 2 1', '0,171,205,27'),
                                   self.step(5, '5 171 205 27', '0,12,0,0'),
                                   missed, stop, self.step(8, '2 0 0 0', '0,0,220,5'))
        self.assertTrue(bench.deactivate_brake())
        with self.assertRaisesRegex(BrakeReleaseInterrupted, 'BRK KEEP'):
            bench.keep_release(Event())
        self.assertEqual(port.commands[-2:], [missed[0], stop[0]])
        self.assertEqual(bench.read_status(), (0, False, False, False))
        self.assertFalse(port.closed)

    def test_lost_keepalive_reports_unconfirmed_stop_if_both_replies_are_missing(self):
        bench, _ = self.connect(self.step(3, '7 0 0 0', '0,100,1,0'),
                                self.step(4, '4 5 2 1', '0,171,205,27'),
                                self.step(5, '5 171 205 27', '0,12,0,0'),
                                self.step(6, '6 171 205 27', '0,0,0,0', 'max_rt,no_echo'),
                                self.step(7, '1 0 0 0', '0,0,0,0', 'max_rt,no_echo'))
        self.assertTrue(bench.deactivate_brake())
        with self.assertRaisesRegex(OSError, 'Brake stop could not be confirmed') as caught:
            bench.keep_release(Event())
        self.assertNotIsInstance(caught.exception, BrakeReleaseInterrupted)

    def test_status_ignores_replies_from_other_runs_and_sequences(self):
        command, fresh = self.step(3, '2 0 0 0', '0,1,220,5')
        _, old = self.step(2, '2 0 0 0', '0,0,220,5')
        wrong_run = fresh.replace(self.RUN, 'deadbeef').replace('0,1,220,5', '0,0,220,5')
        bench, _ = self.connect((command, f'{old}\r\n{wrong_run}\r\n{fresh}'))
        self.assertEqual(bench.read_status(), (1, False, False, False))

    def test_old_stm32_firmware_cannot_connect_in_wireless_brake_mode(self):
        port = FakeBrakePort((f'B {self.RUN} 1 1 0 0 0', 'ERR,expected_INFO_P_or_PWM'))
        with patch('dashboard_transports.PwmBenchTransport.new_run', return_value=self.RUN):
            with patch('dashboard_transports.open_serial_port', return_value=port):
                with self.assertRaisesRegex(OSError, 'Flash the STM32 wireless brake bench firmware'):
                    WirelessBrakeBenchTransport('COM5')
        self.assertTrue(port.closed)


class FakeLateralPort:
    def __init__(self):
        self.state = 'idle'
        self.response = b''
        self.started = []
        self.commands = []
        self.mapped = False
        self.stuck_pin = False
        self.expire_before_disable = False
        self.reply_enabled = True
        self.closed = False

    def reset_input_buffer(self):
        self.response = b''

    def write(self, data):
        command = data.decode('ascii').strip()
        self.commands.append(command)
        if not self.reply_enabled:
            return len(data)
        levels = '1/0/0/0' if self.stuck_pin and self.started else '0/0/0/0'
        if command == 'LAT ENABLE':
            self.state = 'armed'
            line = f'LAT_ENABLED,levels={levels},enable={1 if self.mapped else "unmapped"}'
        elif command == 'LAT MAP 3':
            self.mapped = True
            line = f'LAT_IDLE,levels={levels},enable=0'
        elif command == 'LAT ARM DRIVE' and self.mapped:
            self.state = 'drive_armed'
            line = f'LAT_DRIVE_ARMED,levels={levels},enable=0'
        elif command.startswith('LAT JOG ') and self.state == 'drive_armed':
            _, _, motor, direction, duty, ms = command.split()
            key = f'{motor} {direction}'
            self.started.append(key)
            self.state = 'idle'
            self.active_gpio = LATERAL_OUTPUTS[key][2]
            line = (f'LAT_JOG,{key},gpio={self.active_gpio},hz=10000,duty={duty},ms={ms}\r\n'
                    'LAT_JOG_DONE,levels=0/0/0/0,enable=0,delta=-82')
        elif command == 'LAT DISABLE':
            self.state = 'idle'
            line = f'LAT_DISABLED,levels={levels},enable={0 if self.mapped else "unmapped"}'
        elif command == 'LAT STATUS':
            if self.state == 'active' and self.expire_before_disable:
                self.state = 'idle'
                self.response += b'LAT_DONE,levels=0/0/0/0,enable=unmapped\r\n'
            enable = int(self.state != 'idle') if self.mapped else 'unmapped'
            if self.state == 'active':
                line = f'LAT_ACTIVE,gpio={self.active_gpio},enable={enable}'
            else:
                line = f'LAT_{self.state.upper()},levels={levels},enable={enable}'
        elif command[4:7] in LATERAL_OUTPUTS:
            if self.state == 'idle':
                line = 'LAT_BLOCKED,disabled'
            else:
                key = command[4:7]
                duty = command[7:].strip() or '50'
                self.started.append(key)
                self.active_gpio = LATERAL_OUTPUTS[key][2]
                self.state = 'active'
                line = f'LAT_PWM,{key},gpio={self.active_gpio},hz=10000,duty={duty},ms=4000'
        else:
            raise AssertionError(f'Unexpected lateral command {command}')
        self.response += (line+'\r\n').encode('ascii')
        return len(data)

    def read_until(self, delimiter, size):
        # Split replies across reads to exercise line reassembly.
        count = min(7, size, len(self.response))
        end = self.response.find(delimiter, 0, count)
        if end >= 0:
            count = end + 1
        data, self.response = self.response[:count], self.response[count:]
        return data

    def close(self):
        self.closed = True


class FakeBenchPort:
    def __init__(self):
        self.commands=[]
        self.has_echo=True
        self.pwm_flags=127
        self.closed=False
        self.response=b''

    def reset_input_buffer(self):
        self.response=b''

    def write(self, data):
        command=data.decode('ascii').split()
        self.commands.append(command)
        kind=command[0]
        outcome='ack,0,echo' if self.has_echo else 'max_rt,3,no_echo'
        if kind=='INFO':
            line='CFG,1,80,250,0,3,1000,20,16,120'
        elif kind=='SPIMODE':
            line='SPI,GPIO'
        elif kind=='P':
            line=f'R,{command[1]},{command[2]},{outcome},29,0'
        elif kind=='PWM':
            measurements=','.join(command[3:]+[str(self.pwm_flags)]) if self.has_echo else '0,0,0,0'
            line=f'PWM_R,{command[1]},{command[2]},{outcome},60,0,{measurements}'
        else:
            raise AssertionError(f'Unexpected serial command: {kind}')
        self.response=(line+'\r\n').encode('ascii')
        return len(data)

    def read_until(self, delimiter, size):
        response,self.response=self.response,b''
        return response

    def close(self):
        self.closed=True


if __name__=='__main__':
    unittest.main(verbosity=2)
