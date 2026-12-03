"""Crane dashboard model, geometry and client. No GUI/serial dependency.

All default dimensions/timings are examples. This module does not implement
the actual ESP32/VFD/brake firmware. See PROTOCOL.md before hardware use.
"""
from collections import OrderedDict, deque
import copy
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import time
import uuid

PROTOCOL = 'REII-DASH-1'
TERMINAL = {'COMPLETED', 'REJECTED', 'FAILED', 'CANCELLED'}
COMMAND_PROGRESS = {'SENT': 0, 'RECEIVED': 1, 'ACCEPTED': 2, 'EXECUTING': 3}
CONTROLLER_COMMAND_STATUSES = TERMINAL | (COMMAND_PROGRESS.keys() - {'SENT'})
CONTROL_COMMANDS = {'STOP', 'FAULT_RESET', 'BRAKE'}
MEASUREMENTS = {
    's': 's_m', 'h': 'h_m', 'load': 'load_kg', 'current': 'current_a',
    'speed_s': 'speed_s_mps', 'speed_h': 'speed_h_mps',
    'hoist_distance': 'hoist_distance_m',
}
POSITION_CHANNELS = {'s', 'h'}
CONTROLLER_STATES = {'IDLE', 'MOVING', 'HOMING', 'JOGGING', 'STOPPING', 'FAULT'}


def number(value, name='value'):
    try:
        if type(value) in (int, float) and math.isfinite(value):
            return float(value)
    except OverflowError:
        pass
    raise ValueError(name + ' must be a finite number')


def load_config(path):
    def reject_constant(value):
        raise ValueError('Non-finite configuration value: '+value)
    c = json.loads(Path(path).read_text(encoding='utf-8'),parse_constant=reject_constant)
    validate_config(c)
    return c


def validate_config(c):
    for key in ['hardware_motion_enabled', 'hardware_map_verified']:
        if type(c[key]) is not bool:
            raise ValueError(key + ' must be true or false')
    for key in ['s_limits_m', 'h_limits_m']:
        low, high = c[key]
        if not number(low) < number(high):
            raise ValueError(key + ' must contain ordered bounds')
    for key in ['active_interval_s', 'jog_renew_s', 'jog_lease_s', 'link_timeout_s',
                'telemetry_stale_s', 'acceptance_timeout_s', 'completion_timeout_s',
                'position_confirmation_m', 'extra_height_m']:
        if number(c[key], key) <= 0:
            raise ValueError(key + ' must be positive')
    if c['jog_renew_s'] >= c['jog_lease_s'] or c['active_interval_s'] >= c['link_timeout_s']:
        raise ValueError('Refresh intervals must be shorter than their expiry limits')
    if c['rail_height_m'] <= c['h_limits_m'][1]:
        raise ValueError('Rail must be above the permitted payload-centre heights')
    for key in ['rail_height_m','home_s_m','home_h_m','minimum_travel_height_m']:
        number(c[key],key)
    if not isinstance(c['required_measurements'],list) or not set(c['required_measurements'])<= {'s','h','load','current'}:
        raise ValueError('Unknown required measurement')
    for axis in ['lateral', 'hoist']:
        for group in ['max_speed_mps', 'acceleration_mps2', 'jog_speed_mps']:
            if number(c[group][axis]) <= 0:
                raise ValueError(group + ' must be positive')
        if c['jog_speed_mps'][axis] > c['max_speed_mps'][axis]:
            raise ValueError('JOG speed exceeds its configured limit')
    if not 0 <= number(c['design_damping_ratio']) < 1:
        raise ValueError('Damping must be in [0,1)')
    if not 0 <= number(c['assumed_sway_deg']) < 45:
        raise ValueError('Use a verified sway assumption below 45 degrees')
    for key in ['payload_half_width_m', 'payload_half_height_m', 'clearance_m',
                'position_uncertainty_m', 'simulation_load_kg']:
        if number(c[key]) < 0:
            raise ValueError(key + ' cannot be negative')
    for r in c['obstacles_sh_m']:
        if len(r) != 4 or not all(math.isfinite(number(x)) for x in r) or not (r[0] < r[1] and r[2] < r[3]):
            raise ValueError('Obstacle rows must be [sMin,sMax,hMin,hMax]')
    if type(c['max_retries']) is not int or c['max_retries'] < 0:
        raise ValueError('max_retries must be a nonnegative integer')
    if not c['s_limits_m'][0] <= c['home_s_m'] <= c['s_limits_m'][1] or not c['h_limits_m'][0] <= c['home_h_m'] <= c['h_limits_m'][1]:
        raise ValueError('Home coordinates must be within limits')


def expanded_obstacles(c):
    length = c['rail_height_m'] - c['h_limits_m'][0]
    angle = math.radians(c['assumed_sway_deg'])
    ms = c['payload_half_width_m'] + c['clearance_m'] + c['position_uncertainty_m'] + length*math.sin(angle)
    mh = c['payload_half_height_m'] + c['clearance_m'] + c['position_uncertainty_m'] + length*(1-math.cos(angle))
    return [[r[0]-ms, r[1]+ms, r[2]-mh, r[3]+mh] for r in c['obstacles_sh_m']]


def segment_hits(p, q, r):
    low, high = (r[0], r[2]), (r[1], r[3])
    t0, t1 = 0., 1.
    for dim in (0, 1):
        d = q[dim]-p[dim]
        if abs(d) < 1e-12:
            if p[dim] < low[dim]-1e-12 or p[dim] > high[dim]+1e-12:
                return False
        else:
            a, b = (low[dim]-p[dim])/d, (high[dim]-p[dim])/d
            t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
            if t0 > t1+1e-12:
                return False
    return True


def route_clear(route, c):
    if not route:
        return False, 'Empty route'
    for p in route:
        if len(p) != 2 or not all(type(v) in (int,float) and math.isfinite(v) for v in p):
            return False, 'Invalid waypoint'
        if not c['s_limits_m'][0] <= p[0] <= c['s_limits_m'][1] or not c['h_limits_m'][0] <= p[1] <= c['h_limits_m'][1]:
            return False, 'Outside permitted travel/height'
    pairs = list(zip(route[:-1], route[1:])) or [(route[0], route[0])]
    for r in expanded_obstacles(c):
        if any(segment_hits(p,q,r) for p,q in pairs):
            return False, 'Route touches the expanded obstacle region'
    return True, 'Clear under the configured map and margin assumptions'


def plan_route(start, goal, c):
    ok, why = route_clear([start,goal],c)
    if ok and (abs(start[0]-goal[0]) < 1e-10 or abs(start[1]-goal[1]) < 1e-10):
        return [start,goal]
    height = max(start[1],goal[1],c['minimum_travel_height_m'])
    for r in expanded_obstacles(c):
        if r[1] >= min(start[0],goal[0]) and r[0] <= max(start[0],goal[0]):
            height = max(height,r[3]+c['extra_height_m'])
    route = [start,[start[0],height],[goal[0],height],goal]
    route = [p for i,p in enumerate(route) if i == 0 or p != route[i-1]]
    ok, why = route_clear(route,c)
    if not ok:
        raise ValueError('No clear lift-travel-lower route: ' + why)
    return route


def motion_parameters(distance, speed, acceleration):
    ta = min(speed/acceleration, math.sqrt(abs(distance)/acceleration)) if distance else 0.
    peak = acceleration*ta
    tc = max(0.,(abs(distance)-acceleration*ta*ta)/peak) if peak else 0.
    return ta,tc,2*ta+tc


def reference(t, distance, speed, acceleration):
    ta,tc,total = motion_parameters(distance,speed,acceleration)
    direction = 1 if distance >= 0 else -1
    peak = acceleration*ta
    if t < 0:
        return 0.,0.,0.
    if t < ta:
        return direction*.5*acceleration*t*t, direction*acceleration*t, direction*acceleration
    if t < ta+tc:
        return direction*(.5*acceleration*ta*ta+peak*(t-ta)),direction*peak,0.
    if t < total:
        left=total-t
        return distance-direction*.5*acceleration*left*left,direction*acceleration*left,-direction*acceleration
    return distance,0.,0.


def zvd_parameters(length, damping):
    wn = math.sqrt(9.81/number(length,'Hanging length'))
    wd = wn*math.sqrt(1-damping*damping)
    k=math.exp(-damping*math.pi/math.sqrt(1-damping*damping))
    return {'weights':[1/(1+k)**2,2*k/(1+k)**2,k*k/(1+k)**2],
            'delays_s':[0.,math.pi/wd,2*math.pi/wd], 'length_m':length,'damping':damping}


def validate_shaper(shaper):
    if shaper is None:
        return
    if not isinstance(shaper,dict):
        raise ValueError('Invalid ZVD parameters')
    w,d=shaper.get('weights',[]),shaper.get('delays_s',[])
    if len(w)!=3 or len(d)!=3 or not all(number(x)>=0 for x in w+d):
        raise ValueError('Use three finite nonnegative weights/delays')
    if abs(sum(w)-1)>1e-6 or abs(d[0])>1e-9 or not d[0]<d[1]<d[2]<=10:
        raise ValueError('Invalid shaper gain or timing')


def shaped_reference(t, distance, speed, acceleration, shaper=None):
    if shaper is None:
        return reference(t,distance,speed,acceleration)
    values=[0.,0.,0.]
    for weight,delay in zip(shaper['weights'],shaper['delays_s']):
        part=reference(t-delay,distance,speed,acceleration)
        values=[a+weight*b for a,b in zip(values,part)]
    return tuple(values)


class JsonLineParser:
    def __init__(self, maximum=8192):
        self.maximum=maximum; self.buffer=bytearray(); self.dropping=False; self.errors=0

    def feed(self,data):
        messages=[]
        def invalid_constant(x):
            raise ValueError(x)
        for b in data:
            if self.dropping:
                if b==10:self.dropping=False
                continue
            if b!=10:
                self.buffer.append(b)
                if len(self.buffer)>self.maximum:
                    self.buffer.clear();self.dropping=True;self.errors+=1
                continue
            raw=bytes(self.buffer).strip();self.buffer.clear()
            if not raw:continue
            try:
                m=json.loads(raw.decode('utf-8'),parse_constant=invalid_constant)
                if not isinstance(m,dict):raise ValueError('Expected object')
                messages.append(m)
            except (ValueError,UnicodeError,RecursionError):self.errors+=1
        return messages


class DashboardClient:
    """UI-independent PC logic. A complete stage waits for NEW confirming telemetry."""
    def __init__(self,cfg,clock=time.monotonic):
        self.cfg=cfg;self.clock=clock;self.transport=None;self.session='';self.boot=None
        self.ready=False;self.mode='Disconnected';self.telemetry=None;self.last_telemetry=None
        self.sample_id=-1;self.sequence=0;self.next_id=1;self.last_active=-math.inf
        self.commands=OrderedDict();self.events=deque(maxlen=800);self.rows=deque(maxlen=100000)
        self.queue=[];self.active_id=None;self.confirm=None;self.jog=None;self.last_jog=-math.inf;self.jog_id=None
        self.route=[];self.notice='Start simulation, then HOME both axes.';self.handshake_start=None
        self.tripped=False

    def event(self,text):
        now=self.clock();stamp=datetime.now().astimezone().isoformat(timespec='milliseconds')
        self.events.append((stamp,text))
        self.rows.append({'time':stamp,'elapsed_s':now,'kind':'EVENT','mode':self.mode,'detail':text})

    def connect(self,transport,mode):
        if self.transport:self.disconnect()
        self.transport=transport;self.mode=mode;self.session=uuid.uuid4().hex
        self.ready=False;self.boot=None;self.telemetry=None;self.last_telemetry=None;self.sample_id=-1
        self.queue=[];self.active_id=None;self.confirm=None;self.jog=None;self.jog_id=None;self.tripped=False
        self.capabilities={}
        self.sequence=0;self.last_active=-math.inf;self.handshake_start=self.clock()
        self.notice='Waiting for the ESP32 controller handshake.'
        try:
            self._tx({'type':'HELLO','protocol':PROTOCOL,'session':self.session})
        except (OSError, ValueError):
            self.disconnect()
            raise
        self.event('Connected transport; waiting for controller handshake.')

    def disconnect(self):
        try:
            if self.transport and self.ready:
                self.stop('Disconnect')
        finally:
            transport, self.transport = self.transport, None
            self.ready = False
            self.handshake_start = None
            self._discard_motion('Disconnected')
            self._cancel_commands(CONTROL_COMMANDS, 'Disconnected')
            self.notice = 'Disconnected.'
            self.event(self.notice)
            self.mode = 'Disconnected'
            self.telemetry = None
            self.last_telemetry = None
            if transport:
                transport.close()

    def _tx(self,msg):
        if not self.transport:raise ValueError('Not connected')
        if msg['type']!='HELLO':
            self.sequence=(self.sequence+1)&65535
            msg=dict(msg,protocol=PROTOCOL,session=self.session,seq=self.sequence)
        self.transport.send(msg,self.clock())
        self._log_frame('TX',msg)

    def _log_frame(self, kind, message, **fields):
        self.rows.append(dict(
            time=datetime.now().astimezone().isoformat(timespec='milliseconds'),
            elapsed_s=self.clock(), kind=kind, mode=self.mode,
            detail=json.dumps(message, allow_nan=False, separators=(',', ':')), **fields,
        ))

    def fresh(self):
        return self.ready and self.last_telemetry is not None and self.clock()-self.last_telemetry<self.cfg['telemetry_stale_s']

    def idle(self):
        return self.fresh() and self.telemetry.get('state')=='IDLE' and not self.telemetry.get('faults')

    def _missing_measurements(self, homing=False):
        required = set(self.cfg['required_measurements'])
        required = required - POSITION_CHANNELS if homing else required | POSITION_CHANNELS
        return sorted(key for key in required if not self.telemetry['valid'].get(key))

    def _motion_allowed(self, *, homing=False):
        if not self.fresh():raise ValueError('Fresh controller telemetry and handshake are required')
        if self.tripped:raise ValueError('Reset/recover the interrupted operation before starting a new one')
        if self.telemetry['faults'] or self.telemetry['state']=='FAULT':
            raise ValueError('Resolve the fault, then request FAULT_RESET')
        if self.mode=='USB serial' and self.telemetry.get('simulated',True):
            raise ValueError('Simulated telemetry cannot authorise hardware movement')
        missing = self._missing_measurements(homing)
        if missing:
            raise ValueError('Required measurement invalid or unavailable: ' + ', '.join(missing))
        if self.mode=='USB serial' and not self.cfg['hardware_motion_enabled']:
            raise ValueError('Hardware motion is disabled in dashboard_config.json; monitoring/STOP only')
        if self.mode=='USB serial' and not self.cfg['hardware_map_verified']:
            raise ValueError('Verify the actual map/limits before enabling hardware motion')

    def _position(self):
        v=self.telemetry.get('valid',{})
        if not v.get('s') or not v.get('h'):raise ValueError('Position/height reading is invalid')
        return [number(self.telemetry['s_m']),number(self.telemetry['h_m'])]

    def _referenced(self):
        return all(self.telemetry.get('referenced',{}).get(a,False) for a in ('lateral','hoist'))

    def _control_pending(self):
        return any(rec['session'] == self.session and rec['kind'] in CONTROL_COMMANDS
                   and rec['status'] not in TERMINAL for rec in self.commands.values())

    def _require_idle(self):
        if self.active_id or self.queue or self.jog or self._control_pending() or not self.idle():
            raise ValueError('Finish or STOP the current operation first')

    def command(self,kind,**fields):
        if not self.ready:raise ValueError('Controller handshake is not complete')
        cid=self.next_id;self.next_id+=1
        msg=dict(type=kind,command_id=cid,**fields)
        self.commands[cid]={'id':cid,'session':self.session,'kind':kind,'message':msg,'status':'SENT','detail':'',
                            'created':self.clock(),'last_sent':self.clock(),'attempts':1,'accepted':False}
        while len(self.commands)>400:
            old=next(iter(self.commands))
            if old==self.active_id:break
            self.commands.popitem(last=False)
        try:
            self._tx(msg)
        except (OSError, ValueError) as err:
            self.commands[cid].update(status='FAILED', detail=str(err))
            self._transport_error(err)
            raise
        if kind!='JOG':
            self.notice = f'{kind} #{cid} sent. Waiting for the controller.'
            self.event(self.notice)
        return cid

    def _move_origin(self):
        self._motion_allowed()
        self._require_idle()
        if not self._referenced():raise ValueError('HOME both axes first')
        return self._position()

    def move(self,mode,s,h,speed_s,speed_h,zvd=True):
        start = self._move_origin()
        if mode=='Trolley only':
            route=[start,[number(s, 'Trolley target'),start[1]]]
        elif mode=='Hoist only':
            route=[start,[start[0],number(h, 'Payload height')]]
        elif mode=='Planned route':
            route=plan_route(start,[number(s, 'Trolley target'),number(h, 'Payload height')],self.cfg)
        else:
            raise ValueError('Unknown move mode')
        self._queue_move_route(route, speed_s, speed_h, zvd)

    def move_step(self, axis, direction, distance_m, zvd=True):
        if axis not in ('lateral', 'hoist') or direction not in (-1, 1):
            raise ValueError('Invalid step direction')
        distance = number(distance_m, 'Step distance')
        if distance <= 0:
            raise ValueError('Enter a positive step distance in metres')
        start = self._move_origin()
        target = start.copy()
        target[0 if axis == 'lateral' else 1] += direction * distance
        speeds = self.cfg['jog_speed_mps']
        self._queue_move_route([start, target], speeds['lateral'], speeds['hoist'], zvd)

    def _queue_move_route(self, route, speed_s, speed_h, zvd):
        ok,why=route_clear(route,self.cfg)
        if not ok:raise ValueError(why+'; try Planned route')
        tasks=[]
        for p,q in zip(route[:-1],route[1:]):
            for index, axis, speed in ((0, 'lateral', speed_s), (1, 'hoist', speed_h)):
                if abs(q[index]-p[index])<=1e-8:
                    continue
                speed = number(speed, axis+' speed')
                if not 0<speed<=self.cfg['max_speed_mps'][axis]:
                    raise ValueError(axis+' speed exceeds the configured range')
                shaped = axis=='lateral' and zvd
                if shaped and not self.capabilities.get('zvd',False):
                    raise ValueError('Controller does not advertise ZVD support')
                tasks.append(dict(type='MOVE',axis=axis,target_m=q[index],speed_mps=speed,
                                  acceleration_mps2=self.cfg['acceleration_mps2'][axis],zvd=shaped))
        if not tasks:raise ValueError('Already at this target')
        self.route=route;self.queue=tasks;self.event('Checked route: {} stages.'.format(len(tasks)))
        self._next()

    def home_both(self):
        self.home('both')

    def home(self, axis):
        self._motion_allowed(homing=True)
        self._require_idle()
        if axis not in ('both','lateral','hoist'):
            raise ValueError('Unknown home axis')
        axes = ('hoist', 'lateral') if axis=='both' else (axis,)
        self.queue=[dict(type='HOME',axis=selected) for selected in axes]
        self.route=[];self._next()

    def _next(self):
        if self.queue and self.active_id is None and self.confirm is None and self.idle():
            task=self.queue.pop(0);kind=task.pop('type')
            try:
                self._motion_allowed(homing=kind=='HOME')
                if kind=='MOVE':
                    if not self._referenced():
                        raise ValueError('Position reference is needed')
                    start=self._position()
                    goal=start.copy()
                    goal[0 if task['axis']=='lateral' else 1]=task['target_m']
                    clear, reason=route_clear([start,goal],self.cfg)
                    if not clear:
                        raise ValueError(reason)
                    task['zvd'] = (zvd_parameters(self.cfg['rail_height_m']-start[1],self.cfg['design_damping_ratio'])
                                   if task['zvd'] else None)
                    validate_shaper(task['zvd'])
            except ValueError as err:
                self._halt(f'Next {kind} stage blocked: {err}')
                return
            self.active_id=self.command(kind,**task)

    def start_jog(self,axis,direction):
        self._motion_allowed()
        self._require_idle()
        if not self._referenced():raise ValueError('HOME both axes first')
        if axis not in ('lateral','hoist') or direction not in (-1,1):raise ValueError('Invalid JOG')
        self._check_jog_path(axis,direction)
        self.jog=(axis,direction);self.last_jog=-math.inf;self._renew_jog()

    def _check_jog_path(self,axis,direction):
        p=self._position();q=p.copy();v=self.cfg['jog_speed_mps'][axis];a=self.cfg['acceleration_mps2'][axis]
        reserve=v*self.cfg['link_timeout_s']+v*v/(2*a)+self.cfg['position_uncertainty_m']
        q[0 if axis=='lateral' else 1]+=direction*reserve
        ok,why=route_clear([p,q],self.cfg)
        if not ok:raise ValueError('JOG clearance: '+why)

    def _renew_jog(self):
        if self.jog is None:return
        axis,direction=self.jog
        try:self._check_jog_path(axis,direction)
        except ValueError as err:
            self.stop(str(err));return
        self.jog_id=self.command('JOG',axis=axis,direction=direction,speed_mps=self.cfg['jog_speed_mps'][axis],lease_ms=round(1000*self.cfg['jog_lease_s']))
        self.last_jog=self.clock()

    def _cancel_commands(self,kinds,reason):
        for rec in self.commands.values():
            if rec['session']==self.session and rec['kind'] in kinds and rec['status'] not in TERMINAL:
                rec['status']='CANCELLED';rec['detail']=reason

    def _discard_motion(self,reason):
        if self.confirm:
            rec=self.commands[self.active_id]
            rec['status']='FAILED';rec['detail']=reason
        self.jog=None;self.jog_id=None;self.queue=[];self.active_id=None;self.confirm=None;self.route=[]
        self._cancel_commands({'MOVE','HOME','JOG'},reason)

    def stop(self,reason='Operator STOP'):
        self._discard_motion(reason)
        self._cancel_commands(CONTROL_COMMANDS, reason)
        self.event(reason)
        self.notice=reason
        if self.ready and self.transport:
            return self.command('STOP',axis='all')

    def request_brake(self, hold):
        if not self.ready or self.capabilities.get('manual_brake') is not True:
            raise ValueError('The controller must advertise manual brake requests.')
        if hold:
            reason = 'Operator requested brake hold'
            self._discard_motion(reason)
            self._cancel_commands(CONTROL_COMMANDS, reason)
        else:
            self._motion_allowed(homing=True)
            self._require_idle()
        return self.command('BRAKE', request='hold' if hold else 'release')

    def fault_reset(self):
        if not self.fresh():raise ValueError('Fresh telemetry is required')
        if self.mode=='USB serial' and (self.telemetry['simulated'] or not self.cfg['hardware_motion_enabled']
                                        or not self.cfg['hardware_map_verified']):
            raise ValueError('Hardware recovery requires live controller data and both hardware motion gates')
        if (self.active_id or self.queue or self.jog or self._control_pending()
                or self.telemetry['state'] not in {'IDLE','FAULT'}):
            raise ValueError('Wait until stopping has completed before resetting faults')
        faults = self.telemetry['faults']
        return self.command('FAULT_RESET', fault_id=faults[0]) if len(faults)==1 else self.command('FAULT_RESET')

    def _halt(self,reason):
        if not self.tripped:
            self.tripped=True;self.stop(reason)
        else:
            self._discard_motion(reason)
            self._cancel_commands({'FAULT_RESET', 'BRAKE'},reason)
        self.notice=reason

    def _process(self,msg):
        if not isinstance(msg,dict) or msg.get('protocol')!=PROTOCOL or msg.get('session')!=self.session:return
        kind=msg.get('type')
        if kind=='HELLO_ACK':
            if self.ready or self.handshake_start is None:return
            if msg.get('controller')!='ESP32-S3' or not isinstance(msg.get('boot_id'),str) or not msg['boot_id']:return
            caps=msg.get('capabilities')
            if not isinstance(caps,dict) or not all(caps.get(key) is True for key in ('command_status','local_watchdog','jog_lease')):return
            self.boot=msg['boot_id'];self.capabilities=caps;self.ready=True;self.handshake_start=None
            self.notice='Controller connected. HOME both axes before movement.'
            self.event('Controller handshake complete.');return
        if not self.ready:return
        if msg.get('boot_id')!=self.boot:
            self._halt('Controller reset detected; disconnect and reconnect, then re-reference.')
            self.ready=False;return
        if kind=='TELEMETRY':
            self._process_telemetry(msg)
        elif kind=='COMMAND_STATUS':
            self._process_status(msg)

    def _process_telemetry(self, msg):
        sid = msg.get('sample_id')
        if type(sid) is not int or sid <= self.sample_id or type(msg.get('simulated')) is not bool:
            return
        valid, refs = msg.get('valid'), msg.get('referenced')
        available = msg.get('available', {})
        for flags in (valid, refs, available):
            if not isinstance(flags, dict) or not all(type(v) is bool for v in flags.values()):
                return
        state, faults, brake = msg.get('state'), msg.get('faults'), msg.get('brake_requested')
        if not isinstance(state, str) or state not in CONTROLLER_STATES:
            return
        if not isinstance(faults, list) or not all(isinstance(fault, str) for fault in faults):
            return
        if brake is not None and not isinstance(brake, str):
            return

        available = dict(available)
        measurements = {}
        validity = {}
        try:
            for key, field in MEASUREMENTS.items():
                is_speed = key in ('speed_s','speed_h')
                value = msg.get(field)
                if field not in msg and key not in available and key not in valid:
                    available[key] = False
                present = available.get(key)
                good = valid.get(key, is_speed and value is not None and present is not False)
                if value is not None or good:
                    number(value, field)
                if good and present is False:
                    return
                measurements[field] = value
                validity[key] = good
            sway = msg.get('sway_deg') if msg['simulated'] else None
            if sway is not None:
                number(sway, 'Sway angle')
        except ValueError:
            return

        sample = dict(
            type='TELEMETRY', protocol=PROTOCOL, session=self.session, boot_id=self.boot,
            sample_id=sid, simulated=msg['simulated'], valid=validity, referenced=refs,
            available=available, state=state, faults=faults, brake_requested=brake, sway_deg=sway,
            **measurements,
        )
        self.telemetry=sample;self.sample_id=sid;self.last_telemetry=self.clock()
        self._log_frame('TELEMETRY', sample,
                        sample_id=sid, simulated=sample['simulated'], state=state, brake_requested=brake,
                        **measurements)

        if self.queue or self.active_id or self.jog:
            if faults or state=='FAULT':
                self._halt('Controller fault' + (': '+', '.join(faults) if faults else ''))
                return
            homing = self.commands.get(self.active_id, {}).get('kind')=='HOME'
            if (self._missing_measurements(homing) or (not homing and not self._referenced())
                    or (self.mode=='USB serial' and sample['simulated'])):
                self._halt('Required feedback or position reference lost; operation cancelled.')
                return

        if self.confirm and sid>self.confirm['after_sample'] and state=='IDLE' and not faults:
            cmd=self.confirm['command']
            key='s' if cmd['axis']=='lateral' else 'h'
            if validity[key] and refs.get(cmd['axis'],False):
                if cmd['type']=='HOME' or abs(measurements[MEASUREMENTS[key]]-cmd['target_m'])<=self.cfg['position_confirmation_m']:
                    self.confirm=None;self.active_id=None
                    if not self.queue:
                        self.notice=f"{cmd['type']} #{cmd['command_id']} completed and confirmed."
                        self.event(self.notice)

    def _process_status(self, msg):
        cid, status = msg.get('command_id'), msg.get('status')
        if type(cid) is not int or not isinstance(status,str) or status not in CONTROLLER_COMMAND_STATUSES:
            return
        rec=self.commands.get(cid)
        if not rec or rec['session']!=self.session or rec['status'] in TERMINAL:
            return
        if status in COMMAND_PROGRESS and COMMAND_PROGRESS[status]<=COMMAND_PROGRESS[rec['status']]:
            return
        reason = msg.get('reason')
        rec['status']=status;rec['detail']=reason[:300] if isinstance(reason,str) else ''
        if status in {'ACCEPTED','EXECUTING','COMPLETED'}:
            rec['accepted']=True
        self._log_frame('COMMAND_STATUS', dict(session=self.session, boot_id=self.boot, command_id=cid,
                                              command=rec['kind'], status=status, reason=rec['detail']))
        notice = f"{rec['kind']} #{cid} {status.lower()}"
        if rec['detail']:
            notice += ': ' + rec['detail']
        if rec['kind']!='JOG' or cid==self.jog_id:
            self.notice=notice
        if rec['kind']!='JOG':
            self.event(notice)
        if status=='COMPLETED' and rec['kind']=='FAULT_RESET':
            self.tripped=False;self.notice='Recovery acknowledged. Enter a fresh movement command.'
        if cid==self.active_id:
            if status=='COMPLETED':
                self.confirm={'command':rec['message'],'after_sample':self.sample_id,'since':self.clock()}
                self.notice='Controller reported completion. Waiting for position/reference confirmation.'
            elif status=='REJECTED':
                self._discard_motion(notice)
            elif status in {'FAILED','CANCELLED'}:
                self._halt(notice)
        elif cid==self.jog_id and status in {'REJECTED','FAILED','CANCELLED'}:
            self._halt(notice)

    def pump(self):
        if not self.transport:return
        now=self.clock()
        try:
            for msg in self.transport.poll(now):self._process(msg)
            if not self.ready:
                if self.handshake_start is not None and now-self.handshake_start>3:
                    self.notice='No matching controller handshake. Firmware must implement PROTOCOL.md.'
                return
            fresh=self.fresh()
            if not fresh:
                release_reported = self.telemetry and self.telemetry.get('brake_requested') == 'RELEASE REQUESTED'
                release_pending = any(
                    rec['session'] == self.session and rec['kind'] == 'BRAKE'
                    and rec['message'].get('request') == 'release' and rec['status'] not in TERMINAL
                    for rec in self.commands.values()
                )
                if self.active_id or self.queue or self.jog or release_reported or release_pending:
                    self._halt('Telemetry stale; operation cancelled. Controller watchdog must stop locally.')
                self._cancel_commands({'FAULT_RESET', 'BRAKE'}, 'Telemetry stale')
            elif now-self.last_active>=self.cfg['active_interval_s']:
                self._tx({'type':'ACTIVE'});self.last_active=now
            if fresh and self.jog and now-self.last_jog>=self.cfg['jog_renew_s']:self._renew_jog()
            for rec in list(self.commands.values()):
                if rec['session']!=self.session or rec['status'] in TERMINAL:continue
                kind=rec['kind']
                if not rec['accepted'] and now-rec['last_sent']>=self.cfg['acceptance_timeout_s']:
                    if kind!='JOG' and (fresh or kind=='STOP') and rec['attempts']<=self.cfg['max_retries']:
                        self._tx(rec['message']);rec['attempts']+=1;rec['last_sent']=now
                    else:
                        rec['status']='FAILED';rec['detail']='No application acceptance reply'
                        if kind!='JOG' or rec['id']==self.jog_id:
                            self._halt(f'{kind} acceptance timed out. No automatic restart.')
                elif rec['accepted'] and kind!='JOG' and now-rec['created']>self.cfg['completion_timeout_s']:
                    rec['status']='FAILED';rec['detail']='Completion timeout'
                    self._halt(f'{kind} completion timed out.')
            if self.confirm and now-self.confirm['since']>self.cfg['telemetry_stale_s']*3:
                self._halt('Completion was not confirmed by fresh position/reference data.')
            for msg in self.transport.poll(now):self._process(msg)
            self._next()
        except (OSError,ValueError) as err:
            if self.transport:
                self._transport_error(err)

    def _transport_error(self, err):
        self.notice='Transport error: '+str(err)
        self._discard_motion(self.notice)
        self._cancel_commands(CONTROL_COMMANDS, self.notice)
        self.ready=False;self.handshake_start=None
        self.event(self.notice)
        transport, self.transport = self.transport, None
        try:
            transport.close()
        except OSError:
            pass

    def export_csv(self,path):
        fields=['time','elapsed_s','kind','mode','sample_id','simulated',*MEASUREMENTS.values(),'state','brake_requested','detail']
        with Path(path).open('w',newline='',encoding='utf-8-sig') as f:
            writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');writer.writeheader();writer.writerows(self.rows)
