"""Pure safety gate, enforced on S600 independently of the PC/ROS/UI."""
from dataclasses import dataclass, asdict, replace
from collections import deque
import math
import secrets

LINEAR_RANGE = (.05,.50)
YAW_RANGE = (.10,1.00)
WHEELS = ('front_left','front_right','rear_left','rear_right')


class VelocityCurve:
    """One convex, finite-duration velocity transition, with latest intent only.

    Linear x/y share a scalar interpolation, so the speed norm cannot exceed
    either endpoint. An opposite goal first brakes to a zero command for one
    tick, then accelerates toward the latest goal; no queued keyboard actions.
    Each leg has zero acceleration and jerk at its endpoints. Retargeting uses
    the last output, so releasing during acceleration never increases output.
    """
    def __init__(self,dimensions):
        self.zero=(0.,)*dimensions
        self.reset()

    def reset(self):
        self.value=self.goal=self.start=self.end=self.zero
        self.began=None;self.duration=0.;self.phase='idle'

    def _plan(self,end,now,duration,phase):
        self.start=self.value;self.end=end
        self.began=now;self.duration=duration;self.phase=phase
        if self.start==end:
            self.began=None;self.phase='idle' if end==self.zero else 'steady'

    def request(self,goal,now,up,down):
        goal=tuple(goal)
        if goal==self.goal:return  # Repeated heartbeats must not extend a ramp.
        self.goal=goal
        reverse=sum(a*b for a,b in zip(self.value,goal))<0.
        end=self.zero if reverse else goal
        # Keep the original braking deadline when reverse intent changes or
        # is cancelled by a release. Only the latest post-zero goal is retained.
        if self.began is not None and self.end==self.zero and end==self.zero:
            self.phase='reverse_brake' if reverse else 'decel'
            return
        slowing=sum(x*x for x in end)<sum(x*x for x in self.value) or end==self.zero
        self._plan(end,now,down if slowing else up,
                   'reverse_brake' if reverse else 'decel' if slowing else 'accel')

    def advance(self,now,up):
        if self.began is None:return self.value
        u=max(0.,min(1.,(now-self.began)/self.duration))
        s=max(0.,min(1.,u*u*u*(10.+u*(-15.+6.*u))))
        self.value=tuple(a+(b-a)*s for a,b in zip(self.start,self.end))
        if u>=1.:
            self.value=self.end;self.began=None
            self.phase='idle' if self.value==self.zero else 'steady'
            if self.goal!=self.end:
                self._plan(self.goal,now,up,'reverse_accel')
        return self.value

    def snapshot(self,now):
        remaining=max(0.,self.began+self.duration-now) if self.began is not None else 0.
        return dict(phase=self.phase,goal=self.goal,segment_goal=self.end,output=self.value,
                    segment_remaining_seconds=remaining,
                    reverse_pending=self.end!=self.goal)


class TurnCoordinator:
    """Feedback-gated start of a pure yaw command, not a steering-ready bit.

    No HT wheel geometry is assumed. All four angles must settle while fresh
    body feedback confirms a low-speed turn in the requested direction. Time
    alone never releases the full yaw target. Histories are bounded and each
    wheel owns its timestamp; one healthy wheel cannot refresh another.
    """
    PREP_YAW = .10
    PREP_UP_TIME = .4
    ANGLE_TIMEOUT = .30
    WINDOW = .20
    SAMPLE_GAP = .10
    ANGLE_SPREAD = math.radians(1.5)
    RUNNING_ANGLE_CHANGE = math.radians(5.)
    STOP_TIMEOUT = 2.5
    ALIGN_TIMEOUT = 3.

    def __init__(self):
        self.angles={name:deque(maxlen=160) for name in WHEELS}
        self.motion=deque(maxlen=160)
        self.reset()

    def reset(self):
        self.phase='idle';self.since=None;self.direction=0
        self.prep_sent_at=None;self.ready_at=None;self.reference={}
        self.detail='inactive';self.evidence={}

    @staticmethod
    def _append(history,now,value):
        # Several CAN frames in a receive batch share one host timestamp.
        if history and now==history[-1][0]:history[-1]=(now,value)
        elif not history or now>history[-1][0]:history.append((now,value))

    def observe(self,can_id,updates,now):
        if can_id==0x13:
            for name,value in updates.get('angle',{}).items():
                if name in self.angles and type(value) in (float,int) and math.isfinite(value):
                    self._append(self.angles[name],now,float(value))
        elif can_id==0x10 and 'motion' in updates:
            m=updates['motion'];mode=m.get('motion_mode')
            if mode==1:
                values=(m.get('linear_x'),m.get('linear_y'),m.get('angular_z'))
            else:values=(m.get('linear'),0.,m.get('angular'))
            if mode in (0,1,2) and all(type(v) in (float,int) and math.isfinite(v) for v in values):
                self._append(self.motion,now,(math.hypot(*values[:2]),values[2],mode))

    def begin(self,wz,now):
        self.reset();self.phase='waiting_stop';self.since=now
        self.direction=1 if wz>0 else -1;self.detail='waiting_for_stationary_feedback'

    def note_transmitted(self,values,now):
        if (self.phase=='aligning' and self.prep_sent_at is None and
                not any(values[:2]) and self.direction*values[2]>=.001):
            self.prep_sent_at=now

    def angle_ages(self,now):
        return {name:None if not h else now-h[-1][0] for name,h in self.angles.items()}

    def angles_fresh(self,now):
        return all(age is not None and 0<=age<=self.ANGLE_TIMEOUT for age in self.angle_ages(now).values())

    def _window(self,history,now,since,duration):
        if since is None:return []
        cutoff=now-duration
        rows=[r for r in history if since<=r[0]<=now]
        anchors=[i for i,r in enumerate(rows) if r[0]<=cutoff+1e-9]
        if not anchors:return []
        rows=rows[anchors[-1]:]
        if (len(rows)<3 or now-rows[-1][0]>self.SAMPLE_GAP or
                any(b[0]-a[0]>self.SAMPLE_GAP+1e-9 for a,b in zip(rows,rows[1:]))):
            return []
        return rows

    @staticmethod
    def angle_delta(a,b):
        return math.atan2(math.sin(a-b),math.cos(a-b))

    def step(self,desired,linear_output,yaw_output,now):
        """Return (effective yaw goal, preparation ramp, pause reason)."""
        if self.phase=='idle':return desired,False,None
        if self.phase=='waiting_stop':
            rows=self._window(self.motion,now,self.since,.15)
            stationary=bool(rows) and all(v<=.015 and abs(w)<=.03 for _,(v,w,_) in rows)
            if not any(linear_output) and abs(yaw_output)<1e-9 and stationary and self.angles_fresh(now):
                self.phase='aligning';self.since=now;self.detail='waiting_for_stable_wheels_and_low_speed_turn'
            elif now-self.since>=self.STOP_TIMEOUT:
                return 0.,False,'turn_stop_not_confirmed_release_required' if self.angles_fresh(now) else 'turn_angle_feedback_missing_release_required'
            else:return 0.,False,None
        if not self.angles_fresh(now):
            return 0.,False,'turn_angle_feedback_missing_release_required'
        if self.phase=='running':
            if any(abs(self.angle_delta(h[-1][1],self.reference[name]))>self.RUNNING_ANGLE_CHANGE for name,h in self.angles.items()):
                return 0.,False,'turn_wheels_changed_release_required'
            return desired,False,None
        prep=self.direction*min(abs(desired),self.PREP_YAW)
        stable={}
        for name,h in self.angles.items():
            rows=self._window(h,now,self.prep_sent_at,self.WINDOW)
            offsets=[self.angle_delta(v,rows[0][1]) for _,v in rows] if rows else []
            stable[name]=bool(offsets) and max(offsets)-min(offsets)<=self.ANGLE_SPREAD
        motion=self._window(self.motion,now,self.prep_sent_at,self.WINDOW)
        turning=bool(motion) and all(mode==1 and v<=.03 and
            .5*abs(prep)<=self.direction*w<=1.5*abs(prep)+.02 for _,(v,w,mode) in motion)
        self.evidence=dict(stable_wheels=stable,low_speed_turn_confirmed=turning,
                           sustained_seconds=self.WINDOW,official_steering_ready=False)
        if all(stable.values()) and turning:
            self.phase='running';self.since=now;self.ready_at=now;self.detail='feedback_confirmed_start'
            self.reference={name:h[-1][1] for name,h in self.angles.items()}
            return desired,False,None
        if now-self.since>=self.ALIGN_TIMEOUT:
            return 0.,False,'turn_alignment_timeout_release_required'
        return prep,True,None

    def snapshot(self,now):
        return dict(phase=self.phase,detail=self.detail,direction=self.direction,
                    phase_elapsed_seconds=None if self.since is None else max(0.,now-self.since),
                    preparation_yaw_cap=self.PREP_YAW,prep_sent_at=self.prep_sent_at,ready_at=self.ready_at,
                    wheel_feedback_age_seconds=self.angle_ages(now),evidence=self.evidence.copy(),
                    angle_timeout_seconds=self.ANGLE_TIMEOUT,alignment_timeout_seconds=self.ALIGN_TIMEOUT)


@dataclass(frozen=True)
class Limits:
    max_linear: float = 0.05
    max_yaw: float = 0.10
    allow_turn: bool = True
    allow_lateral: bool = False
    bms_warning_test: bool = False
    smooth_motion: bool = True
    ramp_up_time: float = .8
    ramp_down_time: float = .4
    yaw_ramp_up_time: float = 1.2
    yaw_ramp_down_time: float = .4

    def parameter_bounds(self):
        """Editable magnitudes; defaults do not define the permitted range."""
        return dict(max_linear=LINEAR_RANGE,max_yaw=YAW_RANGE,
                    ramp_up_time=(.2,2.),ramp_down_time=(.1,.8),
                    yaw_ramp_up_time=(.4,3.),yaw_ramp_down_time=(.1,.8))

    def updated(self, values):
        if not isinstance(values, dict) or set(values) - set(asdict(self)):
            raise ValueError('Unknown parameter')
        result = replace(self, **values)
        bounds = self.parameter_bounds()
        for key, (low, high) in bounds.items():
            value = getattr(result,key)
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f'{key} must be finite in [{low}, {high}]')
        if any(type(getattr(result,k)) is not bool for k in ('allow_turn','allow_lateral','bms_warning_test','smooth_motion')):
            raise ValueError('Switches must be boolean')
        if result.bms_warning_test and result.allow_lateral:
            raise ValueError('BMS 试验例外模式下横移必须关闭')
        return result


class Controller:
    # Command delivery deadline and round-trip telemetry lease are different.
    # A healthy 25 Hz command stream must survive delayed 10 Hz PC telemetry.
    WATCHDOG = .25
    LEASE_TTL = .75
    PC_FEEDBACK_GRACE = .50
    FEEDBACK_TIMEOUT = .5
    # 0x52 is observed at 1 Hz. Never use the faster 0x50 age for its bits.
    BMS_WARNING_TIMEOUT = 1.5
    # Operator-approved raw bits ONLY. HT's DALY mapping remains unconfirmed.
    BMS_TEST_MASK = (0x11,0,0,0,0,0,0,0)

    def __init__(self, enabled=False, bms_warning_test=False):
        if type(bms_warning_test) is not bool or (bms_warning_test and not enabled):
            raise ValueError('BMS test exception requires an explicitly enabled motion session')
        self.enabled = enabled
        self.limits = Limits(bms_warning_test=bms_warning_test)
        self.armed = False
        self.target = (0.,0.,0.)
        self.output = (0.,0.,0.)
        self.linear_curve=VelocityCurve(2);self.yaw_curve=VelocityCurve(1)
        self.turn=TurnCoordinator()
        self.last_command = None
        self.reason = 'read_only' if not enabled else 'not_armed'
        self.state = {}
        self.motion = {}
        self.bms = {}
        self.feedback_times = {}
        self.error_words = {}
        self.nonces = {}
        self.arm_mode = None
        self.last_seq = -1
        self.release_required = False
        self.release_nonce_after = None
        self.last_disarm = None
        self.last_pause = None
        self.first_motion_tx = None
        self.mode_transition_notice = None

    def issue_nonce(self, now):
        self.nonces = {n:t for n,t in self.nonces.items() if now-t < self.LEASE_TTL}
        nonce = secrets.token_hex(12)
        self.nonces[nonce] = now
        return nonce

    def update_feedback(self, can_id, updates, now):
        if can_id in (0x10,0x11,0x30,0x50,0x52) and not updates:
            return
        self.feedback_times[can_id] = now
        self.state.update(updates.get('state', {}))
        self.motion.update(updates.get('motion', {}))
        self.bms.update(updates.get('bms', {}))
        self.error_words.update(updates.get('errors', {}))
        self.turn.observe(can_id,updates,now)

    def bms_warning_policy(self, now):
        raw=self.bms.get('warning')
        age=None if 0x52 not in self.feedback_times else now-self.feedback_times[0x52]
        warning=self.bms.get('is_warning',True)
        configured=self.limits.bms_warning_test
        applied=False;blocking='bms_warning' if warning else None
        if configured:
            valid=(isinstance(raw,list) and len(raw)==8 and
                   all(type(v) is int and 0<=v<=255 for v in raw))
            if not valid or age is None or not 0<=age<=self.BMS_WARNING_TIMEOUT:
                blocking='bms_warning_detail_timeout'
            elif any(v & ~mask for v,mask in zip(raw,self.BMS_TEST_MASK)):
                blocking='bms_warning_not_allowed'
            elif warning and not any(raw):
                blocking='bms_warning_unclassified'
            else:
                applied=bool(warning and any(raw));blocking=None
        return dict(configured=configured,applied=applied,blocking_reason=blocking,
                    raw=raw,detail_age_seconds=age,detail_timeout_seconds=self.BMS_WARNING_TIMEOUT,
                    allowed_bit_mask=list(self.BMS_TEST_MASK),HT_bit_mapping_confirmed=False,
                    max_linear=min(self.limits.max_linear,LINEAR_RANGE[1]),
                    max_yaw=min(self.limits.max_yaw,YAW_RANGE[1]),
                    parameter_bounds=self.limits.parameter_bounds())

    def feedback_speed_limits(self):
        # Preserve the original trips at default speeds. Higher operator-set
        # speeds need headroom so expected feedback does not trigger a stop.
        return (max(.25,1.2*min(self.limits.max_linear,LINEAR_RANGE[1])),
                max(.40,1.2*min(self.limits.max_yaw,YAW_RANGE[1])))

    def safety_reason(self, now):
        if any(now-self.feedback_times.get(i,-1e9) > self.FEEDBACK_TIMEOUT for i in (0x10,0x11,0x30)):
            return 'feedback_timeout'
        if now-self.feedback_times.get(0x50,-1e9) > self.FEEDBACK_TIMEOUT:
            return 'bms_feedback_timeout'
        for key in ('stop_button','remote_control_stop','software_stop','front_collision',
                    'rear_collision','motor_drive_error','motor_encoder_error'):
            if self.state.get(key,True):
                return key
        if not self.state.get('motor_drive_online',False):
            return 'motor_drive_offline'
        if self.bms.get('is_offline',True):
            return 'bms_offline'
        warning_reason=self.bms_warning_policy(now)['blocking_reason']
        if warning_reason:return warning_reason
        if self.bms.get('state') == 1:
            return 'battery_charging'
        if self.bms.get('soc',0.) <= 0:
            return 'battery_empty'
        if self.limits.bms_warning_test and self.bms.get('state') not in (0,2):
            return 'bms_state_unknown'
        if self.limits.bms_warning_test and not self.bms.get('discharge_mos_is_open',False):
            return 'bms_discharge_mos_closed'
        if any(self.error_words.values()):
            return 'motor_error_code'
        speed, yaw = self.measured_speed()
        speed_limit,yaw_limit=self.feedback_speed_limits()
        if speed > speed_limit or yaw > yaw_limit:
            return 'feedback_overspeed'
        if self.armed and self.arm_mode != self.state.get('control_mode'):
            return 'control_mode_changed'
        return None

    def measured_speed(self):
        if self.motion.get('motion_mode')==1:
            return math.hypot(self.motion.get('linear_x',0.),self.motion.get('linear_y',0.)),abs(self.motion.get('angular_z',0.))
        return abs(self.motion.get('linear',0.)),abs(self.motion.get('angular',0.))

    def disarm(self, reason, now=None, source=None):
        if self.armed:
            self.last_disarm = dict(reason=reason, mono=now, source=source)
            if reason=='feedback_overspeed':
                self.last_disarm['trigger']=dict(motion=dict(self.motion),measured=self.measured_speed(),
                    limits=self.feedback_speed_limits(),target=self.target,output=self.output,
                    turn=self.turn.snapshot(now) if now is not None else None)
        self.armed = False
        self.output = self.target = (0.,0.,0.)
        self.linear_curve.reset();self.yaw_curve.reset()
        self.turn.reset()
        self.release_required = False
        self.release_nonce_after = None
        self.reason = reason
        self.nonces.clear()  # Previously queued commands cannot re-arm after a fault.

    def pause(self, reason, now, source=None, restart=False):
        """Zero output and require a new neutral acknowledgement; keep enable."""
        self.target = self.output = (0.,0.,0.)
        self.linear_curve.reset();self.yaw_curve.reset()
        self.turn.reset()
        if not self.armed:return
        if not self.release_required or restart:
            self.release_required = True
            self.release_nonce_after = now
            self.reason = reason
            self.last_pause = dict(reason=reason,mono=now,source=source)

    def note_transmitted(self, values, now):
        # Called only after a successful SDK send, never merely on requested input.
        if self.armed and any(values) and self.first_motion_tx is None:
            self.first_motion_tx = now
        if self.armed:self.turn.note_transmitted(values,now)

    def request_target(self,values,now):
        self.target=tuple(values)
        if self.limits.smooth_motion:
            self.linear_curve.request(self.target[:2],now,self.limits.ramp_up_time,self.limits.ramp_down_time)
        pure_turn=not any(self.target[:2]) and bool(self.target[2])
        if pure_turn:
            if self.turn.phase=='idle' or self.target[2]*self.turn.direction<0:
                self.turn.begin(self.target[2],now)
                # Direct mode may not have used the yaw curve on the last tick.
                self.yaw_curve.reset()
                self.yaw_curve.value=self.yaw_curve.goal=(self.output[2],)
                self.yaw_curve.request((0.,),now,self.limits.yaw_ramp_up_time,self.limits.yaw_ramp_down_time)
        else:
            self.turn.reset()
            if self.limits.smooth_motion:
                self.yaw_curve.request(self.target[2:],now,self.limits.yaw_ramp_up_time,self.limits.yaw_ramp_down_time)
            else:
                self.yaw_curve.reset()
        if not self.limits.smooth_motion and not any(self.target):
            self.output=(0.,0.,0.)

    def ramp_snapshot(self,now):
        linear=self.linear_curve.snapshot(now);yaw=self.yaw_curve.snapshot(now)
        stopping=self.limits.smooth_motion and not any(self.target) and any(self.output)
        return dict(enabled=self.limits.smooth_motion,profile='quintic_velocity_s_curve',
                    up_time=self.limits.ramp_up_time,down_time=self.limits.ramp_down_time,
                    yaw_up_time=self.limits.yaw_ramp_up_time,yaw_down_time=self.limits.yaw_ramp_down_time,
                    linear=linear,yaw=yaw,
                    normal_stop_remaining_seconds=max(linear['segment_remaining_seconds'],yaw['segment_remaining_seconds']) if stopping else 0.,
                    emergency_and_faults_bypass_curve=True)

    def handle(self, message, now):
        if not isinstance(message,dict):
            raise ValueError('Command must be an object')
        op = message.get('op')
        if op == 'pause':
            self.pause('operator_pause_release_required',now,str(message.get('source','operator'))[:80])
            return
        if op == 'stop':
            # A delayed stop acknowledgement must not erase the fault that
            # already stopped the chassis. All unarmed outputs are already zero.
            if self.armed or self.reason in ('not_armed','read_only'):
                source = str(message.get('source','operator'))[:80]
                self.disarm('operator_stop', now, source)
            return
        # Drain in-flight velocities after a stop without re-labelling its cause.
        # These messages cannot arm, refresh a watchdog, or produce any output.
        if op == 'velocity' and not self.armed:
            return
        seq = message.get('seq')
        if type(seq) is not int or seq <= self.last_seq:
            raise ValueError('Stale command sequence')
        self.last_seq = seq
        nonce = message.get('nonce')
        issued = self.nonces.get(nonce) if isinstance(nonce,str) else None
        if issued is None or now-issued >= self.LEASE_TTL:
            if op in ('velocity','configure'):
                self.pause('expired_network_command_release_required',now)
                return dict(dropped='Command lease expired',lease_age_seconds=None if issued is None else now-issued)
            raise ValueError('Command lease expired')
        if op == 'configure':
            new_limits = self.limits.updated(message.get('parameters',{}))
            if new_limits.bms_warning_test and not self.enabled:
                raise ValueError('BMS test exception unavailable in read-only mode')
            # Updating limits is a neutral pause, not a new arm/disarm cycle.
            # Require a released clutch before accepting another motion request.
            self.pause('parameters_updated_release_required',now,restart=True)
            self.limits = new_limits
            return
        if op == 'arm':
            if not self.enabled or message.get('operator_confirmed') is not True:
                raise ValueError('Motion disabled or operator confirmation missing')
            if self.armed:
                # Idempotent acknowledgement: never reset watchdog clocks
                # or change a running target on a duplicate button request.
                return
            reason = self.safety_reason(now)
            if reason:
                raise ValueError(reason)
            speed,yaw=self.measured_speed()
            if speed>.005 or yaw>.02:
                raise ValueError('Chassis is not stationary; wait before arming')
            self.armed = True
            self.arm_mode = self.state.get('control_mode')
            self.first_motion_tx = None
            self.target = self.output = (0.,0.,0.)
            self.linear_curve.reset();self.yaw_curve.reset()
            self.turn.reset()
            self.last_command = now
            self.release_required = False
            self.release_nonce_after = None
            self.reason = 'armed_waiting_for_deadman'
            return
        if op != 'velocity':
            raise ValueError('Unknown command operation')
        if not self.armed:
            return
        values = tuple(message.get(k,0.) for k in ('vx','vy','wz'))
        if not all(not isinstance(x,bool) and isinstance(x,(int,float)) and math.isfinite(x) for x in values):
            raise ValueError('Velocity must be finite')
        self.last_command = now
        if message.get('deadman') is not True:
            self.request_target((0.,0.,0.),now)
            # A neutral command queued before a pause cannot acknowledge it.
            if self.release_required and issued < self.release_nonce_after:
                return
            self.release_required = False
            self.release_nonce_after = None
            self.reason = 'deadman_released'
            return
        if self.release_required:
            self.target = self.output = (0.,0.,0.)
            self.linear_curve.reset();self.yaw_curve.reset()
            self.turn.reset()
            return
        vx,vy,wz = values
        testing=self.limits.bms_warning_test
        max_linear=min(self.limits.max_linear,LINEAR_RANGE[1])
        max_yaw=min(self.limits.max_yaw,YAW_RANGE[1])
        if testing or not self.limits.allow_lateral: vy=0.
        if not self.limits.allow_turn: wz=0.
        norm = math.hypot(vx,vy)
        if norm > max_linear:
            vx *= max_linear/norm; vy *= max_linear/norm
        vy = max(-.05,min(.05,vy))
        wz = max(-max_yaw,min(max_yaw,wz))
        self.request_target((vx,vy,wz),now)
        self.reason = 'command_active'

    def tick(self, now):
        if not self.armed:
            return self.output
        reason = self.safety_reason(now)
        # Every observed first CAN command changed raw control mode 0 -> 2.
        # Accept only that bounded, successfully transmitted handover in FTFD;
        # other transitions still stop until the operator releases the clutch.
        if (reason == 'control_mode_changed' and self.arm_mode == 0
                and self.state.get('control_mode') == 2
                and self.motion.get('motion_mode') == 1
                and self.first_motion_tx is not None
                and 0 <= now-self.first_motion_tx <= .5):
            self.arm_mode = 2
            self.mode_transition_notice = dict(previous=0,current=2,mono=now,
                                              kind='observed_first_CAN_command_handover')
            reason = None
        if reason in (None,'control_mode_changed') and (self.last_command is None or now-self.last_command >= self.WATCHDOG):
            self.pause('command_timeout_release_required',now)
            return self.output
        if reason == 'control_mode_changed':
            # Keep the operator's enable permission, but never drive through a
            # mode transition. A released clutch is required before continuing.
            self.arm_mode = self.state.get('control_mode')
            self.pause('control_mode_changed_release_required',now,restart=True)
            return self.output
        if reason:
            self.disarm(reason, now)
            return self.output
        linear=self.linear_curve.advance(now,self.limits.ramp_up_time) if self.limits.smooth_motion else self.target[:2]
        if self.turn.phase!='idle':
            goal,preparing,failure=self.turn.step(self.target[2],linear,self.yaw_curve.value[0],now)
            if failure:
                evidence=self.turn.snapshot(now)
                self.pause(failure,now,'turn_coordinator')
                self.last_pause['turn']=evidence
                return self.output
            up=self.turn.PREP_UP_TIME if preparing else self.limits.yaw_ramp_up_time
            self.yaw_curve.request((goal,),now,up,self.limits.yaw_ramp_down_time)
            yaw=self.yaw_curve.advance(now,up)
        elif self.limits.smooth_motion:
            yaw=self.yaw_curve.advance(now,self.limits.yaw_ramp_up_time)
        else:yaw=self.target[2:]
        self.output=linear+yaw
        return self.output

    def snapshot(self, now):
        return dict(enabled=self.enabled, armed=self.armed, target=self.target, output=self.output,
                    reason=self.reason, safety_reason=self.safety_reason(now), limits=asdict(self.limits),
                    parameter_bounds=self.limits.parameter_bounds(),
                    feedback_overspeed_limits=dict(zip(('linear','yaw'),self.feedback_speed_limits())),
                    velocity_ramp=self.ramp_snapshot(now),
                    turn_coordinator=self.turn.snapshot(now),
                    bms_warning_policy=self.bms_warning_policy(now),
                    release_required=self.release_required, last_disarm=self.last_disarm,
                    last_pause=self.last_pause, mode_transition_notice=self.mode_transition_notice,
                    motion_behavior='hold_space_to_run',
                    velocity_response='quintic_s_curve_latest_target' if self.limits.smooth_motion else 'direct_setpoint_no_time_accumulation',
                    last_command_seq=self.last_seq,
                    command_age_seconds=None if self.last_command is None else max(0.,now-self.last_command),
                    watchdog_seconds=self.WATCHDOG, lease_ttl_seconds=self.LEASE_TTL,
                    pc_feedback_grace_seconds=self.PC_FEEDBACK_GRACE,
                    feedback_timeout_seconds=self.FEEDBACK_TIMEOUT)
