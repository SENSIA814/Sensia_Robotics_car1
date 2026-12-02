"""PC API. Call set_velocity repeatedly while the operator holds the deadman."""
import json
import hashlib
import math
import os
import re
from pathlib import Path
import shlex
import subprocess
import sys
import threading
import time
from .control import Controller, Limits


class TelemetryDelayed(RuntimeError):
    """A delayed feedback lease is a neutral pause, not loss of enable."""


class ChassisClient:
    FEEDBACK_GRACE=Controller.PC_FEEDBACK_GRACE
    def __init__(self, session, directory, enable_motion=False, seconds=600, *, bms_warning_test=False):
        if bms_warning_test and not enable_motion:raise ValueError('只读模式不能开启 BMS 试验例外')
        self.ssh_target = os.environ.get('HT_SSH_TARGET', 's600')
        if not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.@-]*', self.ssh_target):
            raise ValueError('Set HT_SSH_TARGET to an SSH alias or user@host')
        serial = os.environ.get('HT_CAN_SERIAL', '').strip()
        if not serial:
            raise ValueError('Set HT_CAN_SERIAL to the expected USB2CAN serial number')
        self.initial_limits=Limits().updated({'bms_warning_test':bms_warning_test})
        self.session=session;self.directory=Path(directory)
        self.enable_motion=enable_motion
        self.latest={};self.last_rx=0.;self.sequence=0;self.motion_intent=False
        self.lock=threading.RLock();self.events=[];self.events_lock=threading.Lock()
        self.arm_pending=None
        self.telemetry_pause_active=False
        self.closed=False
        self.event_log=(self.directory/'pc_events.jsonl').open('w',buffering=1)
        self.raw=(self.directory/'transport.jsonl').open('w',buffering=1)
        self.err=(self.directory/'ssh_stderr.log').open('w')
        command=['env', 'HT_CAN_SERIAL=' + serial, 'python3','-u','-m','ht_experiment.gateway','--session',session,'--seconds',str(seconds)]
        if enable_motion:command.append('--enable-motion')
        if bms_warning_test:command.append('--bms-11-low-speed')
        names=('__init__.py','protocol.py','control.py','can_adapter.py','gateway.py')
        manifest={name:hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest() for name in names}
        (self.directory/'runtime_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
        checks=''.join(f'{digest}  ht_experiment/{name}\n' for name,digest in manifest.items())
        remote=('cd "$HOME/sensia-car1/runtime" && '
                'printf %s '+shlex.quote(checks)+' | sha256sum --check --status && exec '+shlex.join(command))
        self.process=subprocess.Popen(['ssh','-T','-S','~/.ssh/ht-car1-%C',
                    '-o','BatchMode=yes','-o','ConnectTimeout=8','-o','ServerAliveInterval=3',
                    '-o','ServerAliveCountMax=2','-o','StrictHostKeyChecking=yes',
                    self.ssh_target,remote],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                    stderr=self.err,text=True,bufsize=1)
        self.thread=threading.Thread(target=self._read,daemon=True);self.thread.start()

    def _read(self):
        for line in self.process.stdout:
            try:item=json.loads(line)
            except ValueError:item={'event':'sdk_text','text':line.strip()}
            item['pc_time']=time.time();item['pc_mono']=time.monotonic()
            self.raw.write(json.dumps(item,ensure_ascii=False)+'\n')
            if item.get('event')=='telemetry':
                with self.lock:
                    self.latest=item;self.last_rx=time.monotonic()
                    ctl=item['controller']
                    if ctl.get('armed'):
                        self.arm_pending=None
                    elif self.arm_pending is None or ctl.get('last_command_seq',-1)>=self.arm_pending:
                        if self.motion_intent:self.record_event('remote_disarmed',reason=ctl.get('reason'),last_disarm=ctl.get('last_disarm'))
                        self.motion_intent=False;self.arm_pending=None
            with self.events_lock:
                self.events.append(item)
                if len(self.events)>200:self.events=self.events[-200:]

    def drain(self):
        with self.events_lock:
            events=self.events;self.events=[]
        return events

    def record_event(self,event,**fields):
        if not hasattr(self,'event_log') or self.event_log.closed:return
        with self.events_lock:
            self.event_log.write(json.dumps(dict(event=event,pc_time=time.time(),pc_mono=time.monotonic(),**fields),ensure_ascii=False)+'\n')

    def _send(self, op, **fields):
        with self.lock:
            if self.closed or self.process.poll() is not None:raise RuntimeError('S600 connection closed')
            message=dict(op=op,**fields)
            if op not in ('stop','pause'):
                if not self.latest or time.monotonic()-self.last_rx>self.FEEDBACK_GRACE:
                    raise TelemetryDelayed('遥测暂缓：已请求停车并保留使能，恢复后松开空格再按。')
                self.sequence+=1
                message.update(seq=self.sequence,nonce=self.latest['nonce'])
            began=time.monotonic()
            self.process.stdin.write(json.dumps(message)+'\n');self.process.stdin.flush()
            done=time.monotonic()
            if op=='velocity':
                current=(fields['vx'],fields['vy'],fields['wz'],fields['deadman'])
                if (current!=getattr(self,'last_logged_velocity',None)
                        or done-getattr(self,'last_velocity_log_mono',0.)>=1.
                        or done-began>.05):
                    self.record_event('velocity_submitted',sequence=message['seq'],
                        velocity=list(current[:3]),deadman=current[3],
                        write_start_mono=began,write_seconds=done-began,
                        scope='PC SSH stdin accepted; not CAN delivery acknowledgement')
                    self.last_logged_velocity=current;self.last_velocity_log_mono=done
            return message.get('seq')

    def arm(self, operator_confirmed=False):
        if not self.enable_motion:raise RuntimeError('只读模式不能使能运动')
        with self.lock:
            if self.motion_intent:return
            self.arm_pending=self._send('arm',operator_confirmed=operator_confirmed)
            self.motion_intent=True
            self.record_event('arm_requested',sequence=self.arm_pending)

    def set_velocity(self, vx=0., vy=0., wz=0., *, deadman=False):
        """Latest target (m/s, m/s, rad/s), streamed with a live heartbeat.

        S600 may smooth ordinary target changes and release-to-zero. stop() and
        pause() bypass the curve and immediately request zero output.
        Pure yaw starts with a bounded preparation command and requires fresh
        wheel/body feedback before accelerating to the requested yaw target.
        """
        if not all(not isinstance(v,bool) and isinstance(v,(int,float)) and math.isfinite(v) for v in (vx,vy,wz)):
            self.stop();raise ValueError('Velocity must be finite')
        if not self.enable_motion:
            if any((vx,vy,wz)) or deadman:raise RuntimeError('只读模式不能请求速度')
            return
        with self.lock:
            if not self.motion_intent:return
            # Only zero heartbeats until the remote arm acknowledgement arrives.
            if self.arm_pending is not None:vx=vy=wz=0.;deadman=False
            try:
                self._send('velocity',vx=float(vx),vy=float(vy),wz=float(wz),deadman=bool(deadman))
                self.telemetry_pause_active=False
            except TelemetryDelayed:
                if not self.telemetry_pause_active:
                    self.pause(source='pc_telemetry_delayed')
                    self.telemetry_pause_active=True
                raise
            except Exception as error:
                self.record_event('transport_error',detail=str(error))
                self.stop(source='command_send_failed');raise

    def configure(self, **parameters):
        if not self.enable_motion:raise RuntimeError('只读模式不能修改控制参数')
        self._send('configure',parameters=parameters)
        self.record_event('parameters_requested',parameters=parameters)

    def pause(self,source='operator_pause'):
        """Stop-only message does not need a round-trip lease; keeps enable."""
        if not self.motion_intent:return
        self._send('pause',source=source)
        self.record_event('pause_requested',source=source)

    def stop(self,source='operator'):
        with self.lock:
            was_active=self.motion_intent or self.latest.get('controller',{}).get('armed',False)
            self.motion_intent=False;self.arm_pending=None
            if was_active:self.record_event('stop_requested',source=source)
            try:self._send('stop',source=source)
            except (OSError,RuntimeError):pass

    def close(self):
        if self.closed:return
        self.stop(source='client_close')
        try:self.process.stdin.close()
        except OSError:pass
        try:self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:self.process.terminate();self.process.wait(timeout=5)
        self.thread.join(timeout=2);self.closed=True
        if not self.thread.is_alive():self.raw.close()
        self.err.close()
        self.event_log.close()
