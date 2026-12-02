"""Offline keyboard practice. No SSH, CAN, ROS node or hardware dependencies."""
import json
from pathlib import Path
import time
from types import SimpleNamespace
from .control import Controller, Limits, WHEELS
from .protocol import decode


class DemoClient:
    simulated=True

    def __init__(self,directory,clock=time.monotonic,*,bms_warning_test=False):
        self.directory=Path(directory);self.clock=clock;self.sequence=0
        self.initial_limits=Limits().updated({'bms_warning_test':bms_warning_test})
        self.gate=Controller(True,bms_warning_test=bms_warning_test);self.motion_intent=False;self.closed=False
        self.simulated_bms_warning=[0x11 if bms_warning_test else 0,0,0,0,0,0,0,0]
        self.latest={};self.last_rx=0.;self.command_count=0;self.nonzero_samples=0
        self.began=clock();self.log=(self.directory/'demo_events.jsonl').open('w',buffering=1)
        self.tick()

    def _handle(self,op,**fields):
        now=self.clock();self.sequence+=1
        message=dict(op=op,seq=self.sequence,nonce=self.gate.issue_nonce(now),**fields)
        try:self.gate.handle(message,now)
        except Exception:self.stop();raise
        self.command_count+=1
        self.log.write(json.dumps({'kind':'SIMULATION_NO_HARDWARE','elapsed_s':now-self.began,'command':message})+'\n')

    def arm(self,operator_confirmed=False):
        self._handle('arm',operator_confirmed=operator_confirmed);self.motion_intent=True

    def set_velocity(self,vx=0.,vy=0.,wz=0.,*,deadman=False):
        if self.motion_intent:self._handle('velocity',vx=vx,vy=vy,wz=wz,deadman=deadman)

    def configure(self,**parameters):
        self._handle('configure',parameters=parameters)

    def pause(self,source='operator_pause'):
        if self.motion_intent:self._handle('pause',source=source)
        self.record_event('pause_requested',source=source)

    def record_event(self,event,**fields):
        if not self.log.closed:self.log.write(json.dumps(dict(event=event,pc_time=self.clock(),simulation=True,**fields),ensure_ascii=False)+'\n')

    def stop(self,source='operator'):
        self.motion_intent=False
        self._handle('stop',source=source)

    def tick(self):
        now=self.clock()
        bms_payload=('0e' if any(self.simulated_bms_warning) else '0c')+'02f00000002003'
        for cid,payload in ((0x11,'f000000000000050'),
                            (0x30,'0000000000000000'),(0x50,bms_payload),
                            (0x52,bytes(self.simulated_bms_warning).hex())):
            self.gate.update_feedback(cid,decode(cid,bytes.fromhex(payload)),now)
        # Explicit synthetic feedback from the previous output. Never use these
        # acknowledgements in the hardware gateway or claim a dynamics model.
        previous=self.gate.output
        self.gate.update_feedback(0x10,{'motion':dict(motion_mode=1,linear_x=previous[0],
                                  linear_y=previous[1],angular_z=previous[2])},now)
        for name in WHEELS:
            self.gate.update_feedback(0x13,{'angle':{name:0.}},now)
        output=self.gate.tick(now)
        self.gate.note_transmitted(output,now)  # Simulated dispatch, no CAN API.
        if not self.gate.armed:self.motion_intent=False
        if any(output):self.nonzero_samples+=1
        # Feedback is a synthetic echo for keyboard practice, not vehicle physics.
        motion=dict(self.gate.motion,linear_x=output[0],linear_y=output[1],angular_z=output[2])
        self.latest={'controller':self.gate.snapshot(now),'tx_count':0,
                     'telemetry':{'state':dict(self.gate.state),'bms':dict(self.gate.bms),
                                  'battery':{'percent':80,'voltage':24.},'motion':motion,
                                  'angle':{name:0. for name in WHEELS}},
                     'simulation':True,'simulated_nonzero_samples':self.nonzero_samples}
        self.last_rx=now

    def close(self):
        if self.closed:return
        self.stop();self.closed=True;self.log.close()
        (self.directory/'demo_report.json').write_text(json.dumps({
            'kind':'SIMULATION_NO_HARDWARE','duration_s':self.clock()-self.began,
            'commands_processed':self.command_count,'nonzero_simulated_samples':self.nonzero_samples,
            'CAN_application_tx_count':0,'SSH_connections':0,'ROS_nodes_started':0,
            'final_output':self.gate.output},ensure_ascii=False,indent=2)+'\n')


class DemoParameters:
    def __init__(self,client):self.client=client
    def set_parameters_atomically(self,parameters):
        try:
            self.client.configure(**{p.name:p.value for p in parameters})
            return SimpleNamespace(successful=True,reason='离线演练参数已更新')
        except Exception as error:return SimpleNamespace(successful=False,reason=str(error))
