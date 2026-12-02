"""Deterministic synthetic feedback/replay; never connect to a CAN adapter."""
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import types
import unittest
import zipfile

from ht_experiment.control import Controller,Limits,TurnCoordinator,WHEELS
from test_bms_warning_exception import feed,message


class Rig:
    def __init__(self,**parameters):
        self.g=Controller(True,bms_warning_test=True);self.t=0.
        self.intent=(0.,0.,.5);self.deadman=True;self.sent=True
        self.feedback(0.,(0.,0.,0.),{name:0. for name in WHEELS})
        message(self.g,'configure',0.,parameters=dict(max_linear=.5,max_yaw=1.,**parameters))
        message(self.g,'arm',0.,operator_confirmed=True)
        self.request(self.intent)
        self.rows=[]

    def feedback(self,t,motion,angles):
        feed(self.g,t)
        self.g.update_feedback(0x10,{'motion':dict(motion_mode=1,linear_x=motion[0],
                                linear_y=motion[1],angular_z=motion[2])},t)
        for name,value in angles.items():self.g.update_feedback(0x13,{'angle':{name:value}},t)

    def request(self,values,deadman=True):
        self.intent=values;self.deadman=deadman
        message(self.g,'velocity',self.t,vx=values[0],vy=values[1],wz=values[2],deadman=deadman)

    def step(self,motion=None,angles=None):
        self.t=round(self.t+.02,10)
        self.feedback(self.t,self.g.output if motion is None else motion,
                      {name:1. for name in WHEELS} if angles is None else angles)
        self.request(self.intent,self.deadman)
        output=self.g.tick(self.t)
        if self.sent:self.g.note_transmitted(output,self.t)
        self.rows.append((self.t,output,self.g.turn.phase))
        return output

    def run_to(self,end,**feedback):
        while self.t<end-1e-9:self.step(**feedback)


class TurnTests(unittest.TestCase):
    def test_alignment_delay_does_not_preload_high_yaw_then_fresh_feedback_unlocks(self):
        r=Rig()
        while r.t<1.:
            r.step(motion=(0.,0.,0.),angles={name:r.t*2 for name in WHEELS})
            self.assertLessEqual(abs(r.g.output[2]),.1)
            self.assertNotEqual(r.g.turn.phase,'running')
        r.run_to(1.5)
        self.assertEqual(r.g.turn.phase,'running')
        ready=r.g.turn.ready_at
        self.assertGreaterEqual(ready,1.2)
        self.assertLess(r.g.output[2],.5)
        r.run_to(ready+1.22)
        self.assertEqual(r.g.output,(0.,0.,.5));self.assertTrue(r.g.armed)
        values=[v[2] for t,v,_ in r.rows if t>=ready]
        self.assertTrue(all(a<=b for a,b in zip(values,values[1:])))
        self.assertLess(max(b-a for a,b in zip(values,values[1:])),.02)

    def test_no_fixed_delay_release_when_wheels_still_moving_or_yaw_missing_or_wrong(self):
        for condition in ('moving_wheels','no_yaw','wrong_yaw','excess_translation'):
            with self.subTest(condition=condition):
                r=Rig()
                while r.t<3.5:
                    # Allow the initial stationary check before injecting faults.
                    aligning=r.g.turn.phase=='aligning'
                    motion=(0.,0.,0.)
                    if aligning:motion={'moving_wheels':(0.,0.,.1),'no_yaw':(0.,0.,0.),
                                        'wrong_yaw':(0.,0.,-.1),'excess_translation':(.05,0.,.1)}[condition]
                    angles={name:r.t*2 if condition=='moving_wheels' else 1. for name in WHEELS}
                    r.step(motion=motion,angles=angles)
                    self.assertLessEqual(abs(r.g.output[2]),.1)
                    self.assertNotEqual(r.g.turn.phase,'running')
                self.assertEqual(r.g.reason,'turn_alignment_timeout_release_required')
                self.assertTrue(r.g.armed);self.assertTrue(r.g.release_required)
                self.assertEqual(r.g.output,(0.,0.,0.))
                self.assertIn('turn',r.g.last_pause)
                # Held commands cannot restart a timed-out preparation.
                r.run_to(4.);self.assertEqual(r.g.output,(0.,0.,0.))

    def test_one_wheel_cannot_refresh_another_and_bad_angles_do_not_count(self):
        r=Rig();r.run_to(.3,motion=(0.,0.,0.))
        last=r.g.turn.angles['rear_right'][-1][0]
        for value in (float('nan'),float('inf'),True,'1'):
            r.g.update_feedback(0x13,{'angle':{'rear_right':value}},.31)
        r.g.update_feedback(0x13,{},.32)
        self.assertEqual(r.g.turn.angles['rear_right'][-1][0],last)
        r.run_to(.65,motion=(0.,0.,.1),angles={n:1. for n in WHEELS if n!='rear_right'})
        self.assertEqual(r.g.output,(0.,0.,0.));self.assertTrue(r.g.release_required)
        self.assertEqual(r.g.reason,'turn_angle_feedback_missing_release_required')

    def test_no_angles_at_start_produces_no_nonzero_command(self):
        r=Rig()
        for h in r.g.turn.angles.values():h.clear()
        r.run_to(2.6,angles={})
        self.assertTrue(all(not any(out) for _,out,_ in r.rows))
        self.assertEqual(r.g.reason,'turn_angle_feedback_missing_release_required')

    def test_no_successful_dispatch_no_ready_and_no_same_batch_sample_counting(self):
        r=Rig();r.sent=False
        r.run_to(.2)
        r.run_to(1.,motion=(0.,0.,.1))
        self.assertEqual(r.g.turn.phase,'aligning');self.assertIsNone(r.g.turn.prep_sent_at)
        for i in range(100):
            for name in WHEELS:r.g.update_feedback(0x13,{'angle':{name:1.}},r.t)
        self.assertEqual(sum(t==r.t for t,_ in r.g.turn.angles['front_left']),1)
        r.sent=True;r.run_to(1.05,motion=(0.,0.,.1))
        self.assertEqual(r.g.turn.phase,'aligning')
        r.run_to(1.3,motion=(0.,0.,.1));self.assertEqual(r.g.turn.phase,'running')

    def test_angle_wrap_is_stable_without_hardcoded_chassis_geometry(self):
        r=Rig()
        for i in range(100):
            r.step(angles={n:(math.pi-.001 if i%2 else -math.pi+.001) for n in WHEELS})
        self.assertEqual(r.g.turn.phase,'running');self.assertEqual(r.g.output,(0.,0.,.5))

    def test_entering_pure_turn_finishes_existing_linear_deceleration_before_preparation(self):
        r=Rig();r.request((.5,0.,0.));r.run_to(1.)
        r.request((0.,0.,.5));start=r.t
        r.run_to(start+.4)
        tail=[out for t,out,_ in r.rows if t>start]
        self.assertTrue(all(out[2]==0. for out in tail))
        self.assertAlmostEqual(r.g.output[0],0.)
        self.assertEqual(r.g.turn.phase,'waiting_stop')
        r.run_to(start+.7);self.assertGreater(r.g.output[2],0.)
        self.assertLessEqual(r.g.output[2],.1)

    def test_release_cancels_pending_high_target_in_every_stage_without_disarming(self):
        for end in (.08,.4,1.2):
            with self.subTest(release_at=end):
                r=Rig();r.run_to(end);before=r.g.output[2]
                r.request((0.,0.,0.),False)
                r.run_to(end+.5)
                outputs=[out[2] for t,out,_ in r.rows if t>end]
                self.assertTrue(all(0<=v<=before for v in outputs))
                self.assertEqual(r.g.output,(0.,0.,0.));self.assertEqual(r.g.turn.phase,'idle')
                self.assertTrue(r.g.armed);self.assertEqual(r.g.target,(0.,0.,0.))
                r.run_to(end+2.);self.assertEqual(r.g.output,(0.,0.,0.))

    def test_reverse_waits_for_stop_and_new_feedback_then_uses_latest_direction_only(self):
        r=Rig();r.run_to(2.);self.assertEqual(r.g.output[2],.5)
        r.request((0.,0.,-.5));began=r.t
        r.run_to(began+.4)
        self.assertTrue(all(out[2]>=0 for t,out,_ in r.rows if t>began))
        self.assertAlmostEqual(r.g.output[2],0.)
        r.run_to(began+1.1)
        self.assertLess(r.g.output[2],0)
        reversed_rows=[(t,out,phase) for t,out,phase in r.rows if t>began]
        first_negative=next(i for i,(_,out,_) in enumerate(reversed_rows) if out[2]<0)
        self.assertEqual(reversed_rows[first_negative-1][1][2],0.)
        self.assertTrue(all(abs(out[2])<=.1 for _,out,phase in reversed_rows if phase=='aligning'))
        r.run_to(began+2.7);self.assertEqual(r.g.output[2],-.5)

    def test_wheel_feedback_loss_or_change_after_ready_pauses_without_auto_resume(self):
        for failure in ('lost','changed'):
            r=Rig();r.run_to(2.)
            if failure=='lost':r.run_to(2.4,angles={n:1. for n in WHEELS if n!='rear_right'})
            else:r.step(angles={n:1.2 if n=='rear_right' else 1. for n in WHEELS})
            self.assertEqual(r.g.output,(0.,0.,0.));self.assertTrue(r.g.armed)
            self.assertTrue(r.g.release_required)
            r.run_to(3.);self.assertEqual(r.g.output,(0.,0.,0.))

    def test_protections_bypass_all_turn_stages(self):
        for stage_time in (.08,.4,1.2):
            for fault in ('stop','pause','estop','bms','motor','charging','feedback','watchdog','expired_lease','overspeed'):
                with self.subTest(stage=stage_time,fault=fault):
                    r=Rig();r.run_to(stage_time)
                    if fault in ('stop','pause'):r.g.handle({'op':fault},r.t)
                    elif fault=='estop':r.g.state['stop_button']=True
                    elif fault=='bms':r.g.bms['warning']=[0x31]+[0]*7
                    elif fault=='motor':r.g.error_words['drive_front_left']=1
                    elif fault=='charging':r.g.bms['state']=1
                    elif fault=='feedback':r.g.feedback_times[0x10]=-1.
                    elif fault=='watchdog':r.g.last_command=r.t-.26
                    elif fault=='expired_lease':r.g.handle(dict(op='velocity',seq=r.g.last_seq+1,nonce='bad',deadman=True,wz=.5),r.t)
                    elif fault=='overspeed':r.g.motion['angular_z']=1.201
                    r.g.tick(r.t)
                    self.assertEqual(r.g.output,(0.,0.,0.));self.assertEqual(r.g.target,(0.,0.,0.))
                    self.assertEqual(r.g.turn.phase,'idle')
                    r.run_to(stage_time+.4);self.assertEqual(r.g.output,(0.,0.,0.))

    def test_overspeed_threshold_unchanged_and_exact_trigger_saved(self):
        r=Rig();message(r.g,'configure',0.,parameters={'max_yaw':.5})
        r.request((0.,0.,0.),False);r.request((0.,0.,.5));r.run_to(.4)
        r.g.motion['angular_z']=.673;r.g.tick(r.t)
        self.assertFalse(r.g.armed);self.assertEqual(r.g.feedback_speed_limits(),(.6,.6))
        self.assertEqual(r.g.last_disarm['trigger']['motion']['angular_z'],.673)
        self.assertEqual(r.g.last_disarm['trigger']['turn']['phase'],'aligning')

    def test_direct_mode_still_cannot_skip_pure_turn_preparation(self):
        r=Rig(smooth_motion=False)
        r.run_to(1.,motion=(0.,0.,0.))
        self.assertTrue(all(out[2]<=.1 for _,out,_ in r.rows))
        r.run_to(2.5);self.assertEqual(r.g.output,(0.,0.,.5))
        r.request((0.,0.,0.),False);self.assertEqual(r.g.output,(0.,0.,0.))

    def test_new_parameters_finite_bounded_independent_and_no_default_speed_change(self):
        lim=Limits()
        self.assertEqual((lim.max_linear,lim.max_yaw,lim.ramp_up_time,lim.ramp_down_time),(.05,.1,.8,.4))
        self.assertEqual((lim.yaw_ramp_up_time,lim.yaw_ramp_down_time),(1.2,.4))
        for p in ({'yaw_ramp_up_time':.39},{'yaw_ramp_up_time':3.01},{'yaw_ramp_down_time':.09},
                  {'yaw_ramp_down_time':.81},{'yaw_ramp_up_time':True},{'yaw_ramp_down_time':float('nan')}):
            with self.assertRaises(ValueError):lim.updated(p)
        changed=lim.updated({'yaw_ramp_up_time':2.,'yaw_ramp_down_time':.8})
        self.assertEqual((changed.ramp_up_time,changed.ramp_down_time),(.8,.4))

    def test_recorded_wheel_alignment_cannot_consume_full_yaw_ramp(self):
        # Replay the recorded 10 Hz wheel/body feedback as evidence, not as a
        # counterfactual vehicle simulation. Real frames still trip overspeed.
        if not os.environ.get('HT_HISTORICAL_TURN_LOG'):
            self.skipTest('Optional historical field capture: set HT_HISTORICAL_TURN_LOG')
        path = Path(os.environ['HT_HISTORICAL_TURN_LOG'])
        events=[json.loads(line) for line in path.read_text().splitlines()]
        snapshots=[e['snapshot'] for e in events if e.get('event')=='snapshot']
        base=next(s['mono'] for s in snapshots if 4654.1<s['mono']<4654.25)
        r=Rig();message(r.g,'configure',0.,parameters={'max_yaw':.5})
        r.request((0.,0.,0.),False);r.request((0.,0.,.5))
        count=0
        for s in snapshots:
            t=s['mono']-base
            if not 0<=t<=1.4:continue
            r.t=t;m=s['telemetry']['motion']
            r.feedback(t,(m['linear_x'],m['linear_y'],m['angular_z']),s['telemetry'].get('angle',{}))
            r.request(r.intent);out=r.g.tick(t);r.g.note_transmitted(out,t)
            self.assertLessEqual(abs(out[2]),.1);count+=1
            if abs(m['angular_z'])>.6:
                self.assertFalse(r.g.armed);self.assertEqual(r.g.reason,'feedback_overspeed')
                break
        self.assertGreater(count,5)

    def test_straight_outputs_are_identical_to_verified_previous_program(self):
        if not os.environ.get('HT_HISTORICAL_CONTROL_ZIP'):
            self.skipTest('Optional verified previous release: set HT_HISTORICAL_CONTROL_ZIP')
        with zipfile.ZipFile(os.environ['HT_HISTORICAL_CONTROL_ZIP']) as z:
            source=z.read('ht_experiment/control.py')
        self.assertEqual(hashlib.sha256(source).hexdigest(),'68c19550a9f07138051a2840fe302dd80b64f2e090b64781786ff559c5e05caa')
        old=types.ModuleType('_ht_straight_baseline');sys.modules[old.__name__]=old
        try:exec(compile(source,'verified_straight_baseline','exec'),old.__dict__)
        finally:sys.modules.pop(old.__name__,None)
        for up,down in ((.8,.4),(.2,.1),(2.,.8),(.8,.8)):
            gates=[old.Controller(True,bms_warning_test=True),Controller(True,bms_warning_test=True)]
            for g in gates:
                feed(g,0.);message(g,'configure',0.,parameters={'max_linear':.5,'ramp_up_time':up,'ramp_down_time':down})
                message(g,'arm',0.,operator_confirmed=True)
            for i in range(1200):
                t=i*.02;vx=(.5,0.,-.5,.1,-.05,0.,.3)[(i//37)%7]
                for g in gates:
                    feed(g,t);message(g,'velocity',t,vx=vx,deadman=bool(vx));g.tick(t)
                self.assertEqual(gates[0].output,gates[1].output,(up,down,t))
                self.assertEqual(gates[0].linear_curve.snapshot(t),gates[1].linear_curve.snapshot(t))


if __name__=='__main__':unittest.main()
