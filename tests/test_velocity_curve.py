import math
import random
import unittest
from ht_experiment.control import Controller,Limits,VelocityCurve
from test_bms_warning_exception import feed,message


class CurveTests(unittest.TestCase):
    def setUp(self):
        self.g=Controller(True,bms_warning_test=True);self.now=0.
        feed(self.g,0.)
        # Match durations for vector-curve algebra checks; independent defaults
        # and pure-turn transitions are covered in test_turn_coordinator.py.
        message(self.g,'configure',0.,parameters={'max_linear':.5,'max_yaw':1.,'yaw_ramp_up_time':.8})
        message(self.g,'arm',0.,operator_confirmed=True)
        self.intent=(.5,0.,1.);self.deadman=True
        self.request(self.intent)

    def request(self,values,deadman=True):
        self.intent=values;self.deadman=deadman
        message(self.g,'velocity',self.now,vx=values[0],vy=values[1],wz=values[2],deadman=deadman)

    def run_to(self,end):
        rows=[]
        while self.now<end-1e-10:
            self.now=min(end,round(self.now+.02,10));feed(self.g,self.now)
            self.request(self.intent,self.deadman)
            rows.append((self.now,self.g.tick(self.now)))
        return rows

    def test_default_enabled_monotone_finite_curve_not_restarted_by_heartbeats(self):
        self.assertTrue(Limits().smooth_motion)
        self.assertEqual(self.g.output,(0.,0.,0.))
        rows=self.run_to(.4);self.assertAlmostEqual(rows[-1][1][0],.25)
        self.assertTrue(all(0<=a[1][0]<=b[1][0]<=.5 for a,b in zip(rows,rows[1:])))
        self.run_to(.8);self.assertEqual(self.g.output,(.5,0.,1.))
        self.run_to(2.);self.assertEqual(self.g.output,(.5,0.,1.));self.assertTrue(self.g.armed)

    def test_release_during_acceleration_immediately_changes_target_without_increasing_output(self):
        self.run_to(.3);before=self.g.output
        self.request((0.,0.,0.),False)
        self.assertEqual(self.g.target,(0.,0.,0.));self.assertEqual(self.g.output,before)
        rows=[(self.now,before)]+self.run_to(.72)
        self.assertTrue(all(a[1][0]+1e-12>=b[1][0]>=0 for a,b in zip(rows,rows[1:])))
        self.assertEqual(self.g.output,(0.,0.,0.));self.assertTrue(self.g.armed)
        self.run_to(1.5);self.assertEqual(self.g.output,(0.,0.,0.))

    def test_full_speed_release_reaches_zero_in_down_time_and_does_not_keep_old_target(self):
        self.run_to(.8);self.request((0.,0.,0.),False)
        rows=self.run_to(1.22)
        self.assertTrue(all(r[1][0]>=0 and r[1][2]>=0 for r in rows))
        self.assertEqual(self.g.output,(0.,0.,0.))
        self.assertEqual(self.g.snapshot(self.now)['velocity_ramp']['normal_stop_remaining_seconds'],0.)
        self.assertTrue(self.g.armed)

    def test_yaw_release_leaves_held_linear_axis_steady(self):
        self.run_to(.8);self.request((.5,0.,0.))
        rows=self.run_to(1.22)
        self.assertTrue(all(row[1][0]==.5 for row in rows))
        self.assertEqual(self.g.output,(.5,0.,0.))

    def test_reverse_brakes_to_a_zero_tick_then_accelerates(self):
        self.run_to(.8);self.request((-.5,0.,-1.))
        rows=self.run_to(2.04)
        first_negative=next(i for i,r in enumerate(rows) if r[1][0]<0)
        self.assertEqual(rows[first_negative-1][1],(0.,0.,0.))
        self.assertTrue(all(r[1][0]>=0 for r in rows[:first_negative]))
        self.assertEqual(self.g.output,(-.5,0.,-1.))

    def test_release_cancels_pending_reverse_without_extending_braking_deadline(self):
        self.run_to(.8);self.request((-.5,0.,-1.));self.run_to(1.)
        self.request((0.,0.,0.),False);rows=self.run_to(1.8)
        self.assertTrue(all(r[1][0]>=0 and r[1][2]>=0 for r in rows))
        self.assertTrue(all(r[1]==(0.,0.,0.) for r in rows if r[0]>=1.22))
        self.assertEqual(self.g.target,(0.,0.,0.))

    def test_latest_same_direction_intent_cancels_queued_reverse(self):
        self.run_to(.8);self.request((-.5,0.,-1.));self.run_to(1.)
        self.request((.3,0.,.6));rows=self.run_to(2.)
        self.assertTrue(all(r[1][0]>=0 and r[1][2]>=0 for r in rows))
        self.assertEqual(self.g.output,(.3,0.,.6))

    def test_nonzero_same_direction_speed_reduction_uses_deceleration_time(self):
        self.run_to(.8);self.request((.1,0.,.2))
        rows=self.run_to(1.22)
        self.assertTrue(all(.1-1e-12<=r[1][0]<=.5 for r in rows))
        self.assertEqual(self.g.output,(.1,0.,.2))

    def test_stop_pause_faults_and_watchdog_bypass_all_curve_state(self):
        cases=['stop','pause','estop','bms','motor','charging','feedback','watchdog']
        for case in cases:
            with self.subTest(case=case):
                self.setUp();self.run_to(.4);self.assertGreater(self.g.output[0],0.)
                if case in ('stop','pause'):self.g.handle({'op':case},self.now)
                elif case=='estop':self.g.state['stop_button']=True
                elif case=='bms':self.g.bms['warning']=[0x31]+[0]*7
                elif case=='motor':self.g.error_words['drive_front_left']=1
                elif case=='charging':self.g.bms['state']=1
                elif case=='feedback':self.g.feedback_times[0x10]=-1.
                elif case=='watchdog':self.now+=.26;feed(self.g,self.now)
                self.g.tick(self.now)
                self.assertEqual(self.g.output,(0.,0.,0.));self.assertEqual(self.g.target,(0.,0.,0.))
                self.assertEqual(self.g.linear_curve.goal,(0.,0.));self.assertEqual(self.g.yaw_curve.goal,(0.,))
                feed(self.g,self.now+.01);self.g.tick(self.now+.01)
                self.assertEqual(self.g.output,(0.,0.,0.))

    def test_control_loss_while_soft_stopping_does_not_wait_for_curve(self):
        self.run_to(.8);self.request((0.,0.,0.),False)
        self.now=1.06;feed(self.g,self.now);self.g.tick(self.now)
        self.assertEqual(self.g.output,(0.,0.,0.));self.assertTrue(self.g.release_required)
        self.assertEqual(self.g.reason,'command_timeout_release_required')

    def test_restart_after_normal_stop_starts_from_zero_under_same_arm(self):
        self.run_to(.8);self.request((0.,0.,0.),False);self.run_to(1.3)
        self.request((.5,0.,1.));self.assertEqual(self.g.output,(0.,0.,0.))
        self.run_to(1.7);self.assertAlmostEqual(self.g.output[0],.25)
        self.run_to(2.1);self.assertAlmostEqual(self.g.output[0],.5)
        self.assertTrue(self.g.armed)

    def test_curves_remain_inside_bounded_linear_disk_and_yaw_interval(self):
        rng=random.Random(181);linear=VelocityCurve(2);yaw=VelocityCurve(1)
        for i in range(1000):
            t=i*.02
            if i%13==0:
                vx=rng.uniform(-.49,.49);vy=rng.uniform(-.05,.05)
                linear.request((vx,vy),t,.8,.4);yaw.request((rng.uniform(-1.,1.),),t,.8,.4)
            v=linear.advance(t,.8);w=yaw.advance(t,.8)[0]
            self.assertLessEqual(math.hypot(*v),.5+1e-12)
            self.assertLessEqual(abs(v[1]),.05+1e-12);self.assertLessEqual(abs(w),1.+1e-12)

    def test_profile_limits_and_explicit_direct_mode(self):
        for p in ({'ramp_up_time':.19},{'ramp_up_time':2.01},{'ramp_down_time':0.},
                  {'ramp_down_time':.81},{'ramp_down_time':float('nan')},{'smooth_motion':1}):
            with self.assertRaises(ValueError):Limits().updated(p)
        message(self.g,'configure',0.,parameters={'smooth_motion':False})
        self.request((0.,0.,0.),False);self.request((.5,0.,1.));self.g.tick(0.)
        self.assertEqual(self.g.output,(.5,0.,1.))
        self.request((0.,0.,0.),False);self.assertEqual(self.g.output,(0.,0.,0.))


if __name__=='__main__':unittest.main()
