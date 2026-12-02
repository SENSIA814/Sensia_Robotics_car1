import math
import unittest
from ht_experiment.control import Controller, Limits
from ht_experiment.protocol import motion_packet, decode


def feedback(g,now,stop=False):
    for cid,data in [(0x10,bytes.fromhex('01 01 00 00 00 00 00 00')),
                     (0x11,bytes([240,0,0,2 if stop else 0,0,0,0,80])),
                     (0x30,bytes(8)),
                     (0x50,bytes.fromhex('00 02 f0 00 00 00 20 03'))]:
        g.update_feedback(cid,decode(cid,data),now)


class ControlTests(unittest.TestCase):
    def armed(self):
        g=Controller(True);g.limits=Limits(smooth_motion=False);feedback(g,0.)
        g.handle(dict(op='arm',seq=0,nonce=g.issue_nonce(0.),operator_confirmed=True),0.)
        g.tick(0.)
        return g

    def drive(self,g,t,seq=1,**kw):
        g.handle(dict(op='velocity',seq=seq,nonce=g.issue_nonce(t),deadman=True,vx=.2,vy=.2,wz=.8,**kw),t)

    def test_fixed_wire_vector_including_lateral_low_byte(self):
        self.assertEqual(motion_packet(.1,.258,-.1).hex(),'0101640002019cff')
        self.assertEqual(motion_packet(0,0,0).hex(),'0101000000000000')
        with self.assertRaises(ValueError):motion_packet(float('nan'),0,0)

    def test_decode_sign_and_flags(self):
        m=decode(0x10,bytes.fromhex('01 01 9c ff 32 00 38 ff'))['motion']
        self.assertAlmostEqual(m['linear_x'],-.1);self.assertAlmostEqual(m['angular_z'],-.2)
        self.assertEqual(decode(0x11,b'bad'),{})
        self.assertEqual(decode(0x40,bytes.fromhex('01 00 ff ff 0a 00 f6 ff'))['current']['front_steering_right'],-.1)

    def test_readonly_cannot_arm(self):
        g=Controller();feedback(g,0.)
        with self.assertRaises(ValueError):g.handle(dict(op='arm',seq=0,nonce=g.issue_nonce(0),operator_confirmed=True),0.)
        self.assertFalse(g.armed);self.assertEqual(g.tick(1),(0.,0.,0.))

    def test_estop_and_stale_feedback_reject_arm(self):
        g=Controller(True);feedback(g,0.,True)
        with self.assertRaisesRegex(ValueError,'stop_button'):g.handle(dict(op='arm',seq=0,nonce=g.issue_nonce(0),operator_confirmed=True),0.)
        feedback(g,0.)
        with self.assertRaisesRegex(ValueError,'feedback_timeout'):g.handle(dict(op='arm',seq=1,nonce=g.issue_nonce(1),operator_confirmed=True),1.)

    def test_direct_limits_without_acceleration_and_deadman(self):
        g=self.armed();self.drive(g,.01)
        self.assertEqual(g.target,(.05,0.,.1))
        out=g.tick(.02);self.assertEqual(out,(.05,0.,.1))
        g.handle(dict(op='velocity',seq=2,nonce=g.issue_nonce(.03),deadman=False),.03)
        self.assertEqual(g.output,(0.,0.,0.))

    def test_releasing_one_axis_has_no_velocity_tail(self):
        g=self.armed();self.drive(g,.01);g.tick(.02)
        g.handle(dict(op='velocity',seq=2,nonce=g.issue_nonce(.03),deadman=True,vx=0,vy=0,wz=.1),.03)
        self.assertEqual(g.tick(.03),(0.,0.,.1))
        g.handle(dict(op='velocity',seq=3,nonce=g.issue_nonce(.04),deadman=True,vx=-.05,vy=0,wz=0),.04)
        self.assertEqual(g.tick(.04),(-.05,0.,0.))
        g.handle(dict(op='velocity',seq=4,nonce=g.issue_nonce(.05),deadman=True,vx=0,vy=0,wz=0),.05)
        self.assertEqual(g.output,(0.,0.,0.));self.assertTrue(g.armed)

    def test_watchdog_pauses_and_old_network_buffer_cannot_resume(self):
        g=self.armed();nonce=g.issue_nonce(.01);self.drive(g,.01);g.tick(.02)
        feedback(g,.30);g.tick(.30)
        self.assertEqual(g.reason,'command_timeout_release_required');self.assertTrue(g.armed)
        g.handle(dict(op='velocity',seq=2,nonce=nonce,deadman=False),.31)
        self.drive(g,.32,seq=3);g.tick(.32)
        self.assertTrue(g.release_required)
        self.assertEqual(g.output,(0.,0.,0.))
        g.handle(dict(op='velocity',seq=4,nonce=g.issue_nonce(.33),deadman=False),.33)
        self.drive(g,.34,seq=5);g.tick(.34)
        self.assertTrue(g.armed);self.assertGreater(g.output[0],0)

    def test_delayed_telemetry_lease_is_independent_of_command_watchdog(self):
        g=self.armed();nonce=g.issue_nonce(0.)
        for i in range(1,13):
            t=i*.05;feedback(g,t)
            g.handle(dict(op='velocity',seq=i,nonce=nonce,deadman=True,vx=.05),t)
            g.tick(t);self.assertTrue(g.armed);self.assertGreater(g.output[0],0)
        feedback(g,.8)
        outcome=g.handle(dict(op='velocity',seq=13,nonce=nonce,deadman=True,vx=.05),.8)
        self.assertEqual(outcome['dropped'],'Command lease expired')
        self.assertTrue(g.armed);self.assertEqual(g.output,(0.,0.,0.))

    def test_stop_invalidates_old_arm_even_when_lease_would_still_be_young(self):
        g=self.armed();nonce=g.issue_nonce(.01)
        g.handle(dict(op='stop'),.02)
        with self.assertRaises(ValueError):g.handle(dict(op='arm',seq=1,nonce=nonce,operator_confirmed=True),.03)
        self.assertFalse(g.armed)

    def test_feedback_loss_stops_even_with_fresh_command(self):
        g=self.armed();self.drive(g,.49);g.tick(.51)
        self.assertEqual(g.reason,'feedback_timeout');self.assertEqual(g.output,(0.,0.,0.))

    def test_hold_thirty_seconds_and_repeated_clutch_cycles_need_one_arm(self):
        g=self.armed()
        for i in range(1,601):
            t=i*.05;feedback(g,t);self.drive(g,t,seq=i);g.tick(t)
            self.assertTrue(g.armed);self.assertEqual(g.output,(.05,0.,.1))
        seq=600;t=30.
        for _ in range(10):
            seq+=1;t+=.05;feedback(g,t)
            g.handle(dict(op='velocity',seq=seq,nonce=g.issue_nonce(t),deadman=False),t);g.tick(t)
            self.assertEqual(g.output,(0.,0.,0.))
            self.assertTrue(g.armed)
            seq+=1;t+=.05;feedback(g,t);self.drive(g,t,seq=seq);g.tick(t)
            self.assertGreater(g.output[0],0);self.assertTrue(g.armed)
        g.handle(dict(op='stop'),t+.01)
        self.assertFalse(g.armed);self.assertEqual(g.output,(0.,0.,0.))

    def test_parameter_change_pauses_until_clutch_released_without_disarming(self):
        g=self.armed();self.drive(g,.01);g.tick(.02)
        g.handle(dict(op='configure',seq=2,nonce=g.issue_nonce(.03),parameters={'max_linear':.1}),.03)
        self.assertTrue(g.armed);self.assertEqual(g.output,(0.,0.,0.));self.assertEqual(g.limits.max_linear,.1)
        self.drive(g,.04,seq=3);g.tick(.04)
        self.assertTrue(g.armed);self.assertEqual(g.output,(0.,0.,0.))
        self.assertEqual(g.reason,'parameters_updated_release_required')
        g.handle(dict(op='velocity',seq=4,nonce=g.issue_nonce(.05),deadman=False),.05)
        self.drive(g,.06,seq=5);g.tick(.06)
        self.assertTrue(g.armed);self.assertGreater(g.output[0],0)
        g.handle(dict(op='stop'),.07)
        g.handle(dict(op='configure',seq=6,nonce=g.issue_nonce(.08),parameters={'max_linear':.06}),.08)
        self.assertFalse(g.armed)

    def test_continuous_hold_still_requires_commands_and_physical_deadman(self):
        g=self.armed()
        for i in range(1,81):
            t=i*.05;feedback(g,t);self.drive(g,t,seq=i);g.tick(t)
        self.assertTrue(g.armed);self.assertGreater(g.output[0],0)
        g.handle(dict(op='velocity',seq=81,nonce=g.issue_nonce(4.05),deadman=False),4.05)
        self.assertEqual(g.output,(0.,0.,0.));self.assertTrue(g.armed)
        self.drive(g,4.10,seq=82);feedback(g,4.4);g.tick(4.4)
        self.assertTrue(g.armed);self.assertEqual(g.reason,'command_timeout_release_required')
        feedback(g,4.45);self.drive(g,4.45,seq=83);g.tick(4.45)
        self.assertTrue(g.armed);self.assertEqual(g.output,(0.,0.,0.))

    def test_duplicate_arm_does_not_reset_motion_or_watchdog(self):
        g=self.armed();self.drive(g,.01);g.tick(.02)
        before=(g.output,g.target,g.last_command)
        g.handle(dict(op='arm',seq=2,nonce=g.issue_nonce(.03),operator_confirmed=True),.03)
        self.assertTrue(g.armed)
        self.assertEqual((g.output,g.target,g.last_command),before)
        feedback(g,.3);g.tick(.3)
        self.assertTrue(g.armed);self.assertEqual(g.reason,'command_timeout_release_required')

    def test_delayed_velocity_and_stop_preserve_original_fault(self):
        g=self.armed();self.drive(g,.01);feedback(g,.03,stop=True);g.tick(.03)
        g.handle(dict(op='velocity',seq=2,nonce='stale',deadman=True,vx=.2),.04)
        g.handle(dict(op='stop',source='pc_feedback_timeout'),.05)
        self.assertEqual(g.reason,'stop_button');self.assertFalse(g.armed)
        self.assertEqual(g.last_disarm,dict(reason='stop_button',mono=.03,source=None))

    def test_hard_caps_and_nonfinite_parameters(self):
        for values in [{'max_linear':.501},{'max_yaw':1.001},{'max_linear':.049},{'max_yaw':.099},{'pulse_seconds':6},
                       {'max_linear':float('inf')},{'linear_accel':float('nan')},{'allow_turn':1},
                       {'continuous_hold':1},{'unused':1}]:
            with self.assertRaises(ValueError):Limits().updated(values)

    def test_moving_chassis_cannot_arm_and_feedback_overspeed_stops(self):
        g=Controller(True);feedback(g,0.)
        g.motion['linear_x']=.03
        with self.assertRaisesRegex(ValueError,'not stationary'):
            g.handle(dict(op='arm',seq=0,nonce=g.issue_nonce(0),operator_confirmed=True),0.)
        g=self.armed();g.motion['angular_z']=.5;g.tick(.02)
        self.assertEqual(g.reason,'feedback_overspeed');self.assertFalse(g.armed)

    def test_unknown_motion_packet_does_not_refresh_readiness(self):
        g=Controller(True);feedback(g,0.)
        g.update_feedback(0x10,decode(0x10,bytes.fromhex('01 ff 00 00 00 00 00 00')),.49)
        self.assertEqual(g.feedback_times[0x10],0.)

    def test_bms_warning_offline_empty_and_stale_feedback_stop(self):
        for field,value,reason in [('is_warning',True,'bms_warning'),
                                   ('is_offline',True,'bms_offline'),('soc',0.,'battery_empty'),
                                   ('state',1,'battery_charging')]:
            g=self.armed();self.drive(g,.01);g.tick(.02)
            g.bms[field]=value;g.tick(.03)
            self.assertFalse(g.armed);self.assertEqual(g.output,(0.,0.,0.));self.assertEqual(g.reason,reason)
        g=self.armed();feedback(g,.49);g.feedback_times[0x50]=0.
        self.drive(g,.49);g.tick(.51)
        self.assertFalse(g.armed);self.assertEqual(g.reason,'bms_feedback_timeout')

    def test_zero_soc_with_warning_cannot_arm(self):
        g=Controller(True);feedback(g,0.)
        g.update_feedback(0x50,decode(0x50,bytes.fromhex('0e 02 aa 00 df ff 00 00')),0.)
        with self.assertRaisesRegex(ValueError,'bms_warning'):
            g.handle(dict(op='arm',seq=0,nonce=g.issue_nonce(0),operator_confirmed=True),0.)
        self.assertFalse(g.armed)

    def test_charging_cannot_arm_even_without_bms_warning(self):
        g=Controller(True);feedback(g,0.)
        g.bms['state']=1
        with self.assertRaisesRegex(ValueError,'battery_charging'):
            g.handle(dict(op='arm',seq=0,nonce=g.issue_nonce(0),operator_confirmed=True),0.)
        self.assertFalse(g.armed);self.assertEqual(g.output,(0.,0.,0.))

    def test_physical_stop_disarms(self):
        g=self.armed();self.drive(g,.01);g.tick(.02)
        feedback(g,.03,stop=True)
        g.tick(.03);self.assertFalse(g.armed);self.assertEqual(g.output,(0.,0.,0.))

    def test_mode_change_pauses_and_held_clutch_cannot_resume(self):
        g=self.armed();self.drive(g,.01);g.tick(.02)
        old_nonce=g.issue_nonce(.02)
        g.state['control_mode']=2;g.tick(.03)
        self.assertTrue(g.armed);self.assertEqual(g.output,(0.,0.,0.))
        g.handle(dict(op='velocity',seq=2,nonce=old_nonce,deadman=False),.04)
        self.assertTrue(g.release_required)
        for i in range(3,6):
            t=i*.04;self.drive(g,t,seq=i);g.tick(t)
            self.assertEqual(g.output,(0.,0.,0.))
            self.assertEqual(g.reason,'control_mode_changed_release_required')
        g.handle(dict(op='velocity',seq=6,nonce=g.issue_nonce(.21),deadman=False),.21)
        self.drive(g,.22,seq=7);g.tick(.22)
        self.assertTrue(g.armed);self.assertGreater(g.output[0],0)
        # A mode change cannot mask a simultaneous missing heartbeat.
        feedback(g,.6);g.state['control_mode']=3;g.tick(.6)
        self.assertTrue(g.armed);self.assertEqual(g.reason,'command_timeout_release_required')

    def test_first_successful_can_handover_does_not_interrupt_motion(self):
        g=self.armed();self.drive(g,.01);out=g.tick(.02)
        g.note_transmitted(out,.021);g.state['control_mode']=2
        g.tick(.04)
        self.assertTrue(g.armed);self.assertGreater(g.output[0],0)
        self.assertFalse(g.release_required);self.assertEqual(g.arm_mode,2)
        self.assertEqual(g.mode_transition_notice['kind'],'observed_first_CAN_command_handover')

    def test_unknown_or_late_mode_changes_still_pause(self):
        for mode,tx_time,tick_time in [(2,None,.04),(2,.02,.6),(3,.02,.04)]:
            g=self.armed();self.drive(g,.01);out=g.tick(.02)
            if tx_time is not None:g.note_transmitted(out,tx_time)
            feedback(g,tick_time);self.drive(g,tick_time,seq=2);g.state['control_mode']=mode
            g.tick(tick_time)
            self.assertTrue(g.armed);self.assertEqual(g.output,(0.,0.,0.))
            self.assertTrue(g.release_required)


if __name__=='__main__':unittest.main()
