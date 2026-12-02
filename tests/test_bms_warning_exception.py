import unittest
from dataclasses import replace
from ht_experiment.control import Controller,Limits
from ht_experiment.protocol import decode
from test_ht_control import feedback


def feed(g,t,code=(0x11,0,0,0,0,0,0,0),detail=True):
    feedback(g,t)
    flag='0e' if any(code) else '0c'
    g.update_feedback(0x50,decode(0x50,bytes.fromhex(flag+'02f500e7ffdd03')),t)
    if detail:g.update_feedback(0x52,decode(0x52,bytes(code)),t)


def message(g,op,t,**fields):
    g.handle(dict(op=op,seq=g.last_seq+1,nonce=g.issue_nonce(t),**fields),t)


class BMSExceptionTests(unittest.TestCase):
    def armed(self):
        g=Controller(True,bms_warning_test=True);g.limits=replace(g.limits,smooth_motion=False);feed(g,0.)
        message(g,'arm',0.,operator_confirmed=True)
        message(g,'velocity',.01,vx=.2,vy=.2,wz=.3,deadman=True)
        g.tick(.02)
        return g

    def test_default_still_blocks_and_mode_never_arms_itself(self):
        g=Controller(True);feed(g,0.)
        with self.assertRaisesRegex(ValueError,'bms_warning'):message(g,'arm',0.,operator_confirmed=True)
        message(g,'configure',.01,parameters={'bms_warning_test':True})
        self.assertFalse(g.armed);self.assertEqual(g.output,(0.,0.,0.))
        self.assertTrue(g.snapshot(.01)['bms_warning_policy']['applied'])
        message(g,'arm',.02,operator_confirmed=True)
        self.assertTrue(g.armed);self.assertTrue(g.bms['is_warning'])

    def test_allowed_bits_can_clear_individually_without_cutting_enable(self):
        g=self.armed()
        for i,first in enumerate((0x11,0x01,0x10,0,0x11),1):
            t=i*.1;feed(g,t,(first,0,0,0,0,0,0,0))
            message(g,'velocity',t,vx=.2,wz=.3,deadman=True);g.tick(t)
            self.assertTrue(g.armed);self.assertEqual(g.output,(.05,0.,.1))
            self.assertEqual(g.snapshot(t)['bms_warning_policy']['applied'],bool(first))

    def test_every_other_fault_bit_immediately_disarms_on_receipt(self):
        for byte in range(8):
            for bit in range(8):
                if byte==0 and bit in (0,4):continue
                with self.subTest(byte=byte,bit=bit):
                    g=self.armed();code=[0x11,0,0,0,0,0,0,0];code[byte]|=1<<bit
                    feed(g,.03,code);g.tick(.03)
                    self.assertFalse(g.armed);self.assertEqual(g.output,(0.,0.,0.))
                    self.assertEqual(g.reason,'bms_warning_not_allowed')

    def test_summary_without_matching_detail_and_malformed_detail_are_blocked(self):
        g=Controller(True,bms_warning_test=True);feed(g,0.,detail=False)
        self.assertEqual(g.safety_reason(0.),'bms_warning_detail_timeout')
        feed(g,0.);g.bms['warning']=[0]*8
        self.assertEqual(g.safety_reason(0.),'bms_warning_unclassified')
        for value in ([17],None,[True]+[0]*7,[256]+[0]*7,['17']+[0]*7):
            g.bms['warning']=value
            self.assertEqual(g.safety_reason(0.),'bms_warning_detail_timeout')
        feed(g,0.)
        for cid in (0x50,0x52):
            g.update_feedback(cid,decode(cid,b'bad'),.49)
            self.assertEqual(g.feedback_times[cid],0.)

    def test_one_hz_detail_is_supported_but_faster_state_cannot_refresh_it(self):
        g=self.armed()
        for i in range(1,101):
            t=i*.05;feed(g,t,detail=(i%20==0))
            message(g,'velocity',t,vx=.05,deadman=True);g.tick(t)
            self.assertTrue(g.armed)
        for i in range(101,132):
            t=i*.05;feed(g,t,detail=False)
            message(g,'velocity',t,vx=.05,deadman=True);g.tick(t)
        self.assertFalse(g.armed);self.assertEqual(g.reason,'bms_warning_detail_timeout')

    def test_existing_hardware_protections_are_preserved(self):
        faults=[('state',k,True,k) for k in ('stop_button','remote_control_stop','software_stop',
            'front_collision','rear_collision','motor_drive_error','motor_encoder_error')]
        faults += [('state','motor_drive_online',False,'motor_drive_offline'),
            ('bms','is_offline',True,'bms_offline'),('bms','state',1,'battery_charging'),
            ('bms','soc',0.,'battery_empty'),('bms','discharge_mos_is_open',False,'bms_discharge_mos_closed'),
            ('bms','state',255,'bms_state_unknown'),('error_words','drive_front_left',1,'motor_error_code'),
            ('motion','linear_x',.3,'feedback_overspeed')]
        for group,key,value,reason in faults:
            with self.subTest(reason=reason):
                g=self.armed();getattr(g,group)[key]=value;g.tick(.03)
                self.assertFalse(g.armed);self.assertEqual(g.reason,reason);self.assertEqual(g.output,(0.,0.,0.))
        for family,reason in ((0x10,'feedback_timeout'),(0x50,'bms_feedback_timeout')):
            g=self.armed();g.feedback_times[family]=-1.;g.tick(.03)
            self.assertFalse(g.armed);self.assertEqual(g.reason,reason)

    def test_deadman_timeout_and_lease_still_stop_with_exception(self):
        g=self.armed();message(g,'velocity',.03,deadman=False);g.tick(.03)
        self.assertTrue(g.armed);self.assertEqual(g.output,(0.,0.,0.))
        message(g,'velocity',.04,vx=.05,deadman=True);g.tick(.04)
        feed(g,.31);g.tick(.31)
        self.assertTrue(g.armed);self.assertEqual(g.reason,'command_timeout_release_required')
        self.assertEqual(g.output,(0.,0.,0.))
        g=self.armed();g.handle(dict(op='velocity',seq=9,nonce='expired',vx=.05,deadman=True),.03)
        self.assertEqual(g.output,(0.,0.,0.));self.assertTrue(g.armed)
        self.assertEqual(g.reason,'expired_network_command_release_required')

    def test_operator_caps_lateral_and_boolean_validation(self):
        g=self.armed();self.assertEqual(g.output,(.05,0.,.1))
        for params in ({'max_linear':.501},{'max_yaw':1.001},{'allow_lateral':True},{'bms_warning_test':1}):
            with self.assertRaises(ValueError):g.limits.updated(params)
        # Defensive hard caps survive a future erroneous direct Limits assignment.
        g.limits=replace(g.limits,max_linear=.9,max_yaw=2.,allow_lateral=True)
        message(g,'velocity',.03,vx=-.9,vy=.2,wz=-2.,deadman=True);g.tick(.03)
        self.assertEqual(g.output,(-.5,0.,-1.))

    def test_operator_range_defaults_and_zero_stop_are_distinct(self):
        self.assertEqual((Limits().max_linear,Limits().max_yaw),(.05,.10))
        for testing in (False,True):
            with self.subTest(test_mode=testing):
                g=Controller(True,bms_warning_test=testing)
                feed(g,0.,(0x11 if testing else 0,0,0,0,0,0,0,0))
                message(g,'configure',0.,parameters={'max_linear':.50,'max_yaw':1.00,'smooth_motion':False})
                message(g,'arm',.01,operator_confirmed=True)
                message(g,'velocity',.02,vx=.50,wz=1.00,deadman=True);g.tick(.02)
                self.assertEqual(g.output,(.50,0.,1.00));self.assertTrue(g.armed)
                message(g,'velocity',.03,deadman=False);g.tick(.03)
                self.assertEqual(g.output,(0.,0.,0.));self.assertTrue(g.armed)
                message(g,'configure',.04,parameters={'max_linear':.05,'max_yaw':.10})
                message(g,'velocity',.05,deadman=False)
                message(g,'velocity',.06,vx=-.5,wz=-1.,deadman=True);g.tick(.06)
                self.assertEqual(g.output,(-.05,0.,-.10));self.assertTrue(g.armed)
                for values in ({'max_linear':0.},{'max_linear':.049},{'max_yaw':.099}):
                    with self.assertRaises(ValueError):g.limits.updated(values)

    def test_higher_setpoints_have_bounded_overspeed_headroom_and_keep_fault_stops(self):
        faults=[('motion','linear_x',.601,'feedback_overspeed'),
                ('motion','angular_z',1.201,'feedback_overspeed'),
                ('state','stop_button',True,'stop_button'),
                ('bms','state',1,'battery_charging'),
                ('bms','warning',[0x31,0,0,0,0,0,0,0],'bms_warning_not_allowed')]
        self.assertEqual(Controller(True).feedback_speed_limits(),(.25,.40))
        for group,key,value,reason in faults:
            with self.subTest(fault=reason,axis=key):
                g=Controller(True,bms_warning_test=True);feed(g,0.)
                message(g,'configure',0.,parameters={'max_linear':.5,'max_yaw':1.,'smooth_motion':False})
                message(g,'arm',.01,operator_confirmed=True)
                message(g,'velocity',.02,vx=.5,wz=1.,deadman=True)
                g.motion.update(linear_x=.5,angular_z=1.)
                g.tick(.03);self.assertTrue(g.armed);self.assertEqual(g.output,(.5,0.,1.))
                self.assertEqual(g.feedback_speed_limits(),(.6,1.2))
                getattr(g,group)[key]=value;g.tick(.04)
                self.assertFalse(g.armed);self.assertEqual(g.output,(0.,0.,0.));self.assertEqual(g.reason,reason)

    def test_turning_off_restores_interlock_and_new_session_defaults_off(self):
        g=self.armed();message(g,'configure',.03,parameters={'bms_warning_test':False});g.tick(.03)
        self.assertFalse(g.armed);self.assertEqual(g.reason,'bms_warning')
        self.assertFalse(Controller(True).limits.bms_warning_test)
        with self.assertRaises(ValueError):Controller(False,bms_warning_test=True)
        g=Controller(False);feed(g,0.)
        with self.assertRaises(ValueError):message(g,'configure',0.,parameters={'bms_warning_test':True})
        self.assertFalse(g.armed)
