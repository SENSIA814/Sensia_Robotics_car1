import math
from pathlib import Path
import tempfile
import threading
import io
import json
import unittest
from unittest.mock import Mock,patch

from ht_experiment.keyboard import velocity_from_keys
from ht_experiment.control import Limits,Controller
from ht_experiment.demo import DemoClient
from ht_experiment.client import ChassisClient,TelemetryDelayed


class KeyboardTests(unittest.TestCase):
    def test_command_log_includes_changes_and_zero_after_pipe_write(self):
        client=ChassisClient.__new__(ChassisClient)
        client.enable_motion=True;client.motion_intent=True;client.arm_pending=None
        client.lock=threading.RLock();client.closed=False;client.sequence=0
        client.latest={'nonce':'test'};client.last_rx=100.
        client.record_event=Mock();client.process=Mock();client.process.poll.return_value=None
        with patch('ht_experiment.client.time.monotonic',return_value=100.):
            client.set_velocity(.05,deadman=True)
            client.set_velocity(.05,deadman=True)
            client.set_velocity(0.,deadman=True)
        records=[call.kwargs for call in client.record_event.call_args_list if call.args[0]=='velocity_submitted']
        self.assertEqual([r['velocity'] for r in records],[[.05,0.,0.],[0.,0.,0.]])
        self.assertEqual([r['sequence'] for r in records],[1,3])
        self.assertEqual(client.process.stdin.flush.call_count,3)

    def test_deadman_required_and_opposing_keys_cancel(self):
        limits=vars(Limits())
        self.assertEqual(velocity_from_keys({'w','a'},limits),(0.,0.,0.,False))
        self.assertEqual(velocity_from_keys({'space','w','s','a','d'},limits),(0.,0.,0.,True))

    def test_directions_and_disabled_axes(self):
        limits=vars(Limits())
        for key,axis,sign in [('w',0,1),('s',0,-1),('a',2,1),('d',2,-1)]:
            values=velocity_from_keys({'space',key},limits)
            self.assertGreater(values[axis]*sign,0)
        self.assertEqual(velocity_from_keys({'space','q'},limits),(0.,0.,0.,True))
        limits['allow_turn']=False
        self.assertEqual(velocity_from_keys({'space','a'},limits),(0.,0.,0.,True))

    def test_combined_linear_vector_is_bounded(self):
        limits=vars(Limits(max_linear=.2,allow_lateral=True))
        vx,vy,wz,held=velocity_from_keys({'space','w','q','a'},limits)
        self.assertLessEqual(math.hypot(vx,vy),.2)
        self.assertLessEqual(abs(vy),.05);self.assertEqual(wz,.1);self.assertTrue(held)

    def test_readonly_client_rejects_commands_before_transport(self):
        client=ChassisClient.__new__(ChassisClient)
        client.enable_motion=False;client.motion_intent=False;client._send=Mock()
        for action in (lambda:client.arm(True),lambda:client.configure(max_linear=.1),
                       lambda:client.set_velocity(.01,deadman=True)):
            with self.assertRaises(RuntimeError):action()
        client.set_velocity();client._send.assert_not_called()

    def test_client_pending_arm_and_remote_fault_never_send_new_motion(self):
        client=ChassisClient.__new__(ChassisClient)
        client.enable_motion=True;client.motion_intent=False;client.arm_pending=None
        client.lock=threading.RLock();client.events_lock=threading.Lock();client.events=[]
        client.record_event=Mock();client._send=Mock(return_value=1);client.raw=io.StringIO()
        client.arm(True);client.arm(True)
        self.assertEqual(client._send.call_count,1)
        client.set_velocity(.05,deadman=True)
        client._send.assert_called_with('velocity',vx=0.,vy=0.,wz=0.,deadman=False)
        client.process=Mock(stdout=iter([json.dumps(dict(event='telemetry',controller=dict(armed=True,last_command_seq=2)))+'\n']))
        client._read();client.set_velocity(.05,deadman=True)
        client._send.assert_called_with('velocity',vx=.05,vy=0.,wz=0.,deadman=True)
        client.process=Mock(stdout=iter([json.dumps(dict(event='telemetry',controller=dict(armed=False,last_command_seq=3,reason='command_timeout')))+'\n']))
        client._read();client._send.reset_mock();client.set_velocity(.05,deadman=True)
        client._send.assert_not_called();self.assertFalse(client.motion_intent)

    def test_downlink_delay_does_not_disarm_or_cut_a_live_command_stream(self):
        from test_ht_control import feedback
        gate=Controller(True);gate.limits=Limits(smooth_motion=False);feedback(gate,0.)
        nonce=gate.issue_nonce(0.)
        gate.handle(dict(op='arm',seq=0,nonce=nonce,operator_confirmed=True),0.);gate.tick(0.)
        client=ChassisClient.__new__(ChassisClient)
        client.enable_motion=True;client.motion_intent=True;client.arm_pending=None
        client.lock=threading.RLock();client.closed=False;client.telemetry_pause_active=False
        client.latest={'nonce':nonce,'controller':{'armed':True}};client.last_rx=0.;client.sequence=0
        client.record_event=Mock();client.process=Mock();client.process.poll.return_value=None
        now=[0.]
        def deliver(line):gate.handle(json.loads(line),now[0])
        client.process.stdin.write.side_effect=deliver
        with patch('ht_experiment.client.time.monotonic',side_effect=lambda:now[0]):
            for i in range(1,10):
                now[0]=i*.05;feedback(gate,now[0])
                client.set_velocity(.05,deadman=True);gate.tick(now[0])
                self.assertTrue(gate.armed);self.assertGreater(gate.output[0],0)
            # Over 500 ms without telemetry pauses, but never sends op=stop.
            now[0]=.51;feedback(gate,.51)
            with self.assertRaises(TelemetryDelayed):client.set_velocity(.05,deadman=True)
            self.assertTrue(client.motion_intent);self.assertTrue(gate.armed)
            self.assertEqual(gate.output,(0.,0.,0.))
            messages=[json.loads(call.args[0]) for call in client.process.stdin.write.call_args_list]
            self.assertFalse(any(m['op']=='stop' for m in messages))
            # Fresh link with held keys cannot resume until neutral is acknowledged.
            now[0]=.55;client.latest['nonce']=gate.issue_nonce(.55);client.last_rx=.55
            client.set_velocity(.05,deadman=True);gate.tick(.55)
            self.assertEqual(gate.output,(0.,0.,0.))
            client.set_velocity(deadman=False)
            now[0]=.60;feedback(gate,.60);client.set_velocity(.05,deadman=True);gate.tick(.60)
            self.assertTrue(gate.armed);self.assertGreater(gate.output[0],0)

    def test_demo_uses_same_interface_without_network_or_native_sdk(self):
        now=[100.]
        with tempfile.TemporaryDirectory() as temp, \
             patch('subprocess.Popen',side_effect=AssertionError('No processes in demo')), \
             patch('socket.socket',side_effect=AssertionError('No network in demo')), \
             patch('ctypes.CDLL',side_effect=AssertionError('No native SDK in demo')):
            client=DemoClient(Path(temp),clock=lambda:now[0])
            try:
                client.configure(smooth_motion=False)
                client.arm(operator_confirmed=True)
                values=velocity_from_keys({'space','w','a'},vars(Limits()))
                client.set_velocity(*values[:3],deadman=values[3])
                now[0]+=.04;client.tick()
                self.assertGreater(client.latest['controller']['output'][0],0)
                self.assertGreater(client.latest['controller']['output'][2],0)
                client.set_velocity(deadman=False);now[0]+=.04;client.tick()
                self.assertEqual(client.gate.output,(0.,0.,0.))
                client.configure(max_linear=.06)
                self.assertTrue(client.gate.armed)
                client.set_velocity(deadman=False)
                for _ in range(150):
                    client.set_velocity(.05,deadman=True);now[0]+=.04;client.tick()
                self.assertTrue(client.gate.armed)
                self.assertGreater(client.gate.output[0],0.)
                self.assertEqual(client.gate.reason,'command_active')
                client.pause(source='window_focus_lost')
                self.assertEqual(client.gate.output,(0.,0.,0.));self.assertTrue(client.gate.armed)
                self.assertEqual(client.latest['tx_count'],0)
            finally:client.close()
            self.assertTrue((Path(temp)/'demo_report.json').exists())


if __name__=='__main__':unittest.main()
