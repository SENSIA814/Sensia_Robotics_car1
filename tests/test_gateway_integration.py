import json
from pathlib import Path
import select
import subprocess
import sys
import tempfile
import time
import unittest
import uuid


class GatewayTests(unittest.TestCase):
    def test_mock_pure_turn_decodes_four_wheels_logs_readiness_and_stops_on_disconnect(self):
        with tempfile.TemporaryDirectory() as directory:
            session=uuid.uuid4().hex
            p=subprocess.Popen([sys.executable,str(Path(__file__).with_name('fake_gateway.py')),
                '--session',session,'--seconds','6','--enable-motion','--log-root',directory],
                stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,bufsize=1)
            started=time.monotonic();seq=0;armed=False;reached=False
            try:
                while time.monotonic()-started<4.:
                    ready,_,_=select.select([p.stdout],[],[],.2)
                    if not ready:continue
                    item=json.loads(p.stdout.readline())
                    if item.get('event')!='telemetry':continue
                    def send(op,**fields):
                        nonlocal seq
                        p.stdin.write(json.dumps(dict(op=op,seq=seq,nonce=item['nonce'],**fields))+'\n')
                        p.stdin.flush();seq+=1
                    if not armed:
                        send('configure',parameters={'max_yaw':.5})
                        send('arm',operator_confirmed=True);armed=True
                    if time.monotonic()-started<3.4:send('velocity',wz=.5,deadman=True)
                    if item['controller']['output']==[0.,0.,.5]:reached=True
                p.stdin.close();p.stdin=None
                _,stderr=p.communicate(timeout=5)
                self.assertEqual(p.returncode,0,stderr);self.assertTrue(reached)
                events=[json.loads(l) for l in (Path(directory)/session/'gateway.jsonl').read_text().splitlines()]
                stages=[e for e in events if e['event']=='turn_coordination']
                self.assertTrue({'waiting_stop','aligning','running'}<={e['turn']['phase'] for e in stages})
                ready=next(e for e in stages if e['turn']['phase']=='running')
                prep=next(e for e in stages if e['turn']['phase']=='aligning')
                self.assertGreater(ready['mono']-prep['mono'],.9)
                self.assertTrue(all(abs(e['velocity'][2])<=.1 for e in events if e['event']=='tx' and e['mono']<ready['mono']))
                self.assertTrue(any(e['event']=='pause' and e['detail']['reason']=='command_timeout_release_required' for e in events))
                self.assertEqual([e for e in events if e['event']=='tx'][-1]['raw'],'0101000000000000')
            finally:
                if p.poll() is None:p.kill();p.wait()

    def test_mock_disconnect_stops_and_preflight_has_no_tx(self):
        for enabled,exception in ((False,False),(True,False),(True,True)):
            with tempfile.TemporaryDirectory() as directory:
                session=uuid.uuid4().hex
                command=[sys.executable,str(Path(__file__).with_name('fake_gateway.py')),
                         '--session',session,'--seconds','4','--log-root',directory]
                if enabled:command.append('--enable-motion')
                if exception:command.append('--bms-11-low-speed')
                p=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,bufsize=1)
                seq=0;armed=False;moving=False;stopped=False;last_sent=0;began=time.monotonic()
                try:
                    while time.monotonic()-began<2.2:
                        ready,_,_=select.select([p.stdout],[],[],.2)
                        if not ready:continue
                        item=json.loads(p.stdout.readline())
                        if item.get('event')!='telemetry':continue
                        if enabled and not armed:
                            p.stdin.write(json.dumps(dict(op='configure',seq=seq,nonce=item['nonce'],parameters={'max_linear':.5,'max_yaw':1.}))+'\n');p.stdin.flush();seq+=1
                            p.stdin.write(json.dumps(dict(op='arm',seq=seq,nonce=item['nonce'],operator_confirmed=True))+'\n');p.stdin.flush();seq+=1;armed=True
                        if enabled and time.monotonic()-began<1.6:
                            p.stdin.write(json.dumps(dict(op='velocity',seq=seq,nonce=item['nonce'],deadman=True,vx=.5,vy=0,wz=1.))+'\n');p.stdin.flush();seq+=1;last_sent=time.monotonic()
                        if item['controller']['output']==[.5,0.,1.]:moving=True
                        if enabled and time.monotonic()-last_sent>.35 and item['controller']['armed'] and item['controller']['reason']=='command_timeout_release_required':stopped=True
                    p.stdin.close();p.stdin=None
                    stdout,stderr=p.communicate(timeout=5)
                    self.assertEqual(p.returncode,0,stderr)
                    result=json.loads((Path(directory)/session/'summary.json').read_text())
                    if exception:
                        events=[json.loads(l) for l in (Path(directory)/session/'gateway.jsonl').read_text().splitlines()]
                        self.assertTrue(any(e.get('event')=='bms_warning_policy' and e['policy']['applied'] for e in events))
                    if enabled:
                        self.assertTrue(moving);self.assertTrue(stopped);self.assertGreater(result['tx_count'],0)
                        self.assertEqual(result['returns']['last_simulated_payload'],'0101000000000000')
                    else:self.assertEqual(result['tx_count'],0)
                finally:
                    if p.poll() is None:p.kill();p.wait()


if __name__=='__main__':unittest.main()
