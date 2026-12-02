"""S600 CAN owner. No motion unless enabled AND explicitly armed by the operator."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import queue
import re
import signal
import sys
import threading
import time

from .can_adapter import Adapter
from .control import Controller
from .protocol import decode, motion_packet


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library',default=Path.home()/'sensia-car1/vendor/libcontrolcan.so')
    parser.add_argument('--session',required=True)
    parser.add_argument('--seconds',type=float,default=600)
    parser.add_argument('--enable-motion',action='store_true')
    parser.add_argument('--bms-11-low-speed',action='store_true')
    parser.add_argument('--log-root',default=Path.home()/'sensia-car1/experiment_logs')
    args=parser.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,90}',args.session) or not 1<=args.seconds<=900:
        parser.error('Invalid session or duration (1..900 seconds)')
    if args.bms_11_low_speed and not args.enable_motion:
        parser.error('BMS low-speed exception is unavailable in read-only mode')
    directory=Path(args.log_root)/args.session;directory.mkdir(parents=True,exist_ok=False)
    commands=queue.Queue(maxsize=100)
    output=queue.Queue(maxsize=8)
    stop=threading.Event()
    gate=Controller(args.enable_motion,bms_warning_test=args.bms_11_low_speed)
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,lambda *_:stop.set())

    def read_commands():
        try:
            for line in sys.stdin:
                if len(line)>8192:stop.set();return
                commands.put_nowait(json.loads(line))
        except (ValueError,queue.Full):pass
        finally:stop.set()

    def write_output():
        while True:
            item=output.get()
            if item is None:return
            try:print(json.dumps(item,ensure_ascii=False),flush=True)
            except (BrokenPipeError,OSError):stop.set();return

    def publish(item):
        try:output.put_nowait(item)
        except queue.Full:
            try:output.get_nowait()
            except queue.Empty:pass
            try:output.put_nowait(item)
            except queue.Full:pass

    threading.Thread(target=read_commands,daemon=True).start()
    threading.Thread(target=write_output,daemon=True).start()
    began=time.monotonic();next_tick=next_snapshot=began
    telemetry={};versions={};frame_counts={};raw_frames={};ever_sent=False;last_reason=None;last_handover=None;last_pause=None
    adapter=None;failed=False;last_bms_policy=None;last_target=None;last_turn=None
    with (directory/'gateway.jsonl').open('w',buffering=1) as log:
        def record(event,**data):
            log.write(json.dumps(dict(event=event,mono=time.monotonic(),**data),ensure_ascii=False)+'\n')
        try:
            adapter=Adapter(args.library,args.enable_motion)
            record('startup',enabled=args.enable_motion,bms_11_low_speed=args.bms_11_low_speed,
                   usb_node=adapter.usb_node,returns=adapter.returns)
            while not stop.is_set() and time.monotonic()-began<args.seconds:
                now=time.monotonic()
                for can_id,data in adapter.receive():
                    key=f'{can_id:03x}' + (f':{data[1]}' if can_id in (0x12,0x13) else '')
                    raw_frames[key]=data.hex(' ')
                    updates=decode(can_id,data)
                    gate.update_feedback(can_id,updates,now)
                    frame_counts[str(can_id)]=frame_counts.get(str(can_id),0)+1
                    for topic,fields in updates.items():
                        telemetry.setdefault(topic,{}).update(fields)
                        versions[topic]=versions.get(topic,0)+1
                if stop.is_set():
                    gate.disarm('input_closed_or_signal')
                    break
                for _ in range(100):
                    try:message=commands.get_nowait()
                    except queue.Empty:break
                    try:
                        outcome=gate.handle(message,time.monotonic())
                        if outcome:
                            record('dropped',**outcome,command=message,state=gate.snapshot(time.monotonic()))
                            publish(dict(event='dropped',**outcome))
                        if message.get('op')!='velocity':record('command',command=message)
                    except (ValueError,TypeError,KeyError) as error:
                        if gate.armed:gate.disarm('invalid_or_rejected_command',time.monotonic())
                        record('rejected',detail=str(error),command=message,state=gate.snapshot(time.monotonic()))
                        publish(dict(event='rejected',detail=str(error)))
                now=time.monotonic()
                if now>=next_tick:
                    values=gate.tick(now)
                    turn=gate.turn.snapshot(now)
                    turn_signature=(turn['phase'],turn['direction'],turn['ready_at'])
                    if turn_signature!=last_turn:
                        record('turn_coordination',turn=turn,target=gate.target,output=gate.output)
                        last_turn=turn_signature
                    if gate.target!=last_target:
                        record('velocity_target',target=gate.target,ramp=gate.ramp_snapshot(now),reason=gate.reason)
                        last_target=gate.target
                    policy=gate.bms_warning_policy(now)
                    signature=(policy['configured'],policy['applied'],policy['blocking_reason'],
                               tuple(policy['raw']) if isinstance(policy['raw'],list) else None)
                    if signature!=last_bms_policy:
                        record('bms_warning_policy',policy=policy);last_bms_policy=signature
                    # Arming alone sends nothing. Once a nonzero command has been
                    # sent, keep zero stop packets flowing while this session lives.
                    if args.enable_motion and (any(values) or ever_sent):
                        adapter.transmit(motion_packet(*values));ever_sent=True
                        gate.note_transmitted(values,time.monotonic())
                        record('tx',velocity=values,target=gate.target,raw=motion_packet(*values).hex())
                    if gate.mode_transition_notice != last_handover:
                        last_handover=gate.mode_transition_notice
                        record('control_handover',transition=last_handover)
                    if gate.last_pause != last_pause:
                        last_pause=gate.last_pause
                        record('pause',detail=last_pause,state=gate.snapshot(now))
                    if gate.reason!=last_reason:
                        record('gate',state=gate.snapshot(now));last_reason=gate.reason
                    next_tick=now+.02
                if now>=next_snapshot:
                    item=dict(event='telemetry',session=args.session,mono=now,
                              nonce=gate.issue_nonce(now),telemetry=telemetry,versions=versions,
                              frame_counts=frame_counts,controller=gate.snapshot(now),
                              raw_frames=raw_frames,
                              feedback_age={str(k):now-v for k,v in gate.feedback_times.items()},
                              tx_count=adapter.tx_count)
                    # Copy through JSON before queueing: no mutable shared snapshots.
                    item=json.loads(json.dumps(item))
                    publish(item);record('snapshot',snapshot=item)
                    next_snapshot=now+.1
                time.sleep(.001)
        except Exception as error:
            failed=True
            gate.disarm('gateway_exception');record('error',detail=str(error))
            publish(dict(event='error',detail=str(error)))
        finally:
            gate.disarm('session_finished')
            if adapter and ever_sent:
                for _ in range(3):
                    try:adapter.transmit(motion_packet(0,0,0))
                    except Exception as error:record('stop_tx_failed',detail=str(error))
            if adapter:adapter.close()
            result=dict(event='finished',session=args.session,frame_counts=frame_counts,
                        tx_count=adapter.tx_count if adapter else 0,
                        returns=adapter.returns if adapter else {},
                        remote_log=str(directory/'gateway.jsonl'))
            record('finished',result=result);publish(result)
            (directory/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
            # Writer can be blocked by a lost SSH connection; never block safety loop.
            time.sleep(.05)
    return 1 if failed else 0


if __name__=='__main__':raise SystemExit(main())
