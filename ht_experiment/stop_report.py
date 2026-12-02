"""Offline separation of keyboard receipt, SDK transmit and measured stopping.

No hardware access. All response times use the S600 monotonic clock; cross-host
key-release matching is explicitly approximate and is not physical release time.
"""
import bisect
import csv
import json
import math
from pathlib import Path


def records(path):
    if not path.exists():return []
    result=[]
    for line in path.read_text().splitlines():
        try:result.append(json.loads(line))
        except ValueError:pass
    return result


def settled(snapshot):
    data=snapshot.get('telemetry',{});m=data.get('motion',{});w=data.get('speed',{})
    ages=snapshot.get('feedback_age',{})
    if m.get('motion_mode')!=1 or len(w)!=4:return False
    if any(ages.get(str(cid),float('inf'))>.15 for cid in (0x10,0x12)):return False
    return (math.hypot(m['linear_x'],m['linear_y'])<=.005 and abs(m['angular_z'])<=.02
            and max(abs(v) for v in w.values())<=5)


def analyze(directory):
    directory=Path(directory)
    log=records(directory/'remote_gateway.jsonl')
    tx=[r for r in log if r.get('event')=='tx']
    snapshots=[r['snapshot'] for r in log if r.get('event')=='snapshot']
    if not tx or not snapshots:return {'available':False,'reason':'No recorded CAN commands or S600 snapshots'}
    start=snapshots[0]['mono'];end=snapshots[-1]['mono']
    changes=[];previous=(0.,0.,0.)
    for row in tx:
        value=tuple(row['velocity'])
        if value!=previous:
            changes.append({'mono':row['mono'],'velocity':list(value),'previous':list(previous)})
            previous=value
    episodes=[]
    for i,change in enumerate(changes):
        if any(change['velocity']) or not any(change['previous']):continue
        stop=change['mono'];next_command=changes[i+1]['mono'] if i+1<len(changes) else None
        cutoff=next_command if next_command is not None else end+.000001
        samples=[s for s in snapshots if stop<=s['mono']<cutoff]
        first_low=None;confirmed=None;stable_start=None;previous_sample=None
        for sample in samples:
            if settled(sample):
                if stable_start is None or (previous_sample is not None and sample['mono']-previous_sample>.2):
                    stable_start=sample['mono']
                if first_low is None:first_low=sample['mono']
                if sample['mono']-stable_start>=.30:
                    confirmed=(stable_start,sample['mono']);break
            else:stable_start=None
            previous_sample=sample['mono']
        vx_before=change['previous'][0]
        opposite=max([max(0.,-math.copysign(1.,vx_before)*s['telemetry']['motion'].get('linear_x',0.))
                      for s in samples],default=0.) if vx_before else None
        episodes.append(dict(zero_tx_seconds=round(stop-start,6),previous_command=change['previous'],
            zero_command_window_seconds=round(cutoff-stop,6),
            next_nonzero_command_seconds=round(next_command-start,6) if next_command is not None else None,
            stable_stop_start_delay_seconds=round(confirmed[0]-stop,6) if confirmed else None,
            stable_stop_confirmed_delay_seconds=round(confirmed[1]-stop,6) if confirmed else None,
            first_below_threshold_delay_seconds=round(first_low-stop,6) if first_low else None,
            result='stable_feedback_observed' if confirmed else ('new_motion_before_stable_stop_confirmed' if next_command is not None else 'insufficient_stable_feedback'),
            peak_opposite_vx_during_zero=round(opposite,6) if opposite is not None else None,
            zero_tx_frames=sum(1 for r in tx if stop<=r['mono']<cutoff),
            feedback_samples=len(samples)))
    transport=[r for r in records(directory/'transport.jsonl') if r.get('event')=='telemetry']
    pc_events=records(directory/'pc_events.jsonl')
    offset=min((r['pc_time']-r['mono'] for r in transport),default=None)
    approximate_delays=[]
    if offset is not None:
        for event in pc_events:
            if event.get('event')!='key_up':continue
            mapped=event['pc_time']-offset-start
            following=next((e for e in episodes if 0<=e['zero_tx_seconds']-mapped<=.15),None)
            if following:approximate_delays.append(dict(key=event['key'],key_up_seconds_estimate=round(mapped,6),
                zero_tx_seconds=following['zero_tx_seconds'],delay_seconds_estimate=round(following['zero_tx_seconds']-mapped,6)))
    result=dict(available=True,session=directory.name,time_origin='first S600 telemetry mono',
        stationary_thresholds={'linear_m_s':.005,'yaw_rad_s':.02,'all_wheels_mm_s':5,
                               'continuous_seconds':.30,'maximum_snapshot_gap_seconds':.20,'maximum_feedback_age_seconds':.15},
        stop_episodes=episodes,command_changes=[dict(seconds=round(c['mono']-start,6),velocity=c['velocity']) for c in changes],
        approximate_key_up_to_zero_tx=approximate_delays,
        has_desktop_key_state_log=any(e.get('event')=='keyboard_backend' for e in pc_events),
        has_pc_command_submission_log=any(e.get('event')=='velocity_submitted' for e in pc_events),
        limitations=['Tk key_up in old logs is a processed event, not the physical release instant.',
                     'Cross-host key timing uses the minimum observed receive offset and is only approximate.',
                     'TX means the SDK returned success, not independently observed CAN-bus delivery.',
                     'Feedback can demonstrate residual or opposite speed but cannot identify firmware tuning, driver buffering or mechanical cause.',
                     'Stable stop is inferred from sampled fresh telemetry, not an independently measured chassis pose.'])
    (directory/'停车响应分析.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    tx_times=[r['mono'] for r in tx];csv_rows=[]
    for sample in snapshots:
        index=bisect.bisect_right(tx_times,sample['mono'])-1
        command=tx[index]['velocity'] if index>=0 else (0.,0.,0.)
        m=sample['telemetry'].get('motion',{});w=sample['telemetry'].get('speed',{})
        csv_rows.append(dict(seconds=sample['mono']-start,command_vx=command[0],command_vy=command[1],command_wz=command[2],
            feedback_vx=m.get('linear_x'),feedback_vy=m.get('linear_y'),feedback_wz=m.get('angular_z'),
            **{'wheel_'+k:w.get(k) for k in ('front_left','front_right','rear_left','rear_right')}))
    with (directory/'S600指令与反馈.csv').open('w',newline='') as out:
        writer=csv.DictWriter(out,fieldnames=list(csv_rows[0]));writer.writeheader();writer.writerows(csv_rows)
    return result


def plot_evidence(directory,result):
    """Zoom the two largest longitudinal rebounds during zero commands."""
    if not result.get('available'):return
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    directory=Path(directory)
    rows=list(csv.DictReader((directory/'S600指令与反馈.csv').open()))
    examples=sorted((e for e in result['stop_episodes'] if e['peak_opposite_vx_during_zero']),
                    key=lambda e:e['peak_opposite_vx_during_zero'],reverse=True)[:2]
    if not examples:return
    fig,axes=plt.subplots(len(examples),1,figsize=(10,3.5*len(examples)),squeeze=False)
    changes=result['command_changes']
    for ax,episode in zip(axes[:,0],examples):
        t=episode['zero_tx_seconds'];low=t-.8;high=t+1.5
        chosen=[r for r in rows if low<=float(r['seconds'])<=high]
        # Use exact SDK-return transition times for the command step trace.
        initial=next((c['velocity'][0] for c in reversed(changes) if c['seconds']<=low),0.)
        points=[(low,initial)]+[(c['seconds'],c['velocity'][0]) for c in changes if low<c['seconds']<=high]
        points.append((high,points[-1][1]))
        ax.step([p[0] for p in points],[p[1] for p in points],where='post',label='CAN SDK command Vx',color='black')
        ax.plot([float(r['seconds']) for r in chosen],[float(r['feedback_vx']) for r in chosen],'.-',label='Chassis Vx feedback',color='#cb4b16')
        for wheel in ('front_left','front_right','rear_left','rear_right'):
            ax.plot([float(r['seconds']) for r in chosen],[float(r['wheel_'+wheel])/1000 for r in chosen],alpha=.30,linewidth=.8)
        ax.axvline(t,color='#268bd2',linestyle='--',label='First zero command')
        ax.axhline(0,color='gray',linewidth=.5);ax.set_xlim(low,high)
        ax.set_ylabel('Velocity (m/s)');ax.set_xlabel('S600 monotonic time from first snapshot (s)')
        ax.set_title(f'Zero command at {t:.3f} s; opposite feedback peak {episode["peak_opposite_vx_during_zero"]:.3f} m/s')
        ax.legend(fontsize=8);ax.grid(alpha=.2)
    fig.suptitle(result['session']+' - command / measured feedback; thin lines: wheel speeds')
    fig.tight_layout();fig.savefig(directory/'停车与换向证据.png',dpi=160);plt.close(fig)


if __name__=='__main__':
    import sys
    path=Path(sys.argv[1]);result=analyze(path);plot_evidence(path,result)
    print(json.dumps({'available':result['available'],'stop_episodes':len(result.get('stop_episodes',[]))}))
