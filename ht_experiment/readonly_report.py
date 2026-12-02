"""Offline assessment of saved read-only captures. No hardware/network access."""
import argparse
import csv
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import statistics
from zoneinfo import ZoneInfo

TOPICS = {
    'state': ('/ht/state_info', 'ChassisState'),
    'motion': ('/ht/motion_info', 'FourWheelSteerMotion'),
    'battery': ('/ht/battery_info', 'BatteryState'),
    'bms': ('/ht/bms_info', 'Bms'),
    'speed': ('/ht/speed_info', 'FourWheelSteerSpeed'),
    'encoder': ('/ht/encoder_count_info', 'FourWheelSteerEncoder'),
    'angle': ('/ht/angle_info', 'FourWheelSteerAngle'),
    'current': ('/ht/current_info', 'FourWheelSteerCurrent'),
    'remote': ('/ht/remote_control_info', 'RemoteControl'),
    'auto_charge': ('/ht/auto_charge_info', 'AutoCharge'),
    'errors': ('/ht/experiment/motor_errors', 'std_msgs/msg/String'),
}
WHEELS = ('front_left', 'front_right', 'rear_left', 'rear_right')
KNOWN_IDS = {0x10,0x11,0x12,0x13,0x14,0x15,0x16,0x30,0x40,0x41,0x42,0x43,0x50,0x51,0x52}


def records(path, truncations=None):
    if path.exists():
        text=path.read_text();lines=text.splitlines()
        for index,line in enumerate(lines):
            if line.strip():
                try: yield json.loads(line)
                except json.JSONDecodeError:
                    if index==len(lines)-1 and not text.endswith('\n'):
                        if truncations is not None:truncations.append({'file':path.name,'line':index+1,'reason':'incomplete final JSON record ignored'})
                    else: raise


def stats(values):
    finite = [v for v in values if not isinstance(v,bool) and isinstance(v,(int,float)) and math.isfinite(v)]
    if not finite:
        result={'count': len(values), 'first': values[0] if values else None,
                'last': values[-1] if values else None,
                'changes':sum(a!=b for a,b in zip(values,values[1:]))}
        if values and all(isinstance(v,bool) for v in values):
            result.update(true_samples=sum(values),false_samples=len(values)-sum(values))
        return result
    return {'count': len(values), 'first': values[0], 'last': values[-1],
            'minimum': min(finite), 'maximum': max(finite), 'mean': statistics.fmean(finite)}


def provenance(group, field):
    unit = None
    if group == 'state':
        can_id = 0x30 if field in ('front_collision','rear_collision','lamp_enable','motor_drive_online') else 0x11
        if field == 'auto_charge_enable': return None,None
    elif group == 'bms':
        can_id = 0x52 if field == 'warning' else 0x51 if field in ('remain_capacity','maximum_temperature_value','minimum_temperature_value') else 0x50
        unit = {'voltage':'V','current':'A','soc':'%','remain_capacity':'Ah',
                'maximum_temperature_value':'degC','minimum_temperature_value':'degC'}.get(field)
    elif group == 'current': can_id,unit = (0x40 if 'steering' in field else 0x41),'A'
    elif group == 'remote': can_id = 0x15 if field.startswith('rocker') else 0x16
    elif group == 'errors': can_id = 0x42 if field.startswith('steer_') else 0x43
    else:
        can_id = {'motion':0x10,'battery':0x11,'speed':0x12,'encoder':0x12,'angle':0x13,'auto_charge':0x14}[group]
        if group == 'motion':
            unit = 'rad' if field=='steering' else 'rad/s' if field.startswith('angular') else 'm/s' if field.startswith('linear') else None
        elif group == 'battery': unit = '%' if field=='percent' else 'V'
        else: unit = {'speed':'mm/s','encoder':'count (uint32)','angle':'rad'}.get(group)
    return can_id,unit


def assess(directory):
    directory = Path(directory)
    report = json.loads((directory/'report.json').read_text())
    truncations=[]
    snapshots = [x for x in records(directory/'transport.jsonl',truncations) if x.get('event')=='telemetry']
    if not snapshots: raise ValueError('No telemetry: cannot assess a successful read-only capture')
    first,last = snapshots[0],snapshots[-1]
    duration = last['mono']-first['mono']
    ros = list(records(directory/'ros_monitor.jsonl',truncations))
    remote = list(records(directory/'remote_gateway.jsonl',truncations))
    graph_path = directory/'ros_independent_check.json'
    graph = json.loads(graph_path.read_text()) if graph_path.exists() else {}
    timezone = ZoneInfo('Asia/Shanghai')
    iso = lambda t: datetime.fromtimestamp(t,timezone).isoformat(timespec='milliseconds')

    topic_stats = {}
    for topic in sorted({row['topic'] for row in ros}):
        samples = [row for row in ros if row['topic']==topic]
        times = [row['pc_time'] for row in samples]
        gaps = [b-a for a,b in zip(times,times[1:])]
        topic_stats[topic] = {'samples':len(samples),
            'observed_hz':(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else None,
            'maximum_gap_s':max(gaps,default=None),
            'p95_gap_s':sorted(gaps)[int(.95*(len(gaps)-1))] if gaps else None,
            'independent_subscriber_samples':graph.get('topics',{}).get(topic,{}).get('count'),
            'type':graph.get('graph',{}).get(topic), 'latest':samples[-1]['data']}

    field_stats = {};field_samples = {}
    for snapshot in snapshots:
        for group,data in snapshot['telemetry'].items():
            for name,value in data.items(): field_samples.setdefault(f'{group}.{name}',[]).append(value)
    for name,values in field_samples.items(): field_stats[name] = stats(values)
    battery_rows = [];mismatches=[]
    for snapshot in snapshots:
        raw = snapshot.get('raw_frames',{});data=snapshot['telemetry']
        if not all(key in raw for key in ('011','050')): continue
        d11,d50 = (bytes.fromhex(raw[key]) for key in ('011','050'))
        summary_soc = d11[7];bms_soc = int.from_bytes(d50[6:8],'little')/10
        summary_v = int.from_bytes(d11[:2],'little')/10;bms_v = int.from_bytes(d50[2:4],'little')/10
        if (data['battery']['percent']!=summary_soc or
            abs(data['bms']['soc']-bms_soc)>1e-6 or
            abs(data['battery']['voltage']-summary_v)>1e-6 or abs(data['bms']['voltage']-bms_v)>1e-6):
            mismatches.append(snapshot['mono'])
        ages=snapshot.get('feedback_age',{})
        battery_rows.append({'pc_time_iso':iso(snapshot['pc_time']),'seconds':snapshot['mono']-first['mono'],
            'summary_soc_percent':summary_soc,'bms_soc_percent':bms_soc,'difference_percentage_points':summary_soc-bms_soc,
            'summary_voltage_V':summary_v,'bms_voltage_V':bms_v,'bms_current_A':data['bms']['current'],
            'bms_state':data['bms']['state'],'bms_warning':data['bms']['is_warning'],
            'summary_source_age_s':ages.get('17'),'bms_source_age_s':ages.get('80'),
            'raw_0x11':raw['011'],'raw_0x50':raw['050']})

    wheel_stats = {}
    for wheel in WHEELS:
        encoders=field_samples.get('encoder.'+wheel,[])
        deltas=[(b-a+2**31)%2**32-2**31 for a,b in zip(encoders,encoders[1:])]
        angles=field_samples.get('angle.'+wheel,[])
        wheel_stats[wheel] = {
            'speed_mm_s':field_stats.get('speed.'+wheel),
            'angle_degrees':stats([math.degrees(v) for v in angles]),
            'encoder_uint32':field_stats.get('encoder.'+wheel),
            'encoder_max_abs_snapshot_delta_counts':max(map(abs,deltas),default=0),
            'drive_current_A':field_stats.get('current.'+wheel),
            'steer_current_A':field_stats.get('current.'+wheel.replace('_','_steering_',1))}

    # Age is time since frame receipt on S600, not absolute CAN sampling time.
    ages = {}
    for snapshot in snapshots:
        for cid,age in snapshot.get('feedback_age',{}).items(): ages.setdefault(int(cid),[]).append(age)
    can = {}
    counts = report['remote_summary'].get('frame_counts',{})
    for cid,values in sorted(ages.items()):
        end_count=last['frame_counts'].get(str(cid),0);start_count=first['frame_counts'].get(str(cid),0)
        can[f'0x{cid:03x}'] = {'received_frames':counts.get(str(cid)),
            'observed_family_hz':(end_count-start_count)/duration if duration>0 else None,
            'maximum_age_at_snapshot_s':max(values),'decoded':cid in KNOWN_IDS}

    # Export an explicitly historical data sample with per-field provenance.
    fields = {};display_fields = {}
    for group,data in last['telemetry'].items():
        topic,type_name=TOPICS[group]
        for field,value in data.items():
            cid,unit=provenance(group,field)
            note=''
            quality='observed';display_value=value
            if group=='motion':
                mode=data.get('motion_mode')
                inactive=(field in ('linear','steering','angular') if mode==1 else field in ('linear_x','linear_y','angular_z'))
                if inactive: quality='not_applicable_in_current_mode';display_value=None
            if group=='remote' and not data.get('online',False) and field!='online':
                quality='source_offline';display_value=None
            if group=='auto_charge' and not data.get('online',False) and field!='online':
                quality='source_offline';display_value=None
            if group in ('speed','encoder','angle'):
                note='Frame age covers the CAN ID family, not this individual wheel; individual wheel freshness is not yet recorded.'
            name=f'{group}.{field}'
            source={'topic':topic,'message_type':type_name if '/' in type_name else 'robot_ros2_msgs/msg/'+type_name,
                    'ros_field_type':graph.get('topics',{}).get(topic,{}).get('fields',{}).get(field),
                    'field':field,'can_id':f'0x{cid:03x}' if cid is not None else None,'unit':unit,
                    'age_scope':'CAN ID family on S600','note':note}
            fields[name]=source
            display_fields[name]={'value':display_value,'raw_value':value,'quality':quality,
                'source_age_s':last.get('feedback_age',{}).get(str(cid)),'source':source}
    # The vendor message contains a field which its receive handler never populates.
    fields['state.auto_charge_enable']={'topic':'/ht/state_info','message_type':'robot_ros2_msgs/msg/ChassisState',
        'field':'auto_charge_enable','can_id':None,'unit':None,'age_scope':None,'note':'Unassigned vendor default; not observed.'}
    display_fields['state.auto_charge_enable']={'value':None,'raw_value':False,'quality':'unknown_vendor_default',
        'source_age_s':None,'source':fields['state.auto_charge_enable']}

    startups=[row for row in remote if row.get('event')=='startup']
    safety = {'mode_readonly':report['session'].get('enable_motion') is False,
              'startup_transmit_disabled':all(row.get('enabled') is False for row in startups) if startups else None,
              'finished_summary_available':report['remote_summary'].get('event')=='finished',
              'final_total_tx_count':report['remote_summary'].get('tx_count'),
              'can_application_tx_count':report['can_application_tx_count'],
              'remote_tx_log_records':sum(row.get('event')=='tx' for row in remote),
              'all_snapshots_disarmed':all(not s['controller']['armed'] for s in snapshots),
              'parameter_change_commands':sum(row.get('event')=='command' and row.get('command',{}).get('op')=='configure' for row in remote),
              'arm_or_velocity_commands':sum(row.get('event')=='command' and row.get('command',{}).get('op') in ('arm','velocity') for row in remote),
              'stop_button_true_samples':sum(s['telemetry'].get('state',{}).get('stop_button') is True for s in snapshots),
              'state_samples':sum('state' in s['telemetry'] for s in snapshots)}
    safety['evidence_note']='Velocity commands are not individually logged by the gateway; zero TX, read-only startup and disarmed snapshots are the transmission evidence. No chassis parameter/mode/fault-reset API was invoked.'
    limitations=[
        'ROS nodes run on PC; S600 CAN gateway streams through Wi-Fi SSH. ROS feedback is sampled at about 10 Hz, not the original CAN frame rate.',
        'ROS messages have no Header; record PC receipt time plus S600 monotonic time/frame age. Clocks are not synchronized; one-way network latency is not measured.',
        'No sequence numbers in these messages: packet loss cannot be quantified from receive intervals alone.',
        'Raw payloads retain the latest value per CAN ID/wheel at each roughly 10 Hz snapshot, not every CAN frame; frame counters count all received frames.',
        'Family-level freshness does not prove freshness of every wheel; per-wheel ages need a future collector extension.',
        'BMS values from 0x50 and temperature/capacity/warnings from 0x51/0x52 have different rates; do not assign the 0x50 freshness to all BMS fields.',
        'BMS and summary SOC differ in raw packets. The firmware calculation/calibration behind this difference requires vendor confirmation.',
        'Read-only observations verify reporting, not response to collision, emergency-stop release, motion, or charging commands.',
        'Unsigned encoder values near 2^32 are retained as defined by the vendor; counts are not distance without encoder resolution and geometry.',
        'Auto-charge-module online=false does not mean the manual battery charger is disconnected; use BMS charging state for battery information.',
        'Unknown CAN IDs are counted and their latest raw payload retained, without invented field meanings.'
    ]
    result={'session':report['session']['session'],'capture_start':iso(first['pc_time']),
        'capture_end':iso(last['pc_time']),'duration_s':duration,'snapshots':len(snapshots),
        'read_only_evidence':safety,'topic_statistics':topic_stats,'can_statistics':can,
        'truncated_final_records':truncations,
        'field_statistics':field_stats,'wheel_baseline':wheel_stats,
        'battery_decode_mismatches':mismatches,'battery_first':battery_rows[0] if battery_rows else None,
        'battery_last':battery_rows[-1] if battery_rows else None,
        'battery_SOC_difference_percentage_points':stats([r['difference_percentage_points'] for r in battery_rows]),
        'limitations':limitations}
    (directory/'read_only_report.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    (directory/'visualization_fields.json').write_text(json.dumps({'fields':fields,'limitations':limitations},ensure_ascii=False,indent=2)+'\n')
    (directory/'visualization_snapshot.json').write_text(json.dumps({'mode':'historical_snapshot_not_live',
        'capture_time':iso(last['pc_time']),'session':result['session'],'fields':display_fields},ensure_ascii=False,indent=2)+'\n')
    if battery_rows:
        with (directory/'battery_sources.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(battery_rows[0]));writer.writeheader();writer.writerows(battery_rows)
    with (directory/'topic_statistics.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['topic','samples','observed_hz','maximum_gap_s','p95_gap_s','independent_samples'])
        for topic,data in topic_stats.items():writer.writerow([topic]+[data[k] for k in ('samples','observed_hz','maximum_gap_s','p95_gap_s','independent_subscriber_samples')])
    numeric_fields=[key for key,values in field_samples.items() if isinstance(values[-1],(int,float,bool))]
    with (directory/'feedback_series.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['pc_time_iso','s600_mono','elapsed_s']+numeric_fields)
        for s in snapshots:
            writer.writerow([iso(s['pc_time']),s['mono'],s['mono']-first['mono']]+[
                s['telemetry'].get(key.split('.')[0],{}).get(key.split('.')[1]) for key in numeric_fields])

    b=result['battery_last'] or {};notes=[]
    for wheel,data in wheel_stats.items():
        a=data['angle_degrees'];e=data['encoder_uint32'];current=data['drive_current_A']
        notes.append(f"{wheel}: 轮速 {data['speed_mm_s']['minimum']}～{data['speed_mm_s']['maximum']} mm/s；角度 {a['minimum']:.2f}～{a['maximum']:.2f}°；编码器 {e['first']}→{e['last']}，最大相邻快照差 {data['encoder_max_abs_snapshot_delta_counts']} count；驱动电流 {current['minimum']:.2f}～{current['maximum']:.2f} A。")
    text=f'''HT 底盘真机只读验证报告（项目 1、2、3、4、5、10）
采集时间：{result['capture_start']} 至 {result['capture_end']}
有效快照跨度：{duration:.2f} 秒；快照数：{len(snapshots)}。

只读证据：已记录的 CAN 应用发送计数 {safety['can_application_tx_count']}；最终汇总发送计数 {safety['final_total_tx_count']}；TX 日志 {safety['remote_tx_log_records']}；所有快照未使能={safety['all_snapshots_disarmed']}；参数变更命令 {safety['parameter_change_commands']}。
正常结束汇总存在={safety['finished_summary_available']}；末尾不完整记录的恢复情况={json.dumps(truncations,ensure_ascii=False)}。缺少最终汇总时不能确认完整会话的最终发送数。
本轮使用已部署程序的只读模式，未部署/改写 S600 程序，未发送运动、模式切换、急停清除、碰撞清除、自动充电或参数设置报文。USB2CAN 使用既有 500 kbit/s 接收配置；正常 CAN 接收可能有硬件 ACK，不等于应用控制报文。

1. 充电与 BMS
最后 BMS 电量 {b.get('bms_soc_percent')}%，电压 {b.get('bms_voltage_V')} V，电流 {b.get('bms_current_A')} A，状态 {b.get('bms_state')}（0 静止/未充电，1 充电，2 放电），告警 {b.get('bms_warning')}。
温度/容量/告警字节及变化范围见 read_only_report.json 的 field_statistics；充电趋势见 battery_sources.csv 和 read_only_overview.png。

2. 双电量来源
最后底盘摘要 {b.get('summary_soc_percent')}%，BMS {b.get('bms_soc_percent')}%，相差 {b.get('difference_percentage_points',0):.1f} 个百分点。
0x11 原文：{b.get('raw_0x11')}；0x50 原文：{b.get('raw_0x50')}。
直接按厂家字段核对 {len(battery_rows)} 对快照，解码不一致 {len(mismatches)} 次。差异已存在于底盘原始报文，不是 PC 将同一个字段换算出两个结果；固件估算/标定原因尚未查明。上位机应分别标明“BMS 电量”和“底盘摘要电量”，不可平均或静默覆盖。

3. 底盘状态
急停置位 {safety['stop_button_true_samples']}/{safety['state_samples']} 个状态快照。
最后状态：{json.dumps(last['telemetry'].get('state',{}),ensure_ascii=False)}
控制模式仅显示原始枚举，未对未知枚举赋予含义。auto_charge_enable 没有实际赋值来源，显示“未知”，不能把 ROS 默认 false 显示成“确认未充电”。

4. 四轮静止基线
{chr(10).join(notes)}
速度单位按厂家 .msg 为 mm/s，角度 ROS 原值为 rad，界面可转换为度。计数按 uint32 保存，未换算距离；轮位名称沿用厂家映射，未做动作或几何校准。静止观测不验证电机/转向响应。

5. ROS 接收链路
已接收 {len(topic_stats)} 个话题。独立进程订阅结果保存在 ros_independent_check.json；统计见 topic_statistics.csv。
{chr(10).join(f"{topic}: {d['samples']} 条，{d['observed_hz']:.2f} Hz，最大间隔 {d['maximum_gap_s']:.3f} s，独立订阅 {d['independent_subscriber_samples']} 条" for topic,d in topic_stats.items() if d['observed_hz'] is not None)}
CAN 原始各 ID 频率见 can_statistics。ROS 约 10 Hz 为 PC 桥接输出频率，不代表原始 CAN 速率。原消息无 Header，当前记录 PC 接收时间、S600 单调时间及源帧年龄；无法据此断言单向网络延迟或零丢包。

10. 日志及可视化数据准备
原始日志保留 transport.jsonl、ros_monitor.jsonl、remote_gateway.jsonl、remote_summary.json。
raw_frames 是每次约 10 Hz 快照时各 CAN ID/轮位的最新报文，不是逐帧 CAN 抓包；frame_counts 统计全部接收帧。
visualization_fields.json：字段、消息类型、CAN 来源、单位及限制。
visualization_snapshot.json：带来源和质量标记的历史数据样例，绝不是实时在线状态。
feedback_series.csv：各数值字段时间序列；battery_sources.csv：逐样本双电量与原始报文。
BMS 0x50 与 0x51/0x52 的更新周期不同，未来界面按字段来源判定过期。四轮目前只有 CAN ID 家族年龄，不能保证每个轮子单独新鲜；扩展逐轮时间戳应放在后续明确授权的采集程序修改中。
遥控器/自动充电模块离线时，其附属值显示不可用；自动充电模块离线不等于手动充电器断开。
manifest_sha256.json 保存本轮原始文件哈希。没有对实机制造故障、断连或切换状态，异常退出恢复仅用已有日志离线重建验证。
'''
    (directory/'只读验证报告.txt').write_text(text,encoding='utf-8-sig')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(3,1,figsize=(11,8),sharex=True)
        ts=[r['seconds'] for r in battery_rows]
        for key,label in [('summary_soc_percent','Chassis summary SOC'),('bms_soc_percent','BMS SOC')]:
            axes[0].plot(ts,[r[key] for r in battery_rows],label=label)
        axes[0].set_ylabel('SOC (%)');axes[0].legend()
        for key,label in [('summary_voltage_V','Chassis summary'),('bms_voltage_V','BMS')]:
            axes[1].plot(ts,[r[key] for r in battery_rows],label=label)
        axes[1].set_ylabel('Voltage (V)');axes[1].legend()
        axes[2].plot(ts,[r['bms_current_A'] for r in battery_rows],label='BMS current')
        axes[2].set_ylabel('Current (A)');axes[2].set_xlabel('Elapsed time (s)')
        for ax in axes:ax.grid(alpha=.3)
        fig.suptitle('HT read-only charging feedback | '+result['session']);fig.tight_layout()
        fig.savefig(directory/'read_only_overview.png',dpi=150);plt.close(fig)
    except ImportError: pass
    originals=('session.json','runtime_manifest.json','transport.jsonl','ros_monitor.jsonl','remote_gateway.jsonl','remote_summary.json','ros_independent_check.json')
    manifest={name:hashlib.sha256((directory/name).read_bytes()).hexdigest() for name in originals if (directory/name).exists()}
    (directory/'manifest_sha256.json').write_text(json.dumps(manifest,indent=2)+'\n')
    return result


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('directory',type=Path)
    args=parser.parse_args();result=assess(args.directory)
    print(json.dumps({'report':str(args.directory/'只读验证报告.txt'),'duration':result['duration_s'],
                      'battery_last':result['battery_last'],'read_only_evidence':result['read_only_evidence']},ensure_ascii=False))
