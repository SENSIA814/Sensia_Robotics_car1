import csv
import json
import math
from pathlib import Path
from collections import Counter
from .stop_report import analyze as analyze_stop_response


def analyze_disarms(directory):
    """Use S600 gate transitions rather than 10 Hz ROS snapshots for faults."""
    directory=Path(directory)
    def records(name):
        path=directory/name
        if not path.exists():return
        with path.open() as stream:
            for line in stream:
                try:yield json.loads(line)
                except ValueError:continue
    transitions=[];rejections=Counter();gate_counts=Counter();pc_sources=Counter();pause_sources=Counter();remote_pauses=Counter();dropped=Counter();handovers=[]
    previously_armed=False;origin=None;nonzero=0;mode_changes=[];previous_mode=None;turn_events=[];turn_pauses=[]
    for item in records('remote_gateway.jsonl'):
        if origin is None:origin=item['mono']
        event=item.get('event');elapsed=round(item['mono']-origin,4)
        if event=='gate':
            ctl=item['state'];gate_counts[ctl['reason']]+=1
            if previously_armed and not ctl['armed']:
                transitions.append(dict(seconds=elapsed,reason=ctl['reason'],
                                        last_disarm=ctl.get('last_disarm')))
            previously_armed=ctl['armed']
        elif event=='rejected':rejections[item['detail']]+=1
        elif event=='dropped':dropped[item['dropped']]+=1
        elif event=='pause':
            remote_pauses[item['detail']['reason']]+=1
            if item['detail'].get('turn'):turn_pauses.append(dict(seconds=elapsed,detail=item['detail']))
        elif event=='turn_coordination':
            turn_events.append(dict(seconds=elapsed,turn=item['turn'],target=item['target'],output=item['output']))
        elif event=='control_handover':handovers.append(item['transition'])
        elif event=='tx' and any(item['velocity']):nonzero+=1
        elif event=='snapshot':
            data=item['snapshot'].get('telemetry',{})
            mode=(data.get('state',{}).get('control_mode'),data.get('motion',{}).get('motion_mode'))
            if mode!=previous_mode:
                mode_changes.append(dict(seconds=elapsed,control_mode=mode[0],motion_mode=mode[1]))
                previous_mode=mode
    for item in records('pc_events.jsonl'):
        if item.get('event')=='stop_requested':pc_sources[item.get('source','unknown')]+=1
        if item.get('event')=='pause_requested':pause_sources[item.get('source','unknown')]+=1
    max_gap=0.;previous=None;gaps=[]
    for item in records('transport.jsonl'):
        if item.get('event')!='telemetry':continue
        if previous:
            gap=item['pc_time']-previous['pc_time'];max_gap=max(gap,max_gap)
            if gap>.20 and previous['controller'].get('armed'):
                gaps.append(dict(s600_seconds=round(item['mono']-origin,4) if origin is not None else None,
                                 pc_receive_gap_seconds=round(gap,4),
                                 s600_snapshot_gap_seconds=round(item['mono']-previous['mono'],4)))
        previous=item
    return dict(source='remote_gateway.jsonl' if origin is not None else 'unavailable',
                armed_to_disarmed_transitions=transitions,
                disarm_reason_counts=dict(Counter(t['reason'] for t in transitions)),
                gate_reason_transition_counts=dict(gate_counts),command_rejection_counts=dict(rejections),
                pc_stop_source_counts=dict(pc_sources),pc_pause_source_counts=dict(pause_sources),logged_nonzero_can_tx=nonzero,
                remote_pause_counts=dict(remote_pauses),dropped_command_counts=dict(dropped),accepted_control_handovers=handovers,
                control_and_motion_mode_changes=mode_changes,maximum_PC_receive_gap_seconds=max_gap,
                receive_gaps_over_200ms_while_armed=gaps,
                turn_coordination_events=turn_events,turn_coordination_pauses=turn_pauses,
                limitation='Old logs do not distinguish button, focus, or PC timeout stops. Same-loop rejected arms may not appear as a gate transition. Receive gaps do not identify network versus host scheduling delay.')


def generate(directory):
    directory=Path(directory)
    metadata=json.loads((directory/'session.json').read_text())
    rows=[];counts={};latest={};flags={};bms_flags={};parameter_changes=[];last_limits=None
    last_topic_time={};max_topic_gap={};gate_reasons={}
    minimum_voltage=None;maximum_current=0.;max_feedback_linear=0.;max_feedback_yaw=0.
    max_command_linear=0.;max_command_yaw=0.;tx_count=0;first_time=None
    monitor=directory/'ros_monitor.jsonl'
    for line in monitor.read_text().splitlines() if monitor.exists() else []:
        try:item=json.loads(line)
        except ValueError:continue
        t=item['pc_time'];first_time=t if first_time is None else first_time
        topic=item['topic'];data=item['data'];counts[topic]=counts.get(topic,0)+1;latest[topic]=data
        if topic in last_topic_time:max_topic_gap[topic]=max(max_topic_gap.get(topic,0),t-last_topic_time[topic])
        last_topic_time[topic]=t
        if topic=='/ht/experiment/status':
            ctl=data['controller'];cmd=ctl['output'];tx_count=max(tx_count,data['tx_count'])
            reason=ctl.get('reason','unknown');gate_reasons[reason]=gate_reasons.get(reason,0)+1
            max_command_linear=max(max_command_linear,math.hypot(cmd[0],cmd[1]))
            max_command_yaw=max(max_command_yaw,abs(cmd[2]))
            if ctl['limits']!=last_limits:
                parameter_changes.append({'seconds':round(t-first_time,3),'limits':ctl['limits']});last_limits=ctl['limits']
        if topic=='/ht/state_info':
            for key in ('stop_button','remote_control_stop','software_stop','front_collision','rear_collision','motor_drive_error','motor_encoder_error'):
                if data.get(key):flags[key]=flags.get(key,0)+1
        if topic=='/ht/bms_info':
            for key,active in (('bms_warning',data.get('is_warning')),('bms_offline',data.get('is_offline')),
                               ('battery_empty',data.get('soc',0)<=0),('battery_charging',data.get('state')==1)):
                if active:bms_flags[key]=bms_flags.get(key,0)+1
        if topic=='/ht/current_info':maximum_current=max(maximum_current,*[abs(v) for v in data.values()])
        if topic=='/ht/battery_info' and data.get('voltage',0)>0:
            minimum_voltage=data['voltage'] if minimum_voltage is None else min(minimum_voltage,data['voltage'])
        if topic=='/ht/motion_info':
            vx=data['linear_x'] if data['motion_mode']==1 else data['linear']
            vy=data['linear_y'] if data['motion_mode']==1 else 0.
            wz=data['angular_z'] if data['motion_mode']==1 else data['angular']
            max_feedback_linear=max(max_feedback_linear,math.hypot(vx,vy));max_feedback_yaw=max(max_feedback_yaw,abs(wz))
            status=latest.get('/ht/experiment/status',{}).get('controller',{})
            cmd=status.get('output',(0.,0.,0.))
            target=status.get('target',cmd)
            rows.append(dict(seconds=t-first_time,command_vx=cmd[0],command_vy=cmd[1],command_wz=cmd[2],
                             target_vx=target[0],target_vy=target[1],target_wz=target[2],
                             feedback_vx=vx,feedback_vy=vy,feedback_wz=wz,
                             voltage=latest.get('/ht/battery_info',{}).get('voltage',''),
                             gate_reason=status.get('reason','')))
    remote=directory/'remote_summary.json'
    remote_summary=json.loads(remote.read_text()) if remote.exists() else {}
    tx_count=max(tx_count,remote_summary.get('tx_count',0))
    required=('/ht/state_info','/ht/motion_info','/ht/current_info','/ht/speed_info','/ht/angle_info','/ht/bms_info')
    missing_topics=[topic for topic in required if not counts.get(topic)]
    communication_passed=(not missing_topics and tx_count==0 and metadata.get('gateway_exit_code',0)==0
                          and remote_summary.get('event')=='finished'
                          and remote_summary.get('tx_count')==0) if metadata.get('preflight') else None
    state=latest.get('/ht/state_info',{});bms=latest.get('/ht/bms_info',{})
    bms_policy=latest.get('/ht/experiment/status',{}).get('controller',{}).get('bms_warning_policy',{})
    blockers=['missing_topic:'+topic for topic in missing_topics]
    blockers.extend(key for key in ('stop_button','remote_control_stop','software_stop','front_collision',
                    'rear_collision','motor_drive_error','motor_encoder_error') if state.get(key))
    if state and not state.get('motor_drive_online'):blockers.append('motor_drive_offline')
    if bms:
        if bms.get('is_offline'):blockers.append('bms_offline')
        if bms.get('is_warning') and not bms_policy.get('applied'):blockers.append('bms_warning')
        if bms.get('state')==1:blockers.append('battery_charging')
        if bms.get('soc',0)<=0:blockers.append('battery_empty')
    if any(latest.get('/ht/experiment/motor_errors',{}).values()):blockers.append('motor_error_code')
    gate_reason=latest.get('/ht/experiment/status',{}).get('controller',{}).get('safety_reason')
    if gate_reason and gate_reason not in blockers:blockers.append(gate_reason)
    # A saved report cannot establish current readiness or confirm physical conditions.
    readiness='blocked_by_observed_telemetry' if blockers else 'requires_fresh_feedback_and_operator_confirmation'
    disarms=analyze_disarms(directory)
    stop_response=analyze_stop_response(directory)
    result=dict(session=metadata,ros_topic_counts=counts,can_application_tx_count=tx_count,
                communication_preflight_passed=communication_passed,
                motion_readiness_assessment=readiness,last_observed_motion_blockers=blockers,
                max_command_linear_mps=max_command_linear,max_command_yaw_radps=max_command_yaw,
                max_feedback_linear_mps=max_feedback_linear,max_feedback_yaw_radps=max_feedback_yaw,
                minimum_battery_voltage=minimum_voltage,maximum_observed_motor_current_A=maximum_current,
                asserted_state_sample_counts=flags,asserted_bms_sample_counts=bms_flags,parameter_history=parameter_changes,
                maximum_ROS_receive_gap_seconds=max_topic_gap,gate_reason_sample_counts=gate_reasons,
                latest_messages=latest,remote_summary=remote_summary,disarm_analysis=disarms,
                stop_response_analysis=stop_response,
                bms_warning_policy=bms_policy,
                velocity_response=latest.get('/ht/experiment/status',{}).get('controller',{}).get('velocity_response','not_recorded'),
                velocity_ramp=latest.get('/ht/experiment/status',{}).get('controller',{}).get('velocity_ramp',{}),
                motion_physical_outcome='Requires operator observation; telemetry is recorded, not a visual measurement',
                known_limitations=['state.auto_charge_enable is an unobserved vendor default',
                                  'No URDF or verified chassis geometry provided',
                                  'Stopping is a zero velocity request, not a replacement for the physical emergency stop'])
    (directory/'report.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    (directory/'使能中断分析.json').write_text(json.dumps(disarms,ensure_ascii=False,indent=2)+'\n')
    turn_analysis=dict(stages=disarms['turn_coordination_events'],pauses=disarms['turn_coordination_pauses'],
                       confirmed_starts=sum(e['turn']['phase']=='running' for e in disarms['turn_coordination_events']),
                       limitation='Feedback-gated low-speed onset, not an official steering-ready acknowledgement or proof of physical comfort.')
    (directory/'转向协调记录.json').write_text(json.dumps(turn_analysis,ensure_ascii=False,indent=2)+'\n')
    if rows:
        with (directory/'motion.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    text=f'''HT 底盘实验日志报告
实验编号：{metadata['session']}
运行方式：{'真机控制许可已开启（仍需人工使能）' if metadata['enable_motion'] else '只读预检，控制发送禁用'}
连接：S600 USB2CAN/CAN1，500 kbit/s → Wi-Fi SSH → PC ROS2。

预检结论：
零发送通信预检：{'通过' if communication_passed else '未通过' if communication_passed is False else '本轮不是只读预检'}。
运动条件：{'反馈中存在阻止使能的状态' if blockers else '仍需最新反馈与现场人员确认，历史报告不能作为运动许可'}。
最近反馈中的阻止使能原因：{json.dumps(blockers,ensure_ascii=False)}
最近 BMS 电压：{bms.get('voltage','未收到')} V；电量：{bms.get('soc','未收到')} %；告警：{bms.get('is_warning','未收到')}；离线：{bms.get('is_offline','未收到')}。
最近 BMS 电流：{bms.get('current','未收到')} A；状态：{bms.get('state','未收到')}（0 未充电，1 充电，2 放电）。
BMS 原始告警字节：{json.dumps(bms.get('warning',[]))}。各位的具体含义需厂家协议确认，不能仅凭本记录断定电池损坏。
本轮最终 BMS 例外策略：{json.dumps(bms_policy,ensure_ascii=False)}。
默认 BMS 告警仍阻止使能。用户可明确开启仅指定原始位的低速试验例外；applied=true 表示本轮软件允许该告警位，不代表电池告警解除或厂家已确认安全。原始告警、异常样本计数始终保留。
BMS 离线、充电中、空电量和其他故障仍阻止使能，通信通过不能代替运动前的现场确认。

ROS 实际订阅统计：
{json.dumps(counts,ensure_ascii=False,indent=2)}

CAN 应用报文发送计数：{tx_count}
记录到的最大指令线速度：{max_command_linear:.4f} m/s
记录到的最大指令角速度：{max_command_yaw:.4f} rad/s
最大反馈线速度：{max_feedback_linear:.4f} m/s
最大反馈角速度：{max_feedback_yaw:.4f} rad/s
最低已报告电池电压：{minimum_voltage} V
最大已报告电机电流绝对值：{maximum_current:.2f} A
状态标志置位样本计数：{json.dumps(flags,ensure_ascii=False)}
BMS 异常样本计数：{json.dumps(bms_flags,ensure_ascii=False)}
控制门控状态样本计数：{json.dumps(gate_reasons,ensure_ascii=False)}
S600 实际撤销使能事件计数：{json.dumps(disarms['disarm_reason_counts'],ensure_ascii=False)}
PC 停止请求来源计数：{json.dumps(disarms['pc_stop_source_counts'],ensure_ascii=False)}
PC 保留使能的暂停来源计数：{json.dumps(disarms['pc_pause_source_counts'],ensure_ascii=False)}
S600 保留使能的暂停计数：{json.dumps(disarms['remote_pause_counts'],ensure_ascii=False)}
原地转向低速起转确认次数：{turn_analysis['confirmed_starts']}；协调暂停次数：{len(turn_analysis['pauses'])}（详见 转向协调记录.json；旧版未记录时为零）。
S600 丢弃的过期指令计数：{json.dumps(disarms['dropped_command_counts'],ensure_ascii=False)}
指令拒绝原因计数：{json.dumps(disarms['command_rejection_counts'],ensure_ascii=False)}
最大 ROS 接收间隔（秒）：{json.dumps(max_topic_gap,ensure_ascii=False)}

实际参数历史：
{json.dumps(parameter_changes,ensure_ascii=False,indent=2)}

解读：
只读预检不能验证发送和真机运动。启用控制后，驱动发送成功也不等于已确认车辆按预期运动，需结合反馈与现场观察。
当前版本固定为空格离合：持续按住空格和方向键运行，松开空格或全部方向键请求零速度并保留使能；无定时点动限制。短按按键自行控制短时运动。
本轮记录的速度响应策略：{result['velocity_response']}。最终曲线状态：{json.dumps(result['velocity_ramp'],ensure_ascii=False)}。
当 smooth_motion=true 时，最新按键目标经过有明确截止时间的分段 S 曲线；普通松键立即改变目标为零，平移输出在 ramp_down_time 内降零，新版转向独立使用 yaw_ramp_down_time，重复零目标不会延长减速。反向先将指令减至零再提速；松键取消待执行的反向目标。进入参数页、失焦、Esc、断线、超时或故障会立即请求零速度，不等待曲线。实际车辆可能继续制动或回摆，不能把命令归零时间当作车辆停稳时间。
含 turn_coordinator 的新版程序在进入原地转向时先确认停稳，再以最多 0.10 rad/s 低速准备；四轮角度稳定且连续确认同向低速起转后，从当前低速按 yaw_ramp_up_time 提速。等待超时、轮角缺失或运行中明显改变会立即请求停车并保持使能，需松开空格再按；不会按固定延时直接放行。关闭 S 曲线开关仍保留原地转向准备及提速协调。此判断依据反馈，不是厂家就绪位，也不保证物理轮角正确；历史轮次行为以参数、版本与对应日志为准。
当前版本把 750 ms 往返令牌寿命与 250 ms 接收指令期限分开：遥测稍晚不等于失能。PC 遥测超过 500 ms、S600 超过 250 ms 收不到指令或收到过期指令时，停车并保留使能；恢复后必须松开空格再按，旧缓存不能解除暂停。
窗口失焦、修改参数及非预期控制模式变化也只暂停；已成功发送第一条运动报文后 500 ms 内、FTFD 反馈下的原始模式 0→2 作为本机 CAN 接管反馈记录，不额外打断。其他模式变化仍停车等待松键。
Esc/停止按钮/取消现场确认/结束程序主动撤销使能；底盘状态或 BMS 反馈超过 500 ms、急停或硬件故障仍撤销使能。SSH 会话完全结束后不会自动重连或续跑。
指定 BMS 低速试验只允许 0x52 第 0 字节为 11/01/10，其他 7 字节为零；详情须在 1.5 秒内更新（0x52 实测约 1 Hz）。告警总标志为真但详情为零、出现其他位或详情缺失/过期仍停车；充电、空电量、BMS 离线和放电 MOS 关闭也不能放行。例外模式横移禁用；速度以本轮参数历史和回传策略为准，与底盘实际制动距离并非同一指标。
本轮记录的参数可调范围：{json.dumps(bms_policy.get('parameter_bounds','旧版日志未记录'),ensure_ascii=False)}。
历史轮次以 parameter_history 和对应 runtime_manifest 为准；含 pulse_seconds 的旧轮次仍可能有定时点动限制，不能按新版本行为解读。
这些是软件逻辑阈值；USB SDK 阻塞、设备故障或进程被强制终止时，不能替代底盘的物理急停或已验证的底盘固件超时保护。
auto_charge_enable 在厂家状态映射中未赋值，false 为默认值；充电模块信息请查看 /ht/auto_charge_info。
未发现 URDF/Xacro/网格模型，未发布虚构的 TF 或基于未知尺寸的里程计。

文件：ros_monitor.jsonl 是 ROS 订阅日志；transport.jsonl 是网络接收日志；remote_gateway.jsonl 是取回的 S600 网关日志；pc_events.jsonl 记录按键、停止来源，新版另记桌面按键核对结果与 PC 速度提交记录；pc_manifest.json 标识 PC 端程序版本；使能中断分析.json 汇总撤销使能与链路间隔。
转向协调记录.json 汇总准备、起转确认和暂停。新版 last_disarm.trigger 在反馈超速时保存触发当刻的 motion、门限、目标及输出，避免把之后的峰值当作触发帧。
停车响应分析.json 依据 S600 同一时钟区分零指令和实际速度反馈，期间再次运动的片段不算停车超时；软减速时间发生在实际 CAN 指令降到零之前，应结合 velocity_target 和 tx.target/velocity 查看，不能混作底盘制动延迟。S600指令与反馈.csv 使用 SDK 发送时间对齐反馈。motion.csv 和 motion.png 分列目标、曲线后输出及反馈，使用 PC 收包时间，不能代替前者判断延迟。SDK 成功返回不等于独立总线分析仪确认送达，桌面按键状态也不等于物理按键电气测量。
异常退出后可重新运行：python3 -m ht_experiment.report '{directory}'
'''
    (directory/'实验报告.txt').write_text(text,encoding='utf-8-sig')
    if rows:
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True)
            ts=[r['seconds'] for r in rows]
            for axis,command,feedback,label in [(axes[0],'command_vx','feedback_vx','Velocity X (m/s)'),(axes[1],'command_wz','feedback_wz','Yaw rate (rad/s)')]:
                target=command.replace('command_','target_')
                axis.plot(ts,[r[target] for r in rows],label='target',linestyle=':',alpha=.7)
                axis.plot(ts,[r[command] for r in rows],label='CAN command');axis.plot(ts,[r[feedback] for r in rows],label='feedback',alpha=.8)
                axis.set_ylabel(label);axis.legend();axis.grid(alpha=.3)
            axes[1].set_xlabel('PC receive time (s)');fig.tight_layout();fig.savefig(directory/'motion.png',dpi=150);plt.close(fig)
        except Exception as error:(directory/'plot_error.txt').write_text(str(error))
    return result


if __name__=='__main__':
    import sys
    generate(sys.argv[1])
