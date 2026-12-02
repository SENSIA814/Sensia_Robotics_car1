import argparse
import hashlib
from datetime import datetime
import json
import math
import os
from pathlib import Path
import subprocess
import time
import uuid
from zoneinfo import ZoneInfo

from types import SimpleNamespace

from .client import ChassisClient
from .control import Limits, Controller
from .report import generate
from .keyboard import velocity_from_keys, reason_text
from .key_state import X11KeyState, MOTION_KEYS


class Panel:
    KEY_POLL_SECONDS=.02

    @staticmethod
    def scrollable_page(parent,tk,ttk):
        page=ttk.Frame(parent)
        canvas=tk.Canvas(page,height=420,highlightthickness=0)
        scrollbar=ttk.Scrollbar(page,orient='vertical',command=canvas.yview)
        scrollbar.pack(side='right',fill='y');canvas.pack(side='left',fill='both',expand=True)
        canvas.configure(yscrollcommand=scrollbar.set)
        body=ttk.Frame(canvas);window=canvas.create_window((0,0),window=body,anchor='nw')
        body.bind('<Configure>',lambda e:canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>',lambda e:canvas.itemconfigure(window,width=e.width))
        return page,body,canvas

    def __init__(self,client,bridge,enabled,directory,*,key_state=None):
        import tkinter as tk
        from tkinter import ttk,messagebox
        self.tk=tk;self.ttk=ttk;self.messagebox=messagebox
        self.client=client;self.bridge=bridge;self.closed=False;self.enable_motion=enabled
        self.simulated=getattr(client,'simulated',False)
        mode='离线按键演练 · 不连接 S600' if self.simulated else '真机控制 · 启动未使能' if enabled else '只读监测 · 不能运动'
        self.root=tk.Tk();self.root.title('HT 底盘控制台 — '+mode)
        width=min(1040,self.root.winfo_screenwidth()-80)
        height=min(1100,self.root.winfo_screenheight()-120)
        self.root.geometry(f'{width}x{height}');self.root.minsize(min(980,width),min(940,height));self.keys=set()
        self.key_state=key_state;self.input_error=None;self.next_key_poll=0.
        if enabled and self.key_state is None:
            try:
                if self.root.tk.call('tk','windowingsystem')!='x11':
                    raise RuntimeError('当前桌面未提供已验证的按键状态读取接口')
                self.key_state=X11KeyState()
            except Exception as error:self.input_error=str(error)
        self.client.record_event('keyboard_backend',backend=getattr(self.key_state,'name','unavailable'),
                                 error=self.input_error,poll_seconds=self.KEY_POLL_SECONDS)
        self.clutch_release_required=False
        self.status=tk.StringVar(value='等待 S600 实时反馈…');self.detail=tk.StringVar()
        self.actual=tk.StringVar();self.ready=tk.BooleanVar(value=False)
        self.command_view=tk.StringVar();self.wheel_view=tk.StringVar();self.blockers=tk.StringVar()
        self.parameter_status=tk.StringVar(value='填写参数后点击“应用参数”，以下方回传值为准。')
        self.pending_parameters=None;self.parameters_requested_at=0.
        ttk.Label(self.root,text=mode,font=('',17)).pack(pady=10)
        if self.simulated:ttk.Label(self.root,text='仅演练键盘与保护逻辑；显示模拟数据，不模拟真实底盘动力学。',foreground='#a03020').pack()
        self.notebook=ttk.Notebook(self.root);self.notebook.pack(fill='both',expand=True,padx=12,pady=6)
        driving_page,driving,driving_canvas=self.scrollable_page(self.notebook,tk,ttk)
        feedback_page,feedback,feedback_canvas=self.scrollable_page(self.notebook,tk,ttk)
        self.driving=driving_page;self.parameter_page=ttk.Frame(self.notebook)
        self.notebook.add(driving_page,text='键盘控制');self.notebook.add(self.parameter_page,text='运动参数')
        self.notebook.add(feedback_page,text='底盘信息反馈')
        self.scroll_canvases={str(driving_page):driving_canvas,str(feedback_page):feedback_canvas}
        ttk.Label(driving,text='离线键盘操作演练' if self.simulated else 'HT 底盘键盘控制与 ROS 监测',font=('',15)).pack(pady=8)
        ttk.Label(driving,text='英文输入法：按住空格 + W/S 前后，空格 + A/D 转向；Q/E 横移默认关闭。').pack()
        ttk.Label(driving,text='空格离合：按住平滑起步，松开短时减速；Esc 立即请求零速度并失能。').pack(pady=5)
        ready_text='仅演练：确认模拟使能（不代表现场已经准备就绪）' if self.simulated else '已断开充电器、确认 CAN/FTFD 模式及空旷场地，能随时操作物理急停'
        self.ready_button=ttk.Checkbutton(driving,text=ready_text,
            variable=self.ready,command=self.readiness_changed)
        self.ready_button.pack(pady=8)
        if not enabled:self.ready_button.configure(state='disabled')
        buttons=ttk.Frame(driving);buttons.pack()
        self.arm_button=ttk.Button(buttons,text='模拟使能（不连接底盘）' if self.simulated else '使能（不立即运动）',command=self.arm,state='disabled')
        self.arm_button.pack(side='left',padx=8)
        ttk.Button(buttons,text='停止并撤销使能 [Esc]',command=self.stop).pack(side='left',padx=8)
        ttk.Button(buttons,text='结束并生成报告',command=self.close).pack(side='left',padx=8)
        ttk.Button(driving,text='调整运动参数 →',command=self.open_parameters).pack(pady=8)
        ttk.Label(driving,textvariable=self.status,font=('',13),wraplength=840).pack(pady=10)
        ttk.Label(driving,textvariable=self.blockers,wraplength=840,foreground='#a03020').pack()
        ttk.Label(driving,textvariable=self.command_view,wraplength=840,font=('monospace',11)).pack(pady=8)
        ttk.Label(feedback,textvariable=self.detail,justify='left',font=('monospace',11)).pack(pady=12)
        ttk.Label(feedback,textvariable=self.wheel_view,justify='left',font=('monospace',11)).pack(pady=12)
        ttk.Label(feedback,text='轮速单位 mm/s，轮角显示为度；电量来源分别标注。数值过期时不能作为当前状态。',wraplength=840).pack()
        scroll_frame=ttk.Frame(self.parameter_page);scroll_frame.pack(fill='both',expand=True)
        self.parameter_canvas=tk.Canvas(scroll_frame,height=360,highlightthickness=0)
        self.scroll_canvases[str(self.parameter_page)]=self.parameter_canvas
        scrollbar=ttk.Scrollbar(scroll_frame,orient='vertical',command=self.parameter_canvas.yview)
        scrollbar.pack(side='right',fill='y');self.parameter_canvas.pack(side='left',fill='both',expand=True)
        self.parameter_canvas.configure(yscrollcommand=scrollbar.set)
        param_body=ttk.Frame(self.parameter_canvas)
        content_id=self.parameter_canvas.create_window((0,0),window=param_body,anchor='nw')
        param_body.bind('<Configure>',lambda e:self.parameter_canvas.configure(scrollregion=self.parameter_canvas.bbox('all')))
        self.parameter_canvas.bind('<Configure>',lambda e:self.parameter_canvas.itemconfigure(content_id,width=e.width))
        ttk.Label(param_body,text='运动参数',font=('',17)).pack(pady=10)
        ttk.Label(param_body,text='S 曲线只跟随最新按键目标；长按不会超过设定速度，不排队旧动作。\n原地转向先低速摆轮，轮角稳定且确认起转后提速；直行与转向时间独立。\n进入本页先请求立即停车，停稳后调整；应用参数保留使能，返回后松开空格再按。',justify='center',wraplength=820).pack(pady=8)
        frame=ttk.LabelFrame(param_body,text='待应用参数（可滚动）');frame.pack(fill='x',padx=20,pady=8)
        labels={'max_linear':'前进 / 后退速度（m/s）',
                'max_yaw':'转向角速度（rad/s）',
                'ramp_up_time':'直行起步 / 提速时间（秒）',
                'ramp_down_time':'直行减速 / 松键停车时间（秒）',
                'yaw_ramp_up_time':'转向提速时间（秒，低速确认后）',
                'yaw_ramp_down_time':'转向减速 / 松键停车时间（秒）'}
        self.params={}
        self.param_widgets={}
        self.param_range_labels={}
        initial_limits=getattr(client,'initial_limits',Limits())
        for i,(name,label) in enumerate(labels.items()):
            low,high=initial_limits.parameter_bounds()[name]
            ttk.Label(frame,text=label).grid(row=i,column=0,padx=15,pady=9,sticky='w')
            var=tk.StringVar(value=str(getattr(initial_limits,name)));self.params[name]=var
            widget=ttk.Spinbox(frame,textvariable=var,from_=low,to=high,increment=.05 if name.endswith('_time') else .001,width=14)
            widget.grid(row=i,column=1,padx=10,pady=9);self.param_widgets[name]=widget
            range_label=ttk.Label(frame,text=f'{low:g} ～ {high:g}')
            range_label.grid(row=i,column=2,padx=15,sticky='w');self.param_range_labels[name]=range_label
        self.turn=tk.BooleanVar(value=True);self.lateral=tk.BooleanVar(value=False)
        self.smooth=tk.BooleanVar(value=initial_limits.smooth_motion)
        self.bms_test=tk.BooleanVar(value=getattr(client,'initial_limits',Limits()).bms_warning_test)
        r=len(labels)
        ttk.Checkbutton(frame,text='允许 A/D 转向',variable=self.turn).grid(row=r,column=0,pady=8)
        ttk.Checkbutton(frame,text='允许 Q/E 横移（最多 0.05 m/s）',variable=self.lateral).grid(row=r,column=1,columnspan=2)
        ttk.Checkbutton(frame,text='启用 S 曲线（普通松键平滑停车；急停 / 故障 / 断线立即请求零速度）',
                        variable=self.smooth).grid(row=r+1,column=0,columnspan=3,padx=15,pady=8,sticky='w')
        self.bms_test_button=ttk.Checkbutton(frame,text='本轮允许指定 BMS 告警，仅用于低速试验',
            variable=self.bms_test,command=self.bms_test_changed)
        self.bms_test_button.grid(row=r+2,column=0,columnspan=3,padx=15,pady=8,sticky='w')
        ttk.Label(frame,text='仅原始码 11/01/10，其余七字节须为零；含义仍待厂家确认。\n默认 0.05 m/s、0.10 rad/s；本轮可调上限 0.50 m/s、1.00 rad/s，例外模式关闭横移。',
            wraplength=780).grid(row=r+3,column=0,columnspan=3,padx=15,sticky='w')
        ttk.Label(frame,text='原地转向准备上限 0.10 rad/s；不会因等待到时自动提速。\n关闭 S 曲线开关后，原地转向准备和提速协调仍保留。',
            wraplength=780).grid(row=r+4,column=0,columnspan=3,padx=15,pady=8,sticky='w')
        actions=ttk.Frame(self.parameter_page);actions.pack(pady=8)
        self.apply_button=ttk.Button(actions,text='应用参数',command=self.apply)
        self.apply_button.grid(row=0,column=0,padx=12)
        ttk.Button(actions,text='读取当前生效值',command=self.read_parameters).grid(row=0,column=1,padx=12)
        ttk.Button(actions,text='填入默认数值',command=self.default_parameters).grid(row=0,column=2,padx=12)
        if not enabled:
            for widget in frame.winfo_children()+actions.winfo_children():
                if isinstance(widget,(ttk.Entry,ttk.Spinbox,ttk.Checkbutton,ttk.Button)):widget.configure(state='disabled')
        ttk.Label(self.parameter_page,textvariable=self.parameter_status,wraplength=820).pack(pady=8)
        ttk.Label(self.parameter_page,textvariable=self.actual,wraplength=820,font=('',12)).pack(pady=12)
        ttk.Button(self.parameter_page,text='返回键盘控制',command=lambda:self.notebook.select(self.driving)).pack(pady=10)
        ttk.Label(driving,textvariable=self.actual,wraplength=840).pack()
        ttk.Label(self.root,text='日志目录：'+str(directory),wraplength=810).pack(pady=10)
        footer='当前演练不连接 S600、不加载 USB2CAN 库、不发布 ROS 话题。' if self.simulated else '首次发出 FTFD 指令时可能发生转向摆轮。软件停止不替代物理急停。'
        ttk.Label(self.root,text=footer,foreground='#a03020').pack()
        # TButton/TCheckbutton consume Space before toplevel bindings, invoke
        # their command, and block Tk for 100 ms. Intercept motion keys FIRST.
        self.key_tag='HTMotionKeys'+str(id(self))
        self.root.bind_class(self.key_tag,'<KeyPress>',self.press)
        self.root.bind_class(self.key_tag,'<KeyRelease>',self.release)
        for event in ('<MouseWheel>','<Button-4>','<Button-5>'):
            self.root.bind_class(self.key_tag,event,self.scroll_parameters)
        def install_keys(widget):
            widget.bindtags((self.key_tag,)+widget.bindtags())
            for child in widget.winfo_children():install_keys(child)
        install_keys(self.root)
        self.root.bind('<FocusOut>',lambda e:self.root.after_idle(self.check_focus))
        self.notebook.bind('<<NotebookTabChanged>>',self.tab_changed)
        self.root.protocol('WM_DELETE_WINDOW',self.close)

    def tab_changed(self,event=None):
        if self.notebook.select()==str(self.parameter_page):self.pause('parameter_page')

    def open_parameters(self):
        self.notebook.select(self.parameter_page)

    def scroll_parameters(self,event):
        canvas=self.scroll_canvases.get(self.notebook.select())
        if canvas is None:return
        number=getattr(event,'num',None);delta=getattr(event,'delta',0)
        units=-1 if number==4 else 1 if number==5 else -1 if delta>0 else 1 if delta<0 else 0
        canvas.yview_scroll(units,'units')
        return 'break'

    def refresh_parameter_bounds(self):
        for name,(low,high) in Limits(bms_warning_test=self.bms_test.get()).parameter_bounds().items():
            self.param_widgets[name].configure(from_=low,to=high)
            self.param_range_labels[name].configure(text=f'{low:g} ～ {high:g}')

    def bms_test_changed(self):
        if self.bms_test.get():
            for name,(low,high) in Limits().parameter_bounds().items():
                try:value=float(self.params[name].get())
                except ValueError:value=getattr(Limits(),name)
                if not math.isfinite(value):value=getattr(Limits(),name)
                self.params[name].set(str(max(low,min(value,high))))
            self.lateral.set(False)
        self.refresh_parameter_bounds()
        self.parameter_status.set('试验例外选项尚未提交，请点击“应用参数”。关闭例外后恢复普通 BMS 告警拦截。')

    def read_parameters(self):
        limits=self.client.latest.get('controller',{}).get('limits')
        if not limits:
            self.parameter_status.set('尚未收到生效参数，请等待反馈。');return
        for name,var in self.params.items():var.set(str(limits[name]))
        self.turn.set(limits['allow_turn']);self.lateral.set(limits['allow_lateral'])
        self.bms_test.set(limits.get('bms_warning_test',False))
        self.smooth.set(limits.get('smooth_motion',True))
        self.refresh_parameter_bounds()
        self.parameter_status.set('已填入最近收到的生效值；编辑后点击“应用参数”。')

    def default_parameters(self):
        limits=Limits()
        for name,var in self.params.items():var.set(str(getattr(limits,name)))
        self.refresh_parameter_bounds()
        self.parameter_status.set('已填入默认速度与曲线时间，所有开关保持当前选择；点击“应用参数”后生效。')

    def refresh_keys(self,pressed_key=None):
        """Only a focused press may add a key; polling may always remove it.

        This prevents lost releases and queued old presses from renewing a
        motion command forever. Polling never starts motion by itself.
        """
        if not self.enable_motion:return
        try:
            if self.key_state is None:raise RuntimeError(self.input_error or '键盘状态读取不可用')
            held=set(self.key_state.pressed()) & MOTION_KEYS
            self.input_error=None
        except Exception as error:
            changed=self.input_error!=str(error)
            self.input_error=str(error)
            if changed:self.client.record_event('keyboard_state_error',detail=self.input_error)
            if self.client.motion_intent and not self.clutch_release_required:self.pause('keyboard_state_unavailable')
            else:self.clear_keys()
            return
        for key in sorted(self.keys-held):
            self.keys.discard(key)
            self.client.record_event('key_up',key=key,source='desktop_key_state')
        if 'space' not in held:self.clutch_release_required=False
        focus=self.root.focus_displayof()
        allowed=(focus is not None and not isinstance(focus,(self.tk.Entry,self.ttk.Entry,self.ttk.Spinbox))
                 and self.notebook.select()!=str(self.parameter_page))
        if not allowed:
            if self.client.motion_intent and self.keys:
                self.pause('keyboard_focus_not_control')
            else:self.clear_keys()
            if 'space' in held:self.clutch_release_required=True
            return
        if pressed_key in held and pressed_key not in self.keys:
            if pressed_key=='space' and self.clutch_release_required:return
            self.keys.add(pressed_key)
            self.client.record_event('key_down',key=pressed_key,source='focused_press_verified_by_key_state')

    def send_keyboard_intent(self,pressed_key=None):
        self.refresh_keys(pressed_key)
        limits=self.client.latest.get('controller',{}).get('limits',vars(Limits()))
        values=velocity_from_keys(self.keys,limits)
        try:self.client.set_velocity(*values[:3],deadman=values[3])
        except Exception as error:
            self.status.set(str(error));self.clear_keys();self.clutch_release_required=True
        return values

    def poll_keyboard(self):
        now=time.monotonic()
        if now<self.next_key_poll:return
        self.next_key_poll=now+self.KEY_POLL_SECONDS
        self.send_keyboard_intent()

    def readiness_changed(self):
        if not self.ready.get():self.stop('readiness_unchecked')

    def clear_keys(self):
        if self.keys:self.client.record_event('keys_cleared',keys=sorted(self.keys))
        self.keys.clear()

    def arm(self):
        if self.client.motion_intent or self.client.latest.get('controller',{}).get('armed'):return
        self.clear_keys()
        self.clutch_release_required=True
        self.arm_button.configure(state='disabled')
        try:
            if not self.enable_motion:raise ValueError('当前是只读模式。')
            self.refresh_keys()
            if self.input_error or self.key_state is None:raise ValueError('无法核对按键状态，不能使能：'+str(self.input_error))
            if not self.ready.get():raise ValueError('请先确认现场与控制模式。')
            self.client.arm(operator_confirmed=True);self.root.focus_set()
        except Exception as error:self.messagebox.showerror('暂不能使能',str(error))

    def stop(self,source='stop_button'):self.clear_keys();self.client.stop(source=source)

    def pause(self,source):
        self.clear_keys()
        if not self.client.motion_intent:return
        self.clutch_release_required=True
        try:self.client.pause(source=source)
        except Exception as error:self.status.set(str(error))

    def press(self,event):
        key=event.keysym.lower()
        if key=='escape':self.stop('escape');return 'break'
        if isinstance(self.root.focus_get(),(self.tk.Entry,self.ttk.Entry,self.ttk.Spinbox)):return
        if self.notebook.select()==str(self.parameter_page):
            return 'break' if key in MOTION_KEYS else None
        if key in MOTION_KEYS:
            self.client.record_event('keyboard_event',action='press',key=key,
                desktop_event_time_ms=getattr(event,'time',None),keycode=getattr(event,'keycode',None))
            self.send_keyboard_intent(pressed_key=key)
            return 'break'

    def release(self,event):
        key=event.keysym.lower()
        if key not in MOTION_KEYS:return
        self.client.record_event('keyboard_event',action='release',key=key,
            desktop_event_time_ms=getattr(event,'time',None),keycode=getattr(event,'keycode',None))
        # Real release: zero TARGET now; S600 performs the bounded soft stop.
        # Auto-repeat still reports held, so no artificial release timer is used.
        self.send_keyboard_intent()
        return 'break'

    def check_focus(self):
        focus=self.root.focus_displayof()
        if focus is None or isinstance(focus,(self.tk.Entry,self.ttk.Entry,self.ttk.Spinbox)):
            if self.client.motion_intent and not self.clutch_release_required:
                self.pause('window_focus_lost' if focus is None else 'parameter_edit')
            else:self.clear_keys()

    def apply(self):
        try:
            if not self.enable_motion:raise ValueError('只读模式不能修改控制参数。')
            values={k:float(v.get()) for k,v in self.params.items()}
            values.update(allow_turn=self.turn.get(),allow_lateral=self.lateral.get(),bms_warning_test=self.bms_test.get(),smooth_motion=self.smooth.get())
            self.pause('parameter_apply');Limits().updated(values);self.clear_keys()
            if self.simulated:
                parameters = [SimpleNamespace(name=name, value=value) for name, value in values.items()]
            else:
                from rclpy.parameter import Parameter
                parameters = [Parameter(name, value=value) for name, value in values.items()]
            result = self.bridge.set_parameters_atomically(parameters)
            if not result.successful:raise ValueError(result.reason)
            self.pending_parameters=values;self.parameters_requested_at=time.monotonic()
            self.parameter_status.set('已提交，等待 S600 回传确认…' if not self.simulated else '已提交，等待模拟控制器确认…')
        except Exception as error:
            self.pending_parameters=None
            self.pause('invalid_parameter');self.parameter_status.set('参数未应用：'+str(error))
            self.messagebox.showerror('参数未应用',str(error))

    def tick(self):
        item=self.client.latest;ctl=item.get('controller',{});data=item.get('telemetry',{})
        age=time.monotonic()-self.client.last_rx
        if age>Controller.PC_FEEDBACK_GRACE:
            if self.client.motion_intent and not self.clutch_release_required:self.pause('pc_telemetry_delayed')
            self.status.set('遥测暂缓：已请求停车并保留使能，恢复后松开空格再按。')
        else:
            self.status.set(('已使能' if ctl.get('armed') else '未使能')+' | '+reason_text(ctl.get('reason')))
            if ctl.get('armed') and self.clutch_release_required:
                self.status.set('已使能，键盘已暂停：请在此窗口内松开空格后再按下，无需重新使能。')
        if not ctl.get('armed'):self.clear_keys()
        can_arm=self.enable_motion and not self.input_error and self.key_state is not None and self.ready.get() and age<=Controller.PC_FEEDBACK_GRACE and not self.client.motion_intent and not ctl.get('armed') and bool(item) and ctl.get('safety_reason') is None
        self.arm_button.configure(state='normal' if can_arm else 'disabled')
        lim=ctl.get('limits',vars(Limits()))
        vx,vy,wz,deadman=self.send_keyboard_intent()
        if self.pending_parameters:
            if age<=Controller.PC_FEEDBACK_GRACE and all(lim.get(k)==v for k,v in self.pending_parameters.items()):
                self.parameter_status.set(f"参数已生效：速度 {lim['max_linear']:.3f} m/s，转向 {lim['max_yaw']:.3f} rad/s；直行起 / 停 {lim.get('ramp_up_time',0):.2f} / {lim.get('ramp_down_time',0):.2f} 秒，转向起 / 停 {lim.get('yaw_ramp_up_time',0):.2f} / {lim.get('yaw_ramp_down_time',0):.2f} 秒。返回键盘页，松开空格再按即可控制。")
                self.pending_parameters=None
            elif time.monotonic()-self.parameters_requested_at>2:
                self.parameter_status.set('尚未确认生效，请查看回传值或重试；当前保持停车。')
        state=data.get('state',{});battery=data.get('battery',{});motion=data.get('motion',{});bms=data.get('bms',{})
        reasons=[ctl['safety_reason']] if ctl.get('safety_reason') else []
        if bms.get('state')==1:reasons.append('battery_charging')
        policy=ctl.get('bms_warning_policy',{})
        if bms.get('is_warning') and not policy.get('applied'):reasons.append('bms_warning')
        if bms.get('is_offline'):reasons.append('bms_offline')
        if 'soc' in bms and bms['soc']<=0:reasons.append('battery_empty')
        notices=[reason_text(reason) for reason in dict.fromkeys(reasons)]
        if policy.get('configured'):
            code=' '.join(f'{v:02X}' for v in bms.get('warning',[])) or '尚未收到'
            notices.append(('BMS 告警仍在，指定告警低速例外生效' if policy.get('applied') else '已开启指定告警低速试验，仍需满足全部保护条件')+
                           '；告警码 '+code+'；可调上限 0.50 m/s / 1.00 rad/s，横移关闭')
        if self.input_error:notices.append('键盘状态不可用，已禁止运动：'+self.input_error)
        if ctl.get('last_disarm'):
            last=ctl['last_disarm'];notices.append('上次撤销使能：'+reason_text(last['reason'])+(' / '+last['source'] if last.get('source') else ''))
        self.blockers.set(' | '.join(notices) or ('请先勾选现场确认' if not self.ready.get() and self.enable_motion else ''))
        output=ctl.get('output',(0.,0.,0.))
        ramp=ctl.get('velocity_ramp',{})
        phase_names={'idle':'零速','steady':'匀速','accel':'提速','decel':'减速','reverse_brake':'换向先减速','reverse_accel':'反向提速'}
        curve_view=('曲线阶段：平移 '+phase_names.get(ramp.get('linear',{}).get('phase'),'未知')+
                    ' / 转向 '+phase_names.get(ramp.get('yaw',{}).get('phase'),'未知')+
                    f"；松键减速剩余 {ramp.get('normal_stop_remaining_seconds',0):.2f} 秒") if ramp.get('enabled') else 'S 曲线关闭；原地转向仍使用准备及提速协调'
        turn=ctl.get('turn_coordinator',{})
        turn_names={'idle':'未进行原地转向','waiting_stop':'等待停稳','aligning':'低速摆轮 / 确认起转','running':'已确认起转，按曲线跟随目标'}
        turn_view='转向协调：'+turn_names.get(turn.get('phase'),'等待回传')
        if turn.get('phase')=='aligning':
            evidence=turn.get('evidence',{})
            turn_view+=f"；稳定轮 {sum(evidence.get('stable_wheels',{}).values())}/4，低速起转{'已确认' if evidence.get('low_speed_turn_confirmed') else '待确认'}"
        self.command_view.set(f"按键：{' + '.join(sorted(self.keys)) or '无'}\n"
            f"按键目标 Vx={vx:.3f} / Vy={vy:.3f} m/s，Wz={wz:.3f} rad/s\n"
            f"{'模拟输出' if self.simulated else 'S600 曲线后指令'} Vx={output[0]:.3f} / Vy={output[1]:.3f}，Wz={output[2]:.3f}\n"+
            curve_view+'\n'+turn_view+'\n'+
            f"{'模拟' if self.simulated else '底盘'}反馈 Vx={motion.get('linear_x','?')} / Vy={motion.get('linear_y','?')}，Wz={motion.get('angular_z','?')}（接收距今 {min(age,99):.2f}s）")
        feedback_vx=motion.get('linear_x','?') if motion.get('motion_mode')==1 else motion.get('linear','?')
        feedback_wz=motion.get('angular_z','?') if motion.get('motion_mode')==1 else motion.get('angular','?')
        self.detail.set(f"急停={state.get('stop_button','?')}  电机在线={state.get('motor_drive_online','?')}  遥控在线={state.get('remote_control_online','?')}\n"
             f"驱动错误={state.get('motor_drive_error','?')}  编码器错误={state.get('motor_encoder_error','?')}  碰撞={state.get('front_collision','?')}/{state.get('rear_collision','?')}\n"
             f"底盘摘要：电压={battery.get('voltage','?')} V  电量={battery.get('percent','?')} %\n"
             f"BMS告警={bms.get('is_warning','?')}  BMS离线={bms.get('is_offline','?')}  BMS电量={bms.get('soc','?')} %\n"
             f"BMS告警原始字节={' '.join(f'{v:02X}' for v in bms.get('warning',[])) or '尚未收到'}\n"
             f"BMS：{ {0:'未充电/静止',1:'正在充电',2:'放电'}.get(bms.get('state'),'未知')}  电压={bms.get('voltage','?')} V  电流={bms.get('current','?')} A\n"
             f"BMS温度={bms.get('minimum_temperature_value','?')}～{bms.get('maximum_temperature_value','?')} ℃  控制模式原值={state.get('control_mode','?')}  运动模式={motion.get('motion_mode','?')}\n"
             f"反馈 Vx={feedback_vx}  Vy={motion.get('linear_y','?')}  Wz={feedback_wz}\n"
             f"CAN发送计数={item.get('tx_count',0)}  数据年龄={min(age,99):.2f}s")
        overspeed=ctl.get('feedback_overspeed_limits',{})
        self.actual.set(('模拟回传值' if self.simulated else 'S600 最近回传的生效值')+
            f"：线速度 {lim['max_linear']} m/s，角速度 {lim['max_yaw']} rad/s；"+
            (f"直行起 / 停 {lim.get('ramp_up_time',0):.2f} / {lim.get('ramp_down_time',0):.2f} 秒，转向起 / 停 {lim.get('yaw_ramp_up_time',0):.2f} / {lim.get('yaw_ramp_down_time',0):.2f} 秒" if lim.get('smooth_motion') else '直接给定；原地转向仍协调')+
            f"；转向{'开' if lim['allow_turn'] else '关'}，横移{'开' if lim['allow_lateral'] else '关'}；"+
            f"BMS指定告警试验例外{'开' if lim.get('bms_warning_test') else '关'}"+
            (f"；反馈超速停车阈值 {overspeed['linear']:.3f} m/s / {overspeed['yaw']:.3f} rad/s" if overspeed else ''))
        wheel_lines=['四轮反馈（历史零点/几何未校准）']
        for wheel,label in (('front_left','前左'),('front_right','前右'),('rear_left','后左'),('rear_right','后右')):
            angle=data.get('angle',{}).get(wheel)
            angle_text=f'{math.degrees(angle):.2f}°' if angle is not None else '未知'
            wheel_lines.append(f"{label}：速度 {data.get('speed',{}).get(wheel,'未知')} mm/s，角度 {angle_text}，电流 {data.get('current',{}).get(wheel,'未知')} A\n"
                               f"      编码器 {data.get('encoder',{}).get(wheel,'未知')}")
        self.wheel_view.set('\n'.join(wheel_lines))

    def close(self):
        if self.closed:return
        self.stop('panel_close');self.closed=True
        if self.key_state is not None:self.key_state.close()
        self.root.destroy()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--demo',action='store_true',help='离线按键演练，不连接 S600/CAN，不发布 ROS 话题')
    parser.add_argument('--enable-motion',action='store_true')
    parser.add_argument('--preflight',action='store_true')
    parser.add_argument('--bms-11-low-speed',action='store_true',help='本轮仅允许已记录的 BMS 告警位，限制低速；不自动使能')
    parser.add_argument('--seconds',type=int,default=600)
    args=parser.parse_args()
    if args.demo and (args.preflight or args.enable_motion):parser.error('Demo cannot be combined with hardware modes')
    if args.preflight and args.enable_motion:parser.error('Preflight never enables motion')
    if args.bms_11_low_speed and not (args.enable_motion or args.demo):
        parser.error('BMS 试验例外仅适用于 drive 或 demo，不能用于只读模式')
    if not 2<=args.seconds<=900:parser.error('seconds must be 2..900')
    session=datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]
    directory=Path(__file__).resolve().parents[1]/('experiments/demo_runs' if args.demo else 'experiments/runs')/session;directory.mkdir(parents=True)
    metadata=dict(session=session,enable_motion=args.enable_motion,preflight=args.preflight,seconds=args.seconds,
                  kind='SIMULATION_NO_HARDWARE' if args.demo else 'HARDWARE',bms_11_low_speed_requested=args.bms_11_low_speed)
    (directory/'session.json').write_text(json.dumps(metadata,indent=2)+'\n')
    (directory/'pc_manifest.json').write_text(json.dumps({name:hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
        for name in ('console.py','key_state.py','keyboard.py','client.py')},indent=2)+'\n')
    (directory.parent/'LATEST').write_text(str(directory)+'\n')
    print('RUN_DIRECTORY='+str(directory),flush=True)
    if args.demo:
        from .demo import DemoClient, DemoParameters
        client=DemoClient(directory,bms_warning_test=args.bms_11_low_speed);panel=None;began=time.monotonic();next_render=began
        try:
            panel=Panel(client,DemoParameters(client),True,directory)
            while not panel.closed and time.monotonic()-began<args.seconds:
                panel.root.update()
                if panel.closed:break
                client.tick();panel.poll_keyboard()
                if time.monotonic()>=next_render:panel.tick();next_render=time.monotonic()+.1
                time.sleep(.01)
        except KeyboardInterrupt:pass
        finally:
            if panel and not panel.closed:panel.close()
            client.close()
            print('离线演练结束；未连接 S600、CAN 或启动 ROS 节点。报告：'+str(directory/'demo_report.json'),flush=True)
        return 0
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from .ros_support import Bridge, Monitor
    os.environ.setdefault('ROS_LOG_DIR',str(directory/'ros_logs'))
    client=ChassisClient(session,directory,args.enable_motion,args.seconds,bms_warning_test=args.bms_11_low_speed)
    rclpy.init();bridge=Bridge(client);monitor=Monitor(directory)
    executor=SingleThreadedExecutor();executor.add_node(bridge);executor.add_node(monitor)
    panel=None;began=time.monotonic();next_render=began
    try:
        if not args.preflight:panel=Panel(client,bridge,args.enable_motion,directory)
        while time.monotonic()-began<args.seconds+3:
            if panel and panel.closed:break
            if panel:
                panel.root.update()
                if panel.closed:break
                panel.poll_keyboard()
            for item in client.drain():
                if item.get('event')=='telemetry':bridge.publish_snapshot(item)
                elif item.get('event') in ('error','rejected','dropped'):print(json.dumps(item,ensure_ascii=False),flush=True)
            for _ in range(25):executor.spin_once(timeout_sec=0)
            if panel and time.monotonic()>=next_render:
                panel.tick();next_render=time.monotonic()+.1
            if client.process.poll() is not None:break
            time.sleep(.01)
    except KeyboardInterrupt:pass
    finally:
        if panel and not panel.closed:panel.close()
        client.close()
        metadata['gateway_exit_code']=client.process.returncode
        (directory/'session.json').write_text(json.dumps(metadata,indent=2)+'\n')
        for _ in range(30):executor.spin_once(timeout_sec=.002)
        executor.remove_node(monitor);executor.remove_node(bridge);monitor.close();bridge.destroy_node();executor.shutdown();rclpy.shutdown()
        for remote_name,local_name in [('gateway.jsonl','remote_gateway.jsonl'),('summary.json','remote_summary.json')]:
            try:
                result=subprocess.run(['scp','-o','ControlPath=~/.ssh/ht-car1-%C','-o','BatchMode=yes','-o','ConnectTimeout=5',
                    f'{client.ssh_target}:sensia-car1/experiment_logs/{session}/{remote_name}',str(directory/local_name)],capture_output=True,text=True,timeout=15)
                if result.returncode:(directory/'remote_copy_error.txt').write_text(result.stderr)
            except Exception as error:(directory/'remote_copy_error.txt').write_text(str(error))
        result=generate(directory)
        print(json.dumps({'report':str(directory/'实验报告.txt'),'ROS_topics':result['ros_topic_counts'],
                          'CAN_TX':result['can_application_tx_count'],
                          'communication_preflight_passed':result['communication_preflight_passed'],
                          'motion_readiness':result['motion_readiness_assessment'],
                          'motion_blockers':result['last_observed_motion_blockers']},ensure_ascii=False),flush=True)
    if args.preflight:
        return 0 if result['communication_preflight_passed'] else 2
    return 0 if client.process.returncode==0 else 1


if __name__=='__main__':raise SystemExit(main())
