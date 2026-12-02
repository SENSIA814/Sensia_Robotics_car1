"""Hidden Tk regression checks. Fake desktop key state + DemoClient, never CAN."""
from pathlib import Path
from dataclasses import replace
import json
import sys
import tempfile
import time
from types import SimpleNamespace
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from ht_experiment.console import Panel
from ht_experiment.demo import DemoClient, DemoParameters


class FakeKeyState:
    name='TEST_ONLY_KEY_STATE'
    def __init__(self):self.held=set();self.error=None;self.closed=False
    def pressed(self):
        if self.error:raise RuntimeError(self.error)
        return set(self.held)
    def close(self):self.closed=True


def main():
    with tempfile.TemporaryDirectory(prefix='ht_keyboard_ui_') as temp, \
         patch('subprocess.Popen',side_effect=AssertionError('No child processes in UI check')), \
         patch('socket.socket',side_effect=AssertionError('No networking in UI check')):
        client=DemoClient(Path(temp));state=FakeKeyState()
        # This suite checks raw key handling in the explicit direct mode.
        # check_smooth_panel.py validates the default curved output separately.
        client.initial_limits=replace(client.initial_limits,smooth_motion=False)
        client.gate.limits=client.initial_limits;client.tick()
        panel=Panel(client,DemoParameters(client),True,Path(temp),key_state=state)
        panel.root.withdraw();panel.root.update()
        def press(key,actual=True):
            if actual:state.held.add(key.lower())
            return panel.press(SimpleNamespace(keysym=key))
        def release(key,actual=True):
            if actual:state.held.discard(key.lower())
            return panel.release(SimpleNamespace(keysym=key))
        def poll():
            panel.next_key_poll=0.;panel.poll_keyboard();client.tick()
        def step():
            client.tick();panel.tick();client.tick()
        try:
            with patch.object(panel.root,'focus_get',return_value=panel.root), \
                 patch.object(panel.root,'focus_displayof',return_value=panel.root), \
                 patch.object(panel.messagebox,'showerror') as errors:
                step();assert str(panel.arm_button['state'])=='disabled'
                panel.ready.set(True);step();assert str(panel.arm_button['state'])=='normal'
                panel.arm();step()
                press('space');press('w');press('a');step()
                assert client.gate.output==(.05,0.,.1)
                # Autorepeat's artificial release must not pause a held key.
                for _ in range(20):
                    release('space',actual=False);press('space',actual=False);poll()
                    assert client.gate.output==(.05,0.,.1)
                # Real release emits zero immediately; no debounce timer or UI tick.
                release('space')
                assert client.gate.output==(0.,0.,0.) and client.gate.armed
                press('space');step();assert client.gate.output==(.05,0.,.1)
                # Lose BOTH Tk release notifications. Poll must clear both axes.
                state.held.difference_update(('w','a'));poll()
                assert client.gate.output==(0.,0.,0.) and panel.keys=={'space'}
                # Process a queued obsolete keypress: desktop is already up.
                press('w',actual=False);poll()
                assert 'w' not in panel.keys and client.gate.output==(0.,0.,0.)
                # W -> S while Tk's W release is lost: no old forward command.
                press('w');step();assert client.gate.output[0]==.05
                state.held.discard('w');press('s');step()
                assert client.gate.output==(-.05,0.,0.) and 'w' not in panel.keys
                # Lose Space release: independent state polling still stops.
                state.held.discard('space');poll()
                assert client.gate.output==(0.,0.,0.) and client.gate.armed
                state.held.clear();poll()
                # Merely observing physically held keys never starts motion.
                state.held.update(('space','w'));poll()
                assert client.gate.output==(0.,0.,0.)
                press('space',False);press('w',False);step();assert client.gate.output[0]==.05
                # State backend fails closed, preserves enable and requires clutch reset.
                state.error='test unavailable';poll()
                assert client.gate.output==(0.,0.,0.) and client.gate.armed
                state.error=None;press('space',False);step()
                assert client.gate.output==(0.,0.,0.) and panel.clutch_release_required
                state.held.clear();poll();press('space');press('w');step()
                assert client.gate.output[0]==.05 and client.gate.armed
                press('Escape');assert not client.gate.armed
                # Enabling while Space is already held must not accept repeats
                # as a fresh clutch engagement.
                state.held.update(('space','w'));step();panel.arm();step()
                press('space',False);press('w',False);step()
                assert client.gate.armed and client.gate.output==(0.,0.,0.)
                release('space');press('space');step();assert client.gate.output[0]==.05
                panel.stop('test_rearm');step()
                state.held.clear();step();panel.arm();step()
                panel.open_parameters();panel.root.update()
                assert panel.notebook.select()==str(panel.parameter_page)
                assert client.gate.armed and client.gate.output==(0.,0.,0.)
                panel.read_parameters();assert float(panel.params['max_linear'].get())==.05
                panel.params['max_linear'].set('0.06');panel.apply()
                assert client.gate.limits.max_linear==.06 and client.gate.armed
                step();assert '已生效' in panel.parameter_status.get()
                press('space');press('w');poll();assert not panel.keys
                assert set(panel.params)=={'max_linear','max_yaw','ramp_up_time','ramp_down_time','yaw_ramp_up_time','yaw_ramp_down_time'}
                panel.default_parameters();assert float(panel.params['max_linear'].get())==.05
                assert client.gate.limits.max_linear==.06
                panel.read_parameters();assert float(panel.params['max_linear'].get())==.06
                assert float(panel.param_widgets['max_linear']['from'])==.05
                assert float(panel.param_widgets['max_linear']['to'])==.50
                assert float(panel.param_widgets['max_yaw']['from'])==.10
                assert float(panel.param_widgets['max_yaw']['to'])==1.00
                panel.params['max_linear'].set('0.50');panel.params['max_yaw'].set('1.00')
                panel.apply();step()
                assert client.gate.limits.max_linear==.50 and client.gate.limits.max_yaw==1.00
                assert '1.000' in panel.parameter_status.get()
                panel.params['max_linear'].set('.06');panel.params['max_yaw'].set('.10')
                panel.apply();step()
                panel.notebook.select(panel.driving);panel.root.update()
                # Holding Space across a parameter pause must not auto-resume.
                press('space',False);poll();assert client.gate.output==(0.,0.,0.)
                state.held.clear();poll();press('space');press('w');step()
                assert client.gate.output[0]==.06
                panel.params['max_linear'].set('999');panel.apply()
                assert client.gate.armed and client.gate.output==(0.,0.,0.) and errors.call_count==1
                state.held.clear();poll();press('space');press('w');step()
                assert client.gate.output[0]==.06
            with patch.object(panel.root,'focus_displayof',return_value=None):
                panel.check_focus();poll()
                assert client.gate.armed and client.gate.output==(0.,0.,0.)
            with patch.object(panel.root,'focus_get',return_value=panel.root), \
                 patch.object(panel.root,'focus_displayof',return_value=panel.root):
                press('space',False);press('w',False);step()
                assert client.gate.output==(0.,0.,0.) and panel.clutch_release_required
                # Space released outside the window: no Tk event, still recovers safely.
                state.held.clear();poll();assert not panel.clutch_release_required
                press('space');press('w');step();assert client.gate.output[0]==.06
                panel.ready.set(False);panel.readiness_changed();assert not client.gate.armed
                state.held.clear();step()
                client.latest['telemetry']['bms']['state']=1
                client.latest['controller']['safety_reason']='battery_charging'
                panel.tick();assert str(panel.arm_button['state'])=='disabled'
                assert '正在充电' in panel.blockers.get()
                assert panel.arm_button.bindtags()[0]==panel.key_tag
                assert panel.ready_button.bindtags()[0]==panel.key_tag
                with patch.object(panel.root,'focus_get',return_value=panel.arm_button):
                    assert press('space')=='break'
                # Real UI route: opt into the exact warning bits, keep the alarm
                # visible, and automatically fill conservative request values.
                state.held.clear();client.simulated_bms_warning=[0x11,0,0,0,0,0,0,0]
                panel.ready.set(True);step();assert str(panel.arm_button['state'])=='disabled'
                panel.open_parameters();panel.root.update()
                panel.params['max_linear'].set('.5');panel.params['max_yaw'].set('1.0');panel.lateral.set(True)
                panel.bms_test.set(True);panel.bms_test_changed()
                assert float(panel.params['max_linear'].get())==.5 and float(panel.params['max_yaw'].get())==1.
                assert float(panel.param_widgets['max_linear']['from'])==.05
                assert float(panel.param_widgets['max_linear']['to'])==.5
                assert float(panel.param_widgets['max_yaw']['to'])==1.
                assert not panel.lateral.get()
                panel.apply();step()
                assert client.gate.limits.bms_warning_test and not client.gate.armed
                assert client.latest['telemetry']['bms']['is_warning']
                assert '告警仍在' in panel.blockers.get() and '例外生效' in panel.blockers.get()
                assert str(panel.arm_button['state'])=='normal'
                panel.notebook.select(panel.driving);panel.root.update();panel.arm();step()
                press('space');press('w');press('a');step();assert client.gate.output==(.5,0.,1.)
                release('space');assert client.gate.output==(0.,0.,0.) and client.gate.armed
                release('a');press('space');step();assert client.gate.output[0]==.5
                release('w');assert client.gate.output==(0.,0.,0.) and client.gate.armed
                panel.open_parameters();panel.root.update();panel.default_parameters()
                assert panel.bms_test.get() and client.gate.limits.bms_warning_test
                panel.apply();step()
                assert client.gate.limits.max_linear==.05 and client.gate.limits.max_yaw==.1
                assert client.gate.armed and client.gate.limits.bms_warning_test
                client.simulated_bms_warning[0]|=0x20;step()
                assert not client.gate.armed and client.gate.output==(0.,0.,0.)
                assert str(panel.arm_button['state'])=='disabled'
                assert '范围外' in panel.blockers.get()
            result={'kind':'HIDDEN_TK_WITH_INJECTED_KEY_STATE_DEMO_ONLY',
                'velocity_mode':'explicit_direct_mode_key_handling_regression',
                'lost_direction_release_stops_on_poll':True,'lost_space_release_stops_on_poll':True,
                'obsolete_queued_press_cannot_restart':True,'reversal_prunes_old_forward_key':True,
                'autorepeat_does_not_stop_held_key':True,'release_has_no_debounce_timer':True,
                'polling_alone_never_starts_motion':True,'key_state_failure_pauses_and_requires_fresh_clutch':True,
                'arming_with_space_held_requires_new_clutch':True,
                'focus_loss_pauses_without_disarming':True,'held_space_cannot_resume_after_focus_loss':True,
                'parameter_page_and_acknowledgement':True,'readiness_and_escape_disarm':True,
                'BMS_test_toggle_caps_and_alarm_visibility':True,'BMS_other_bit_blocks_in_UI':True,
                'operator_range_applied_in_normal_and_BMS_modes':True,'default_speed_preserves_BMS_option':True,
                'maximum_speed_release_to_zero':True,
                'CAN_TX':0,'physical_keyboard_and_vehicle_stop_not_validated':True}
            (Path(__file__).resolve().parents[1]/'experiments').mkdir(exist_ok=True)
            (Path(__file__).resolve().parents[1]/'experiments/松键检测面板验证.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
            print(json.dumps(result,ensure_ascii=False))
        finally:
            panel.close();client.close()
            assert state.closed


if __name__=='__main__':main()
