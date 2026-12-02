"""Default S-curve UI checks with a fake clock/key state, no hardware/network."""
from pathlib import Path
import json
import math
import sys
import tempfile
import time
from types import SimpleNamespace
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from ht_experiment.console import Panel
from ht_experiment.demo import DemoClient,DemoParameters
from check_keyboard_panel import FakeKeyState


def main():
    now=[time.monotonic()]
    with tempfile.TemporaryDirectory(prefix='ht_curve_ui_') as temp, \
         patch('subprocess.Popen',side_effect=AssertionError('No processes')), \
         patch('socket.socket',side_effect=AssertionError('No networking')):
        client=DemoClient(Path(temp),clock=lambda:now[0],bms_warning_test=True)
        state=FakeKeyState();panel=Panel(client,DemoParameters(client),True,Path(temp),key_state=state)
        panel.root.withdraw();panel.root.update()
        def step():
            now[0]+=.02;client.tick();panel.next_key_poll=0.;panel.poll_keyboard();panel.tick();client.tick()
        def pump(n):
            values=[]
            for _ in range(n):step();values.append(client.gate.output)
            return values
        def press(key):
            state.held.add(key);panel.press(SimpleNamespace(keysym=key))
        def release(key):
            state.held.discard(key);panel.release(SimpleNamespace(keysym=key))
        try:
            with patch.object(panel.root,'focus_get',return_value=panel.root), \
                 patch.object(panel.root,'focus_displayof',return_value=panel.root), \
                 patch.object(panel.messagebox,'showerror') as errors:
                assert panel.smooth.get()
                assert float(panel.params['ramp_up_time'].get())==.8
                assert float(panel.params['ramp_down_time'].get())==.4
                assert float(panel.params['yaw_ramp_up_time'].get())==1.2
                assert float(panel.params['yaw_ramp_down_time'].get())==.4
                panel.ready.set(True);step()
                panel.open_parameters();panel.root.update()
                panel.params['max_linear'].set('.5');panel.params['max_yaw'].set('1.0')
                panel.apply();step();assert '已生效' in panel.parameter_status.get()
                panel.notebook.select(panel.driving);panel.root.update();panel.arm();step()
                press('space');press('w');press('a');values=pump(65)
                assert client.gate.output==(.5,0.,1.) and client.gate.armed
                assert 0<values[0][0]<values[-1][0]
                # Missing Tk key-up: polling sends a zero target promptly,
                # followed by the bounded curve, rather than latching old input.
                state.held.discard('w');panel.next_key_poll=0.;panel.poll_keyboard()
                assert client.gate.target==(0.,0.,1.)
                assert client.gate.output[0]>.0
                assert client.gate.ramp_snapshot(now[0])['linear']['segment_remaining_seconds']<=.4+1e-8
                pump(22)
                assert client.gate.output==(0.,0.,0.) and client.gate.armed
                assert client.gate.turn.phase=='waiting_stop'
                pump(15);assert client.gate.turn.phase=='aligning'
                assert '低速摆轮' in panel.command_view.get()
                pump(80);assert client.gate.output==(0.,0.,1.) and client.gate.armed
                assert client.gate.turn.phase=='running'
                # Space release smooths the remaining axis without losing enable.
                release('space');assert client.gate.target==(0.,0.,0.)
                step();assert '松键减速剩余' in panel.command_view.get()
                pump(22);assert client.gate.output==(0.,0.,0.) and client.gate.armed
                release('a');press('space');press('w');pump(45)
                assert client.gate.output==(.5,0.,0.)
                # Escape bypasses the curve in the very same input callback.
                panel.press(SimpleNamespace(keysym='Escape'))
                assert client.gate.output==(0.,0.,0.) and not client.gate.armed
                state.held.clear();step();panel.arm();press('space');press('w');pump(45)
                assert client.gate.output[0]==.5
                with patch.object(panel.root,'focus_displayof',return_value=None):panel.check_focus()
                assert client.gate.output==(0.,0.,0.) and client.gate.armed
                assert panel.clutch_release_required
                panel.open_parameters();panel.root.update();panel.default_parameters();panel.apply();step()
                assert client.gate.limits.smooth_motion and client.gate.limits.bms_warning_test
                assert client.gate.limits.max_linear==.05 and client.gate.limits.ramp_down_time==.4
                assert errors.call_count==0
                panel.root.update_idletasks()
                assert panel.root.winfo_reqheight()<=1100
                proof={'kind':'HIDDEN_TK_S_CURVE_FAKE_CLOCK_AND_KEYS_NO_HARDWARE',
                    'default_curve_enabled':True,'parameter_apply_and_round_trip':True,
                    'lost_key_release_changes_target_then_completes_deceleration':True,
                    'arc_to_pure_turn_brakes_then_coordinates':True,
                    'turn_stage_visible':True,'independent_yaw_parameters':True,
                    'space_soft_stop_retains_enable':True,'escape_and_focus_loss_bypass_curve':True,
                    'default_values_preserve_BMS_option':True,'CAN_TX':0,
                    'panel_requested_height':panel.root.winfo_reqheight(),
                    'motion_page_requested_height':panel.parameter_page.winfo_reqheight()}
                (Path(__file__).resolve().parents[1]/'experiments').mkdir(exist_ok=True)
                (Path(__file__).resolve().parents[1]/'experiments/转向协调面板验证.json').write_text(json.dumps(proof,ensure_ascii=False,indent=2)+'\n')
                print(json.dumps(proof,ensure_ascii=False))
        finally:panel.close();client.close()


if __name__=='__main__':main()
