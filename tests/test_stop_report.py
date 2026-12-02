import json
from pathlib import Path
import tempfile
import unittest

from ht_experiment.stop_report import analyze


def snapshot(t,v):
    return dict(event='snapshot',mono=t,snapshot=dict(mono=t,feedback_age={'16':.01,'18':.01},
        telemetry={'motion':{'motion_mode':1,'linear_x':v,'linear_y':0.,'angular_z':0.},
                   'speed':{k:v*1000 for k in ('front_left','front_right','rear_left','rear_right')}}))


class StopReportTests(unittest.TestCase):
    def analyze_rows(self,rows):
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)
            (path/'remote_gateway.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
            return analyze(path)

    def test_one_low_sample_followed_by_rebound_is_not_a_confirmed_stop(self):
        rows=[snapshot(0.,0.),dict(event='tx',mono=.1,velocity=[.05,0.,0.]),
              dict(event='tx',mono=1.,velocity=[0.,0.,0.])]
        rows += [snapshot(t,v) for t,v in [(1.1,0.),(1.2,-.04),(1.3,0.),(1.4,0.),(1.5,0.),(1.61,0.),(1.8,0.)]]
        episode=self.analyze_rows(rows)['stop_episodes'][0]
        self.assertEqual(episode['first_below_threshold_delay_seconds'],.1)
        self.assertEqual(episode['stable_stop_start_delay_seconds'],.3)
        self.assertEqual(episode['result'],'stable_feedback_observed')
        self.assertEqual(episode['peak_opposite_vx_during_zero'],.04)

    def test_new_motion_is_not_misreported_as_ten_second_stop_delay(self):
        rows=[snapshot(0.,0.),dict(event='tx',mono=.1,velocity=[.05,0.,0.]),
              dict(event='tx',mono=1.,velocity=[0.,0.,0.]),snapshot(1.1,.03),
              dict(event='tx',mono=1.2,velocity=[-.05,0.,0.]),snapshot(11.,0.)]
        episode=self.analyze_rows(rows)['stop_episodes'][0]
        self.assertIsNone(episode['stable_stop_start_delay_seconds'])
        self.assertEqual(episode['result'],'new_motion_before_stable_stop_confirmed')
        self.assertEqual(episode['zero_command_window_seconds'],.2)

    def test_no_motion_does_not_invent_stop_evidence(self):
        self.assertFalse(self.analyze_rows([snapshot(0.,0.)])['available'])


if __name__=='__main__':unittest.main()
