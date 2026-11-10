#!/usr/bin/env python3
import contextlib
import csv
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
import numpy as np
sys.path[:0]=[str(Path(__file__).resolve().parents[1]),str(Path(__file__).resolve().parents[1]/'tools')]
import sim_groundtruth as gt


class GroundtruthVerdictTests(unittest.TestCase):
    def verdict(self, *, gap=False, contact=False, duration=2., error=False, invalid=False, sparse=False, missing_contacts=False, wheel_contact=False, stationary=False):
        with tempfile.TemporaryDirectory() as d:
            angles=np.linspace(0.,2*math.pi,120,endpoint=False)
            gt.rl.save_global_path({'path_xy':np.column_stack((.3*np.cos(angles),.3*np.sin(angles))),
                                    'path_ds':np.full(120,2*math.pi*.3/120)},
                                   {'map_yaml':str(Path(d,'map.yaml')),'body_length_m':.37},Path(d,'path.npz'))
            Path(d,'start_pose.yaml').write_text('mapping_start: {map: [0,0,0], odom: [0,0,0]}')
            args=types.SimpleNamespace(outdir=d,body_length=.19,body_width=.31,laps=None,path_npz=str(Path(d,'path.npz')))
            race=dict(started_wall_time=100.,ended_wall_time=100.+duration,lap_count=3,laps_requested=3,
                      exit_reason='callback error' if error else 'completed 3 laps')
            Path(d,'race_node_real.json').write_text(json.dumps(race))
            with Path(d,'groundtruth.csv').open('w',newline='') as f:
                wr=csv.DictWriter(f,fieldnames=['wall_t','car_x','car_y','car_yaw','obstacles','distances'])
                wr.writeheader()
                times=np.arange(100.,100.+duration+.001,.02)
                for i,t in enumerate(times):
                    if gap and 100.4<t<100.8:continue
                    if sparse and i>0:continue
                    phase=(t-100.)*6*math.pi/duration if duration<4. and not stationary else 0.
                    wr.writerow(dict(wall_t=t,car_x=.3*math.cos(phase),car_y=.3*math.sin(phase),car_yaw=phase+math.pi/2,
                        obstacles=json.dumps({'box':[[2.,0.,0.,.3,.3]]}),
                        distances=json.dumps({'box':float('nan') if invalid else 0. if contact else 1.})))
            if not missing_contacts:
                Path(d,'contact_geometry.json').write_text(json.dumps(dict(physics_step_s=.004,all_robot_links=True)))
                with Path(d,'physics_contacts.csv').open('w',newline='') as f:
                    wr=csv.DictWriter(f,fieldnames=['wall_t','sim_t','lag_s','pairs']);wr.writeheader()
                    for t in np.arange(100.,100.+duration+.001,.004):
                        pairs=[['limo::front_left_wheel::collision','box::collision']] if wheel_contact and 100.5<t<100.51 else []
                        wr.writerow(dict(wall_t=t,sim_t=t-90.,lag_s=0.,pairs=json.dumps(pairs)))
            with contextlib.redirect_stdout(io.StringIO()):return gt.summarize(args)

    def test_complete_moving_run_passes(self):self.assertTrue(self.verdict()['pass_run'])
    def test_internal_lap_count_does_not_pass_a_stationary_car(self):
        v=self.verdict(stationary=True)
        self.assertFalse(v['groundtruth_laps_ok'])
        self.assertFalse(v['pass_run'])

    def test_missing_physics_stream_cannot_certify_no_contact(self):
        self.assertFalse(self.verdict(missing_contacts=True)['pass_run'])

    def test_wheel_contact_fails_despite_body_box_clearance(self):
        v=self.verdict(wheel_contact=True)
        self.assertTrue(v['physics_obstacle_contact'])
        self.assertFalse(v['pass_run'])

    def test_contact_pair_parser_ignores_floor_and_obstacle_to_obstacle(self):
        self.assertEqual(gt.contact_pairs('collision1: \"limo::wheel\" collision2: \"map::floor\"','limo',{'box'}),[])
        self.assertEqual(len(gt.contact_pairs('collision1: \"box::body\" collision2: \"limo::wheel\"','limo',{'box'})),1)

    def test_sampled_contact_fails(self):self.assertFalse(self.verdict(contact=True)['pass_run'])
    def test_unknown_gap_is_not_contact_free(self):
        v=self.verdict(gap=True);self.assertFalse(v['coverage_ok']);self.assertFalse(v['pass_run'])
    def test_more_than_five_seconds_stopped_fails_even_with_laps(self):
        v=self.verdict(duration=6.);self.assertGreater(v['max_standstill_s'],5.);self.assertFalse(v['pass_run'])
    def test_callback_error_is_not_success(self):self.assertFalse(self.verdict(error=True)['pass_run'])
    def test_missing_or_nan_measurements_cannot_pass(self):
        with self.assertRaises(ValueError):self.verdict(invalid=True)
        with self.assertRaises(ValueError):self.verdict(sparse=True)


if __name__=='__main__':unittest.main()
