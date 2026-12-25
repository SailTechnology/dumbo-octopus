"""Meaningful synthetic checks; no hardware, no physical accuracy claim."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from relative_selfcal import demo_data, matrix, prepare, save_new, solve


class RelativeMapTest(unittest.TestCase):
    def test_relative_geometry_and_block_holdout(self):
        data = demo_data()
        result = solve(data)
        self.assertTrue(result['internal_checks_passed'])
        self.assertFalse(result['formal_fusion_ready'])
        self.assertEqual(result['provenance'], 'synthetic')
        lamps = np.array([[x,y,z] for x in (-1.,1.) for y in (-.7,.7) for z in (3.,4.)])
        p0 = np.array([0.,.3,0.])
        expected = (matrix(data['views'][0]['q_wxyz']).T@(lamps-p0).T).T
        estimate = np.array([result['beacons'][str(i+1)] for i in range(8)])
        self.assertLess(float(np.sqrt(np.mean((estimate-expected)**2))), .03)
        self.assertGreaterEqual(result['checks']['holdout_count'], 4)

    def test_single_axis_motion_is_rejected(self):
        data = demo_data()
        for i,v in enumerate(data['views']):
            q = Rotation.from_rotvec([0,0,.03*i]).as_quat()
            v['q_wxyz'] = q[[3,0,1,2]].tolist()
        with self.assertRaisesRegex(ValueError, 'independent axes'):
            solve(data)

    def test_holdout_corruption_cannot_be_fitted_away(self):
        data = demo_data()
        for i,v in enumerate(data['views']):
            if (i//2)%5 == 4:
                target = sorted(o['beacon'] for o in v['observations'])[i%8]
                for o in v['observations']:
                    if o['beacon'] == target: o['uv'][0] += .3
        result = solve(data)
        self.assertFalse(result['internal_checks_passed'])
        self.assertGreater(result['checks']['holdout_rms_deg'], 3)

    def test_plateau_and_duplicate_ids_rejected(self):
        data = demo_data()
        for v in data['views']:
            for o in v['observations']: o['uv']=[0.,0.]
        with self.assertRaisesRegex(ValueError, 'coverage'): solve(data)
        data = demo_data()
        data['views'][0]['observations'].append(copy.deepcopy(data['views'][0]['observations'][0]))
        with self.assertRaisesRegex(ValueError, 'Duplicate'): solve(data)

    def test_no_overwrite(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/'result.json'
            save_new(p, {'original': True})
            with self.assertRaises(FileExistsError): save_new(p, {'original': False})
            self.assertTrue(json.loads(p.read_text())['original'])

    def test_raw_recording_decode_and_gyro_checks(self):
        # Eight seconds, a quiet prefix and three independently modulated lamps.
        # Raw channels follow the real A/B/C/D -> CH1/0/3/2 mapping.
        events = [dict(type='header', data={'schema_version':2})]
        imu = [dict(time_s=i*.005, epoch='one', sequence=i, valid=True, saturated=False,
                    timebase_ready=True, gyro_rps=[0,0,0], accel_mps2=[0,0,9.80665]) for i in range(1601)]
        events.append(dict(type='imu_samples', data=imu))
        for i in range(1,1600):
            times = np.array([i*.005+j*.0002 for j in range(4)])
            raw = np.zeros(4, int)
            for ch,q in enumerate([1,0,3,2]):
                total=0.
                for f,u,v in [(8,.2,.1),(13,-.2,.15),(18,.1,-.2)]:
                    signs=[(1,-1),(1,1),(-1,1),(-1,-1)]
                    amp=.005*(1+signs[q][0]*u+signs[q][1]*v)
                    total+=amp*np.cos(2*np.pi*f*times[ch])
                raw[ch]=round((1-total)*8388608/2.8)
            frame=dict(seq=i, eye=0, boot_id=11, board_boot_id=22, raw=raw.tolist(),
                       read_us_ch=(times*1e6).astype(int).tolist(), counter_ch=[(i*4+j)%256 for j in range(4)])
            events.append(dict(type='eye_frame', data=frame))
        events.append(dict(type='footer', data={}))
        config=dict(frequencies_hz=[8,13,18],window_s=.75,declared_initial_still_s=2,
                    eyes={'eye0':dict(hardware_eye_index=0,q_body_eye_wxyz=[1,0,0,0],
                                     tangent_matrix=[[-.8,0,0],[0,-.8,0]])})
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'joint.jsonl'
            path.write_text('\n'.join(json.dumps(e) for e in events),encoding='utf-8')
            result=prepare(path,config)
            self.assertGreater(len(result['views']),3)
            self.assertEqual(len(result['views'][0]['observations']),3)
            self.assertTrue(np.allclose(result['acquisition']['gyro_bias_rps'],0))
            imu[10]['sequence']+=1
            path.write_text('\n'.join(json.dumps(e) for e in events),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'sequence/time gap'): prepare(path,config)


if __name__ == '__main__': unittest.main()
