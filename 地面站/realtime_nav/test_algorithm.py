"""Deployment and numerical failure boundaries; no hardware access."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
from .algorithm import assets, frontend, navigation, startup
from .paths import PROJECT


class AlgorithmTests(unittest.TestCase):
    def test_bundle_integrity_and_tampered_asset(self):
        self.assertEqual(assets.verify_bundle(),'pool-iq-gls-causal-v3-20261204')
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'data').mkdir();(root/'data/model.json').write_text('{}')
            (root/'manifest.json').write_text(json.dumps(dict(algorithm_id='test',files={'data/model.json':'0'*64})))
            with patch.object(assets,'DATA',root/'data'):
                with self.assertRaisesRegex(ValueError,'SHA mismatch'):assets.verify_bundle()

    def test_runtime_does_not_open_research_sources(self):
        code='''import sys,json
from pathlib import Path
station=Path(sys.argv[1]);sys.path.insert(0,str(station))
def audit(event,args):
    if event=='open' and isinstance(args[0],(str,bytes)):
        p=Path(args[0]).resolve()
        if p.is_relative_to(station.parent/'outputs'):
            raise RuntimeError('research file read: '+str(p))
sys.addaudithook(audit)
from realtime_nav.engine import warmup,RealtimeSession
from realtime_nav.algorithm.startup_worker import StartupWorker
warmup()
worker=StartupWorker()
try:
    session=RealtimeSession(dict(boot_id=1,begin_us=1000000,surface_pa=101845.5,density_kg_m3=1000,experimental_startup=True),startup_worker=worker)
    assert session.status(0)['position_cm'] is None
    session.close()
finally:worker.close()
print('standalone startup passed')
'''
        result=subprocess.run([sys.executable,'-B','-X','utf8','-c',code,str(PROJECT/'地面站')],
                              capture_output=True,text=True,encoding='utf8',timeout=30)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertIn('standalone startup passed',result.stdout)

    def test_imu_long_run_bounds_and_gap(self):
        from scipy.spatial.transform import Rotation
        imu=navigation.ImuBuffer([0,0,0],Rotation.identity(),True)
        value=[1.,0,0]+[0.]*9+[1.,0,0,0]
        for i in range(800*12):imu.push(i/800,value,1)
        self.assertLessEqual(len(imu.ts),1602)
        dp,dv,_=imu.integral(11.,11.5)
        np.testing.assert_allclose(dp,[.125,0],atol=1e-14,rtol=0)
        np.testing.assert_allclose(dv,[.5,0],atol=1e-14,rtol=0)
        imu.push(12.1,value,1)
        with self.assertRaisesRegex(navigation.StreamFault,'gap'):imu.integral(11.9,12.1)

    def test_raw_fault_latches_and_sessions_are_independent(self):
        a=frontend.RawStream(1,1000000);b=frontend.RawStream(2,1000000)
        with self.assertRaisesRegex(ValueError,'boot changed'):a.push([],2,1000000)
        with self.assertRaisesRegex(RuntimeError,'failed'):a.push([],1,1000000)
        self.assertEqual(b.push([],2,1000000),[])
        self.assertFalse(b.failed)

    def test_unknown_heading_rejects_gaps_and_competing_branches(self):
        times=np.arange(0,4.01,.25)
        solution=dict(valid=True,success=True,cost=1.,yaw_deg=10.,min_forward_x_m=.1,
                      eye_xy_m=[[1.,1.]],active_xy_bounds=0,shift_deg=0)
        self.assertEqual(startup.qualify(times,[dict(solution)]*5)[1],'qualified_candidate_unvalidated')
        branches=[dict(solution)]*4+[dict(solution,yaw_deg=50.)]
        self.assertEqual(startup.qualify(times,branches)[1],'competing_branch')
        self.assertEqual(startup.qualify(np.r_[times[:6],times[11:]],[dict(solution)]*5)[1],'discontinuous_support')


if __name__=='__main__':unittest.main()
