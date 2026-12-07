"""Numerical boundaries: pressure confirmation and no future sensor acceptance."""
import unittest
import numpy as np
from .engine import ApiPressureBuffer, PressureBuffer, RealtimeSession


class EngineBoundaryTests(unittest.TestCase):
    def test_api_pressure_same_causal_rule_on_qualified_history(self):
        # Historical files are used only by this offline regression test.
        import sys
        from .paths import PROJECT
        sys.path.insert(0,str(PROJECT/'outputs/水池实测_Mac_20261202/多工况前向优化_20261204/代码与门限审查_20261204'))
        import audit_common
        current=audit_common.entry();base=current.app.d.r.b
        counts={}
        for scene in (3,5,9):
            meta=base.d.metadata(scene)
            rows=np.fromfile(base.d.ROOT/base.d.SS[scene]['raw_dir']/'depth.bin',dtype=base.d.old.t.r.DEPTH)
            raw=PressureBuffer(meta['surface_pa'],meta['density_kg_m3'],101845.5)
            api=ApiPressureBuffer(meta['surface_pa'],meta['density_kg_m3'],101845.5)
            accepted=0
            for v in rows:
                # Missing ADC qualification cannot be invented by the API test.
                if not (int(v['reserved'])==0 and 0<int(v['d1'])<=0xffffff and 0<int(v['d2'])<=0xffffff):
                    raw=PressureBuffer(meta['surface_pa'],meta['density_kg_m3'],101845.5)
                    api=ApiPressureBuffer(meta['surface_pa'],meta['density_kg_m3'],101845.5)
                    continue
                t=(int(v['t'])-meta['begin_us'])*1e-6
                sample={k:int(v[k]) for k in ('seq','p','temp')}
                raw.push(t,**sample,**{k:int(v[k]) for k in ('d1','d2','reserved')})
                api.push_api(t,dict(sample,quality_source='depth_api_v1',quality=dict(
                    valid=True,started=True,prom_valid=True,device_ack=True,recovering=False)))
                self.assertEqual(raw.finalized,api.finalized)
                if api.finalized:
                    self.assertLess(api.finalized[-1]['t'],api.finalized[-1]['confirm'])
                    self.assertLessEqual(api.finalized[-1]['confirm'],t)
                accepted+=1
            counts[scene]=accepted
            self.assertGreater(accepted,1000)
        print('qualified pressure parity:',counts)

    def test_future_imu_and_mixed_pressure_quality_latch_fault(self):
        cfg=dict(boot_id=1,begin_us=1000000,surface_pa=101845.5,density_kg_m3=1000.)
        session=RealtimeSession(cfg)
        try:
            out=session.process(dict(type='sensors',boot_id=1,now_s=0.,imu=[dict(
                t_us=1000001,v=[0.]*12+[1.,0,0,0],flags=1)]))
            self.assertEqual(out['health']['status'],'INVALID')
            self.assertIn('future_imu',out['health']['reasons'])
            again=session.process(dict(type='tick',boot_id=1,now_s=.1))
            self.assertIsNone(again['position_cm'])
            self.assertEqual(again['health']['status'],'INVALID')
        finally:session.close()
        session=RealtimeSession(dict(cfg,pressure_mode='depth_api_v1'))
        try:
            out=session.process(dict(type='sensors',boot_id=1,now_s=0.,pressure=[{}]))
            self.assertIn('raw_pressure_disabled',out['health']['reasons'])
            self.assertIsNone(out['position_cm'])
        finally:session.close()


if __name__=='__main__':unittest.main()
