"""Pool layout and optical preview regression checks; no physical devices."""
import copy
import http.client
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

import app
from pool_test import profile
from fusion_observations import synthetic_decoded


class PoolTestTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.server=app.create_server(0,Path(self.tmp.name))
        self.a=self.server.app
        self.a.transport=lambda *a,**k:(_ for _ in ()).throw(AssertionError('Unexpected physical device access'))
    def tearDown(self):
        self.a.stop.set();self.a.retire_monitor();self.server.server_close();self.tmp.cleanup()

    def test_apply_measured_dimensions_id_order_and_shared_decoder(self):
        s=self.a.pool_test.apply({})
        self.assertTrue(s['applied']);self.assertFalse(s['formal_ready'])
        d=self.server.station.draft;active=[b for b in d['beacons'] if b['enabled']]
        self.assertEqual([b['position_m'] for b in active],[[.85,0,.6],[2.35,0,.9],[3.85,0,.6],
                                                           [3.85,2.3,.6],[2.35,2.3,.9],[.85,2.3,.6]])
        self.assertEqual([b['channel'] for b in active],[1,2,3,5,6,7])
        self.assertEqual(self.server.monitor.station_decoder['frequencies_hz'],[8.,13.,18.,22.5,28.5,33.])
        config,_,_=self.server.station._build()
        for opt in config['optical']['eyes'].values():
            self.assertEqual(opt['id_mapping'],{str(i+1):b['id'] for i,b in enumerate(active)})
        self.assertEqual(self.a.workspace.layout['pool_dimensions_m'],[4.7,2.3,1.5])
        self.assertEqual(s['z_reference'],'pool_floor_z_up')
        self.assertEqual(list(s['test_z_range_m']),[.1,1.4])
        self.assertNotIn('water_surface_z_m',self.a.workspace.layout)
        self.assertEqual(d['fusion_options']['attitude_mode'],'imu_relative')
        self.assertFalse(d['initial']['confirmed']);self.assertFalse(s['recording'])

    def test_sparse_lamp_ids_and_nominal_directions_are_not_formal_pose(self):
        self.a.pool_test.apply({})
        decoded=synthetic_decoded();third=copy.deepcopy(decoded['ids'][0]);third.update(id=3,frequency_hz=18.)
        decoded['ids'].append(third);decoded['eye']=0
        with patch.object(self.server.monitor,'snapshot',return_value={'connected':True,'codes':{'eyes':[decoded]}}):
            s=self.a.pool_test.snapshot()
        eye=s['eyes'][0];self.assertTrue(eye['fresh']);self.assertEqual(len(eye['rows']),6)
        self.assertEqual([r['detected'] for r in eye['rows']],[True]*3+[False]*3)
        self.assertTrue(all(len(r['amplitude_abcd_mv'])==4 for r in eye['rows'][:3]))
        self.assertFalse(any(r['direction_valid'] for r in eye['rows']))
        self.assertFalse(s['formal_ready']);self.assertIsNone(s['estimate'])
        with patch.object(self.server.monitor,'snapshot',return_value={'connected':False,'codes':{'eyes':[decoded]}}):
            offline=self.a.pool_test.snapshot()
        self.assertFalse(offline['eyes'][0]['fresh'])
        self.assertTrue(all(r['amplitude_abcd_mv'] is None for r in offline['eyes'][0]['rows']))

    def test_invalid_offset_and_running_beacons_block_changes(self):
        for value in [-.1,2.3,float('nan'),True]:
            with self.subTest(value=value),self.assertRaises(ValueError):profile(value)
        before=copy.deepcopy(self.server.station.draft)
        self.a.beacon.status={'running':True}
        with self.assertRaises(RuntimeError):self.a.pool_test.apply({})
        self.assertEqual(before,self.server.station.draft)

    def test_eye_hardware_metadata_is_separate_from_decode(self):
        self.a.pool_test.apply({})
        raw={'connected':True,'age_ms':20,'codes':{'eyes':[]},
             'eyes':{'eyes':[{'address':0x45,'online':True,'fresh':True,'age_ms':12,'frame_hz':110},
                             {'address':0x44,'online':True,'fresh':True,'age_ms':8,'frame_hz':90}]}}
        with patch.object(self.server.monitor,'snapshot',return_value=raw):
            eyes=self.a.pool_test.snapshot()['eyes']
        self.assertEqual([e['online'] for e in eyes],[True,True])
        self.assertEqual([e['frame_hz'] for e in eyes],[90,110])
        self.assertEqual([e['sample_rate_low'] for e in eyes],[True,False])
        self.assertEqual([e['fresh'] for e in eyes],[False,False])
        raw['age_ms']=3000
        with patch.object(self.server.monitor,'snapshot',return_value=raw):
            eyes=self.a.pool_test.snapshot()['eyes']
        self.assertTrue(all(e['online'] is None and e['frame_hz'] is None for e in eyes))

    def test_compact_telemetry_rates_and_unknown(self):
        self.a.pool_test.apply({})
        raw={'connected':True,'age_ms':10,'codes':{'eyes':[]},
             'board':{'eyes':{'online':[True,False],'frame_hz':[101,0]}},
             'eyes':{'eyes':[{'index':0,'online':True},{'index':1,'online':False}]}}
        with patch.object(self.server.monitor,'snapshot',return_value=raw):
            left,right=self.a.pool_test.snapshot()['eyes']
        self.assertEqual((left['online'],left['frame_hz'],left['sample_rate_low']),(True,101,False))
        self.assertEqual((right['online'],right['frame_hz'],right['sample_rate_low']),(False,None,None))

    def test_http_pool_test_and_asset(self):
        worker=threading.Thread(target=self.server.serve_forever,daemon=True);worker.start()
        def request(path,data=None):
            c=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=3)
            c.request('POST' if data is not None else 'GET',path,json.dumps(data) if data is not None else None,{'Content-Type':'application/json'})
            r=c.getresponse();status,body=r.status,r.read();c.close();return status,body
        try:
            self.assertEqual(request('/assets/pool-test.js')[0],200)
            code,body=request('/gcs/api/pool-test/apply',{'wall_offset_m':0.})
            self.assertEqual(code,200,body);self.assertTrue(json.loads(body)['applied'])
            self.assertEqual(request('/gcs/api/pool-test')[0],200)
        finally:self.server.shutdown();worker.join(3)


if __name__=='__main__':unittest.main()
