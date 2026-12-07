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
        self.assertEqual([b['position_m'] for b in active],[[3.85,0.,.4],[2.35,0.,.9],[.85,0.,.4]])
        self.assertEqual([b['id'] for b in active],['beacon1','beacon2','beacon3'])
        self.assertEqual(self.server.monitor.station_decoder['frequencies_hz'],[8.,13.,18.])
        self.assertEqual(self.a.workspace.layout['pool_dimensions_m'],[4.7,2.3,1.1])
        self.assertEqual(self.a.workspace.layout['water_surface_z_m'],1.1)
        self.assertEqual(d['fusion_options']['attitude_mode'],'imu_relative')
        self.assertFalse(d['initial']['confirmed']);self.assertFalse(s['recording'])

    def test_live_three_id_quadrants_and_nominal_directions_are_not_formal_pose(self):
        self.a.pool_test.apply({})
        decoded=synthetic_decoded();third=copy.deepcopy(decoded['ids'][0]);third.update(id=3,frequency_hz=18.)
        decoded['ids'].append(third);decoded['eye']=0
        with patch.object(self.server.monitor,'snapshot',return_value={'connected':True,'codes':{'eyes':[decoded]}}):
            s=self.a.pool_test.snapshot()
        eye=s['eyes'][0];self.assertTrue(eye['fresh']);self.assertEqual(len(eye['rows']),3)
        self.assertTrue(all(r['detected'] for r in eye['rows']))
        self.assertTrue(all(len(r['amplitude_abcd_mv'])==4 for r in eye['rows']))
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
