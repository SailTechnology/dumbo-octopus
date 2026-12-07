"""Verify HTTP workflow/provenance/origin boundaries without a physical board."""
import http.client
import json
import tempfile
import threading
import unittest

from ground_station import GroundStation
from test_ground_station import FakeMonitor
from types import SimpleNamespace
from viewer import Handler,ViewerServer


class StationHTTPTests(unittest.TestCase):
    def test_station_routes_mutation_and_origin_guards(self):
        with tempfile.TemporaryDirectory() as folder:
            server=ViewerServer(('127.0.0.1',0),Handler)
            server.monitor=FakeMonitor();server.trial=SimpleNamespace(snapshot=lambda:{'recording':False})
            server.station=GroundStation(server.monitor,server.trial,root=folder,
                transport=lambda *args:(_ for _ in ()).throw(AssertionError('Unexpected hardware access')))
            server.control_lock=threading.Lock()
            worker=threading.Thread(target=server.serve_forever,daemon=True);worker.start()
            def request(path,data=None,origin=None):
                c=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=3)
                headers={'Content-Type':'application/json'}
                if origin: headers['Origin']=origin
                c.request('GET' if data is None else 'POST',path,None if data is None else json.dumps(data),headers)
                r=c.getresponse();status,body=r.status,r.read();c.close();return status,body
            try:
                for path in ('/station','/station.js','/station.css','/api/station/status','/api/station/beacon','/api/station/export'):
                    self.assertEqual(request(path)[0],200,path)
                s=json.loads(request('/api/station/status')[1]);self.assertFalse(s['ready'])
                page=request('/station')[1].decode('utf8')
                for field in ('gs-attitude-mode','gs-amplitude-mv','gs-min-snr','gs-max-bearing-angle'):
                    self.assertIn('id="'+field+'"',page)
                s['draft']['fusion_options'].update(minimum_amplitude_mv=1.2,
                    minimum_amplitude_snr=12.,maximum_bearing_residual_deg=18.)
                self.assertEqual(request('/api/station/draft',s['draft'])[0],200)
                saved=json.loads(request('/api/station/status')[1])['draft']['fusion_options']
                self.assertEqual(saved['attitude_mode'],'imu_relative')
                self.assertEqual(saved['minimum_amplitude_mv'],1.2)
                self.assertEqual(saved['minimum_amplitude_snr'],12.)
                self.assertEqual(saved['maximum_bearing_residual_deg'],18.)
                self.assertEqual(request('/api/station/draft',s['draft'],'http://unrelated.example')[0],403)
                self.assertEqual(request('/api/station/activate',{})[0],409)
                self.assertEqual(request('/api/station/export?kind=config')[0],409)
                self.assertEqual(request('/api/station/capture/start',{'confirm_reference':False})[0],400)
                self.assertEqual(request('/api/station/board',{'kind':'servo','action':'move'})[0],400)
            finally:
                server.shutdown();server.server_close();worker.join(timeout=3)


if __name__=='__main__': unittest.main()
