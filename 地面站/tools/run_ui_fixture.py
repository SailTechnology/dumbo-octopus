"""Isolated UI fixture. All device I/O is a local Python double; no network devices."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import threading
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import app
from test_ptk_bridge import FakeDevice
import bridge_codec

device=FakeDevice()
calls=[]
cap={'device_id':'beacon-test','protocol':'dumbo_beacons_v1','active':False,'running':False,'identifying':False,
     'applied_command_id':0,'limits':{'run_max_lease_ms':3600000},'channels':[]}


def io(url,path,payload=None,timeout=10):
    calls.append({'url':url,'path':path,'payload':copy.deepcopy(payload),'at':time.monotonic()})
    if url=='http://127.0.0.3':
        if path=='/api/status':return {'device_id':'beacon-test','project':'dumbo_beacon','version':'fixture-beacon',
            'boot_confirmed':True,'timer_healthy':True,'status_leds':{'state':'ready'}}
        if path=='/api/beacons':
            if payload:
                action=payload['action'];cap['applied_command_id']+=1
                if action=='off':cap.update(active=False,running=False,identifying=False)
                elif action=='start':cap.update(active=True,running=True,lease_remaining_ms=payload['lease_ms'])
                elif action=='identify':cap.update(active=True,identifying=True,identify_remaining_ms=5000)
                elif action=='configure':cap['channels']=[{'channel':r['channel'],'configured_enabled':r['enabled'],
                    'configured_frequency_hz':r['frequency_hz'],'configured_duty':r['duty']} for r in payload['channels']]
                return {'accepted':True,'command_id':cap['applied_command_id']}
            return copy.deepcopy(cap)
    if url!='http://127.0.0.2':raise OSError('Fixture device is offline')
    r=device(url,path,payload,timeout)
    if path=='/api/ptk' and payload is None:r.update(read_only=True,actions='block')
    if path=='/api/status':r.update(version='fixture-controller',power={'pack_v':9.0,'fresh':True,
        'channels':[{'servo':i,'valid':True,'age_ms':0,'current_a':1.1 if i==4 else .02,'bus_v':9.0} for i in range(5)]})
    return r


class Handler(app.Handler):
    def do_GET(self):
        if self.path=='/fixture/report':
            return self.respond({'fixture':True,'hardware_io':False,'calls':calls,'pwm_enabled':device.pwm_enabled,
                'pulse_us':device.pulse,'parameters':bridge_codec.decode_block(device.frame)['parameters']})
        return super().do_GET()


with tempfile.TemporaryDirectory(prefix='dumbo-ui-') as folder:
    server=app.create_server(8898,Path(folder));server.RequestHandlerClass=Handler
    a=server.app;a.transport=io;a.source='live';a.device_id=device.identity
    server.monitor.url='http://127.0.0.2';a.board=io(server.monitor.url,'/api/status');a.board_at=time.monotonic()
    a.capability=io(server.monitor.url,'/api/ptk')
    server.station.draft['beacon_device']={'url':'http://127.0.0.3','device_id':''}
    threading.Thread(target=a.worker,daemon=True).start()
    print('UI fixture http://127.0.0.1:8898 | hardware_io=false',flush=True)
    try:server.serve_forever(poll_interval=.2)
    finally:a.stop.set();a.retire_monitor();server.server_close()
