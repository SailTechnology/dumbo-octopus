"""HTTP transactions against independent fake devices. No real hardware I/O."""
import copy
import http.client
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import app
from test_ptk_bridge import FakeDevice, ORIGINAL
from ptk_bridge import canonical


class UnifiedTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.server=app.create_server(0,Path(self.tmp.name))
        self.a=self.server.app;self.device=FakeDevice()
        self.cap={'device_id':'beacon-test','protocol':'dumbo_beacons_v1','active':False,'running':False,
                  'identifying':False,'applied_command_id':0,'limits':{'run_max_lease_ms':3600000},'channels':[]}
        self.calls=[];self.cancel_before_write=False;self.mismatch_config=False
        self.a.transport=self.io
        self.a.source='live';self.a.device_id=self.device.identity
        self.a.board=self.device('http://127.0.0.2','/api/status');self.a.board_at=time.monotonic()
        self.a.capability=self.io('http://127.0.0.2','/api/ptk')
        self.server.monitor.url='http://127.0.0.2'
        self.server.station.draft['beacon_device']={'url':'http://127.0.0.3','device_id':'beacon-test'}
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()

    def tearDown(self):
        self.server.shutdown();self.thread.join(2)
        self.a.stop.set();self.a.retire_monitor();self.server.server_close();self.tmp.cleanup()

    def io(self,url,path,payload=None,timeout=10):
        self.calls.append((url,path,copy.deepcopy(payload)))
        if url=='http://127.0.0.3':
            if path=='/api/status':return {'device_id':'beacon-test','project':'dumbo_beacon','boot_confirmed':True,'timer_healthy':True,'version':'1.0.1-n8r8'}
            if path=='/api/beacons':
                if payload:
                    self.cap['applied_command_id']+=1
                    action=payload['action']
                    if action=='off':self.cap.update(active=False,running=False)
                    elif action=='start':self.cap.update(active=True,running=True)
                    elif action=='configure':
                        self.cap['channels']=[{'channel':c['channel'],'configured_enabled':c['enabled'],
                            'configured_frequency_hz':c['frequency_hz']+(1 if self.mismatch_config else 0),'configured_duty':c['duty']} for c in payload['channels']]
                    return {'accepted':True,'command_id':self.cap['applied_command_id']}
                return copy.deepcopy(self.cap)
        result=self.device(url,path,payload,timeout)
        if path=='/api/ptk' and payload is None:result.update(read_only=True,actions='block')
        if self.cancel_before_write and path=='/api/ptk' and payload:
            self.server.stop_epoch+=1
        return result

    def post(self,path,data,origin=None):
        if self.a.source=='live' and self.a.board:
            self.a.board_at=time.monotonic()  # 模拟调度器的新鲜回读。
        c=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=5)
        headers={'Content-Type':'application/json'}
        if origin:headers['Origin']=origin
        c.request('POST',path,json.dumps(data),headers);r=c.getresponse();body=json.loads(r.read());status=r.status;c.close()
        return status,body

    def read(self):
        status,r=self.post('/gcs/api/servos/read',{'servo':4});self.assertEqual(status,200,r);return r

    def test_http_commit_independent_readback_and_backup_restore(self):
        r=self.read();count=len(self.device.calls)
        status,p=self.post('/gcs/api/servos/preview',{'servo':4,'parameters':{'neutral':2056},'snapshot_id':r['snapshot_id']})
        self.assertEqual(status,200,p);self.assertEqual(len(self.device.calls),count)
        status,w=self.post('/gcs/api/servos/write',{'servo':4,'parameters':{'neutral':2056},'snapshot_id':r['snapshot_id']})
        self.assertEqual(status,200,w);self.assertEqual(w['snapshot']['parameters']['neutral'],2056)
        backup=self.a.ptk_backups()[0];self.assertTrue(backup['verified'])
        status,restored=self.post('/gcs/api/servos/restore',{'servo':4,'name':backup['name']})
        self.assertEqual(status,200,restored);self.assertEqual(canonical(self.device.frame),canonical(ORIGINAL))

    def test_stop_between_preflight_and_write_sends_no_write(self):
        r=self.read();self.cancel_before_write=True
        status,w=self.post('/gcs/api/servos/write',{'servo':4,'parameters':{'neutral':2056},'snapshot_id':r['snapshot_id']})
        self.assertEqual(status,409,w);self.assertFalse(any(p=='/api/ptk-write' for p,_ in self.device.calls))

    def test_stale_snapshot_is_rebased_but_missing_changes_and_cross_origin_are_rejected(self):
        r=self.read()
        self.assertIn(self.post('/gcs/api/servos/write',{'servo':0})[0],(400,409))
        self.assertEqual(self.post('/gcs/api/servos/write',{'servo':4},'http://elsewhere.invalid')[0],403)
        self.assertFalse(any(p=='/api/ptk-write' for p,_ in self.device.calls))
        status,response=self.post('/gcs/api/servos/write',{'servo':4,'snapshot_id':'old','parameters':{'gain':12}})
        self.assertEqual(status,200,response)
        self.assertEqual(response['snapshot']['parameters'],dict(r['parameters'],gain=12))

    def test_disconnect_invalidates_snapshot(self):
        r=self.read();self.post('/gcs/api/connect',{'source':'offline'})
        self.assertIsNone(self.a.ptk)
        status,_=self.post('/gcs/api/servos/write',{'servo':4,'parameters':{'neutral':2056},'snapshot_id':r['snapshot_id']})
        self.assertEqual(status,409)

    def test_live_hold_start_keeps_unchanged_snapshot_valid_for_write(self):
        r=self.read()
        status,s=self.post('/gcs/api/servos/live',{'servo':4,'action':'start'})
        self.assertEqual(status,200,s)
        status,_=self.post('/gcs/api/servos/live',{'servo':4,'action':'stop','id':s['id']})
        self.assertEqual(status,200)
        status,w=self.post('/gcs/api/servos/write',{'servo':4,'parameters':{'neutral':2056},'snapshot_id':r['snapshot_id']})
        self.assertEqual(status,200,w)
        self.assertTrue(w['verified'])
        self.assertEqual(w['snapshot']['parameters']['neutral'],2056)

    def test_connect_both_has_no_mutation_and_no_second_collector(self):
        with patch.object(app.Monitor,'run'),patch.object(app.Monitor,'run_aux'),patch.object(app.Monitor,'run_codes'),patch('fusion_runtime.FusionRuntime.run'):
            status,r=self.post('/gcs/api/connect',{'source':'live','url':'http://127.0.0.2','device_id':self.device.identity,
                'beacon':{'url':'http://127.0.0.3','device_id':'beacon-test'}})
        self.assertEqual(status,200,r);self.assertTrue(r['connections']['both_connected'])
        self.assertFalse(any(body for _,_,body in self.calls))
        self.assertIs(self.a.server.monitor,self.a.server.station.monitor)

    def test_beacon_partial_connection_is_reported(self):
        with patch.object(self.a,'connect',side_effect=OSError('robot offline')):
            _,r=self.post('/gcs/api/connect',{'source':'live','url':'http://127.0.0.2','device_id':self.device.identity,
                'beacon':{'url':'http://127.0.0.3','device_id':'beacon-test'}})
        self.assertFalse(r['connections']['both_connected']);self.assertTrue(r['connections']['beacon']['connected'])
        self.assertFalse(any(body for _,_,body in self.calls))

    def test_beacon_run_uses_shared_plan_and_verified_config(self):
        self.a.beacon.connect({'url':'http://127.0.0.3','device_id':'beacon-test'})
        with patch('beacon.inspect_sampling',return_value={'ready':True}):
            status,r=self.post('/gcs/api/beacon/command',{'action':'run','lease_ms':5000})
        self.assertEqual(status,200,r)
        posts=[p['action'] for _,path,p in self.calls if path=='/api/beacons' and p]
        self.assertEqual(posts,['off','configure','start'])
        self.assertTrue(self.server.station.beacon_status['capabilities']['running'])

    def test_config_mismatch_never_starts_and_attempts_off(self):
        self.a.beacon.connect({'url':'http://127.0.0.3','device_id':'beacon-test'});self.mismatch_config=True
        with patch('beacon.inspect_sampling',return_value={'ready':True}):
            status,r=self.post('/api/station/beacon/control',{'action':'run','lease_ms':5000})
        self.assertEqual(status,409,r)
        posts=[p['action'] for _,path,p in self.calls if path=='/api/beacons' and p]
        self.assertEqual(posts,['off','configure','off'])

    def test_live_neutral_and_both_endpoints_commit_and_drive_selected_position(self):
        status,s=self.post('/gcs/api/servos/live',{'servo':4,'action':'start'})
        self.assertEqual(status,200,s);self.assertTrue(self.device.pwm_enabled);self.assertEqual(self.device.pulse,1500)
        self.assertFalse(any(path=='/api/ptk-write' for path,_ in self.device.calls))
        for field,pulse in [('min_angle',2500),('neutral',1500),('max_angle',500)]:
            status,r=self.post('/gcs/api/servos/live',{'servo':4,'action':'update','id':s['id'],'field':field,
                'parameters':{'min_angle':2040,'neutral':2048,'max_angle':2056}})
            self.assertEqual(status,200,r);self.assertEqual(self.device.pulse,pulse)
            self.assertEqual(r['session']['parameters']['min_angle'],2040)
        writes=sum(path=='/api/ptk-write' for path,_ in self.device.calls)
        self.assertEqual(writes,1) # selecting another endpoint never rewrites unchanged parameters
        self.post('/gcs/api/servos/live',{'servo':4,'action':'stop'})
        self.assertFalse(self.device.pwm_enabled)
        status,r=self.post('/gcs/api/servos/restore',{'servo':4,'name':s['backup']})
        self.assertEqual(status,200,r);self.assertEqual(canonical(self.device.frame),canonical(ORIGINAL))

    def test_live_requires_explicit_start_and_stop_cancels_old_token(self):
        self.assertEqual(self.post('/gcs/api/servos/live',{'servo':5,'action':'start'})[0],400)
        self.assertFalse(self.device.pwm_enabled)
        _,s=self.post('/gcs/api/servos/live',{'servo':4,'action':'start'})
        self.assertEqual(self.post('/gcs/api/connect',{'source':'offline'})[0],409)
        self.post('/gcs/api/stop',{})
        self.assertFalse(self.device.pwm_enabled)
        self.assertEqual(self.post('/gcs/api/servos/live',{'servo':4,'action':'update','id':s['id'],'parameters':{'neutral':2050}})[0],409)
        self.assertFalse(any(path=='/api/ptk-write' for path,_ in self.device.calls))

    def test_each_live_channel_is_isolated_and_can_restore_its_backup(self):
        self.a.board={'device_id':self.device.identity,'servo_test':{'direct_target_updates':True,'all_channel_direct_target_updates':True}}
        for servo in range(5):
            status,s=self.post('/gcs/api/servos/live',{'servo':servo,'action':'start'})
            self.assertEqual(status,200,s);self.assertEqual(s['servo'],servo)
            self.assertEqual(self.device.active_servo,servo)
            status,_=self.post('/gcs/api/servos/live',{'servo':(servo+1)%5,'action':'preview','id':s['id'],'parameters':{'neutral':2050}})
            self.assertEqual(status,409)
            status,r=self.post('/gcs/api/servos/live',{'servo':servo,'action':'update','id':s['id'],'field':'neutral','parameters':{'neutral':2050}})
            self.assertEqual(status,200,r);self.assertEqual(r['snapshot']['servo'],servo)
            self.assertEqual(self.post('/gcs/api/servos/live',{'servo':servo,'action':'stop'})[0],200)
            status,r=self.post('/gcs/api/servos/restore',{'servo':servo,'name':s['backup']})
            self.assertEqual(status,200,r);self.assertEqual(canonical(self.device.frames[servo]),canonical(ORIGINAL))
            self.assertTrue(all(canonical(frame)==canonical(ORIGINAL) for frame in self.device.frames))

    def test_profile_save_readback_and_reconnect(self):
        self.device.profile_supported=True
        self.a.board['servo_test']['profile_storage_supported']=True
        status,r=self.post('/gcs/api/servos/identity',{'servo':1,'label':'左拍动','role':'前侧'})
        self.assertEqual(status,200,r)
        status,r=self.post('/gcs/api/servos/read',{'servo':1})
        self.assertEqual(status,200,r)
        self.assertEqual(self.device.profiles[1]['frame_hex'],ORIGINAL.hex())
        self.assertEqual(self.device.profiles[1]['label'],'左拍动')
        self.a.workspace.servos['channels'][1]['label']='local change'
        with patch.object(app.Monitor,'run'),patch.object(app.Monitor,'run_aux'),patch.object(app.Monitor,'run_codes'),patch('fusion_runtime.FusionRuntime.run'):
            status,r=self.post('/gcs/api/connect',{'source':'live','url':'http://127.0.0.2','device_id':self.device.identity})
        self.assertEqual(status,200,r)
        self.assertEqual(self.a.workspace.servos['channels'][1]['label'],'左拍动')
        self.assertEqual(self.a.workspace.servos['channels'][1]['parameters'],app.bridge_codec.decode_block(ORIGINAL)['parameters'])

    def test_drag_preview_moves_without_writing_parameters(self):
        _,s=self.post('/gcs/api/servos/live',{'servo':4,'action':'start'})
        original=self.device.frame
        for neutral in (2049,2050,2052):
            status,r=self.post('/gcs/api/servos/live',{'servo':4,'action':'preview','id':s['id'],
                'field':'neutral','parameters':{'neutral':neutral}})
            self.assertEqual(status,200,r)
        self.assertNotEqual(self.device.pulse,1500)
        self.assertEqual(self.device.frame,original)
        self.assertFalse(any(path=='/api/ptk-write' for path,_ in self.device.calls))
        status,r=self.post('/gcs/api/servos/live',{'servo':4,'action':'update','id':s['id'],
            'field':'neutral','parameters':{'neutral':2052}})
        self.assertEqual(status,200,r);self.assertEqual(r['snapshot']['parameters']['neutral'],2052)

    def test_verified_write_reports_saved_when_output_restart_fails(self):
        status,s=self.post('/gcs/api/servos/live',{'servo':2,'action':'start'})
        self.assertEqual(status,200,s)
        self.device.fail_enable_after_write=True
        status,result=self.post('/gcs/api/servos/live',{'servo':2,'action':'update','id':s['id'],
            'field':'neutral','parameters':{'neutral':2050}})
        self.assertEqual(status,200,result)
        self.assertTrue(result['parameter_written'])
        self.assertEqual(result['snapshot']['parameters']['neutral'],2050)
        self.assertIn('supply_undervoltage',result['output_error'])
        self.assertFalse(result['session']['active'])
        self.assertFalse(self.device.pwm_enabled)

    def test_beacon_runs_without_robot_or_eye_sampling_and_binds_identity(self):
        self.a.source='offline'
        status,r=self.post('/gcs/api/beacon/command',{'action':'run','lease_ms':10000,'continuous':True,
            'channels':self.a.beacon.plan(),'target':{'url':'http://127.0.0.3'}})
        self.assertEqual(status,200,r)
        self.assertTrue(r['status']['running']);self.assertTrue(r['continuous'])
        self.assertEqual(self.a.beacon.target['device_id'],'beacon-test')
        self.assertFalse(any(path=='/api/servo' for _,path,_ in self.calls))
        self.assertEqual(self.post('/gcs/api/beacon/command',{'action':'off'})[0],200)

    def test_manual_ten_channel_run_preserves_requested_decoder_and_carriers(self):
        self.a.source='offline'
        self.calls.clear()
        rows=self.a.beacon.plan()
        for i,row in enumerate(rows):row.update(enabled=True,frequency_hz=9.123+i*7.5,duty=round(.156+i*.01,3))
        status,result=self.post('/gcs/api/beacon/command',{'action':'run','continuous':True,
            'target':{'url':'http://127.0.0.3'},'channels':rows,
            'decoder':{'window_s':.88,'update_interval_ms':140}})
        self.assertEqual(status,200,result)
        decoder=self.a.server.monitor.station_decoder
        self.assertEqual(decoder['frequencies_hz'],[r['frequency_hz'] for r in rows])
        self.assertEqual(decoder['window_s'],.88)
        self.assertEqual(decoder['update_interval_ms'],140)
        applied=self.a.beacon.status['channels']
        self.assertTrue(all(c['configured_enabled'] for c in applied))
        self.assertEqual([c['configured_duty'] for c in applied],[r['duty'] for r in rows])
        self.assertTrue(all(url=='http://127.0.0.3' for url,path,body in self.calls))

    def test_robot_identity_is_automatic_then_remembered(self):
        with patch.object(app.Monitor,'run'),patch.object(app.Monitor,'run_aux'),patch.object(app.Monitor,'run_codes'),patch('fusion_runtime.FusionRuntime.run'):
            status,r=self.post('/gcs/api/connect',{'source':'live','url':'http://127.0.0.2'})
        self.assertEqual(status,200,r)
        self.assertEqual(self.a.workspace.store.load('robot_connection',{})['device_id'],self.device.identity)


if __name__=='__main__':unittest.main(verbosity=2)
