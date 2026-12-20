"""Bench protocol fixtures only. Never connect to a physical controller."""
import base64
from copy import deepcopy
import http.client
import json
import math
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from urllib.parse import parse_qs,urlsplit

import app
from pool_sample import ENDPOINT, EYE, IMU, KEY, RECEIPT, export_session, verify_archive
from pool_test import LAMP_IDS

BOARD='001122334455'
R8='ffeeddccbbaa'
URL='http://192.0.2.2'
F=[8.,13.,18.,22.5,28.5,33.]


class Rig:
    def __init__(self,a):
        self.a=a;self.posts=[];self.lost=False;self.reject=False;self.bad=None
        self.board=dict(protocol='pool_sample_v1',device_id=BOARD,boot_id=731,session_id=0,state='idle',
                        beacon_receipt_version=1,delay_ms=30000,duration_ms=60000,reason='idle',
                        remaining_ms=0,imu_count=0,eye0_count=0,eye1_count=0,clock_epoch=1,calibration_revision=0,
                        begin_us=31_000_000,end_us=91_000_000,eyes=[],eye_boot_id=41)
        self.cap=dict(protocol='dumbo_beacons_v1',device_id=R8,active=False,running=False,mode='off',
                      identifying=False,timing_fault=False,outputs_locked=False,applied_command_id=0,
                      channels=[],limits={'run_max_lease_ms':3600000})
    def __call__(self,url,path,body=None,timeout=3):
        if body is not None:self.posts.append((path,deepcopy(body)))
        if url==URL:
            if path=='/api/status':return dict(device_id=R8,timer_healthy=True,boot_confirmed=True,ota_busy=False)
            if path!='/api/beacons':raise AssertionError(path)
            c=self.cap
            if body is None:return deepcopy(c)
            action=body['action'];c['applied_command_id']+=1
            if action=='configure':
                c['channels']=[dict(channel=r['channel'],configured_enabled=r['enabled'],enabled=False,
                    configured_frequency_hz=r['frequency_hz'],frequency_hz=r['frequency_hz'],
                    configured_duty=r['duty'],duty=r['duty']) for r in body['channels']]
            if action=='start':
                c.update(running=True,active=True,mode='modulation',lease_remaining_ms=body['lease_ms'])
                for r in c['channels']:r.update(enabled=r['configured_enabled'],phase_start_us=123456)
                if self.bad:self.bad(c)
            if action=='identify':
                c.update(active=True,identifying=True,mode='identify',identify_remaining_ms=5000,channels=[dict(channel=body['channel'],enabled=True)])
            if action=='off':
                c.update(active=False,running=False,identifying=False,mode='off')
                for ch in c['channels']:ch['enabled']=False
            return dict(accepted=True,command_id=c['applied_command_id'])
        if url!=self.a.server.monitor.url:raise AssertionError(url)
        if path in ('/api/hello','/api/ptk','/api/parameters'):raise RuntimeError('HTTP 404')
        if path=='/api/status':return dict(device_id=BOARD,pool_sample_protocol='pool_sample_v1')
        if path!=ENDPOINT:raise AssertionError(path)
        if body is None:
            if self.lost=='unreachable' and self.board['state']=='countdown':raise TimeoutError('submerged')
            return deepcopy(self.board)
        if body['action']=='start':
            if self.reject:raise RuntimeError('IMU not ready')
            self.board.update(state='countdown',remaining_ms=30000,session_id=body['session_id']+1,frequencies_hz=body['frequencies_hz'],
                              **{k:body[k] for k in RECEIPT})
            if self.lost:raise TimeoutError('missing ACK')
        if body['action']=='start_sensors':
            if self.reject:raise RuntimeError('IMU not ready')
            self.board.update(state='countdown',remaining_ms=30000,session_id=body['session_id']+1,
                              sensor_only=True,sensor_rates_verified=True)
            if self.lost:raise TimeoutError('missing ACK')
        if body['action']=='cancel':self.board.update(state='cancelled',remaining_ms=0,reason='operator_cancelled')
        if body['action']=='release':
            self.board['state']='idle'
            for k in RECEIPT:self.board.pop(k,None)
        return deepcopy(self.board)


class PoolSampleTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.server=app.create_server(0,Path(self.tmp.name))
        a=self.a=self.server.app;a.pool_test.apply({})
        self.rig=Rig(a);a.transport=self.rig
        self.server.station.draft['beacon_device']={'device_id':R8,'url':URL}
        a.source='live';a.device_id=BOARD;a.board={'device_id':BOARD,'pool_sample_protocol':'pool_sample_v1'};a.board_at=time.monotonic()
    def tearDown(self):
        self.a.stop.set();self.a.retire_monitor();self.server.server_close();self.tmp.cleanup()
    def body(self,action):
        return {'action':action,'beacon_device_id':R8,**{k:self.rig.board[k] for k in KEY}}
    def start(self):
        return self.a.pool_sample.command(self.body('start'))
    def actions(self):
        return [b['action'] for _,b in self.rig.posts]
    def wait_export(self):
        for _ in range(200):
            if self.a.pool_sample.job['state']!='running':return self.a.pool_sample.job
            time.sleep(.01)
        self.fail('取回超时')

    def test_telemetry_preserves_capability_only_for_same_boot(self):
        from board_session import BoardSession
        self.a.board.update(boot_id=731,version='v',control_protocol='dumbo_control_v1',
                            servo_test={'profile_storage_supported':True})
        session=BoardSession(self.a,self.server.monitor);session.mode='new'
        telemetry={'device_id':BOARD,'boot_id':731,'version':'v','power':{},'imu':{},'motion':{},'eyes':{}}
        session.accept_board(telemetry,time.monotonic())
        self.assertTrue(self.a.pool_sample.snapshot()['available'])
        self.assertEqual(self.a.board['control_protocol'],'dumbo_control_v1')
        self.assertTrue(self.a.board['servo_test']['profile_storage_supported'])
        session.accept_board({**telemetry,'boot_id':732},time.monotonic())
        self.assertFalse(self.a.pool_sample.snapshot()['available'])
        self.assertNotIn('pool_sample_protocol',self.a.board)
        self.assertNotIn('profile_storage_supported',self.a.board['servo_test'])

    def test_one_click_and_manual_override(self):
        r=self.start()
        self.assertEqual(self.actions(),['configure','start','start'])
        sent=self.rig.posts
        self.assertEqual([b['channel'] for b in sent[0][1]['channels'] if b['enabled']],list(LAMP_IDS))
        self.assertEqual(r['frequencies_hz'],F);self.assertEqual(r['beacon_command_id'],2)
        self.assertEqual(sent[1][1]['lease_ms'],105000)
        self.assertFalse(self.a.beacon.continuous)
        for _ in range(2):self.a.beacon.poll();self.a.pool_sample.snapshot()
        self.assertEqual(len(sent),3)
        with self.assertRaises(RuntimeError):self.a.beacon.command(dict(action='identify',channel=5))
        self.a.pool_sample.command(self.body('cancel'))
        self.assertEqual(self.actions()[-2:],['cancel','off'])
        with self.assertRaises(ValueError):self.a.pool_sample.command(self.body('release'))
        with self.assertRaisesRegex(ValueError,'不释放'):self.a.pool_sample.command(dict(self.body('release'),confirm_release=True))
        self.a.pool_sample.poll()
        self.assertEqual(self.a.pool_sample.job['state'],'idle')
        self.assertTrue(self.a.pool_sample.command(self.body('export'))['accepted'])
        result=self.wait_export();self.assertTrue(result['raw_verified']);self.assertIn('incomplete.jsonl',result['file'])
        self.a.pool_sample.poll();self.assertIs(result,self.a.pool_sample.job)
        self.assertEqual(self.a.pool_sample.command(dict(self.body('release'),confirm_release=True))['state'],'idle')
        self.assertEqual(self.rig.posts[-1][1]['archived_imu'],0)

    def test_current_lights_arm_raw_capture_and_cancel_owned_lease(self):
        self.rig.board['capture_schema']=2
        for lamp in self.server.station.draft['beacons']:
            channel=lamp['channel']
            lamp['enabled']=channel in (2,3)
            if channel in (2,3):
                lamp['frequency_hz']={2:13,3:8}[channel]
                self.a.beacon.duties[str(channel)]=.5
        self.rig.lost=True  # Read back a lost response without a second start.
        result=self.a.pool_sample.command(self.body('start_lights'))
        self.assertEqual(self.actions(),['configure','start','start_sensors'])
        self.assertTrue(result['sensor_only'])
        self.assertEqual(result['lighting']['channels'],[
            {'channel':2,'frequency_hz':13,'duty':.5}, {'channel':3,'frequency_hz':8,'duty':.5}])
        self.assertEqual(self.a.pool_sample.snapshot()['lighting'],result['lighting'])
        path=self.a.pool_sample.archive_dir(result)/'beacon_receipt.json'
        self.assertEqual(json.loads(path.read_text()),result['lighting'])
        self.a.pool_sample.command(self.body('cancel'))
        self.assertEqual(self.actions()[-2:],['cancel','off'])
        self.assertFalse(self.rig.cap['running'])

    def test_clear_empty_countdown_cancels_and_releases_without_export(self):
        self.rig.board.update(capture_schema=2, depth_count=0)
        started = self.start()
        result = self.a.pool_sample.command(self.body('clear_empty'))
        self.assertEqual(self.actions()[-3:], ['cancel', 'off', 'release'])
        self.assertEqual(result['state'], 'idle')
        self.assertEqual(result['session_id'], started['session_id'])
        self.assertEqual(self.rig.posts[-1][1]['archived_depth'], 0)
        self.assertEqual(self.a.pool_sample.job['state'], 'idle')
        self.assertFalse(self.rig.cap['running'])

    def test_clear_empty_checks_frozen_counts_and_session(self):
        self.start()
        self.a.pool_sample.command(self.body('cancel'))
        clear = self.body('clear_empty')
        before = self.actions()
        self.rig.board.update(capture_schema=2, depth_count=1)
        with self.assertRaisesRegex(ValueError, '零条采样'):
            self.a.pool_sample.command(clear)
        self.rig.board['depth_count'] = 0
        with self.assertRaisesRegex(RuntimeError, '会话已改变'):
            self.a.pool_sample.command({**clear, 'session_id': clear['session_id'] + 1})
        self.assertEqual(self.actions(), before)
        self.assertEqual(self.a.pool_sample.command(clear)['state'], 'idle')
        self.assertEqual(self.actions(), before + ['release'])

    def test_clear_empty_preserves_data_arriving_during_cancel(self):
        self.rig.board.update(capture_schema=2, depth_count=0)
        self.start()
        transport = self.a.transport

        def late_sample(url, path, body=None, **kwargs):
            if body and body.get('action') == 'cancel':
                self.rig.board['depth_count'] = 1
            return transport(url, path, body, **kwargs)

        self.a.transport = late_sample
        with self.assertRaisesRegex(ValueError, '本轮已有数据'):
            self.a.pool_sample.command(self.body('clear_empty'))
        self.assertEqual(self.actions()[-2:], ['cancel', 'off'])
        self.assertNotIn('release', self.actions())
        self.assertEqual(self.rig.board['state'], 'cancelled')
        self.assertEqual(self.rig.board['depth_count'], 1)

    def test_clear_empty_refuses_recording_export_or_failed_archive(self):
        self.start()
        self.rig.board['state'] = 'recording'
        before = self.actions()
        with self.assertRaisesRegex(ValueError, '零条采样'):
            self.a.pool_sample.command(self.body('clear_empty'))
        self.rig.board['state'] = 'cancelled'
        self.a.pool_sample.job['state'] = 'running'
        with self.assertRaisesRegex(RuntimeError, '正在取回'):
            self.a.pool_sample.command(self.body('clear_empty'))
        self.a.pool_sample.job['state'] = 'idle'
        with patch('pool_sample.export_session', side_effect=OSError('disk full')):
            with self.assertRaisesRegex(OSError, 'disk full'):
                self.a.pool_sample.command(self.body('clear_empty'))
        self.assertEqual(self.actions(), before)
        self.assertEqual(self.rig.board['state'], 'cancelled')

    def test_preflight_does_not_steal_outputs_or_arm_old_firmware(self):
        with self.assertRaises(RuntimeError):self.a.pool_sample.command(dict(self.body('start'),beacon_device_id=BOARD))
        self.rig.cap['active']=True
        with self.assertRaises(RuntimeError):self.start()
        self.rig.cap['active']=False;self.rig.board.pop('beacon_receipt_version')
        with self.assertRaises(RuntimeError):self.start()
        self.assertEqual(self.actions(),[])
        attempts=[json.loads(p.read_text('utf-8')) for p in (self.a.pool_sample.root/'attempts').glob('*.json')]
        self.assertEqual(len(attempts),3);self.assertTrue(all(x['state']=='not_confirmed' and x['reason'] for x in attempts))

    def test_bad_sixth_channel_or_short_lease_never_arms(self):
        self.rig.bad=lambda c:c.update(lease_remaining_ms=500)
        with self.assertRaisesRegex(RuntimeError,'租约不足'):self.start()
        self.assertEqual(self.actions(),['configure','start','off'])
        self.rig.bad=lambda c:c['channels'][7].update(enabled=True)
        with self.assertRaisesRegex(RuntimeError,'六路'):self.start()
        self.assertFalse(any(p==ENDPOINT for p,_ in self.rig.posts))

    def test_missing_ack_and_rejection_have_different_outcomes(self):
        self.rig.reject=True
        with self.assertRaisesRegex(RuntimeError,'主板未启动'):self.start()
        self.assertEqual(self.actions(),['configure','start','start','off'])
        self.rig.reject=False;self.rig.lost=True
        self.assertEqual(self.start()['state'],'countdown')
        self.assertEqual(self.actions()[4:],['configure','start','start'])
        self.assertTrue(self.rig.cap['running'])

    def test_disconnected_board_does_not_restart_or_cut_valid_lease(self):
        self.rig.lost='unreachable'
        with self.assertRaisesRegex(RuntimeError,'不重发'):self.start()
        self.assertFalse(self.a.pool_sample.snapshot()['available'])
        self.assertEqual(self.actions(),['configure','start','start'])
        with self.assertRaisesRegex(RuntimeError,'主板取消未确认.*信标已回读关闭'):
            self.a.pool_sample.command(self.body('cancel'))
        self.assertEqual(self.actions()[-1],'off')

    def test_cancel_does_not_stop_someone_elses_new_lamp_run(self):
        self.start();self.rig.cap['applied_command_id']+=1
        with self.assertRaisesRegex(RuntimeError,'不是本轮'):self.a.pool_sample.command(self.body('cancel'))
        self.assertNotIn('off',self.actions())

    def test_prior_boot_without_terminal_is_not_a_recovered_recording(self):
        self.rig.board['journal_version']=1
        j=dict(device_id=BOARD,boot_id=731,read_result='ESP_OK',armed={'boot_id':730,'session_id':9},
               terminal={'boot_id':730,'session_id':8,'state':'failed','reason':'eye_stale'})
        self.a.transport=lambda u,p,*args:deepcopy(j) if p==ENDPOINT+'?journal=1' else self.rig(u,p,*args)
        self.a.pool_sample.poll();journal=self.a.pool_sample.snapshot()['journal']
        self.assertTrue(journal['interrupted']);self.assertEqual(json.loads(Path(journal['file']).read_text('utf-8')),j)
        self.assertEqual(self.a.pool_sample.job['state'],'idle');self.assertEqual(self.actions(),[])
        self.assertFalse(list(self.a.pool_sample.root.rglob('joint.jsonl')))

    def test_log_window_includes_failed_attempt_but_not_other_boot(self):
        p=self.a.pool_sample;s=dict(self.rig.board,session_id=1,state='failed',begin_us=31_000_000,frozen_us=34_000_000)
        wrong=True
        def transport(url,path,timeout=3):
            self.assertTrue(path.startswith('/api/movement-log?'))
            q=parse_qs(urlsplit(path).query);events=q['kind']==['events']
            after=int(q['after'][0]);end=int(q['end'][0]) or 50;limit=int(q['limit'][0])
            seqs=list(range(max(1,after+1),end+1))[:limit]
            return dict(device_id=BOARD,boot_id=732 if wrong and events else 731,rows=[
                        dict(seq=i,uptime_ms=i*1000) for i in seqs],end=end,oldest_available=1,
                        server_ms=50_000,window_s=1800,gap=False,more=bool(seqs and seqs[-1]<end))
        self.a.transport=transport;path=p.archive_dir(s);path.mkdir(parents=True)
        self.assertIn('启动号不符',p._archive_logs(self.server.monitor.url,s,path))
        m=json.loads((path/'board_logs.json').read_text('utf-8'))['rings']
        self.assertFalse(m['events']['rows']);self.assertEqual([x['seq'] for x in m['samples']['rows']],list(range(1,36)))
        wrong=False;self.assertNotIn('未取回',p._archive_logs(self.server.monitor.url,s,path))
        self.assertEqual(len(json.loads((path/'board_logs.json').read_text('utf-8'))['rings']['events']['rows']),35)

    def test_export_reports_download_processing_verify_and_logs_separately(self):
        p=self.a.pool_sample;s=dict(self.rig.board,session_id=1,state='failed',reason='test',
                                  imu_count=1,eye0_count=0,eye1_count=0,binary_page_version=1,binary_page_max=512)
        key={k:s[k] for k in KEY};seen=[]
        def transport(url,path):
            self.assertIn('format=binary&limit=512',path)
            seen.append(p.job['stage'])
            return {**key,'part':'imu','offset':0,'count':1,'data':IMU.pack(1,50,99,0,2,*([0.]*16))}
        self.a.transport=transport;p.job=dict(state='running',progress=0,**key)
        import pool_sample
        original_diagnostic=pool_sample._diagnostic;original_verify=pool_sample.verify_archive
        def diagnostic(*args):seen.append(p.job['stage']);return original_diagnostic(*args)
        def verify(*args):seen.append(p.job['stage']);return original_verify(*args)
        def logs(*args):seen.append(p.job['stage']);return 'test logs'
        with patch('pool_sample._diagnostic',diagnostic),patch('pool_sample.verify_archive',verify),patch.object(p,'_archive_logs',logs):
            p._export(self.a.server.monitor.url,s,key)
        self.assertEqual(seen,['download','processing','verify','logs'])
        self.assertEqual(p.job['state'],'done');self.assertTrue(p.job['raw_verified'])
        transfer=p.job['transfer'];self.assertEqual(transfer['requests'],1);self.assertEqual(transfer['received_bytes'],96)
        self.assertEqual(transfer['failed_requests'],0)
        self.assertEqual(json.loads((p.archive_dir(s)/'download_stats.json').read_text('utf-8'))['requests'],1)

    def test_failed_download_request_is_in_timing_and_does_not_allow_release(self):
        p=self.a.pool_sample;s=dict(self.rig.board,session_id=1,state='failed',reason='test',imu_count=1,eye0_count=0,eye1_count=0)
        key={k:s[k] for k in KEY};p.job=dict(state='running',progress=0,**key)
        self.a.transport=lambda *args:(_ for _ in ()).throw(TimeoutError('test read timeout'))
        with patch.object(p,'_archive_logs',return_value='test logs'):
            p._export(self.a.server.monitor.url,s,key)
        self.assertEqual(p.job['state'],'error');self.assertNotIn('raw_verified',p.job)
        self.assertEqual(p.job['transfer']['requests'],1);self.assertEqual(p.job['transfer']['failed_requests'],1)
        self.assertEqual(p.job['transfer']['received_bytes'],0)

    def test_ten_second_probe_has_no_robot_traffic_or_continuous_lease(self):
        self.a.source='offline'
        with self.assertRaises(RuntimeError):self.a.pool_sample.command(dict(action='probe',beacon_device_id=R8))
        self.a.beacon.connect(self.server.station.draft['beacon_device'])
        r=self.a.pool_sample.command(dict(action='probe',beacon_device_id=R8))
        self.assertEqual(r['frequencies_hz'],F);self.assertEqual(self.actions(),['configure','start'])
        self.assertEqual(self.rig.posts[-1][1]['lease_ms'],10000)
        self.assertFalse(self.a.beacon.continuous);self.assertFalse(self.a.beacon.sample_run)
        self.assertEqual(self.rig.board['state'],'idle')

    def test_identification_and_http_snapshot_without_robot(self):
        self.a.source='offline'
        self.a.beacon.connect(self.server.station.draft['beacon_device'])
        self.a.pool_sample.command(dict(action='identify',channel=5,beacon_device_id=R8))
        self.assertEqual(self.rig.posts[-1][1],dict(action='identify',channel=5,lease_ms=5000))
        with self.assertRaises(ValueError):self.a.pool_sample.command(dict(action='identify',channel=4,beacon_device_id=R8))
        th=threading.Thread(target=self.server.serve_forever,daemon=True);th.start()
        try:
            c=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=3)
            c.request('GET','/gcs/api/pool-sample');r=c.getresponse();s=json.loads(r.read());self.assertEqual(r.status,200)
            self.assertFalse(s['available']);self.assertEqual(s['beacon']['readback']['mode'],'identify')
            c.request('POST','/gcs/api/pool-sample',json.dumps(dict(action='off',beacon_device_id=R8)),{'Content-Type':'application/json'})
            r=c.getresponse();r.read();self.assertEqual(r.status,200);c.close()
            self.assertEqual(self.actions(),['identify','off'])
        finally:self.server.shutdown();th.join(3)


class ExportTests(unittest.TestCase):
    def test_binary_failure_resume_and_legacy_archive_have_identical_raw_files(self):
        meta=dict(device_id=BOARD,boot_id=2,session_id=4,state='failed',reason='test_fault',imu_count=700,
                  eye0_count=1,eye1_count=0,begin_us=10,end_us=60,binary_page_version=1,binary_page_max=512)
        imu=b''.join(IMU.pack(i+1,50,99,0,2,*([float(i)]*16)) for i in range(700))
        eye=EYE.pack(15,16,17,18,0,-1,2,3,1,0,0,1,2,3)
        calls=[];wrong=True;phases=[]
        def page(part,offset):
            calls.append((part,offset));data=imu if part=='imu' else eye;size=IMU.size if part=='imu' else EYE.size
            raw=data[offset*size:(offset+512)*size]
            return {**{k:meta[k] for k in KEY},'boot_id':3 if wrong and offset else 2,
                    'part':part,'offset':offset,'count':len(raw)//size,'data':raw}
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'binary'
            with self.assertRaisesRegex(ValueError,'身份'):export_session(meta,page,path,phase=phases.append)
            self.assertEqual((path/'imu.bin').read_bytes(),imu[:512*IMU.size])
            calls.clear();wrong=False
            dest,_=export_session(meta,page,path,phase=phases.append);verify_archive(meta,path)
            self.assertEqual(calls,[('imu',512)]);self.assertEqual(phases,['download','processing']*2)
            self.assertEqual((path/'imu.bin').read_bytes(),imu);self.assertEqual((path/'eyes.bin').read_bytes(),eye)
            def legacy(part,offset):
                p=page(part,offset);raw=p['data'][:128*(IMU.size if part=='imu' else EYE.size)]
                return {**p,'count':len(raw)//(IMU.size if part=='imu' else EYE.size),'data':base64.b64encode(raw).decode()}
            old=Path(tmp)/'legacy';old_dest,_=export_session(meta,legacy,old)
            for name in ('imu.bin','eyes.bin','raw_manifest.json'):
                self.assertEqual((path/name).read_bytes(),(old/name).read_bytes())
            self.assertEqual(Path(dest).read_bytes(),Path(old_dest).read_bytes())

    def test_binary_requires_capability_and_valid_header(self):
        from pool_download import decode_binary_page
        good='1,001122334455,2,4,depth,0,1'
        self.assertEqual(decode_binary_page(bytes(32),good)['count'],1)
        for header in ('',good.replace(',2,',',0,'),good.replace('depth','unknown'),good.replace(',1',',513')):
            with self.subTest(header=header),self.assertRaises(ValueError):decode_binary_page(bytes(32),header)
        with self.assertRaises(ValueError):decode_binary_page(bytes(31),good)
        meta=dict(device_id=BOARD,boot_id=2,session_id=4,state='failed',reason='test',imu_count=1,eye0_count=0,eye1_count=0)
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError,'身份'):
                export_session(meta,lambda p,o:{**{k:meta[k] for k in KEY},'part':p,'offset':o,'count':1,'data':bytes(96)},Path(tmp))

    def test_bad_imu_keeps_raw_bits_and_both_eyes_even_when_board_claims_complete(self):
        meta=dict(device_id=BOARD,boot_id=2,session_id=4,state='complete',reason='ok',imu_count=1,eye0_count=1,eye1_count=1,
                  begin_us=10,end_us=60,clock_epoch=1,calibration_revision=0,eye_boot_id=2,eyes=[],frequencies_hz=F)
        imu=IMU.pack(1,0,99,0,2,float('nan'),*([0.]*15))
        eyes=b''.join(EYE.pack(15,16,17,18,0,-1,2,3,e+1,e,0,1,2,3) for e in (0,1))
        def page(p,o):
            return {**{k:meta[k] for k in KEY},'part':p,'offset':o,'count':1 if p=='imu' else 2,
                    'data':base64.b64encode(imu if p=='imu' else eyes).decode()}
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp);dest,_=export_session(meta,page,path)
            self.assertEqual(Path(dest).name,'incomplete.jsonl')
            self.assertEqual((path/'imu.bin').read_bytes(),imu);self.assertEqual((path/'eyes.bin').read_bytes(),eyes)
            rows=[json.loads(x) for x in Path(dest).read_text('utf-8').splitlines()]
            self.assertIsNone(rows[1]['data']['accel'][0]);self.assertEqual(rows[1]['data']['board_us'],0)
            self.assertEqual([r['data']['eye'] for r in rows if r['type']=='raw_eye'],[0,1]);verify_archive(meta,path)
            (path/'imu.bin').write_bytes(b'X'+imu[1:])
            with self.assertRaisesRegex(ValueError,'SHA256'):verify_archive(meta,path)

    def test_link_failure_keeps_other_source_and_resumes_only_matching_pages(self):
        meta=dict(device_id=BOARD,boot_id=2,session_id=4,state='failed',reason='eye_stale',imu_count=130,eye0_count=1,eye1_count=0,
                  begin_us=10,end_us=60)
        imu=IMU.pack(1,50,99,0,2,*([0.]*16))
        eye=EYE.pack(15,16,17,18,0,-1,2,3,1,0,0,1,2,3)
        calls=[];wrong=True
        def page(p,o):
            calls.append((p,o));n=min(128,130-o) if p=='imu' else 1
            return {**{k:meta[k] for k in KEY},'boot_id':3 if wrong and o else 2,'part':p,'offset':o,'count':n,
                    'data':base64.b64encode(imu*n if p=='imu' else eye).decode()}
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)
            with self.assertRaisesRegex(ValueError,'身份'):export_session(meta,page,path)
            self.assertEqual((path/'imu.bin').read_bytes(),imu*128);self.assertEqual((path/'eyes.bin').read_bytes(),eye)
            self.assertFalse((path/'joint.jsonl').exists())
            with self.assertRaisesRegex(ValueError,'不完整'):verify_archive(meta,path)
            self.assertEqual(calls,[('imu',0),('imu',128),('eye',0)])
            calls.clear();wrong=False;dest,_=export_session(meta,page,path)
            self.assertEqual(calls,[('imu',128)]);self.assertIn('incomplete.jsonl',dest);verify_archive(meta,path)
            with self.assertRaisesRegex(ValueError,'不同'):export_session(dict(meta,session_id=5),page,path)
    def test_paged_adc_decodes_physical_h5_without_confusing_slot_four(self):
        n=128; t0=1000000
        meta=dict(device_id=BOARD,boot_id=23,session_id=7,clock_epoch=1,calibration_revision=2,state='complete',
                  imu_count=800,eye0_count=n,eye1_count=n,frequencies_hz=F,begin_us=t0,end_us=t0+1000000,
                  reason='ok',eyes=[],eye_boot_id=12,beacon_device_id=R8,beacon_command_id=19,beacon_phase_start_us=123)
        imu=[IMU.pack(i+1,t0+i*1250,1000+i*1250,1250,1,*([0.]*12+[1.,0.,0.,0.])) for i in range(800)];eye=[]
        for i in range(n):
            for e in range(2):
                times=[t0+int(i*1e6/n)+q*200+e*50 for q in range(4)]
                raw=[int((1.3+.03*math.sin(2*math.pi*22.5*t/1e6))*8388608/2.8) for t in times]
                eye.append(EYE.pack(*times,*raw,len(eye)+1,e,*[(4*i+j)%256 for j in range(4)]))
        def page(part,off):
            data=(imu if part=='imu' else eye)[off:off+128]
            return {**{k:meta[k] for k in KEY},'part':part,'offset':off,'count':len(data),
                    'data':base64.b64encode(b''.join(data)).decode('ascii')}
        with tempfile.TemporaryDirectory() as tmp:
            dest,stats=export_session(meta,page,Path(tmp)/'one')
            self.assertTrue(Path(dest).is_file())
            self.assertEqual(stats['detected_windows_by_lamp'],[dict.fromkeys(LAMP_IDS,0)|{5:1}]*2)
            header=json.loads(Path(dest).read_text('utf-8').splitlines()[0])['data']
            self.assertEqual(header['lamp_ids'],list(LAMP_IDS));self.assertEqual(header['beacon_gpio_receipt']['beacon_command_id'],19)
            with self.assertRaises(ValueError):export_session(meta,lambda p,o:dict(page(p,o),session_id=8),Path(tmp)/'wrong')
            self.assertFalse((Path(tmp)/'wrong'/'joint.jsonl').exists())

if __name__=='__main__':unittest.main()
