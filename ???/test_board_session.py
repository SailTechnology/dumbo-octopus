"""真实 HTTP mock：唯一调度器的请求数量与页面租约。"""
import collections
import http.server
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from urllib.parse import urlsplit, parse_qs

import app
from board_session import BoardSession, normalize_compact1


class MockBoard(http.server.BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    def log_message(self, *args): pass
    def do_GET(self):
        path = urlsplit(self.path).path
        self.server.calls.append((time.monotonic(), self.path))
        if path == '/api/telemetry':
            if self.server.legacy:
                self.send_response(404); self.send_header('Content-Length', '2'); self.end_headers(); self.wfile.write(b'{}'); return
            data = dict(protocol='dumbo_telemetry_v1', format='compact1', device_id='test', boot_id=1, version='new',
                        power=[False,True,True,7.4,3.7,3.7,31,[0]*5,[7]*5],
                        protection=[True,False,'ok',5,[2]*5], imu=[True,True,1,[1,2,3],[0]*3,25,'ready'],
                        actuators=[False,50,4,[0]*5,'idle'], motion=[False,0,0,0,1,0,False,'idle',0],
                        sweep=[False,0,0,4,2048,2,'idle'], leds=['idle','ok',[0]*3,[0]*3],
                        eyes=[[True,False],[100,0]], pool_sample=['idle',0,0,[0]*3])
        elif path == '/api/motion':
            data = dict(protocol='dumbo_motion_v1', device_id='test', boot_id=1, server_ms=int(time.monotonic()*1000))
        elif path == '/api/status':
            data = dict(device_id='test', version='old', navigation={})
        elif path == '/api/eyes':
            data = dict(started=True, boot_id=1, eyes=[{'index':0,'online':True}])
        elif path == '/api/eyes/frames':
            self.server.seq += 1
            seq = self.server.seq
            after = int(parse_qs(urlsplit(self.path).query).get('after',['0'])[0])
            frame = dict(seq=seq, eye=0, raw_ch=[100,200,300,400],
                         read_us_ch=[seq*100000+i for i in range(4)], counter_ch=[1,2,3,4])
            data = dict(boot_id=1, latest_seq=seq, frames=[frame] if after else [])
        else:
            self.send_error(404); return
        body = json.dumps(data).encode()
        self.send_response(200); self.send_header('Content-Length', str(len(body))); self.end_headers(); self.wfile.write(body)


class SessionTests(unittest.TestCase):
    def run_session(self, legacy):
        board = http.server.ThreadingHTTPServer(('127.0.0.1', 0), MockBoard)
        board.legacy, board.calls, board.seq = legacy, [], 0
        board_thread = threading.Thread(target=board.serve_forever, daemon=True); board_thread.start()
        with tempfile.TemporaryDirectory() as tmp:
            server = app.create_server(0, Path(tmp)); a = server.app
            url = f'http://127.0.0.1:{board.server_port}'
            a.transport.bind(url, 'test')
            a.prepare_monitor(url, 'test')
            a.device_id, a.board, a.board_at, a.source = 'test', {'device_id':'test'}, time.monotonic(), 'live'
            a.board_session = BoardSession(a, server.monitor)
            worker = threading.Thread(target=a.worker, daemon=True); worker.start()
            try:
                time.sleep(1.25)
                before = list(board.calls)
                self.assertEqual(a.require_live(), url)
                self.assertEqual(list(board.calls), before)
                time.sleep(.05)
                a.view_page, a.view_expires = 'optical', time.monotonic()+.85
                time.sleep(.8)
                a.view_page = 'motion'
                time.sleep(.25)
                all_calls = list(board.calls)
                counts = collections.Counter(urlsplit(p).path for _, p in before)
                self.assertFalse(any(urlsplit(p).path in ('/api/eyes/frames','/api/nav/frames','/api/pool-sample') for _,p in before))
                self.assertFalse(any('/api/nav/frames' in p or '/api/pool-sample' in p for _,p in all_calls))
                if legacy:
                    self.assertEqual(counts['/api/telemetry'], 1)
                    self.assertGreaterEqual(counts['/api/motion'], 3)
                    self.assertLessEqual(counts['/api/motion'], 5)
                    self.assertEqual(counts['/api/status'], 1)
                else:
                    self.assertGreaterEqual(counts['/api/telemetry'], 5)
                    self.assertLessEqual(counts['/api/telemetry'], 7)
                    self.assertEqual(counts['/api/status']+counts['/api/motion'], 0)
                frame_calls = [(t,p) for t,p in all_calls if p.startswith('/api/eyes/frames')]
                frames = [t for t,_ in frame_calls]
                self.assertGreaterEqual(len(frames), 2)
                self.assertLessEqual(len(frames), 4)
                self.assertGreater(server.monitor.received, 0)
                self.assertTrue(all(b-a >= .24 for a,b in zip(frames,frames[1:])))
                limits = [parse_qs(urlsplit(p).query)['limit'] for _,p in frame_calls]
                self.assertEqual(limits, [['1']] + [['64']] * (len(limits)-1))
                self.assertEqual(a.board_session.mode, 'legacy' if legacy else 'new')
            finally:
                a.stop.set(); worker.join(3); a.transport.close(); a.retire_monitor(); server.server_close()
        board.shutdown(); board.server_close(); board_thread.join(3)

    def test_new_firmware(self): self.run_session(False)
    def test_legacy_firmware(self): self.run_session(True)

    def test_250hz_preview_negotiates_batch_and_rebases_after_loss_or_reboot(self):
        def frame(seq):
            start = (seq//2)*4000 + (seq%2)*400 + 100000
            return dict(seq=seq, eye=seq%2, raw_ch=[100,200,300,400],
                        read_us_ch=[start+1000*i for i in range(4)],
                        counter_ch=[(seq//2*4+i)%256 for i in range(4)])

        with tempfile.TemporaryDirectory() as tmp:
            server = app.create_server(0, Path(tmp)); a = server.app
            try:
                a.prepare_monitor('http://127.0.0.1:1','test')
                m = server.monitor
                a.source, a.view_page, a.view_expires = 'live', 'optical', 120
                session = BoardSession(a, m)
                replies = iter([
                    dict(started=True, frame_batch_max=128, target_frame_hz_per_eye=250,
                         eyes=[{'online':True}, {'online':True}]),
                    dict(boot_id=11, latest_seq=1000, frames=[], lost=100),
                    dict(boot_id=11, latest_seq=1100, frames=[frame(i) for i in range(1001,1101)]),
                    dict(boot_id=11, latest_seq=1240, frames=[frame(i) for i in range(1101,1229)]),
                    dict(boot_id=11, latest_seq=1350, frames=[frame(i) for i in range(1229,1351)]),
                    dict(boot_id=11, latest_seq=3840, frames=[], lost=442),
                    dict(boot_id=12, latest_seq=12, cursor_ahead=True, frames=[]),
                ])
                calls = []
                def request(path):
                    calls.append(path)
                    return next(replies)
                with patch.object(session, 'request', side_effect=request), patch.object(m.fusion, 'eye_frame') as record:
                    def poll(now):
                        with patch('board_session.time.monotonic', return_value=now):
                            session.poll_eyes(now)
                    poll(100.0)
                    self.assertEqual((m.cursor, m.received, m.lost),(1000,0,0))
                    poll(100.19)
                    self.assertEqual(len(calls), 2)
                    poll(100.20)
                    self.assertEqual((m.cursor, m.received, m.lost),(1100,100,0))
                    self.assertEqual(collections.Counter(f['eye'] for f in m.frames), {0:50,1:50})
                    poll(100.41)
                    self.assertEqual((m.cursor, m.received, m.lost),(1228,228,0))
                    poll(100.62)
                    self.assertEqual((m.cursor, m.received, m.lost),(1350,350,0))
                    self.assertEqual(record.call_count, 350)
                    self.assertEqual(record.call_args.args[0]['read_us_ch'], frame(1350)['read_us_ch'])
                    poll(100.83)
                    # The Mac sampler retains unread frames: account only for
                    # overwritten rows, then continue at the retained prefix.
                    self.assertEqual((m.cursor, m.received, m.lost),(1792,350,442))
                    poll(101.04)
                self.assertEqual((m.boot_id, m.cursor, len(m.frames)), (12,0,0))
                self.assertFalse(session.cursor_initialized)
                self.assertEqual(session.next_eye_meta, 0)
                self.assertEqual(calls, [
                    '/api/eyes','/api/eyes/frames?after=0&limit=1',
                    '/api/eyes/frames?after=1000&limit=128',
                    '/api/eyes/frames?after=1100&limit=128',
                    '/api/eyes/frames?after=1228&limit=128',
                    '/api/eyes/frames?after=1350&limit=128',
                    '/api/eyes/frames?after=1792&limit=128',
                ])
            finally:
                a.stop.set(); a.transport.close(); a.retire_monitor(); server.server_close()

    def test_shutdown_is_local_and_stops_server(self):
        with tempfile.TemporaryDirectory() as tmp:
            server = app.create_server(0, Path(tmp))
            worker = threading.Thread(target=server.serve_forever, daemon=True); worker.start()
            import http.client
            conn = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=3)
            try:
                conn.request('POST', '/api/shutdown', '{}', {'Content-Type':'application/json', 'Origin':'http://evil.invalid'})
                response = conn.getresponse(); response.read(); self.assertEqual(response.status, 403)
                conn.close()
                conn = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=3)
                conn.request('POST', '/api/shutdown', '{}', {'Content-Type':'application/json'})
                response = conn.getresponse(); response.read(); self.assertEqual(response.status, 200)
                worker.join(3)
                self.assertFalse(worker.is_alive())
                self.assertTrue(server.app.stop.is_set())
            finally:
                conn.close(); server.app.retire_monitor(); server.server_close()

    def compact_row(self):
        return dict(format='compact1', power=[False,True,True,7.4,3.7,3.7,31,[1]*5,[7]*5],
                   protection=[True,False,'ok',5,[2]*5], imu=[True,True,1,[1,2,3],[4,5,6],25,'ready'],
                   actuators=[False,50,4,[0]*5,'idle'], motion=[False,0,0,0,1,0,False,'idle',0],
                   sweep=[False,0,0,4,2048,2,'idle'], leds=['idle','ok',[0]*3,[0]*3],
                   eyes=[[True,False],[100,0]], pool_sample=['idle',0,0,[0]*3])

    def test_compact1_grasp_progress_uses_four_wrist_fields(self):
        row=self.compact_row()
        row['motion'][0]=True
        row['water_progress']=[16,2,0,0,0,16.1,16.1,12,60.5,.63,.2,.001,True,2]
        fields=('wrist_phase','wrist_strokes','wrist_pwm_us','wrist_trim_mn')
        for phase,count,pwm in [('seek',0,2500),('touch',0,2500),('grasp',0,1575),('secure',1,500),
                                ('lift',1,500),('arrived',1,500),('release',1,1820),('done',1,2500),('missed',0,2500)]:
            wrist=[phase,count,pwm,12.7]
            with self.subTest(phase=phase):
                report=normalize_compact1(dict(row,wrist_progress=wrist))['motion']['water_progress']
                self.assertEqual({k:v for k,v in report.items() if k.startswith('wrist_')},dict(zip(fields,wrist)))
                with self.assertRaises(ValueError):normalize_compact1(dict(row,wrist_progress=wrist,wrist_timing=[0,0,0]))

    def test_compact1_grasp_progress_rejects_malformed_or_wrong_trial(self):
        row=self.compact_row()
        row['motion'][0]=True
        wrist=['seek',0,2500,0]
        coord=[16,2,0,0,0,16.1,16.1,12,60.5,.63,.2,.001,True,2]
        with self.assertRaises(ValueError):normalize_compact1(dict(row,wrist_progress=wrist))
        for progress in ([13]+coord[1:],coord[:-1]+[1]):
            with self.assertRaises(ValueError):normalize_compact1(dict(row,water_progress=progress,wrist_progress=wrist))
        for bad in (wrist[:-1],wrist+[0],['caught',1,500,0],['lift',2,500,0],['lift',True,500,0],
                    ['lift',1.0,500,0],['seek',-1,2500,0],['grasp',0,499,0],['done',1,2501,0],['touch',0,2500,float('nan')]):
            with self.subTest(wrist=bad),self.assertRaises(ValueError):
                normalize_compact1(dict(row,water_progress=coord,wrist_progress=bad))

    def test_compact1_wrist_timing_is_optional_and_latched(self):
        row=self.compact_row()
        row['motion'][0]=True
        row.update(water_progress=[16,2,0,0,0,16.1,16.1,12,60.5,.63,.2,.001,True,2],
                   wrist_progress=['ready',0,500,0])
        fields=('wrist_close_ms','wrist_cycle_ms','wrist_stroke_pct')
        for phase,count,timing in [('ready',0,[0,0,0.0]),('close',0,[314,1114,55.7]),
                                   ('recover',1,[314,1114,55.7]),('prepare',1,[314,1114,55.7]),
                                   ('close',1,[7000,10000,100])]:
            row['wrist_progress'][:2]=[phase,count]
            old=normalize_compact1(row)['motion']['water_progress']
            self.assertTrue(set(fields).isdisjoint(old))
            new=normalize_compact1(dict(row,wrist_timing=timing))['motion']['water_progress']
            self.assertEqual(new,{**old,**dict(zip(fields,timing))})

    def test_compact1_rejects_invalid_or_orphan_wrist_timing(self):
        row=self.compact_row()
        row['motion'][0]=True
        coord=[16,2,0,0,0,16.1,16.1,12,60.5,.63,.2,.001,True,2]
        row.update(water_progress=coord,wrist_progress=['close',0,1700,1.2],wrist_timing=[314,1114,55.7])
        for key in ('water_progress','wrist_progress'):
            with self.assertRaises(ValueError):normalize_compact1({k:v for k,v in row.items() if k!=key})
        for progress in ([13]+coord[1:],coord[:-1]+[1],[16,3]+coord[2:]):
            with self.assertRaises(ValueError):normalize_compact1(dict(row,water_progress=progress))
        with self.assertRaises(ValueError):normalize_compact1(dict(row,motion=[False]+row['motion'][1:]))
        for bad in (None,{},[1,2],[1,2,3,4],[False,0,0],[0,0,False],[1,True,1],[1.0,2,1],[1,2.0,1],
                    [-1,2,1],[0,1,1],[1,0,1],[1,2,0],[2,2,1],[3,2,1],[7001,9000,1],[1,10001,1],
                    [1,2,-.1],[1,2,100.1],[1,2,12.34],[1,2,'1'],[1,2,float('nan')],[1,2,float('inf')]):
            with self.subTest(timing=bad),self.assertRaises(ValueError):
                normalize_compact1(dict(row,wrist_timing=bad))

    def test_compact1_layout_and_reject_truncated(self):
        row=self.compact_row()
        decoded = normalize_compact1(row)
        k=[13,2,0,0,0,10.3,10.5,1,2.3,.63,.6,.001,True,2]
        mk=normalize_compact1(dict(row,water_progress=k))['motion']
        self.assertAlmostEqual(mk['depth_error_m'],.03)
        self.assertEqual(mk['water_progress']['gain_dps'],10.3)
        self.assertEqual(mk['water_progress']['wrist'],2)
        self.assertTrue(mk['yaw_feedback_enabled'])
        coord=[16,2,0,0,0,16.1,16.1,12,60.5,.63,.6,.001,True,2]
        self.assertTrue(normalize_compact1(dict(row,water_progress=coord))['motion']['yaw_feedback_enabled'])
        wrist=['close',4,2200,78.52]
        report=normalize_compact1(dict(row,water_progress=coord,wrist_progress=wrist))['motion']['water_progress']
        self.assertEqual([report[k] for k in ('wrist_phase','wrist_strokes','wrist_pwm_us','wrist_trim_mn')],wrist)
        for bad in [wrist[:-1],['open',3,2501,74.5],['hold',4,500,float('nan')]]:
            with self.assertRaises(ValueError):normalize_compact1(dict(row,water_progress=coord,wrist_progress=bad))
        coord[7]=181
        self.assertEqual(normalize_compact1(dict(row,water_progress=coord))['motion']['water_progress']['updates'],181)
        for i,value in ((6,30),(8,140),(2,1),(7,-1)):
            bad=coord.copy();bad[i]=value
            with self.assertRaises(ValueError):normalize_compact1(dict(row,water_progress=bad))
        direct=[15,1,0,60000,0,0,0,0,0,0,0,0,False,1]
        self.assertEqual(normalize_compact1(dict(row,water_progress=direct,z=[2,1200,20]))['motion']['depth_sensor_m'],1.2)
        self.assertEqual(normalize_compact1(dict(row,water_progress=direct))['motion']['pool_trial_wait_remaining_ms'],60000)
        direct[3]+=1
        with self.assertRaises(ValueError):normalize_compact1(dict(row,water_progress=direct))
        for trial,count in [(12,10),(14,6)]:
            progress=[trial,2,count]+k[3:]
            decoded_water=normalize_compact1(dict(row,water_progress=progress))['motion']
            self.assertEqual(decoded_water['water_progress']['step'],count)
            progress[2]+=1
            with self.assertRaises(ValueError):normalize_compact1(dict(row,water_progress=progress))
        for bad in (k[:-1],[9]+k[1:],k[:5]+[61]+k[6:],k[:-1]+[3],k[:-1]+[True]):
            with self.assertRaises(ValueError):normalize_compact1(dict(row,water_progress=bad))
        with self.assertRaises(ValueError):normalize_compact1(dict(row,water_progress=k,short_progress=[2,'DW',5,0]))
        pulse=normalize_compact1(dict(row,probe_progress=[2,'DW',7,0]))['motion']
        self.assertEqual(pulse['pool_trial_state'],'running')
        self.assertEqual(pulse['probe_progress'],dict(axis='DW',step=7))
        self.assertNotIn('yaw_probe',pulse)
        for bad in ([2,'DW',20,0],[2,'EQ',0,20],[0,'EQ',1,0],[2,'A',7,0],[2,'EQ',True,0]):
            with self.assertRaises(ValueError):normalize_compact1(dict(row,probe_progress=bad))
        for key,trial,cycles in (('short_progress',6,8),('neutral_progress',7,6)):
            example=dict(row,**{key:[3,'EQ',cycles,0]})
            pulse=normalize_compact1(example)['motion']
            self.assertEqual((pulse['pool_trial_id'],pulse['pool_trial_state']),(trial,'complete'))
            self.assertEqual(pulse['probe_progress'],dict(axis='EQ',step=cycles))
            with self.assertRaises(ValueError):normalize_compact1(dict(example,probe_progress=[2,'DW',5,0]))
            with self.assertRaises(ValueError):normalize_compact1(dict(row,**{key:[2,'EQ',cycles+1,0]}))
        with_yaw = dict(row, yaw_cycle=[True,35,-3,-10,False,3,1,2,-.4,7,.01,.99])
        self.assertEqual(normalize_compact1(with_yaw)['motion']['yaw_bias_dps'], -.4)
        self.assertEqual(normalize_compact1(with_yaw)['motion']['yaw_trim_updates'], 7)
        recovery=[True,2,True,3,True,.064,True,False,2]
        live=normalize_compact1(dict(with_yaw,yaw_recovery=recovery))['motion']
        self.assertEqual(live['yaw_recovery_state'],2)
        self.assertTrue(live['yaw_lost'] and live['yaw_capped'])
        self.assertEqual(live['yaw_limit_n'],.064)
        fixture=dict(with_yaw,yaw_recovery=recovery,yaw_recheck=[2,10,0,0,-4])
        self.assertEqual(normalize_compact1(fixture)['motion']['yaw_recheck_drive_dps'],-4)
        self.assertNotIn('yaw_recheck_enabled',live)
        with self.assertRaises(ValueError):normalize_compact1(dict(with_yaw,yaw_recheck=fixture['yaw_recheck']))
        for i,value in [(0,6),(0,True),(1,13),(2,8),(3,-.01),(3,2.1),(3,float('nan')),(4,4.1),(4,False)]:
            bad=fixture['yaw_recheck'].copy();bad[i]=value
            with self.assertRaises(ValueError):normalize_compact1(dict(fixture,yaw_recheck=bad))
        with self.assertRaises(ValueError):normalize_compact1(dict(fixture,yaw_recheck=[2,0,0,0]))
        self.assertNotIn('yaw_lost',normalize_compact1(with_yaw)['motion'])
        with self.assertRaises(ValueError):normalize_compact1(dict(row,yaw_recovery=recovery))
        with self.assertRaises(ValueError):normalize_compact1(dict(with_yaw,yaw_recovery=recovery[:-1]))
        for i,value in [(0,1),(1,4),(1,True),(2,0),(3,-1),(4,False),(5,float('nan')),
                        (5,10.1),(6,1),(7,1),(8,3)]:
            bad=recovery.copy();bad[i]=value
            with self.assertRaises(ValueError):normalize_compact1(dict(with_yaw,yaw_recovery=bad))
        with_yaw['yaw_cycle'].pop()
        with self.assertRaises(ValueError):normalize_compact1(with_yaw)
        self.assertEqual(decoded['power']['cell_v'], [3.7,3.7])
        self.assertEqual(decoded['imu']['rpy_deg'], [1,2,3])
        self.assertEqual(decoded['eyes']['online'], [True,False])
        row['eyes'] = [[True]]
        with self.assertRaises(ValueError): normalize_compact1(row)

    def test_firmware_serialized_fixture_reaches_state(self):
        fixture=Path('H:/Temp/Codex/小飞象章鱼仿生/refactor_20261130/telemetry/result.json')
        if not fixture.exists(): self.skipTest('固件本地序列化产物不可用')
        wire=json.loads(fixture.read_text(encoding='utf-8'))['wire']
        with tempfile.TemporaryDirectory() as tmp:
            server=app.create_server(0,Path(tmp)); a=server.app
            try:
                a.source='live';a.device_id=wire['device_id']
                a.board={'device_id':a.device_id,'boot_id':wire['boot_id'],'version':wire['version'],
                         'servo_test':{'profile_storage_supported':True}}
                session=BoardSession(a,server.monitor);session.mode='new'
                session.accept_board(normalize_compact1(wire),time.monotonic())
                state=a.state()
                self.assertEqual(state['link']['device_id'],wire['device_id'])
                self.assertEqual(state['power']['pack_v'],8.0)
                self.assertEqual(state['channels'][0]['current_a'],.024)
                self.assertTrue(state['telemetry']['imu_valid'])
                self.assertEqual(state['telemetry']['rpy'],[0.0,-0.0,0.0])
                self.assertTrue(state['protection']['enabled'])
                self.assertEqual(state['motion']['target_frequency_hz'],.5)
                self.assertEqual(state['sweep']['revision'],1)
                self.assertTrue(state['servo_test']['profile_storage_supported'])
                self.assertEqual(state['mode'],'idle')
                self.assertEqual(state['power']['cell_v'],[4.0,4.0])
                self.assertEqual((state['servo_group']['cell1_v'],state['servo_group']['cell2_v']),(4.0,4.0))
                self.assertEqual(state['pool_sample']['state'],'complete')
                self.assertEqual(state['status_leds']['state'],'idle')
                self.assertEqual(state['leds']['state'],'idle')
                a.motion.observed['config']={'preserved':True}
                older=normalize_compact1(wire);older['server_ms']=wire['server_ms']-1
                older['mode']='stale'
                session.accept_board(older,time.monotonic())
                self.assertEqual(a.board['mode'],'idle')
                self.assertEqual(a.motion.observed['config'],{'preserved':True})
                newer=normalize_compact1(wire);newer['server_ms']=wire['server_ms']+1
                newer['parameter_revision']=wire['parameter_revision']+1
                newer['parameters_saved']=False
                session.accept_board(newer,time.monotonic())
                self.assertEqual(a.motion.observed['parameter_revision'],newer['parameter_revision'])
                self.assertNotIn('config',a.motion.observed)
                self.assertIs(a.motion.observed['parameters_saved'],False)
            finally:
                a.stop.set();a.retire_monitor();server.server_close()

    def test_gyro_conversion_and_invalid_pose(self):
        with tempfile.TemporaryDirectory() as tmp:
            server=app.create_server(0,Path(tmp));a=server.app
            try:
                a.source='live';a.device_id='test'
                session=BoardSession(a,server.monitor);session.mode='new'
                data={'device_id':'test','boot_id':7,'version':'v','power':{},'motion':{},'eyes':{},
                      'imu':{'pose_valid':True,'age_ms':0,'rate_dps':[180,90,-45]}}
                session.accept_board(data,time.monotonic())
                gyro=a.state()['telemetry']['gyro']
                import math
                for actual, expected in zip(gyro,[math.pi,math.pi/2,-math.pi/4]):
                    self.assertAlmostEqual(actual,expected)
                data['imu']['pose_valid']=False
                session.accept_board(data,time.monotonic())
                self.assertIsNone(a.state()['telemetry']['gyro'])
            finally:
                a.stop.set();a.retire_monitor();server.server_close()

    def test_initial_telemetry_does_not_invalidate_status_capability(self):
        with tempfile.TemporaryDirectory() as tmp:
            server=app.create_server(0,Path(tmp));a=server.app
            try:
                a.source='live';a.device_id='test';a.capability={'device_id':'test','read_only':True}
                a.board={'device_id':'test','boot_id':7,'version':'v','uptime_ms':1000,
                         'pool_sample_protocol':'pool_sample_v1','servo_test':{'profile_storage_supported':True}}
                session=BoardSession(a,server.monitor);session.mode='new'
                session.accept_board({'device_id':'test','boot_id':7,'version':'v','server_ms':1001,
                                      'power':{},'imu':{},'motion':{},'eyes':{}},time.monotonic())
                self.assertTrue(a.capability['read_only'])
                self.assertEqual(a.board['pool_sample_protocol'],'pool_sample_v1')
                self.assertTrue(a.board['servo_test']['profile_storage_supported'])
            finally:
                a.stop.set();a.retire_monitor();server.server_close()

    def test_restart_refresh_and_late_initialization_are_boot_bound(self):
        with tempfile.TemporaryDirectory() as tmp:
            server=app.create_server(0,Path(tmp));a=server.app
            entered=threading.Event();release=threading.Event()
            try:
                a.source='live';a.device_id='test'
                a.board={'device_id':'test','boot_id':7,'version':'v'}
                session=BoardSession(a,server.monitor);session.mode='new'
                def delayed(url,path,payload=None,timeout=1):
                    entered.set();release.wait(2)
                    return {'device_id':'test','boot_id':7,'protocol':'dumbo_motion_v1','server_ms':1}
                a.transport=delayed
                old=threading.Thread(target=session.initialize,args=(7,));old.start()
                self.assertTrue(entered.wait(1));a.board={'device_id':'test','boot_id':8,'version':'v'}
                release.set();old.join(2)
                self.assertNotEqual(a.motion.observed.get('boot_id'),7)
                calls=[]
                def io(url,path,payload=None,timeout=1):
                    calls.append(path)
                    if path=='/api/hello':return {'device_id':'test','boot_id':8,'version':'v'}
                    if path=='/api/status':return {'device_id':'test','version':'v','pool_sample_protocol':'pool_sample_v1',
                                                   'servo_test':{'profile_storage_supported':True}}
                    if path=='/api/ptk':return {'device_id':'test','read_only':True}
                    if path=='/api/parameters':return {'device_id':'test','boot_id':8,'protocol':'dumbo_motion_v1','server_ms':2}
                    raise AssertionError(path)
                a.transport=io;session.refresh_after_restart(8)
                self.assertEqual(calls,['/api/status','/api/ptk','/api/parameters'])
                self.assertEqual(a.board['pool_sample_protocol'],'pool_sample_v1')
                self.assertTrue(a.capability['read_only'])
                self.assertEqual(a.motion.observed['boot_id'],8)
                pause=threading.Event(); resume=threading.Event()
                def delayed_refresh(url,path,payload=None,timeout=1):
                    if path=='/api/ptk': pause.set();resume.wait(2)
                    return io(url,path,payload,timeout)
                a.transport=delayed_refresh
                pending=threading.Thread(target=session.refresh_after_restart,args=(8,));pending.start()
                self.assertTrue(pause.wait(1))
                a.board={'device_id':'test','boot_id':9,'version':'v'};a.capability={}
                resume.set();pending.join(2)
                self.assertNotIn('pool_sample_protocol',a.board)
                self.assertEqual(a.capability,{})
            finally:
                release.set();a.stop.set();a.retire_monitor();server.server_close()

    def test_reboot_rebinds_control_even_after_failed_status(self):
        with tempfile.TemporaryDirectory() as tmp:
            server=app.create_server(0,Path(tmp));a=server.app
            try:
                url='http://127.0.0.1:1'
                a.prepare_monitor(url,'old')
                a.transport.bind(url,'old','dumbo_control_v1')
                client=a.transport.command_client
                a.device_id='old';a.source='live'
                a.board={'device_id':'old','boot_id':7,'version':'v','control_protocol':'dumbo_control_v1'}
                a.servo_live.session={'active':True,'execution':'onboard','boot_id':7}
                session=BoardSession(a,server.monitor);session.mode='new'
                calls=[]
                def get(path):
                    calls.append(path)
                    if path=='/api/status' and calls.count(path)==1:raise TimeoutError()
                    if path=='/api/status':return {'control_protocol':'dumbo_control_v1'}
                    if path=='/api/ptk':return {'read_only':True}
                    if path=='/api/parameters':return dict(protocol='dumbo_motion_v1',device_id='new',boot_id=8,server_ms=3)
                    raise AssertionError(path)
                session.request=get
                session.accept_board(dict(device_id='new',boot_id=8,version='v',server_ms=2,
                                          power={},motion={},imu={},eyes={},control_revision=1),time.monotonic())
                for attempt in range(2):
                    deadline=time.monotonic()+1
                    while session.refreshing and time.monotonic()<deadline:time.sleep(.01)
                    self.assertFalse(session.refreshing)
                    if not attempt:
                        self.assertEqual(session.pending,{'/api/status'})
                        self.assertTrue(a.capability['read_only'])
                        self.assertFalse(a.servo_live.snapshot()['active'])
                        self.assertEqual(a.bound_stop_url(),url)
                        session.retry_at=0
                        session._schedule_refresh(8)
                self.assertEqual(calls,['/api/status','/api/ptk','/api/parameters','/api/status'])
                self.assertIsNot(client,a.transport.command_client)
                self.assertEqual(a.transport.command_client.device_id,'new')
                self.assertEqual(a.transport.command_client.fast_state['boot_id'],8)
                self.assertEqual(a.transport.command_client.commands,[])
            finally:
                a.stop.set();a.retire_monitor();server.server_close()

    def test_telemetry_boot_change_schedules_one_capability_refresh(self):
        with tempfile.TemporaryDirectory() as tmp:
            server=app.create_server(0,Path(tmp));a=server.app
            try:
                a.source='live';a.device_id='test'
                a.board={'device_id':'test','boot_id':7,'version':'v','uptime_ms':1000,
                         'pool_sample_protocol':'pool_sample_v1'}
                a.capability={'device_id':'test','old':True};calls=[]
                def io(url,path,payload=None,timeout=1):
                    calls.append(path)
                    if path=='/api/hello':return {'device_id':'test','boot_id':8,'version':'v'}
                    if path=='/api/status':return {'device_id':'test','version':'v','pool_sample_protocol':'pool_sample_v1'}
                    if path=='/api/ptk':return {'device_id':'test','read_only':True}
                    if path=='/api/parameters':return {'device_id':'test','boot_id':8,'protocol':'dumbo_motion_v1','server_ms':2}
                    raise AssertionError(path)
                a.transport=io;session=BoardSession(a,server.monitor);session.mode='new'
                telemetry={'device_id':'test','boot_id':8,'version':'v','server_ms':1,'power':{},'imu':{},'motion':{},'eyes':{}}
                session.accept_board(telemetry,time.monotonic())
                deadline=time.monotonic()+2
                while not a.capability.get('read_only') and time.monotonic()<deadline: time.sleep(.01)
                self.assertTrue(a.capability.get('read_only'))
                self.assertNotIn('old',a.capability)
                self.assertEqual(a.board['pool_sample_protocol'],'pool_sample_v1')
                session.accept_board({**telemetry,'server_ms':3},time.monotonic())
                self.assertEqual(calls.count('/api/status'),1)
            finally:
                a.stop.set();a.retire_monitor();server.server_close()
