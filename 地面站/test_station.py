"""Offline integration checks. Fake HTTP devices only; no physical operations."""
import copy
import http.client
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

import app
from core import Workspace, demo_state, live_state, mission_defaults, mission_metrics, servo_defaults, validate_mission, validate_servos
from app import GroundStation
from frequency_plans import inspect_sampling, validate_decoder


class StationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.server = app.create_server(0, Path(self.temp.name))
        self.a = self.server.app
        self.server.station = GroundStation(self.server.monitor, self.server.trial, root=Path(self.temp.name)/'optical')
        self.calls = []
        self.cap = {'device_id': 'beacon-test', 'protocol': 'dumbo_beacons_v1', 'active': False,
                    'running': False, 'identifying': False, 'timing_fault': False, 'applied_command_id': 0,
                    'channels': []}
        self.a.transport = self.transport

    def tearDown(self):
        self.a.stop.set()
        self.a.retire_monitor()
        self.a.workspace.record_stop()
        self.server.server_close()
        self.temp.cleanup()

    def transport(self, url, path, payload=None, timeout=3):
        self.calls.append((url, path, payload))
        if path == '/api/beacons':
            if payload:
                self.cap['applied_command_id'] += 1
                if payload['action'] == 'off':
                    self.cap.update(active=False, running=False, identifying=False)
                if payload['action'] == 'start':
                    self.cap.update(active=True, running=True)
                if payload['action'] == 'configure':
                    self.cap['channels'] = [{'channel': c['channel'], 'configured_enabled': c['enabled'],
                        'configured_frequency_hz': c['frequency_hz'], 'configured_duty': c['duty']} for c in payload['channels']]
                return {'accepted': True, 'command_id': self.cap['applied_command_id']}
            return copy.deepcopy(self.cap)
        if path == '/api/status':
            return {'device_id': 'robot-test', 'version': 'test'}
        if path == '/api/servo':
            return {'accepted': True}
        raise ValueError('Unmocked endpoint: '+path)

    def live_beacon(self):
        self.a.source, self.a.device_id = 'live', 'robot-test'
        self.a.beacon.target = {'url': 'http://127.0.0.2', 'device_id': 'beacon-test'}
        self.server.station.draft['beacon_device'] = copy.deepcopy(self.a.beacon.target)
        self.a.beacon.checked = time.monotonic()

    def test_disconnected_and_saving_do_not_access_hardware(self):
        self.a.state()
        self.a.workspace.save_servos(servo_defaults())
        self.a.workspace.save_mission(mission_defaults())
        self.a.beacon.save({'channels': self.a.beacon.plan()})
        self.a.software_stop()
        self.assertEqual(self.calls, [])

    def test_pool_diagnostics_do_not_mix_boards_or_boots(self):
        self.a.source,self.a.device_id='live','robot-test'
        self.a.board=dict(device_id='robot-test',boot_id=11)
        self.a.require_live=lambda:'http://127.0.0.2'
        diagnostic=dict(self.a.board,available=True,pc=123,stack_min_free_bytes={'servo_test':800})
        def fixture(url,path,payload=None,timeout=2):
            self.assertIsNone(payload)
            if path=='/api/crash':return diagnostic
            return dict(self.a.board,protocol='dumbo_motion_v1',water_task_version=1,
                        session_id=2,internal_heap_min_bytes=75,unrelated='ignored')
        self.a.transport=fixture
        self.assertEqual(self.a.motion.trial_readback()['water_task_version'],1)
        report=app.diagnostics.read(self.a,crash=True)
        self.assertEqual(report['crash']['pc'],123)
        self.assertEqual(report['internal_heap_min_bytes'],75)
        self.assertNotIn('unrelated',report['motion'])
        for changed in (dict(boot_id=12),dict(device_id='other')):
            diagnostic.update(self.a.board,**changed)
            with self.assertRaises(RuntimeError):app.diagnostics.read(self.a,crash=True)
        diagnostic.clear()
        self.assertIsNone(app.diagnostics.read(self.a,crash=True)['crash']['available'])

    def test_depth_rate_forwards_only_supported_integer_on_bound_boot(self):
        self.a.source, self.a.device_id = 'live', 'robot-test'
        self.a.board = dict(device_id='robot-test', boot_id=11)
        self.a.require_live = lambda: 'http://127.0.0.2'
        def depth_fixture(url, path, body, timeout):
            self.assertEqual(path, '/api/depth')
            self.calls.append(body)
            return dict(self.a.board, protocol='dumbo_depth_v1',rate_hz=body['rate_hz'])
        self.a.transport = depth_fixture
        cmd = dict(self.a.board, action='config', rate_hz=50)
        self.assertEqual(self.a.depth(cmd)['rate_hz'], 50)
        cmd20 = dict(cmd, rate_hz=20)
        self.assertEqual(self.a.depth(cmd20)['rate_hz'], 20)
        self.assertEqual(self.a.depth(dict(cmd,boot_id=10,device_id='last'))['boot_id'],11)
        for bad in (dict(rate_hz=49), dict(rate_hz=50.5)):
            with self.assertRaises(ValueError):
                self.a.depth(dict(cmd, **bad))
        self.assertEqual(self.calls, [cmd, cmd20, cmd])

    def test_ptk_snapshots_survive_channel_switch_and_invalidate_on_disconnect(self):
        self.a.device_id = 'robot-test'
        self.a.require_live = lambda: 'http://127.0.0.2'
        first = self.a.ptk_bridge(0)
        first.snapshot = {'snapshot_id': 's0'}
        second = self.a.ptk_bridge(1)
        second.snapshot = {'snapshot_id': 's1'}
        self.assertEqual(self.a.ptk_bridge(0).snapshot['snapshot_id'], 's0')
        self.assertEqual(self.a.ptk_bridge(1).snapshot['snapshot_id'], 's1')
        self.a.retire_monitor()
        self.assertIsNone(first.snapshot)
        self.assertIsNone(second.snapshot)

    def test_view_lease_and_stream_contract(self):
        worker = threading.Thread(target=self.server.serve_forever, daemon=True)
        worker.start()
        conn = http.client.HTTPConnection('127.0.0.1', self.server.server_port, timeout=3)
        try:
            conn.request('POST', '/gcs/api/view', json.dumps({'page':'optical'}),
                         {'Content-Type':'application/json'})
            response = conn.getresponse()
            self.assertEqual(response.status, 200)
            self.assertEqual(json.loads(response.read())['lease_ms'], 5000)
            self.assertEqual(self.a.view_page, 'optical')
            self.assertGreater(self.a.view_expires, time.monotonic())
            conn.request('GET', '/gcs/api/stream')
            response = conn.getresponse()
            self.assertTrue(response.getheader('Content-Type').startswith('text/event-stream'))
            line = response.readline().decode('utf-8')
            self.assertTrue(line.startswith('data: '))
            state = json.loads(line[6:])
            self.assertIn('telemetry', state)
            self.assertIn('discovery', state)
        finally:
            conn.close()
            self.a.stop.set()
            self.server.shutdown()
            worker.join(3)

    def test_http_serves_frontend_modules_and_blocks_traversal(self):
        worker = threading.Thread(target=self.server.serve_forever, daemon=True);worker.start()
        conn = http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=3)
        try:
            assets=['main.js','main.css','api.js','store.js','components/topbar.js','components/depth.js',
                    'pages/motion.js','pages/servos.js','pages/optical.js','pages/logs.js',
                    'fov-geometry.js','cad-viewer.js','dumbo.ico']
            conn.request('GET','/')
            response=conn.getresponse();html=response.read().decode('utf-8')
            self.assertEqual(response.status,200);self.assertIn('/assets/main.js',html)
            for name in assets:
                conn.request('GET','/assets/'+name)
                response=conn.getresponse();body=response.read()
                self.assertEqual(response.status,200,name)
                self.assertTrue(body,name)
                if name.endswith('.js'):self.assertTrue(response.getheader('Content-Type').startswith('application/javascript'),name)
                if name.endswith('.css'):self.assertTrue(response.getheader('Content-Type').startswith('text/css'),name)
            for path in ('/assets/../app.py','/assets/%2e%2e/app.py','/assets/%2e%2e%5capp.py',
                         '/assets/components/%2e%2e/%2e%2e/app.py','/assets/missing.js'):
                conn.request('GET',path);response=conn.getresponse();response.read()
                self.assertEqual(response.status,404,path)
        finally:
            conn.close();self.server.shutdown();worker.join(3)

    def test_disconnected_state_has_no_synthetic_measurements(self):
        for _ in range(2):
            state = self.a.state()
            self.assertEqual(state['source'], 'offline')
            self.assertFalse(state['link']['connected'])
            self.assertFalse(state['telemetry']['imu_valid'])
            for key in ('rpy', 'accel', 'gyro', 'position', 'temperature_c', 'depth_m'):
                self.assertIsNone(state['telemetry'][key])
            self.assertIsNone(state['power']['pack_v'])
            self.assertIsNone(state['power']['total_current_a'])
            self.assertIsNone(state['sensors']['pwm_enabled'])
            self.assertTrue(all(c['current_a'] is None and not c['valid'] for c in state['channels']))
            self.assertTrue(all(e['volts'] is None and not e['connected'] for e in state['eyes']['items']))
        self.assertEqual(self.calls, [])

    def test_demo_mode_is_not_available(self):
        with self.assertRaisesRegex(ValueError, '数据来源无效'):
            self.a.connect({'source': 'demo'})
        self.assertEqual(self.a.source, 'offline')
        self.assertEqual(self.calls, [])

    def test_servo_unknowns_and_constraints(self):
        draft = servo_defaults()
        self.assertTrue(all(v is None for v in validate_servos(draft)['channels'][0]['parameters'].values()))
        draft['channels'][0]['parameters'].update(min_angle=100, max_angle=50)
        with self.assertRaises(ValueError): validate_servos(draft)
        draft = servo_defaults(); draft['channels'][1]['parameters']['gain'] = True
        with self.assertRaises(ValueError): validate_servos(draft)

    def test_persistence_keeps_previous_revision(self):
        self.a.workspace.save_servos(servo_defaults())
        changed = servo_defaults(); changed['channels'][4]['parameters']['gain'] = 9
        self.a.workspace.save_servos(changed)
        revisions = list((Path(self.temp.name)/'revisions').glob('servos_*.json'))
        self.assertEqual(len(revisions), 1)
        self.assertIsNone(json.loads(revisions[0].read_text(encoding='utf-8'))['channels'][4]['parameters']['gain'])

    def test_mission_bounds_and_surface_depth(self):
        mission = mission_defaults()
        mission['points'] = [{'id': 'one', 'action': 'surface', 'x': 0, 'y': 0, 'depth_m': .2, 'speed_mps': .1, 'hold_s': 0}]
        with self.assertRaises(ValueError): validate_mission(mission)
        mission['points'][0].update(action='waypoint', x=3.1)
        with self.assertRaises(ValueError): validate_mission(mission)

    def test_mission_metrics_include_depth_and_hold(self):
        mission = mission_defaults()
        mission['points'] = [{'id': str(i), 'action': 'waypoint', 'x': x, 'y': 0, 'depth_m': d, 'speed_mps': .2, 'hold_s': 2}
                             for i, x, d in [(0, 0, 0), (1, .3, .4)]]
        metrics = mission_metrics(validate_mission(mission))
        self.assertEqual(metrics['distance_m'], .5)
        self.assertEqual(metrics['duration_s'], 6.5)

    def test_stale_channels_do_not_borrow_battery_timestamp(self):
        board = {'power': {'pack_v': 8, 'fresh': True, 'channels': [
            {'servo': i, 'valid': True, 'age_ms': 30 if i else 1800, 'current_a': .2, 'bus_v': 8} for i in range(5)]}}
        state = live_state(self.server.monitor, board, 50)
        self.assertIsNone(state['channels'][0]['current_a'])
        self.assertIsNotNone(state['channels'][1]['current_a'])
        self.assertIsNone(state['power']['total_current_a'])
        self.assertIsNone(state['telemetry']['depth_m'])
        offline = live_state(self.server.monitor, board, 3000)
        self.assertIsNone(offline['power']['pack_v'])
        self.assertTrue(all(c['current_a'] is None for c in offline['channels']))

    def test_replay_keeps_original_source_and_seek(self):
        w = self.a.workspace
        lines = [json.dumps({'schema': 1, 'kind': 'dumbo_telemetry', 'source': 'demo'})]
        lines += [json.dumps({'type': 'sample', 't': i, 'source': 'demo', 'state': demo_state(i)}) for i in range(3)]
        w.load_replay('\n'.join(lines)); w.replay_control({'position_s': 2, 'playing': False})
        state = w.replay_state()
        self.assertEqual(state['source'], 'replay')
        self.assertEqual(state['replay']['source'], 'demo')
        self.assertEqual(state['replay']['position_s'], 2)
        self.assertFalse(state['link']['connected'])
        lines[1] = lines[1].replace('"source": "demo"', '"source": "live"', 1)
        with self.assertRaises(ValueError): w.load_replay('\n'.join(lines))

    def test_record_header_and_demo_source(self):
        w=self.a.workspace
        w.record_start('demo'); w.record_sample(demo_state(0)); result=w.record_stop()
        content=w.record_path(result['name']).read_text(encoding='utf-8')
        w.load_replay(content)
        self.assertEqual(w.replay_source, 'demo')
        with self.assertRaises(ValueError): w.record_path('../servos.json')

    def test_old_device_hint_does_not_block_new_connection_or_start_motion(self):
        self.a.connect({'source': 'live', 'url': 'http://127.0.0.1', 'device_id': 'wrong'})
        self.assertEqual(self.a.source, 'live')
        self.assertEqual(self.a.device_id, 'robot-test')
        self.assertTrue(all(payload is None for _,_,payload in self.calls))

    def test_ptk_only_s4_and_only_read_actions(self):
        for payload in [{'servo': 0, 'action': 'block'}, {'servo': True, 'action': 'block'}, {'servo': 4, 'action': 'write'}, {'servo': 4, 'action': 'block', 'data': 42}]:
            with self.assertRaises((ValueError, RuntimeError)): self.a.read_ptk(payload)
        self.assertEqual(self.calls, [])

    def test_partial_ptk_response_does_not_populate_parameters(self):
        self.a.source, self.a.device_id = 'live', 'robot-test'
        self.a.board, self.a.board_at = {'device_id':'robot-test'}, time.monotonic()
        self.a.capability = {'read_only': True, 'actions': 'listen,block,af,session,scan (AF reads)'}
        original = self.a.transport
        def transport(url, path, payload=None, timeout=3):
            if path == '/api/ota':
                return {'device_id':'robot-test','boot_confirmed':True,'busy':False}
            if path == '/api/ptk':
                if payload is None:
                    return {'device_id':'robot-test','servo':4,'gpio':8,'read_only':True,'actions':'block'}
                return {'device_id': 'robot-test', 'servo': 4, 'gpio':8, 'read_only': True, 'response_valid': False,
                        'response_family': 'none', 'rx_hex': '81 00 00 81 26', 'error': 'ESP_OK', 'restore_error': 'ESP_OK'}
            return original(url, path, payload, timeout)
        self.a.transport = transport
        result=self.a.read_ptk({'servo': 4, 'action': 'block'})
        self.assertFalse(result['valid']); self.assertIsNone(result['parameters'])

    def test_beacon_configuration_shares_optical_frequencies(self):
        plan=self.a.beacon.plan(); plan[0]['frequency_hz']=3; plan[1]['frequency_hz']=7
        self.a.beacon.save({'channels': plan})
        self.assertEqual([b['frequency_hz'] for b in self.server.station.draft['beacons'] if b['enabled']], [3,7])
        self.assertEqual(self.server.monitor.station_decoder['frequencies_hz'], [3,7])
        self.assertEqual(self.server.station.draft['decoder']['window_s'],.75)
        self.assertEqual(self.server.station.draft['decoder']['update_interval_ms'],100)
        self.assertEqual(self.calls, [])

    def test_manual_frequencies_preserved_and_shared_with_legacy_station(self):
        plan=self.a.beacon.plan()
        frequencies=[1.001,4.2,9,14,20.2,31,40,55.5,70,99.999]
        for row,f in zip(plan,frequencies):row.update(frequency_hz=f,enabled=True)
        self.a.beacon.save({'channels':plan,'decoder':{'window_s':1.25,'update_interval_ms':200}})
        self.assertEqual([r['frequency_hz'] for r in self.a.beacon.plan()],frequencies)
        self.assertEqual(self.server.monitor.station_decoder['frequencies_hz'],frequencies)
        self.assertEqual(self.server.station.draft['decoder']['window_s'],1.25)
        draft=copy.deepcopy(self.server.station.draft);draft['beacons'][0]['frequency_hz']=2.345
        self.server.station.save_draft(draft)
        self.assertEqual(self.server.station.draft['beacons'][0]['frequency_hz'],2.345)
        self.assertEqual(validate_decoder({'frequencies_hz':[9,14],'window_s':.8,'update_interval_ms':120})['frequencies_hz'],[9,14])
        self.assertEqual(self.calls,[])

    def fresh_eye_samples(self,rate):
        with self.server.monitor.lock:
            self.server.monitor.frames.clear()
            self.server.monitor.frames.extend({'eye':eye,'t_us':int(i*1e6/rate)} for i in range(64) for eye in range(2))
            self.server.monitor.last_frame_by_eye=[time.monotonic()]*2

    def test_actual_sampling_and_pwm_alias_inspection(self):
        self.fresh_eye_samples(500)
        self.assertTrue(inspect_sampling(self.server.monitor,self.a.beacon.plan())['ready'])
        self.fresh_eye_samples(41) # fourth 13 Hz harmonic aliases onto 8 Hz within one window bin.
        report=inspect_sampling(self.server.monitor,self.a.beacon.plan())
        self.assertFalse(report['ready'])
        self.assertTrue(any('谐波/混叠' in text for text in report['issues']))
        self.fresh_eye_samples(20)
        self.assertFalse(inspect_sampling(self.server.monitor,self.a.beacon.plan())['ready'])

    def test_recording_and_replay_cross_old_time_and_count_limits(self):
        w=self.a.workspace;w.record_start('demo');w.record_started-=7200;w.record_count=18000
        w.record_sample(demo_state(0));self.assertIsNotNone(w.recorder)
        saved=w.record_stop();w.load_replay(w.record_path(saved['name']).read_text(encoding='utf-8'))
        self.assertGreaterEqual(w.replay_duration,7200)

    def test_mission_more_than_200_points_and_long_hold(self):
        mission=mission_defaults();mission['points']=[{'id':str(i),'action':'waypoint','x':0,'y':0,'depth_m':0,'speed_mps':.1,'heading_deg':None,'hold_s':7200 if i==0 else 0} for i in range(250)]
        self.assertEqual(len(validate_mission(mission)['points']),250)

    def test_duplicate_and_all_off_are_saved_without_inventing_receiver_ids(self):
        plan=self.a.beacon.plan();plan[1]['frequency_hz']=plan[0]['frequency_hz']
        self.a.beacon.save({'channels':plan})
        self.assertFalse(self.server.monitor.station_decoder['valid'])
        self.assertEqual(self.server.monitor.station_decoder['reason'],'ambiguous_duplicate_carriers')
        self.assertFalse(self.server.station.snapshot()['ready'])
        for row in plan:row['enabled']=False
        self.a.beacon.save({'channels':plan})
        self.assertTrue(all(not row['enabled'] for row in self.a.beacon.plan()))
        self.assertEqual(self.server.monitor.station_decoder['reason'],'no_active_carriers')
        self.assertEqual(self.calls, [])

    def test_legacy_target_change_invalidates_native_connection(self):
        self.live_beacon()
        self.cap['active']=True
        self.a.beacon.status=copy.deepcopy(self.cap)
        self.server.station.draft['beacon_device']={'url':'http://127.0.0.3','device_id':'other-beacon'}
        state=self.a.beacon.snapshot()
        self.assertFalse(state['connected']);self.assertEqual(state['status'],{})
        self.assertEqual(self.calls,[])

    def test_saved_simulation_reload_remains_synthetic(self):
        from simulation_jobs import SimulationJobs
        folder=Path(self.temp.name)/'simulations'/'saved';folder.mkdir(parents=True)
        (folder/'result.json').write_text(json.dumps({'schema':1,'evidence':'synthetic_not_hardware','frames':[{}]}),encoding='utf-8')
        jobs=SimulationJobs(self.a)
        self.assertEqual(jobs.snapshot()['state'],'stale')
        self.assertEqual(self.a.source,'offline');self.assertEqual(self.calls,[])

    def test_beacon_mismatched_identity_blocks_post(self):
        self.live_beacon();self.cap['device_id']='wrong'
        with self.assertRaises(RuntimeError): self.a.beacon.command({'action':'identify','channel':1})
        self.assertTrue(all(c[2] is None for c in self.calls))

    def test_beacon_start_requires_matching_saved_plan(self):
        self.live_beacon()
        with self.assertRaises(RuntimeError):self.a.beacon.command({'action':'start'})
        self.assertFalse(any(c[2] for c in self.calls))
        self.a.beacon.command({'action':'configure'})
        self.fresh_eye_samples(500)
        self.a.beacon.command({'action':'start'})
        self.assertTrue(self.cap['running'])
        self.assertEqual(next(c[2]['lease_ms'] for c in self.calls if c[2] and c[2].get('action')=='start'),3600000)

    def test_beacon_ack_mismatch_is_not_success(self):
        self.live_beacon()
        original=self.a.transport
        def transport(url,path,payload=None,timeout=3):
            if payload:return {'accepted':True,'command_id':999}
            return original(url,path,payload,timeout)
        self.a.transport=transport
        with self.assertRaises(RuntimeError):self.a.beacon.command({'action':'off'})

    def test_identification_mode_cannot_capture_direction(self):
        self.live_beacon();self.cap.update(active=True,running=True,identifying=True)
        with self.assertRaises(RuntimeError):self.a.cooperative_capture({'confirm_reference':True})
        self.assertEqual(self.server.station.capture['state'],'idle')

    def test_stop_distinguishes_receipt_from_pwm_readback(self):
        self.a.source, self.a.device_id = 'live', 'robot-test'
        self.server.monitor.url = 'http://127.0.0.1'
        for reply, ok, stopped in [
            ({'accepted':False},False,False),
            ({'accepted':True},True,False),
            ({'accepted':True,'control':{'pwm_enabled':True}},False,False),
            ({'accepted':True,'control':{'pwm_enabled':False},'servo_program':{'active':True}},False,False),
            ({'accepted':True,'control':{'pwm_enabled':False}},True,True),
        ]:
            with self.subTest(reply=reply):
                self.a.transport=lambda *args:reply
                result=self.a.software_stop()
                self.assertIs(result['ok'],ok)
                self.assertIs(result['pwm_stopped'],stopped)
                self.assertEqual('已确认全部 PWM 停止' in result['message'],stopped)

    def test_stop_beacon_even_if_robot_is_offline(self):
        self.live_beacon()
        original=self.a.transport
        def transport(url,path,payload=None,timeout=3):
            if path=='/api/servo':raise OSError('offline')
            return original(url,path,payload,timeout)
        self.a.transport=transport
        result=self.a.software_stop()
        self.assertFalse(result['ok'])
        self.assertIn('独立信标已确认关闭',result['message'])
        self.assertTrue(any(c[2]=={'action':'off'} for c in self.calls))

    def test_http_origin_and_unimplemented_commands(self):
        thread=threading.Thread(target=self.server.serve_forever,daemon=True);thread.start()
        connection=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=3)
        try:
            connection.request('POST','/gcs/api/servos/save',json.dumps(servo_defaults()),{'Content-Type':'application/json','Origin':'http://evil.invalid'})
            response=connection.getresponse();response.read();self.assertEqual(response.status,403)
            connection.close();connection=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=3)
            for endpoint in ('/gcs/api/servos/write','/gcs/api/mission/upload'):
                connection.request('POST',endpoint,'{"servo":4}',{'Content-Type':'application/json'})
                response=connection.getresponse();response.read();self.assertEqual(response.status,409)
            self.assertEqual(self.calls,[])
        finally:
            connection.close();self.server.shutdown();thread.join(2)

    def test_group_commands_verify_identity_and_stop_order(self):
        thread=threading.Thread(target=self.server.serve_forever,daemon=True);thread.start()
        original=self.a.transport
        def transport(url,path,payload=None,timeout=3):
            if path=='/api/servos':
                self.calls.append((url,path,payload))
                return {'device_id':'robot-test','accepted':True}
            return original(url,path,payload,timeout)
        self.a.transport=transport
        def command(body):
            connection=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=3)
            try:
                connection.request('POST','/gcs/api/servos/group',json.dumps(body),{'Content-Type':'application/json'})
                response=connection.getresponse();data=json.loads(response.read());return response.status,data
            finally:connection.close()
        try:
            self.assertEqual(command({'action':'enable','pulse_us':[1500]*5,'lease_ms':1000})[0],409)
            self.assertEqual(self.calls,[])
            self.a.source,self.a.device_id='live','robot-test'
            self.a.board,self.a.board_at={'device_id':'robot-test'},time.monotonic()
            self.assertEqual(command({'action':'unknown'})[0],400)
            self.assertEqual(command({'action':'configure','current_limit_a':[.6]*5,'hold_ms':200})[0],200)
            epoch=self.server.stop_epoch
            self.a.board_at=time.monotonic()-10
            self.assertEqual(command({'action':'stop'})[0],200)
            self.assertGreater(self.server.stop_epoch,epoch)
            self.assertTrue(all(call[1] in ('/api/status','/api/servos') for call in self.calls))
        finally:
            self.server.shutdown();thread.join(2)


if __name__ == '__main__':
    unittest.main(verbosity=2)
