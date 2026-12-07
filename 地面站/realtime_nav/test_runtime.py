"""Local sockets/subprocesses only: no real device discovery or hardware writes."""
from collections import deque
import http.client
import io
import http.server
import json
import math
from pathlib import Path
import queue
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch, MagicMock
from urllib.parse import parse_qs, urlsplit

from .paths import PROJECT, EVIDENCE
from .service import NavigationService, Run
from .publication import age_output

RESULTS = EVIDENCE/'verification'
RESULTS.mkdir(parents=True, exist_ok=True)


def until(predicate, timeout=10):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(.02)
    raise AssertionError('condition did not become true within timeout')


class SyntheticBoard(http.server.BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    def setup(self):
        super().setup()
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    def log_message(self, *_):
        pass
    def do_POST(self):
        self.server.posts.append(self.path)
        self.send_error(405)
    def do_GET(self):
        parsed = urlsplit(self.path)
        query = parse_qs(parsed.query)
        b = self.server
        now = 1_000_000+int((time.monotonic()-b.started)*1e6)
        b.gets.append(parsed.path)
        if parsed.path == '/api/nav/frames':
            last = now//1250
            after = int(query.get('after', [max(0, last-128)])[0])
            limit = int(query.get('limit', ['128'])[0])
            columns = ['seq','sensor_time_us','board_time_us','fifo_read_us','dt_us','clock_epoch',
                       'calibration_revision','timebase_scale','timebase_rms_us','flags',
                       'accel_mps2','gyro_rps','raw_accel_mps2','raw_gyro_rps','attitude_quaternion']
            rows = [[i,i*1250,i*1250,i*1250,1250,1,1,1.,2.,1,[0,0,9.80665],[0]*3,
                     [0,0,9.80665],[0]*3,[1.,0,0,0]] for i in range(after+1,min(last,after+limit)+1)]
            data = dict(schema=1,device_id='test',board_boot_id=b.boot,board_now_us=now,
                timebase='esp_timer_us',available=True,sensor_ready=True,clock_epoch=1,
                latest_seq=last,frames=rows,columns=columns,lost=0,cursor_ahead=False)
        elif parsed.path == '/api/depth':
            sample = now//50_000*50_000
            data = dict(protocol='dumbo_depth_v1',device_id='test',boot_id=b.boot,valid=True,
                started=True,prom_valid=True,device_ack=True,recovering=False,density_kg_m3=1000.,
                surface_pa=None,pressure_pa=106845.5,temperature_centi_c=2000,
                sample_time_us=sample,sample_count=sample//50_000,age_ms=(now-sample)//1000)
        elif parsed.path == '/api/eyes':
            data = dict(started=True,boot_id=7,board_boot_id=b.boot,frame_batch_max=128,
                        nominal_avdd_v=2.8,eyes=[dict(index=0,online=True),dict(index=1,online=True)])
        elif parsed.path == '/api/eyes/frames':
            last = now//2500
            after = int(query.get('after',['0'])[0])
            limit = int(query.get('limit',['128'])[0])
            frames=[]
            if after:
                for i in range(after+1,min(last,after+limit)+1):
                    t=i*2500
                    raw=[int(50000+5000*math.sin(2*math.pi*13*t/1e6))]*4
                    frames.append(dict(seq=i,eye=i%2,raw_ch=raw,
                                       read_us_ch=[t-1500,t-1000,t-500,t],counter_ch=[1,2,3,4]))
            data=dict(boot_id=7,board_boot_id=b.boot,latest_seq=last,frames=frames,lost=0)
        else:
            self.send_error(404)
            return
        body=json.dumps(data,separators=(',',':')).encode()
        self.send_response(200)
        self.send_header('Content-Type','application/json')
        self.send_header('Content-Length',str(len(body)))
        self.end_headers()
        self.wfile.write(body)


class RuntimeTests(unittest.TestCase):
    def test_publication_ages_qualification_without_moving_position(self):
        row=dict(position_cm=[1.,2.,3.],position_time_s=7.,position_valid=True,
            position_age_upper_s=.01,position_age_lower_s=0.,optical_observation_age_s=.45,
            health=dict(status='TRACKING',reasons='',time_s=7.01,optical_age_s=.45,
                        imu_age_s=.01,pressure_age_s=.08,state_age_s=.20,observability_supported=True))
        age_output(row,.10)
        self.assertEqual(row['position_cm'],[1.,2.,3.])
        self.assertEqual(row['position_time_s'],7.)
        self.assertEqual(row['health']['status'],'DEGRADED')
        self.assertFalse(row['usable_for_display'])
        self.assertFalse(row['health']['observability_supported'])
        age_output(row,.21)
        self.assertEqual(row['health']['status'],'INVALID')
        self.assertIsNone(row['position_cm'])

    def test_snapshot_timeout_and_stopped_run_cannot_contaminate_next(self):
        service=NavigationService(None)
        old=Run(None,RESULTS,1,'old')
        new=Run(None,RESULTS,2,'new')
        service.run=new
        service._running=True
        service.phase='TRACKING'
        service.received=time.perf_counter()-1
        service.latest=dict(type='estimate',position_cm=[1,2,3],height_cm=3,
            position_valid=True,position_time_s=10.,position_age_upper_s=.01,
            usable_for_display=True,health=dict(status='TRACKING'),
            published_monotonic_s=time.perf_counter()-1)
        stale=service.snapshot()
        self.assertEqual(stale['status'],'INVALID')
        self.assertIsNone(stale['estimate']['position_cm'])
        self.assertIsNone(stale['estimate']['height_cm'])
        service._fail('old failure',old)
        service._enqueue(dict(type='tick'),old)
        self.assertTrue(service.active)
        self.assertTrue(new.inputs.empty())
        watch=threading.Thread(target=service._watch,args=(new,))
        watch.start();watch.join(1)
        self.assertTrue(new.stop.is_set())
        self.assertFalse(service.active)
        self.assertIsNone(service.snapshot()['estimate'])
        service.stop()
        service._fail('late output',new)
        self.assertEqual(service.snapshot()['status'],'STOPPED')

    def test_thread_start_failure_reaps_worker_and_allows_retry(self):
        app=MagicMock()
        app.board=dict(boot_id=1)
        app.board_at=time.monotonic()
        app.device_id='test'
        process=MagicMock()
        process.wait.return_value=0
        with tempfile.TemporaryDirectory(prefix='nav_start_') as tmp:
            with patch('realtime_nav.service.EVIDENCE',Path(tmp)), \
                 patch('realtime_nav.service.subprocess.Popen',return_value=process), \
                 patch('realtime_nav.service.threading.Thread.start',side_effect=RuntimeError('thread failure')):
                service=NavigationService(app)
                with self.assertRaisesRegex(RuntimeError,'thread failure'):
                    service.start({})
                process.wait.assert_called_once()
                self.assertTrue(service.run.done.is_set())
                self.assertFalse(service.active)
                with self.assertRaisesRegex(RuntimeError,'thread failure'):
                    service.start({})

    def test_reader_rejects_oversized_and_wrong_session(self):
        for line in ('x'*2_000_001, json.dumps(dict(type='initialized',
                session_id='other', boot_id='1'))+'\n'):
            with self.subTest(size=len(line)), tempfile.TemporaryDirectory(prefix='nav_read_') as tmp:
                class Process:
                    stdout = io.StringIO(line)
                service=NavigationService(None)
                run=Run(Process(), Path(tmp), 1, 'expected', boot_id=1)
                service.run=run
                service._running=True
                service.phase='WARMING'
                service._read(run)
                self.assertTrue(run.stop.is_set())
                self.assertEqual(service.phase,'INVALID')
                self.assertIsNone(service.latest)

    def test_invalid_estimate_formats_are_rejected(self):
        run=Run(None, RESULTS, 1, 's', boot_id=1)
        from .paths import MODEL_SHA
        valid=dict(type='estimate', session_id='s', boot_id='1', model_sha256=MODEL_SHA,
                   position_cm=[1,2,3], position_valid=True,
                   published_monotonic_s=time.perf_counter(), health=dict(status='TRACKING', reasons=''))
        NavigationService._validate_output(valid,run)
        for changes in (dict(session_id='bad'), dict(model_sha256='bad'),
                        dict(position_cm=[1,2]), dict(published_monotonic_s=float('nan')),
                        dict(health=dict(status='TRACKING', reasons=[]))):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                NavigationService._validate_output(dict(valid,**changes),run)

    def test_actual_worker_reset_queue_idle_and_eof(self):
        entry="import runpy,sys;sys.path.insert(0,sys.argv[1]);runpy.run_module('realtime_nav.worker',run_name='__main__')"
        out=queue.Queue()
        with (RESULTS/'worker_protocol.stderr.txt').open('w',encoding='utf-8') as error:
            proc=subprocess.Popen([sys.executable,'-B','-X','utf8','-c',entry,str(PROJECT/'地面站')],
                stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=error,text=True,encoding='utf-8',
                creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        def reader():
            for line in proc.stdout:
                out.put(json.loads(line))
        thread=threading.Thread(target=reader,daemon=True);thread.start()
        def send(row):
            proc.stdin.write(json.dumps(row)+'\n');proc.stdin.flush()
        config=dict(type='init',boot_id=1,begin_us=1_000_000,surface_pa=101845.5,
                    density_kg_m3=1000.,session_id='synthetic')
        observed=[]
        def receive():
            row=out.get(timeout=20);observed.append(row);return row
        try:
            self.assertEqual(receive()['type'],'ready')
            send(config);self.assertEqual(receive()['type'],'initialized')
            send(dict(type='tick',boot_id=1,now_s=0.,host_enqueued_s=time.perf_counter()))
            self.assertEqual(receive()['health']['status'],'WAIT_INIT')
            send(dict(type='tick',boot_id=1,now_s=.1,host_enqueued_s=time.perf_counter()-1))
            bad=receive();self.assertEqual(bad['health']['status'],'INVALID')
            self.assertIsNone(bad['position_cm'])
            send(dict(config,type='reset'));self.assertEqual(receive()['type'],'initialized')
            idle=receive();self.assertIn('idle_timeout',idle['health']['reasons'])
            send(dict(config,type='reset'));self.assertEqual(receive()['type'],'initialized')
            send(dict(type='tick',boot_id=2,now_s=.2))
            self.assertIn('boot_changed',receive()['health']['reasons'])
            proc.stdin.close()
            proc.wait(timeout=5);thread.join(1)
            self.assertEqual(proc.returncode,0)
        finally:
            if proc.poll() is None:proc.kill();proc.wait(3)
            if not proc.stdin.closed:proc.stdin.close()
            proc.stdout.close()
        (RESULTS/'worker_protocol.json').write_text(json.dumps(observed,ensure_ascii=False,indent=2),encoding='utf-8')

    def test_fake_http_to_real_service_and_local_routes(self):
        import app
        from board_session import BoardSession
        board=http.server.ThreadingHTTPServer(('127.0.0.1',0),SyntheticBoard)
        board.started=time.monotonic();board.boot=1;board.gets=[];board.posts=[]
        bt=threading.Thread(target=board.serve_forever,daemon=True);bt.start()
        temp=tempfile.TemporaryDirectory(prefix='nav_local_')
        server=app.create_server(0,Path(temp.name));a=server.app
        url=f'http://127.0.0.1:{board.server_port}'
        a.transport.bind(url,'test');a.prepare_monitor(url,'test')
        a.device_id='test';a.source='live';a.board=dict(device_id='test',boot_id=1);a.board_at=time.monotonic()
        a.board_session=BoardSession(a,server.monitor)
        a.board_session.mode='new';a.board_session.initialized=True
        halted=threading.Event()
        def eyes():
            while not halted.wait(.01):
                a.board_at=time.monotonic()
                a.board_session.poll_eyes(time.monotonic())
        et=threading.Thread(target=eyes,daemon=True);et.start()
        st=threading.Thread(target=server.serve_forever,daemon=True);st.start()
        def api(path,body=None):
            conn=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=2)
            try:
                conn.request('GET' if body is None else 'POST',path,
                    body=None if body is None else json.dumps(body),headers={'Content-Type':'application/json'})
                response=conn.getresponse();data=json.loads(response.read())
                return response.status,data
            finally:conn.close()
        observations=[];timings=[]
        try:
            self.assertEqual(api('/gcs/api/navigation')[1]['status'],'STOPPED')
            status,started=api('/gcs/api/navigation',dict(action='start',experimental_startup=True))
            self.assertEqual(status,200,started)
            until(lambda:a.realtime_navigation.latest is not None or not a.realtime_navigation.active)
            self.assertTrue(a.realtime_navigation.active,a.realtime_navigation.snapshot())
            end=time.monotonic()+1.3
            while time.monotonic()<end:
                t=time.perf_counter();status,row=api('/gcs/api/navigation')
                timings.append((time.perf_counter()-t)*1000);observations.append(row)
                self.assertEqual(status,200)
                self.assertTrue(row['active'],row)
                self.assertFalse(row['control_eligible'])
                time.sleep(.025)
            first_run=a.realtime_navigation.run
            inputs=[json.loads(line) for line in (first_run.directory/'inputs.ndjson').read_text(encoding='utf-8').splitlines()]
            self.assertTrue(any(e.get('eyes') for e in inputs))
            self.assertTrue(any(e.get('imu') for e in inputs))
            self.assertTrue(any(e.get('pressure_api') for e in inputs))
            self.assertTrue(any(e['estimate']['updates']>=1 for e in observations if e.get('estimate')))
            board.boot=2
            until(lambda:not a.realtime_navigation.active)
            invalid=api('/gcs/api/navigation')[1]
            self.assertEqual(invalid['status'],'INVALID',invalid)
            self.assertIsNone(invalid['estimate'])
            until(first_run.done.is_set)
            board.boot=1
            status,restarted=api('/gcs/api/navigation',dict(action='start'))
            self.assertEqual(status,200,restarted)
            self.assertNotEqual(restarted['session_id'],started['session_id'])
            self.assertEqual(api('/gcs/api/navigation',dict(action='stop'))[1]['status'],'STOPPED')
            until(a.realtime_navigation.run.done.is_set)
            self.assertEqual(a.realtime_navigation.snapshot()['status'],'STOPPED')
            self.assertFalse(board.posts,board.posts)
            self.assertEqual(set(board.gets),{'/api/depth','/api/nav/frames','/api/eyes','/api/eyes/frames'})
            self.assertEqual(api('/gcs/api/state')[1]['realtime_navigation']['status'],'STOPPED')
            (RESULTS/'fake_http_summary.json').write_text(json.dumps(dict(
                synthetic=True,hardware_connected=False,gets={p:board.gets.count(p) for p in set(board.gets)},
                hardware_posts=board.posts,api_ms=timings,outputs=len(observations),
                updates=max(e['estimate']['updates'] for e in observations if e.get('estimate')),
                invalid_reason=invalid['reason'],log_directory=str(first_run.directory),
                restart_isolated=True,stop_clears_coordinates=True),ensure_ascii=False,indent=2),encoding='utf-8')
        finally:
            a.realtime_navigation.stop()
            if a.realtime_navigation.run:a.realtime_navigation.run.done.wait(8)
            halted.set();et.join(2)
            a.stop.set();a.retire_monitor();a.transport.close()
            server.shutdown();server.server_close();st.join(2)
            board.shutdown();board.server_close();bt.join(2)
            temp.cleanup()


if __name__=='__main__':
    unittest.main()
