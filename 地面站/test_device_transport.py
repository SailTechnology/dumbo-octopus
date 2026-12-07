"""Real local HTTP tests: keep-alive, command priority and lost acknowledgments."""
import concurrent.futures
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import socket
import threading
import time
import unittest

from device_transport import DeviceTransport


class TransportTests(unittest.TestCase):
    def setUp(self):
        self.requests=[];self.gate=threading.Event();self.entered=threading.Event();self.job_started=0
        owner=self
        class Handler(BaseHTTPRequestHandler):
            protocol_version='HTTP/1.1'
            def log_message(self,*args):pass
            def do_POST(self):self.do_GET()
            def do_GET(self):
                body=self.rfile.read(int(self.headers.get('Content-Length',0)))
                owner.requests.append((self.path,self.command,self.client_address,body))
                if self.path=='/hold':
                    owner.entered.set();owner.gate.wait(3)
                if self.path=='/lost':
                    self.connection.shutdown(socket.SHUT_RDWR);self.close_connection=True;return
                result={'ok':True}
                if self.path.startswith('/api/pool-sample?'):
                    raw=bytes(range(256))*192  # 512 IMU rows, including embedded NULs.
                    header='1,001122334455,7,9,imu,0,512'
                    if 'bad=identity' in self.path:header='1,001122334455,7,9,imu,0,513'
                    if 'bad=size' in self.path:raw=raw[:-1]
                    self.send_response(200);self.send_header('Content-Length',str(len(raw)))
                    self.send_header('Content-Type','application/octet-stream')
                    self.send_header('X-Pool-Page',header);self.end_headers()
                    if 'bad=disconnect' in self.path:
                        self.wfile.write(raw[:100]);self.wfile.flush()
                        self.connection.shutdown(socket.SHUT_RDWR);self.close_connection=True;return
                    self.wfile.write(raw);return
                if self.path=='/api/ptk/job' and self.command=='POST':
                    owner.job_started=time.monotonic();result={'accepted':True,'device_id':'test','boot_id':7,'job_id':1,'state':'running'}
                elif self.path=='/api/ptk/job?id=1':
                    result={'device_id':'test','boot_id':7,'job_id':1,'servo':4,'status':'done' if time.monotonic()-owner.job_started>=1.5 else 'running'}
                    if result['status']=='done':result['result']={'done':True}
                payload=json.dumps(result).encode()
                self.send_response(200);self.send_header('Content-Length',str(len(payload)))
                self.send_header('Content-Type','application/json');self.end_headers();self.wfile.write(payload)
        self.server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
        self.url=f'http://127.0.0.1:{self.server.server_port}'
        self.fallback=[]
        self.transport=DeviceTransport(lambda *args:self.fallback.append(args) or {})
        self.transport.bind(self.url)

    def tearDown(self):
        self.gate.set();self.transport.close();self.server.shutdown();self.server.server_close();self.thread.join(2)

    def test_persistent_connection_and_unbound_discovery(self):
        for _ in range(3):self.assertTrue(self.transport(self.url,'/status')['ok'])
        self.assertEqual(len({r[2] for r in self.requests}),1)
        self.transport('http://127.0.0.2','/status');self.assertEqual(len(self.fallback),1)

    def test_binary_recording_page_on_persistent_and_fallback_connection(self):
        from app import request_json
        path='/api/pool-sample?part=imu&format=binary'
        first=self.transport(self.url,path)
        second=self.transport(self.url,path)
        self.assertEqual(first,second);self.assertEqual(first,request_json(self.url,path))
        self.assertEqual(first['count'],512);self.assertEqual(first['data'],bytes(range(256))*192)
        self.assertEqual(self.requests[0][2],self.requests[1][2])

    def test_invalid_or_truncated_binary_page_rejects_and_reconnects(self):
        for fault in ('identity','size','disconnect'):
            with self.subTest(fault=fault):
                with self.assertRaises(Exception):
                    self.transport(self.url,'/api/pool-sample?format=binary&bad='+fault)
                self.assertIsNone(self.transport.link.connection)
                self.assertTrue(self.transport(self.url,'/status')['ok'])

    def test_queued_command_goes_before_telemetry(self):
        with concurrent.futures.ThreadPoolExecutor(3) as pool:
            first=pool.submit(self.transport,self.url,'/hold')
            self.assertTrue(self.entered.wait(1))
            read=pool.submit(self.transport,self.url,'/telemetry',priority=False)
            write=pool.submit(self.transport,self.url,'/command',{'action':'enable'})
            link=self.transport.link
            with link.condition:
                self.assertTrue(link.condition.wait_for(lambda:link.commands_waiting==1,timeout=1))
            self.gate.set()
            for future in (first,read,write):self.assertTrue(future.result(3)['ok'])
        self.assertEqual([r[0] for r in self.requests],['/hold','/command','/telemetry'])

    def test_lost_post_ack_never_retries_and_next_get_reconnects(self):
        with self.assertRaises(Exception):self.transport(self.url,'/lost',{'action':'start'})
        self.assertEqual(sum(r[0]=='/lost' for r in self.requests),1)
        self.assertTrue(self.transport(self.url,'/status')['ok'])
        self.assertEqual(sum(r[1]=='POST' for r in self.requests),1)
        self.assertEqual(self.transport.snapshot()['errors'],1)

    def test_stop_cancels_an_older_post_waiting_for_the_socket(self):
        with concurrent.futures.ThreadPoolExecutor(3) as pool:
            first=pool.submit(self.transport,self.url,'/hold')
            self.assertTrue(self.entered.wait(1));link=self.transport.link
            start=pool.submit(self.transport,self.url,'/start',{'action':'enable'})
            with link.condition:self.assertTrue(link.condition.wait_for(lambda:link.commands_waiting==1,timeout=1))
            stop=pool.submit(self.transport,self.url,'/stop',{'action':'stop'})
            self.assertTrue(stop.result(1)['ok'])
            self.gate.set();first.result(3)
            with self.assertRaisesRegex(RuntimeError,'取消'):start.result(3)
        self.assertEqual([r[0] for r in self.requests],['/hold','/stop']);self.assertEqual(self.transport.snapshot()['cancelled'],1)

    def test_priority_post_does_not_cancel_other_post(self):
        with concurrent.futures.ThreadPoolExecutor(3) as pool:
            hold=pool.submit(self.transport,self.url,'/hold')
            self.assertTrue(self.entered.wait(1))
            first=pool.submit(self.transport,self.url,'/a',{'action':'enable'})
            with self.transport.link.condition:
                self.assertTrue(self.transport.link.condition.wait_for(lambda:self.transport.link.commands_waiting==1,timeout=1))
            second=pool.submit(self.transport,self.url,'/b',{'action':'configure'})
            self.gate.set()
            for f in (hold,first,second): self.assertTrue(f.result(3)['ok'])
        self.assertEqual(self.transport.link.stop_generation,0)

    def test_async_ptk_leaves_link_free_for_telemetry_and_stop(self):
        from ptk_bridge import PtkBridge
        bridge=PtkBridge(self.url,device_id='test',io=self.transport,job_mode=True,cached_state=lambda:({'device_id':'test','boot_id':7},{}))
        with concurrent.futures.ThreadPoolExecutor(2) as pool:
            future=pool.submit(bridge._job,'read',{'servo':4,'action':'block'},3)
            deadline=time.monotonic()+1
            while not self.job_started and time.monotonic()<deadline: time.sleep(.01)
            self.assertTrue(self.job_started)
            started=time.monotonic()
            self.assertTrue(self.transport(self.url,'/telemetry',priority=False)['ok'])
            self.assertTrue(self.transport(self.url,'/stop',{'action':'stop'})['ok'])
            self.assertLess(time.monotonic()-started,.5)
            self.assertTrue(future.result(4)['done'])

    def test_retirement_finishes_inflight_without_reusing_old_connection(self):
        link=self.transport.link
        with concurrent.futures.ThreadPoolExecutor(1) as pool:
            future=pool.submit(self.transport,self.url,'/hold')
            self.assertTrue(self.entered.wait(1));self.transport.close();self.gate.set()
            self.assertTrue(future.result(3)['ok'])
        self.assertIsNone(link.connection)
        with self.assertRaisesRegex(RuntimeError,'已切换'):link('/status')


if __name__=='__main__':unittest.main()
