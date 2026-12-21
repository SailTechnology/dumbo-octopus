"""Loopback HTTP fault tests for the real DeviceTransport/ControlClient stack."""
import concurrent.futures
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import socket
import threading
import unittest
from urllib.parse import urlsplit, parse_qs

from control_client import CommandUncertain, BoardSessionChanged, ControlClient
from device_transport import DeviceTransport
from control_catalog import catalog, COMMANDS, operation


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.mode='normal';self.boot=17;self.revision=1;self.posts=[];self.receipts={};self.pwm=False
        self.submitted=threading.Event();self.reply_queries=True;self.drop_readback=False
        owner=self
        class Handler(BaseHTTPRequestHandler):
            protocol_version='HTTP/1.1'
            def log_message(self,*args):pass
            def respond(self,data,status=200):
                body=json.dumps(data).encode();self.send_response(status)
                self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(body)))
                self.end_headers();self.wfile.write(body)
            def drop(self):
                self.connection.shutdown(socket.SHUT_RDWR);self.close_connection=True
            def state(self):
                return dict(protocol='dumbo_control_v1',device_id='fixture00001',boot_id=owner.boot,
                    revision=owner.revision,ready=True,pwm_enabled=owner.pwm)
            def do_POST(self):
                b=json.loads(self.rfile.read(int(self.headers['Content-Length'])));owner.posts.append(b)
                assert self.path=='/api/control'
                cid=b['control']['command_id'];op=b['operation']
                r=dict(command_id=cid,operation=op,phase='queued',accepted=True,result='queued')
                owner.receipts[cid]=r
                if op=='stop':
                    for key,v in owner.receipts.items():
                        if key!=cid and v['phase'] in ('queued','executing'):v.update(phase='cancelled',accepted=False,result='superseded_by_stop')
                    r.update(phase='completed',result='applied');owner.pwm=False;owner.revision+=1
                if owner.mode=='submit_reject':r.update(phase='rejected',accepted=False,result='stale_control_revision')
                owner.submitted.set()
                if owner.mode=='lost_ack':return self.drop()
                if owner.mode=='bad_json':
                    self.send_response(200);self.send_header('Content-Length','4');self.end_headers();self.wfile.write(b'{bad');return
                self.respond({**self.state(),'receipt':r},409 if not r['accepted'] else 202)
            def do_GET(self):
                parts=urlsplit(self.path)
                if parts.path!='/api/control':
                    if owner.drop_readback:return self.drop()
                    return self.respond(dict(device_id='fixture00001',boot_id=owner.boot,enabled=owner.pwm))
                query=parse_qs(parts.query)
                if not query:return self.respond(self.state())
                if not owner.reply_queries:return self.drop()
                cid=query['command_id'][0];r=owner.receipts[cid]
                if owner.mode=='reboot':owner.boot=18
                if r['phase']=='queued' and owner.mode not in ('wait','reboot'):
                    if owner.mode=='reject':r.update(phase='rejected',accepted=False,result='state_rejected')
                    else:r.update(phase='completed',result='applied');owner.pwm=r['operation']!='stop';owner.revision+=1
                self.respond({**self.state(),'receipt':r},409 if not r['accepted'] else 200)
        self.server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
        self.url=f'http://127.0.0.1:{self.server.server_port}'
        self.transport=DeviceTransport(lambda *a:None);self.transport.bind(self.url,'fixture00001','dumbo_control_v1')

    def tearDown(self):
        self.transport.close();self.server.shutdown();self.server.server_close();self.thread.join(2)

    def send(self,action='enable',timeout=1):
        return self.transport(self.url,'/api/servo',dict(action=action,servo=0,pulse_us=1500),timeout)

    def test_fast_reply_advances_revision_and_rejects_stale_telemetry(self):
        calls=[]
        def raw(path,payload=None,timeout=3,**kwargs):
            calls.append((path,payload))
            revision=payload['control']['expected_revision']+1
            return dict(protocol='dumbo_control_v1',device_id='fixture00001',boot_id=17,
                        revision=revision,pwm_enabled=False,
                        receipt=dict(command_id=payload['control']['command_id'],phase='completed',accepted=True))
        client=ControlClient(raw,'fixture00001')
        client.set_fast_state(dict(boot_id=17,server_ms=100,control_revision=5))
        client.send_fast('/api/servo',dict(action='enable',servo=0,pulse_us=1500))
        client.set_fast_state(dict(boot_id=17,server_ms=99,control_revision=5))
        client.send_fast('/api/servo',dict(action='enable',servo=0,pulse_us=1500))
        self.assertEqual([c[1]['control']['expected_revision'] for c in calls],[5,6])
        self.assertEqual(len(calls),2)

    def test_fast_stop_requires_pwm_off(self):
        def raw(path,payload=None,timeout=3,**kwargs):
            return dict(protocol='dumbo_control_v1',device_id='fixture00001',boot_id=17,revision=2,pwm_enabled=True,
                        receipt=dict(command_id=payload['control']['command_id'],phase='completed',accepted=True))
        client=ControlClient(raw,'fixture00001');client.set_fast_state(dict(boot_id=17,control_revision=1))
        with self.assertRaisesRegex(RuntimeError,'PWM'):client.send_fast('/api/servo',dict(action='stop'))

    def test_verified_water_actions_cannot_retarget_after_boot_or_device_change(self):
        for fast in (False,True):
            if fast:
                self.transport.command_client.set_fast_state(dict(device_id='fixture00001',boot_id=17,control_revision=1))
            for action in (dict(action='water_upload',water_task={'maneuver':True}),dict(action='water_launch',plan_id=1)):
                for device,boot in (('other',17),('fixture00001',16)):
                    with self.assertRaises(BoardSessionChanged):
                        self.transport(self.url,'/api/motion',dict(action,device_id=device,boot_id=boot),1)
        self.assertEqual(self.posts,[])

    def phase(self):return self.transport.snapshot()['control']['commands'][-1]['phase']

    def test_queued_completes_with_one_submission(self):
        self.assertTrue(self.send()['accepted']);self.assertEqual(self.phase(),'completed');self.assertEqual(len(self.posts),1)
        self.assertEqual(self.posts[0]['operation'],'servo.enable');self.assertEqual(self.posts[0]['control']['boot_id'],17)

    def test_lost_ack_is_queried_never_resent(self):
        self.mode='lost_ack';self.assertTrue(self.send()['accepted']);self.assertEqual(len(self.posts),1)

    def test_structured_execution_rejection_is_terminal(self):
        self.mode='reject'
        with self.assertRaisesRegex(RuntimeError,'state_rejected'):self.send()
        self.assertEqual(self.phase(),'rejected');self.assertEqual(len(self.posts),1)

    def test_corrupt_ack_is_unknown_until_queried(self):
        self.mode='bad_json';self.assertTrue(self.send()['accepted']);self.assertEqual(self.phase(),'completed');self.assertEqual(len(self.posts),1)

    def test_stop_reads_original_group_state(self):
        result=self.transport(self.url,'/api/servos',dict(action='stop'),1)
        self.assertTrue(result['accepted']);self.assertIs(result['enabled'],False)

    def test_structured_submission_rejection_is_terminal(self):
        self.mode='submit_reject'
        with self.assertRaisesRegex(RuntimeError,'stale_control_revision'):self.send()
        self.assertEqual(self.phase(),'rejected')

    def test_unknown_is_reconciled_without_replay(self):
        self.reply_queries=False
        with self.assertRaises(CommandUncertain):self.send(timeout=.2)
        self.assertEqual(self.phase(),'unknown');self.reply_queries=True;self.transport.reconcile()
        self.assertEqual(self.phase(),'completed');self.assertEqual(len(self.posts),1)

    def test_reboot_expires_old_result(self):
        self.mode='reboot'
        with self.assertRaises(BoardSessionChanged):self.send()
        self.assertEqual(self.phase(),'expired');self.assertEqual(len(self.posts),1)

    def test_stop_overtakes_waiting_command_and_cancels_it(self):
        self.mode='wait'
        with concurrent.futures.ThreadPoolExecutor(2) as pool:
            start=pool.submit(self.send,'enable',2)
            self.assertTrue(self.submitted.wait(1))
            stopped=pool.submit(self.send,'stop',2)
            self.assertTrue(stopped.result(3)['accepted'])
            with self.assertRaisesRegex(RuntimeError,'superseded_by_stop'):start.result(3)
        self.assertFalse(self.pwm);self.assertEqual([p['operation'] for p in self.posts],['servo.enable','stop'])

    def test_readback_loss_does_not_undo_completed_receipt(self):
        self.drop_readback=True
        with self.assertRaisesRegex(RuntimeError,'已执行命令'):
            self.transport(self.url,'/api/servos',dict(action='enable',pulse_us=[1500]*5),1)
        self.assertEqual(self.phase(),'completed');self.assertEqual(len(self.posts),1)

    def test_stop_ack_remains_valid_when_optional_readback_is_lost(self):
        self.drop_readback=True;self.assertTrue(self.send('stop')['accepted']);self.assertEqual(self.phase(),'completed')

    def test_cached_device_replaced_by_live_control_status(self):
        self.transport.command_client.device_id='another00001'
        self.assertTrue(self.send()['accepted'])
        self.assertEqual(self.posts[0]['control']['device_id'],'fixture00001')

    def test_catalog_has_unique_operations_and_servo_defaults_are_unknown(self):
        self.assertEqual(len(COMMANDS),len({c['operation'] for c in COMMANDS}))
        for p in catalog()['families']['servo']['parameters']:self.assertIsNone(p['default'])
        self.assertEqual(operation('/api/servos',{'action':'test'})['operation'],'group.test')


if __name__=='__main__':unittest.main()
