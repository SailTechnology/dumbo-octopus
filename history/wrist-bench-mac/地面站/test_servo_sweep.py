"""Onboard command boundary, ambiguous ACKs and reconnect; no hardware I/O."""
import copy
from pathlib import Path
import tempfile
import time
import unittest
from types import SimpleNamespace

import app
from test_ptk_bridge import FakeDevice


class ProgramDevice(FakeDevice):
    def __init__(self):
        super().__init__()
        self.program={'protocol':'dumbo_servo_program_v1','device_id':self.identity,'boot_id':7,
            'revision':1,'session_id':0,'active':False,'server_ms':100,'servo':0,
            'parameters':{},'half_period_s':0,'position':0,'direction':1,'pulse_us':0,
            'reason':'idle','timing':{'ticks':0}}
        self.lose_ack=False;self.before_post=None;self.rejected=False

    def __call__(self,url,path,payload=None,timeout=10):
        if path!='/api/servo-program':
            result=super().__call__(url,path,payload,timeout)
            if path=='/api/servo' and payload['action']=='stop':
                self.program.update(active=False,reason='manual',revision=self.program['revision']+1)
                result['servo_program']=copy.deepcopy(self.program)
            return result
        self.calls.append((path,copy.deepcopy(payload)))
        if payload:
            if self.before_post:self.before_post()
            if self.rejected:raise RuntimeError('HTTP 409 rejected')
            assert payload['device_id']==self.identity and payload['boot_id']==self.program['boot_id']
            assert payload['expected_revision']==self.program['revision']
            if payload['action']=='start':
                assert not self.pwm_enabled
                self.program.update(active=True,reason='running',session_id=self.program['session_id']+1,
                    servo=payload['servo'],parameters=copy.deepcopy(payload['parameters']),
                    half_period_s=payload['half_period_s'],position=payload['parameters']['neutral'],pulse_us=1500)
                self.pwm_enabled=True;self.active_servo=payload['servo']
            elif payload['action']=='set_speed':
                assert payload['session_id']==self.program['session_id'] and self.program['active']
                self.program['half_period_s']=payload['half_period_s']
            self.program['revision']+=1
        self.program['server_ms']+=1
        if payload and self.lose_ack:raise TimeoutError('ACK lost after apply')
        return {**copy.deepcopy(self.program),**({'accepted':True} if payload else {})}


class ServoSweepTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.server=app.create_server(0,Path(self.tmp.name))
        self.a=self.server.app;self.device=ProgramDevice();self.a.transport=self.device
        self.a.source='live';self.a.device_id=self.device.identity;self.server.monitor.url='http://127.0.0.2'
        self.a.board=self.device('http://127.0.0.2','/api/status');self.a.board_at=time.monotonic()
        self.a.capability=self.device('http://127.0.0.2','/api/ptk')

    def tearDown(self):
        self.a.stop.set();self.a.retire_monitor();self.server.server_close();self.tmp.cleanup()

    def start(self,servo=4,seconds=.2):
        return self.a.servo_live.handle({'action':'oscillate','servo':servo,'half_period_s':seconds})

    def posts(self):return [(path,body) for path,body in self.device.calls if body]
    def program_posts(self):return [body for path,body in self.posts() if path=='/api/servo-program']

    def test_fast_receipt_start_speed_and_refresh_readback(self):
        bridge=self.a.ptk_bridge(4)
        self.a.ptk_bridge=lambda servo:bridge
        self.a.board_session=SimpleNamespace(mode='new')
        def fast_io(url,path,payload=None,timeout=10):
            result=self.device(url,path,payload,timeout)
            if path=='/api/servo-program' and payload:
                return {'accepted':True,'receipt':{'phase':'completed'}}
            return result
        self.a.transport=fast_io
        session=self.start()
        self.assertTrue(session['active']);self.assertEqual(session['board_session_id'],1)
        for speed in (.4,.6):
            session=self.a.servo_live.handle({'action':'sweep_speed','servo':4,'id':session['id'],'half_period_s':speed})
            self.assertEqual(session['half_period_s'],speed)
        self.a.servo_live.session=None
        self.a.servo_live.program_status()
        self.assertTrue(self.a.servo_live.snapshot()['active'])
        self.a.servo_live.handle({'action':'stop','servo':4})
        self.assertFalse(self.a.servo_live.snapshot()['active'])

    def test_preview_timeout_preserves_session_for_retry(self):
        session=self.a.servo_live.handle({'action':'start','servo':4})
        original=self.a.transport
        failed=[False]
        def flaky(url,path,payload=None,timeout=10):
            if path=='/api/servo' and payload and payload.get('action')=='move' and not failed[0]:
                failed[0]=True
                raise TimeoutError('temporary timeout')
            return original(url,path,payload,timeout)
        self.a.transport=flaky
        request={'action':'preview','servo':4,'id':session['id'],'parameters':{'neutral':2050}}
        with self.assertRaises(TimeoutError): self.a.servo_live.handle(request)
        self.assertTrue(self.a.servo_live.snapshot()['active'])
        self.assertTrue(self.a.servo_live.handle(request)['active'])

    def test_manual_takeover_stops_once_and_invalidates_old_preview(self):
        session=self.a.servo_live.handle({'action':'start','servo':4})
        self.a.board_session=SimpleNamespace(mode='new')
        self.a.board.update(pool_sample={'state':'idle'},sweep={'active':False})
        self.a.motion.observed={'active':False,'pose_age_ms':0};self.a.motion.received=time.monotonic()
        with self.assertRaises(RuntimeError):self.a.busy()
        count=len(self.device.calls)
        self.assertTrue(self.a.yield_manual_for_takeover())
        self.assertEqual([(p,b['action']) for p,b in self.device.calls[count:] if b], [('/api/servo','stop')])
        with self.assertRaises(RuntimeError):
            self.a.servo_live.handle({'action':'preview','servo':4,'id':session['id'],'parameters':{'neutral':2050}})
        self.assertFalse(self.device.pwm_enabled)

    def test_manual_takeover_never_preempts_other_work(self):
        self.a.servo_live.handle({'action':'start','servo':4})
        self.a.board_session=SimpleNamespace(mode='new')
        self.a.board.update(pool_sample={'state':'recording'},sweep={'active':False})
        self.a.motion.observed={'active':False};self.a.motion.received=time.monotonic()
        count=len(self.device.calls)
        with self.assertRaisesRegex(RuntimeError,'采样'):self.a.yield_manual_for_takeover()
        self.a.board['pool_sample']['state']='idle'
        self.a.board['sweep']['active']=True
        with self.assertRaises(RuntimeError):self.a.yield_manual_for_takeover()
        self.assertEqual(self.device.calls[count:],[])
        self.assertTrue(self.a.servo_live.session['active'])

    def test_single_start_each_channel_without_parameter_writes_or_streaming(self):
        for servo in range(5):
            original=self.device.frames[:];count=len(self.program_posts())
            s=self.start(servo);self.assertEqual(s['execution'],'onboard')
            self.assertEqual(self.device.active_servo,servo);self.assertEqual(len(self.program_posts()),count+1)
            io=len(self.device.calls)
            for t in range(3000):self.a.servo_live.tick(t*.02)
            self.assertEqual(len(self.device.calls),io);self.assertTrue(self.device.pwm_enabled)
            self.assertEqual(self.device.frames,original)
            self.assertFalse(any(path=='/api/ptk-write' for path,_ in self.posts()))
            self.assertFalse(any(path=='/api/servo' and body['action']=='move' for path,body in self.posts()))
            self.a.servo_live.stop()

    def test_offline_tick_and_page_heartbeat_do_not_drive_or_stop_board(self):
        s=self.start();before=len(self.posts())
        self.a.servo_live.handle({'action':'heartbeat','servo':4,'id':s['id']})
        self.a.source='offline';self.a.servo_live.tick(9999)
        self.assertTrue(self.device.pwm_enabled);self.assertEqual(len(self.posts()),before)
        self.assertFalse(self.a.servo_live.snapshot()['telemetry_fresh'])
        with self.assertRaisesRegex(RuntimeError,'停止未确认'):self.a.servo_live.stop()
        self.assertTrue(self.a.servo_live.snapshot()['active'])

    def test_lost_start_ack_is_not_retried_and_readback_recovers(self):
        self.device.lose_ack=True
        with self.assertRaisesRegex(RuntimeError,'未重发'):self.start()
        self.assertTrue(self.device.pwm_enabled);self.assertEqual(len(self.program_posts()),1)
        self.assertTrue(self.a.servo_live.snapshot()['command_uncertain'])
        self.device.lose_ack=False;self.a.servo_live.program_status()
        self.assertFalse(self.a.servo_live.snapshot()['command_uncertain'])
        self.assertEqual(len(self.program_posts()),1)

    def test_stale_poll_cannot_resolve_pending_start(self):
        old=copy.deepcopy(self.device.program)
        self.device.before_post=lambda:self.a.servo_live.observe(old,requested_at=0)
        self.start();self.assertTrue(self.a.servo_live.snapshot()['active'])
        self.a.servo_live.observe(old);self.assertTrue(self.a.servo_live.snapshot()['active'])

    def test_rejected_start_resolves_to_idle_on_later_get(self):
        self.device.rejected=True
        with self.assertRaises(RuntimeError):self.start()
        self.assertFalse(self.device.pwm_enabled)
        self.a.servo_live.program_status()
        self.assertFalse(self.a.servo_live.snapshot()['active'])
        self.assertEqual(len(self.program_posts()),1)

    def test_stop_ack_and_revision_reject_late_active_state(self):
        s=self.start();old=copy.deepcopy(self.device.program)
        self.a.servo_live.stop();count=len(self.device.calls)
        self.a.servo_live.observe(old);self.a.servo_live.tick(9000)
        self.assertFalse(self.a.servo_live.snapshot()['active']);self.assertFalse(self.device.pwm_enabled)
        self.assertEqual(len(self.device.calls),count)
        with self.assertRaises(RuntimeError):
            self.a.servo_live.handle({'action':'sweep_speed','servo':4,'id':s['id'],'half_period_s':1})

    def test_global_stop_ack_needs_no_second_status_call(self):
        self.start();self.server.stop_epoch+=1
        original=self.a.transport
        def transport(url,path,payload=None,timeout=10):
            if path=='/api/servo-program':raise TimeoutError('readback unavailable')
            return original(url,path,payload,timeout)
        self.a.transport=transport
        self.assertTrue(self.a.software_stop()['ok'])
        self.assertTrue(self.a.servo_live.snapshot()['stop_confirmed'])

    def test_stale_board_still_sends_one_global_stop_and_checks_ack(self):
        self.start();self.a.board_at=time.monotonic()-10
        with self.assertRaises(RuntimeError):self.a.require_live()
        before=len(self.device.calls)
        result=self.a.software_stop()
        calls=self.device.calls[before:]
        self.assertTrue(result['ok'])
        self.assertEqual([(p,b.get('action')) for p,b in calls if b], [('/api/servo','stop')])
        self.assertFalse(self.device.pwm_enabled)
        self.assertTrue(self.a.servo_live.snapshot()['stop_confirmed'])

    def test_stale_board_servo_stop_rejects_unacknowledged(self):
        self.start();self.a.board_at=time.monotonic()-10
        original=self.a.transport;attempts=[]
        def no_ack(url,path,payload=None,timeout=10):
            if path=='/api/servo' and payload and payload.get('action')=='stop':
                attempts.append(payload);return {'accepted':False}
            return original(url,path,payload,timeout)
        self.a.transport=no_ack
        with self.assertRaisesRegex(RuntimeError,'未确认'):
            self.a.servo_live.stop()
        self.assertEqual(len(attempts),1)
        self.assertTrue(self.a.servo_live.snapshot()['active'])

    def test_stale_board_servo_stop_accepts_ack(self):
        self.start();self.a.board_at=time.monotonic()-10
        before=len(self.device.calls)
        result=self.a.servo_live.stop()
        self.assertTrue(result['stop_confirmed'])
        self.assertEqual([(p,b.get('action')) for p,b in self.device.calls[before:] if b], [('/api/servo','stop')])

    def test_reconnect_readback_recovers_session_without_restart(self):
        s=self.start();before=len(self.posts())
        self.a.servo_live.session=None
        self.a.servo_live.program_status()
        self.assertEqual(self.a.servo_live.snapshot()['id'],s['id']);self.assertEqual(len(self.posts()),before)

    def test_speed_is_one_command_keeps_position_and_session(self):
        s=self.start();before=self.a.servo_live.snapshot()
        changed=self.a.servo_live.handle({'action':'sweep_speed','servo':4,'id':s['id'],'half_period_s':1})
        self.assertEqual(changed['sweep_position'],before['sweep_position'])
        self.assertEqual(changed['id'],s['id']);self.assertEqual(changed['half_period_s'],1)
        self.assertEqual([p['action'] for p in self.program_posts()],['start','set_speed'])

    def test_new_boot_stays_idle_and_old_boot_cannot_resurrect(self):
        self.start();old=copy.deepcopy(self.device.program)
        self.device.program.update(boot_id=8,server_ms=1,revision=1,active=False,reason='idle',session_id=0)
        self.a.servo_live.program_status();self.a.servo_live.observe(old)
        self.assertFalse(self.a.servo_live.snapshot()['active'])
        self.assertEqual(self.a.servo_live.program['boot_id'],8)

    def test_speed_cannot_bind_old_token_to_reused_session_on_new_boot(self):
        s=self.start();self.device.program.update(boot_id=8,server_ms=1,revision=1)
        with self.assertRaisesRegex(RuntimeError,'会话已改变'):
            self.a.servo_live.handle({'action':'sweep_speed','servo':4,'id':s['id'],'half_period_s':1})
        self.assertEqual(len(self.program_posts()),1)

    def test_wrong_identity_and_old_firmware_rejected_without_start(self):
        self.device.program['device_id']='wrong'
        with self.assertRaisesRegex(RuntimeError,'身份'):self.start()
        self.assertFalse(self.program_posts())
        self.device.program['protocol']='legacy'
        with self.assertRaisesRegex(RuntimeError,'升级'):self.start()
        self.assertFalse(self.program_posts())

    def test_limits_and_other_channel_cannot_be_changed_during_sweep(self):
        s=self.start()
        with self.assertRaisesRegex(RuntimeError,'先停止往复'):
            self.a.servo_live.handle({'action':'preview','servo':4,'id':s['id'],'parameters':{'neutral':2050}})
        with self.assertRaisesRegex(RuntimeError,'另一舵机'):
            self.a.servo_live.handle({'action':'sweep_speed','servo':0,'id':s['id'],'half_period_s':1})

    def test_invalid_speed_is_rejected_before_io(self):
        for value in (True,0,-1,.001,float('nan'),float('inf'),'2'):
            self.device.calls.clear()
            with self.subTest(value=value),self.assertRaises(ValueError):self.start(seconds=value)
            self.assertEqual(self.device.calls,[])


if __name__=='__main__':unittest.main()
