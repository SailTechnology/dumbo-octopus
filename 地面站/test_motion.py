import copy
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from core import Workspace
from motion import MotionLink, defaults, validate


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.calls = []
        self.reply = {'device_id': 'test', 'protocol': 'dumbo_motion_v1', 'boot_id': 31,
                      'session_id': 2, 'accepted': True, 'active': False, 'pwm_enabled': False,
                      'pose_valid': True, 'pose_age_ms': 0, 'body_rpy_deg': [1, 2, 3],
                      'body_rate_dps': [0, 0, 0], 'pulse_us': [1500]*5, 'config': defaults()}
        def io(url, endpoint, payload=None, timeout=3):
            self.calls.append((url, endpoint, payload))
            return copy.deepcopy(self.reply)
        self.app = SimpleNamespace(source='offline', device_id='test', lock=threading.RLock(),
            server=SimpleNamespace(monitor=SimpleNamespace(url='http://fixture.invalid')),
            workspace=Workspace(Path(self.tmp.name)), transport=io, busy=lambda: None)
        self.link = MotionLink(self.app)

    def tearDown(self):
        self.tmp.cleanup()

    def start_body(self):
        return dict(action='start', boot_id=31, config=defaults(), mapping_confirmed=True)

    def test_draft_offline_never_sends(self):
        self.link.save(defaults())
        self.link.poll()
        with self.assertRaises(RuntimeError): self.link.command(self.start_body())
        self.assertEqual(self.calls, [])

    def test_invalid_config(self):
        for key, value in [('amplitude_us', float('nan')), ('frequency_hz', float('inf')),
                           ('channel', [0, 1, 1, 3]), ('channel', [False, 1, 2, 3]),
                           ('center_us', [1500]*4+[1600]), ('direction', [1, 1, 1, 0]),
                           ('duration_s', 61), ('stabilize', 1), ('mount_deg', [0, 0, float('nan')])]:
            with self.subTest(key=key, value=value):
                c = defaults(); c[key] = value
                with self.assertRaises(ValueError): validate(c)

    def test_start_requires_mapping_and_attitude(self):
        self.app.source='live'
        body=self.start_body();body['mapping_confirmed']=False
        with self.assertRaises(ValueError):self.link.command(body)
        body=self.start_body();body['config']['stabilize']=True
        with self.assertRaises(ValueError):self.link.command(body)
        self.assertEqual(self.calls, [])

    def test_boot_binding_no_replacement(self):
        self.app.source='live';body=self.start_body();body['boot_id']=30
        with self.assertRaises(RuntimeError):self.link.command(body)
        self.assertTrue(all(c[2] is None for c in self.calls))

    def test_success_saves_but_does_not_schedule_renewal(self):
        self.app.source='live';self.link.command(self.start_body())
        self.assertEqual(len(self.calls), 2)
        self.assertEqual(self.calls[-1][2]['config'], defaults())
        self.link.snapshot();self.link.snapshot()
        self.assertEqual(len(self.calls), 2)

    def test_identity_failure_and_ambiguous_write_not_retried(self):
        self.app.source='live';self.reply['device_id']='other'
        with self.assertRaises(RuntimeError):self.link.command(self.start_body())
        self.assertEqual(len(self.calls), 1)
        def fail(*args, **kw):
            self.calls.append(args)
            raise TimeoutError('no reply')
        self.app.transport=fail;self.calls=[]
        with self.assertRaises(TimeoutError):self.link.command({'action':'stop'})
        self.assertEqual(len(self.calls), 1)

    def test_age_invalidates_pose_and_outputs(self):
        self.app.source='live';self.link.accept(self.reply,self.app.server.monitor)
        self.assertTrue(self.link.snapshot()['pose_valid'])
        self.link.received=time.monotonic()-.3
        self.assertFalse(self.link.snapshot()['pose_valid'])
        self.link.received=time.monotonic()-.7
        s=self.link.snapshot()
        self.assertFalse(s['fresh']);self.assertIsNone(s['active']);self.assertEqual(s['pulse_us'],[None]*5)
        self.app.source='offline';self.link.received=time.monotonic()
        self.assertFalse(self.link.snapshot()['fresh'])

    def test_old_poll_cannot_overwrite_new_receipt(self):
        self.app.source='live'
        current={**self.reply,'server_ms':200,'active':True}
        self.link.accept(current,self.app.server.monitor)
        self.link.accept({**self.reply,'server_ms':100,'active':False},self.app.server.monitor)
        self.assertTrue(self.link.snapshot()['active'])

    def test_heartbeat_preserves_client_session_and_boot(self):
        self.app.source='live'
        self.link.command({'action':'heartbeat','boot_id':31,'session_id':3})
        self.assertEqual(self.calls[-1][2],{'action':'heartbeat','boot_id':31,'session_id':3})
        self.assertEqual(len(self.calls), 1)


if __name__ == '__main__': unittest.main()
