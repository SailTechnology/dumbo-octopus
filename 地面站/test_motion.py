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
                           ('frequency_slew_hz_s', 0), ('frequency_slew_hz_s', 1.01),
                           ('frequency_slew_hz_s', float('nan')), ('frequency_slew_hz_s', True),
                           ('channel', [0, 1, 1, 3]), ('channel', [False, 1, 2, 3]),
                           ('center_us', [1500]*4+[1600]), ('direction', [1, 1, 1, 0]),
                           ('duration_s', 61), ('stabilize', 1), ('mount_deg', [0, 0, float('nan')])]:
            with self.subTest(key=key, value=value):
                c = defaults(); c[key] = value
                with self.assertRaises(ValueError): validate(c)
        for key,value in [('autonomous',1), ('autonomous',True), ('target_roll_deg',21),
                          ('target_pitch_deg',float('nan')),('target_pitch_deg',-21)]:
            with self.subTest(key=key,value=value):
                c=defaults();c[key]=value
                with self.assertRaises(ValueError):validate(c)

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

    def frequency_body(self):
        return dict(action='set_frequency', boot_id=31, session_id=2, frequency_hz=1.2)

    def running_frequency(self):
        self.app.source = 'live'
        self.reply.update(active=True, variable_frequency_available=True,
                          current_frequency_hz=.5, target_frequency_hz=.5)
        self.link.accept(self.reply, self.app.server.monitor)

    def test_legacy_saved_draft_migrates_without_losing_mapping(self):
        legacy = defaults(); del legacy['frequency_slew_hz_s']
        legacy.update(channel=[3, 2, 1, 0], mount_deg=[2, -3, 5], frequency_hz=.8)
        self.app.workspace.store.save('motion', legacy)
        migrated = MotionLink(self.app)
        self.assertEqual(migrated.draft, {**legacy, 'frequency_slew_hz_s': .25})
        self.assertEqual(self.calls, [])
        with self.assertRaises(ValueError): validate(legacy)

    def test_v071_draft_migration_never_enables_autonomy(self):
        legacy=defaults()
        for key in ('autonomous','target_roll_deg','target_pitch_deg'):del legacy[key]
        legacy.update(stabilize=True, frequency_hz=.9, mount_deg=[1,2,3])
        for old_frequency in (False,True):
            if old_frequency:del legacy['frequency_slew_hz_s']
            self.app.workspace.store.save('motion',legacy)
            migrated=MotionLink(self.app).draft
            self.assertEqual(migrated,{**defaults(),**legacy})
            self.assertFalse(migrated['autonomous'])

    def test_autonomous_start_needs_explicit_confirmation_and_capability(self):
        self.app.source='live'
        body=self.start_body();body['config'].update(autonomous=True,stabilize=True)
        body['attitude_confirmed']=True
        with self.assertRaises(ValueError):self.link.command(body)
        self.assertEqual(self.calls,[])
        body['autonomous_confirmed']=True
        with self.assertRaises(RuntimeError):self.link.command(body)
        self.assertTrue(all(c[2] is None for c in self.calls))
        self.calls=[];self.reply['autonomous_stabilize_available']=True
        self.link.command(body)
        self.assertTrue(self.calls[-1][2]['autonomous_confirmed'])
        self.assertTrue(self.calls[-1][2]['config']['autonomous'])
        self.assertEqual(len(self.calls),2)

    def test_nonzero_attitude_targets_reject_older_firmware(self):
        self.app.source='live';body=self.start_body()
        body['config'].update(stabilize=True,target_roll_deg=5,target_pitch_deg=-3)
        body['attitude_confirmed']=True
        with self.assertRaises(RuntimeError):self.link.command(body)
        self.assertTrue(all(c[2] is None for c in self.calls))
        self.reply['attitude_targets_available']=True
        self.link.command(body)
        self.assertEqual(self.calls[-1][2]['config']['target_roll_deg'],5)
        self.assertEqual(self.calls[-1][2]['config']['target_pitch_deg'],-3)

    def test_frequency_only_sends_bounded_target_and_client_session(self):
        self.running_frequency()
        body = self.frequency_body()
        self.link.command({**body, 'duration_s': 60, 'config': defaults()})
        self.assertEqual(len(self.calls), 1)
        self.assertEqual(self.calls[-1][2], body)
        self.assertEqual(self.link.draft, defaults())

    def test_frequency_rejects_unsupported_stale_idle_or_wrong_session(self):
        cases = [dict(variable_frequency_available=False), dict(active=False),
                 dict(boot_id=32), dict(session_id=3)]
        for changes in cases:
            with self.subTest(changes=changes):
                self.running_frequency()
                self.link.observed.update(changes)
                with self.assertRaises(RuntimeError): self.link.command(self.frequency_body())
        self.running_frequency(); self.link.received = time.monotonic()-.7
        with self.assertRaises(RuntimeError): self.link.command(self.frequency_body())
        self.assertIsNone(self.link.snapshot()['current_frequency_hz'])
        self.app.source = 'offline'
        with self.assertRaises(RuntimeError): self.link.command(self.frequency_body())
        self.assertEqual(self.calls, [])

    def test_frequency_rejects_invalid_values(self):
        self.running_frequency()
        for value in (None, True, '1.2', 0, .099, 1.501, float('nan'), float('inf')):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.link.command({**self.frequency_body(), 'frequency_hz': value})
        self.assertEqual(self.calls, [])

    def test_frequency_timeout_is_not_retried_or_saved(self):
        self.running_frequency()
        def fail(*args, **kwargs):
            self.calls.append(args)
            raise TimeoutError('ambiguous response')
        self.app.transport = fail
        with self.assertRaises(TimeoutError): self.link.command(self.frequency_body())
        self.assertEqual(len(self.calls), 1)
        self.assertEqual(self.link.draft, defaults())


if __name__ == '__main__': unittest.main()
