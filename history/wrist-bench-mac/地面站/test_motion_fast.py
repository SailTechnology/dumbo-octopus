"""统一遥测与控制快回执在真实 MotionLink 调用者上的契约。"""
import copy
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

from core import Workspace
from motion import MotionLink, defaults


class FastMotionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.calls = []
        self.app = SimpleNamespace(
            source='live', device_id='test', lock=threading.RLock(),
            board_session=SimpleNamespace(mode='new'), board={'boot_id': 31},
            server=SimpleNamespace(monitor=SimpleNamespace(url='http://fixture.invalid')),
            workspace=Workspace(Path(self.tmp.name)), busy=lambda: None, yield_manual_for_takeover=lambda: False)
        self.link = MotionLink(self.app)
        self.state = dict(
            protocol='dumbo_motion_v1', device_id='test', boot_id=31,
            session_id=2, server_ms=200, active=True, pwm_enabled=True,
            unrestricted_motion_available=True, variable_frequency_available=True,
            internal_imu_mount_available=True, parameter_schema=1,
            pose_valid=True, pose_age_ms=0, config=defaults())
        self.link.accept(self.state, self.app.server.monitor)
        self.reply = dict(accepted=True, device_id='test', boot_id=31,
                          receipt={'phase': 'completed', 'accepted': True},
                          control={'protocol': 'dumbo_control_v1', 'pwm_enabled': False})

        def io(url, path, payload=None, timeout=3):
            self.calls.append((path, copy.deepcopy(payload)))
            return copy.deepcopy(self.reply if payload is not None else self.state)
        self.app.transport = io

    def tearDown(self):
        self.tmp.cleanup()

    def test_frequency_is_one_roundtrip_and_does_not_refresh_old_pose(self):
        received = self.link.received
        result = self.link.command(dict(action='set_frequency', boot_id=31,
                                        session_id=2, frequency_hz=.7))
        self.assertEqual(len(self.calls), 1)
        self.assertIsNotNone(self.calls[0][1])
        self.assertTrue(result['motion_state_pending'])
        self.assertEqual(self.link.received, received)

    def test_start_uses_initial_capabilities_and_waits_for_real_session(self):
        result = self.link.command(dict(action='start', boot_id=31, config=defaults()))
        self.assertEqual(len(self.calls), 1)
        self.assertTrue(result['accepted'])
        self.assertNotIn('session_id', result)

    def test_stale_session_is_refused_before_post(self):
        with self.assertRaisesRegex(RuntimeError, '会话已过期'):
            self.link.command(dict(action='set_frequency', boot_id=30,
                                   session_id=2, frequency_hz=.7))
        self.assertEqual(self.calls, [])

    def test_stop_requires_pwm_off_ack(self):
        self.reply['control']['pwm_enabled'] = True
        with self.assertRaisesRegex(RuntimeError, 'PWM'):
            self.link.command({'action': 'stop'})

    def test_connection_hold_does_not_promote_stale_pose(self):
        self.link.received = time.monotonic() - 1.2
        self.assertTrue(self.link.snapshot()['fresh'])
        self.assertFalse(self.link.snapshot()['pose_valid'])
        self.link.received = time.monotonic() - 2.6
        self.assertFalse(self.link.snapshot()['fresh'])

    def test_changed_boot_cannot_use_old_capabilities(self):
        self.app.board['boot_id'] = self.state['boot_id'] = 32
        with self.assertRaisesRegex(RuntimeError, '主板已重启'):
            self.link.command(dict(action='start', boot_id=31, config=defaults()))
        self.assertEqual(len(self.calls), 1)
        self.assertIsNone(self.calls[0][1])


if __name__ == '__main__':
    unittest.main()
