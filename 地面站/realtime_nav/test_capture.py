"""Offline capture regression tests; no device connections."""
from collections import deque
from types import SimpleNamespace
import threading
import unittest
from unittest.mock import patch

from .capture import BoardCapture


class CaptureTests(unittest.TestCase):
    def test_pending_fifo_and_optical_sequence(self):
        monitor=SimpleNamespace(lock=threading.Lock(), eyes=dict(boot_id=7, board_boot_id=1),
            generation=2, cursor=10, frames=deque())
        app=SimpleNamespace(server=SimpleNamespace(monitor=monitor), device_id='test',
            board=dict(boot_id=1), require_live=lambda: 'http://127.0.0.1')
        with patch('realtime_nav.capture.TimedImu'), patch('realtime_nav.capture.JsonReader'):
            capture=BoardCapture(app,threading.Event(),None,None,None)
            self.assertIsInstance(capture.pending,deque)
            capture._eye_rows(initial=True)
            monitor.frames.extend([dict(seq=11,board_boot_id=1,read_us_ch=[1,2,3,4]),
                                   dict(seq=12,board_boot_id=1,read_us_ch=[5,6,7,8])])
            capture.pending.extend(capture._eye_rows())
            self.assertEqual([capture.pending.popleft()['seq'] for _ in range(2)],[11,12])
            monitor.frames.append(dict(seq=14,board_boot_id=1,read_us_ch=[9,10,11,12]))
            with self.assertRaisesRegex(ValueError,'sequence gap'):
                capture._eye_rows()


if __name__=='__main__':
    unittest.main()
