import hashlib
import csv
import json
import struct
import sys
import tempfile
import time
import unittest
from types import ModuleType
from pathlib import Path
from unittest.mock import patch

from daq6606 import DaqRecorder, START, STOP, at_rail, unpack_usb, vendor_volts, coordinate_values
from force_monitor import envelope


CAL = dict(sensitivity_mN_per_V=393.001691, channels=[1, 2, 3], tare_applied=False,
           axis_mapping_verified=False, source='TEST_FIXTURE_ONLY')


def fake_usb_modules():
    usb = ModuleType('usb')
    core = ModuleType('usb.core')
    util = ModuleType('usb.util')
    package = ModuleType('libusb_package')
    class USBTimeoutError(Exception): pass
    core.USBTimeoutError = USBTimeoutError
    util.claim_interface = lambda *args: None
    util.release_interface = lambda *args: None
    util.dispose_resources = lambda *args: None
    package.find = lambda **kwargs: None
    usb.core, usb.util = core, util
    return patch.dict(sys.modules, {'usb':usb,'usb.core':core,'usb.util':util,'libusb_package':package})


class Device:
    serial_number = '20251124'
    product = 'USB DAQ-6606'

    def __init__(self, fail=False):
        self.writes = []
        self.fail = fail
        self.reads = 0
        self.payload = struct.pack('>8H', 16384, 49151, 32768, 0, 1, 32767, 65535, 8192)

    def ctrl_transfer(self, *args):
        return 0

    def write(self, ep, data, timeout):
        self.writes.append(bytes(data))
        return len(data)

    def read(self, *args, **kwargs):
        import usb.core
        self.reads += 1
        if self.fail:
            raise OSError('injected disconnect')
        if self.reads == 1:
            return b'\x01\x60' + self.payload[:7]
        if self.reads == 2:
            return b'\x01\x60' + self.payload[7:]
        time.sleep(.01)
        raise usb.core.USBTimeoutError('test timeout')


class TestDaq6606(unittest.TestCase):
    def test_vendor_oracle_and_packet_boundaries(self):
        # Outputs actually obtained from the supplied DLL on Windows.
        self.assertEqual([vendor_volts(v) for v in [0, 1, 32767, 32768, 32769, 65535]],
                         [0, .00030517578125, 9.99969482421875, 10, -9.9993896484375, 0])
        self.assertTrue(at_rail(32768))
        self.assertEqual(unpack_usb(b'\x01\x60' + b'a' * 510 + b'\x01\x60xyz')[0], b'a' * 510 + b'xyz')
        with self.assertRaises(ValueError):
            unpack_usb(b'x')
        self.assertEqual(START.hex(), 'aa000000e80000bb')
        self.assertEqual(STOP.hex(), 'aa000000000000bb')

    def test_raw_preserved_partial_frame_scaling_rail_and_stop(self):
        device = Device()
        with fake_usb_modules(), tempfile.TemporaryDirectory() as tmp:
            calibration = dict(CAL, axis_map=[
                dict(axis='X', channel=1, sign=1, verified=True, positive_direction='forward'),
                dict(axis='Y', channel=2, sign=1, verified=True, positive_direction='left'),
                dict(axis='Z', channel=3, sign=None, verified=False, positive_direction='down')])
            rec = DaqRecorder(Path(tmp), calibration, lambda: device)
            try:
                deadline = time.monotonic() + 2
                while rec.count == 0 and time.monotonic() < deadline:
                    time.sleep(.01)
                snap = rec.snapshot(30, envelope)
                self.assertEqual(snap['count'], 1)
                self.assertAlmostEqual(snap['latest'][1], 1965.008455)
                self.assertAlmostEqual(snap['latest'][2], -1965.008455)
                self.assertIsNone(snap['latest'][3])
                self.assertIn('CH3', snap['warning'])
                self.assertEqual(snap['axes'], ['Fx', 'Fy', 'CH3（Z待验）'])
            finally:
                rec.stop()
            self.assertEqual(device.writes[-1], STOP)
            self.assertEqual((rec.path / 'adc_payload.bin').read_bytes(), device.payload)
            meta = json.loads((rec.path / 'metadata.json').read_text())
            self.assertEqual(meta['adc_sha256'], hashlib.sha256(device.payload).hexdigest())
            self.assertEqual(meta['trailing_bytes'], 0)
            self.assertTrue(meta['stop_sent'])
            self.assertEqual(meta['state'], 'stopped')
            text = (rec.path / 'samples.csv').read_text()
            self.assertIn('1965.008455000,-1965.008455000,,', text)
            row = next(csv.DictReader(text.splitlines()))
            self.assertEqual(row['Fx_mN_untared'], row['CH1_mN_untared'])
            self.assertEqual(row['Fy_mN_untared'], row['CH2_mN_untared'])
            self.assertEqual(row['Fz_mN_untared'], '')
            # An unsaturated but unverified Z must still not become an Fz value.
            shown, confirmed = coordinate_values([10., 20., 30.], calibration['axis_map'])
            self.assertEqual(shown, [10., 20., 30.])
            self.assertEqual(confirmed, [10., 20., None])

    def test_disconnect_still_sends_stop_and_finalizes(self):
        device = Device(fail=True)
        with fake_usb_modules(), tempfile.TemporaryDirectory() as tmp:
            try:
                rec = DaqRecorder(Path(tmp), CAL, lambda: device)
                rec.thread.join(2)
                rec.stop()
            except ValueError as exc:
                self.assertIn('disconnect', str(exc))
            self.assertEqual(device.writes[-1], STOP)
            meta = json.loads(next(Path(tmp).rglob('metadata.json')).read_text())
            self.assertEqual(meta['state'], 'error')
            self.assertIn('disconnect', meta['error'])

    def test_plot_does_not_bridge_invalid_channel(self):
        rows = [[i / 1000, 1., None if 250 < i < 800 else 2., 3., False] for i in range(2000)]
        result = envelope(rows, 30)
        self.assertTrue(any(r[2] is None for r in result))
        self.assertTrue(any(r[0] == .251 for r in result))
        self.assertTrue(any(r[0] == .8 for r in result))


if __name__ == '__main__':
    unittest.main()
