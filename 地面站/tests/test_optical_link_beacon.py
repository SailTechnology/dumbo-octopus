"""No-network tests for R8 command acknowledgement and coordinate conversion."""
import importlib.util
import math
from pathlib import Path
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location("optical_link_beacon", Path(__file__).resolve().parents[1] / "optical_link_beacon.py")
link = importlib.util.module_from_spec(spec)
spec.loader.exec_module(link)


class BeaconCLI(unittest.TestCase):
    def test_coordinate_range_and_resolution(self):
        self.assertEqual(link.millimetres(123.4), 1234)
        self.assertEqual(link.millimetres(6553.5), 65535)
        for value in (-1, 6553.6, 0.01, math.nan, math.inf):
            with self.assertRaises(link.argparse.ArgumentTypeError):
                link.millimetres(value)

    def test_verified_start(self):
        opts = dict(channel=1, bitrate=50, mode="test", offline=True, lease_ms=120000, expiry_ms=1000)
        before = dict(device_id="abcdef123456")
        after = dict(before, **opts, active=True, applied_command_id=9, last_command_result="ok")
        with patch.object(link, "status", side_effect=[before, after]), patch.object(link, "request", return_value=dict(before, accepted=True, command_id=9)) as post:
            result = link.execute("http://fake", "start", **opts)
            self.assertEqual(result["readback"], after)
            self.assertEqual(post.call_args.args[1]["device_id"], "abcdef123456")

    def test_mismatched_confirmation_is_rejected(self):
        before = dict(device_id="abcdef123456")
        with patch.object(link, "status", side_effect=[before, dict(before, active=False, applied_command_id=8, last_command_result="ok")]), patch.object(link, "request", return_value=dict(before, accepted=True, command_id=9)):
            with self.assertRaises(ValueError):
                link.execute("http://fake", "stop")

    def test_receiver_cannot_be_mistaken_for_transmitter(self):
        with patch.object(link, "request", return_value=dict(protocol="optical_link_v1", project="dumbo_controller", device_id="abcdef123456")):
            with self.assertRaises(ValueError):
                link.status("http://fake")


if __name__ == "__main__":
    unittest.main()
