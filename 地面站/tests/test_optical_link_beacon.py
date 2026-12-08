import importlib.util
import math
from pathlib import Path
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('optical_link_beacon', Path(__file__).resolve().parents[1] / 'optical_link_beacon.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class BeaconPoolTests(unittest.TestCase):
    def test_coordinate_range_and_resolution(self):
        self.assertEqual(module.millimetres(123.4),1234)
        self.assertEqual(module.millimetres(6553.5),65535)
        for value in (-1,6553.6,0.01,math.nan,math.inf):
            with self.assertRaises(module.argparse.ArgumentTypeError):module.millimetres(value)

    def test_verified_start(self):
        opts=dict(channel=1,bitrate=50,mode='test',offline=True,lease_ms=120000,expiry_ms=1000)
        before=dict(device_id='abcdef123456')
        after=dict(before,**opts,active=True,applied_command_id=9,last_command_result='ok')
        with patch.object(module,'status',side_effect=[before,after]),patch.object(module,'request',return_value=dict(before,accepted=True,command_id=9)) as req:
            result=module.execute('http://fake','start',**opts)
            self.assertEqual(result['readback'],after)
            self.assertEqual(req.call_args.args[1]['device_id'],'abcdef123456')

    def test_mismatched_confirmation_is_rejected(self):
        before=dict(device_id='abcdef123456')
        with patch.object(module,'status',side_effect=[before,dict(before,active=False,applied_command_id=8,last_command_result='ok')]),patch.object(module,'request',return_value=dict(before,accepted=True,command_id=9)):
            with self.assertRaises(ValueError):module.execute('http://fake','stop')

    def test_receiver_cannot_be_mistaken_for_transmitter(self):
        with patch.object(module,'request',return_value=dict(protocol='optical_link_v1',project='dumbo_controller',device_id='abcdef123456')):
            with self.assertRaises(ValueError):module.status('http://fake')

    def test_old_device_rejected_before_command(self):
        with patch.object(module, 'status', return_value={'device_id': '123456789abc'}), patch.object(module, 'request') as req:
            with self.assertRaisesRegex(ValueError, '不支持'):
                module.execute('http://unused', 'start', bitrate=400, crc_bits=8)
            req.assert_not_called()

    def test_crc_readback_must_match(self):
        before = {'device_id': '123456789abc', 'pool_crc8_supported': True}
        after = {**before, 'applied_command_id': 7, 'last_command_result': 'ok', 'active': True,
                 'channel': 1, 'mode': 'test', 'offline': False, 'bitrate': 400, 'crc_bits': 16}
        with patch.object(module, 'status', side_effect=[before, after]), patch.object(module, 'request', return_value={'device_id': before['device_id'], 'accepted': True, 'command_id': 7}):
            with self.assertRaisesRegex(ValueError, 'CRC'):
                module.execute('http://unused', 'start', channel=1, mode='test', offline=False, bitrate=400, crc_bits=8)

    def test_old_88bit_firmware_still_works(self):
        before={'device_id':'123456789abc'}
        after={**before,'applied_command_id':7,'last_command_result':'ok','active':True,
               'channel':1,'mode':'test','offline':False,'bitrate':50}
        with patch.object(module,'status',side_effect=[before,after]),patch.object(module,'request',return_value={
                'device_id':before['device_id'],'accepted':True,'command_id':7}) as req:
            module.execute('http://unused','start',channel=1,mode='test',offline=False,bitrate=50,crc_bits=16)
        self.assertNotIn('crc_bits',req.call_args.args[1])


if __name__ == '__main__':
    unittest.main()
