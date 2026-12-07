"""Independent staged bridge tests; no actual device writes or motion."""
import copy
import dataclasses
import json
from pathlib import Path
import tempfile
import unittest
import bridge_codec as codec
from ptk_bridge import BridgeError,PtkBridge,canonical,patch_frame

ORIGINAL=bytes.fromhex('26 40 0B 0C 09 C4 05 DC 01 F4 0D 58 08 00 02 A8 32 30 00 01 F4 64 00 00 91 0F 00 41 54 31 0C 00 00 00 01 3C 01 A1')


class FakeDevice:
    def __init__(self):
        self.frame=ORIGINAL;self.calls=[];self.formal=True;self.bad_ack=False;self.timeout_after_write=False;self.identity='ac276ed30abc';self.pwm_enabled=False;self.pulse=0
    def __call__(self,url,path,payload=None,timeout=10):
        self.calls.append((path,copy.deepcopy(payload)))
        if path=='/api/status':return {'device_id':self.identity,'version':'staged-test','servo_pwm_enabled':self.pwm_enabled,
            'servo_test':{'direct_target_updates':True,'pulse_us':self.pulse,'enabled':self.pwm_enabled,'software_electrical_limits':False}}
        if path=='/api/servo':
            self.pwm_enabled=payload['action']!='stop'
            if self.pwm_enabled:self.pulse=payload['pulse_us']
            return {'accepted':True}
        if path=='/api/ota':return {'device_id':self.identity,'boot_confirmed':True,'busy':False}
        if path=='/api/ptk' and payload is None:return {'device_id':self.identity,'servo':4,'gpio':8,'parameter_write_supported':self.formal,'parameter_write_action':'set'}
        if path=='/api/ptk':
            step={'tx_hex':codec.BLOCK_READ_REQUEST.hex(' '),'rx_hex':(codec.BLOCK_READ_REQUEST+self.frame).hex(' '),
                  'response_hex':self.frame.hex(' '),'response_valid':True,'response_family':'block'}
            return {'device_id':self.identity,'servo':4,'gpio':8,'error':'ESP_OK','restore_error':'ESP_OK','steps':[step]}
        if path=='/api/ptk-write':
            assert payload['servo']==4 and payload['action']=='set'
            assert canonical(bytes.fromhex(payload['expected_hex']))==canonical(self.frame)
            # Independent pre-existing vendor encoder, rather than the bridge patcher.
            old=codec.decode_block(self.frame)
            p=dataclasses.replace(codec.ModernParameters(**old['parameters']),**payload['parameters'])
            self.frame=codec.encode_block_write(bytes.fromhex(old['raw_payload_hex']),p)
            if self.timeout_after_write:raise TimeoutError('simulated response lost after apply')
            return {'device_id':self.identity,'servo':4,'gpio':8,'accepted':True,'committed':True,'target_verified':True,'target_ack':True,'recovery_pending':False,
                    'steps':[{'action':'block_write','response_valid':True,'response_hex':'80 80 80' if self.bad_ack else '80 80 80 80'}]}
        raise AssertionError((path,payload))


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.device=FakeDevice()
        self.bridge=PtkBridge('http://127.0.0.2',io=self.device,backup_dir=self.tmp.name)
    def tearDown(self):self.tmp.cleanup()
    def test_construct_and_preview_never_send_commands(self):
        self.assertEqual(self.device.calls,[])
        s=self.bridge.read();count=len(self.device.calls)
        p=self.bridge.preview({'neutral':2056},s['snapshot_id'])
        self.assertEqual(p['changes'],[{'field':'neutral','before':2048,'after':2056}])
        self.assertEqual(len(self.device.calls),count)
        self.assertFalse(any(path=='/api/ptk-write' for path,_ in self.device.calls))

    def test_five_channel_backup_write_and_restore_are_isolated(self):
        devices=[FakeDevice() for _ in range(5)]
        def io(url,path,payload=None,timeout=10):
            index=payload.get('servo',4) if payload else 4
            translated=copy.deepcopy(payload)
            if translated is not None: translated['servo']=4
            response=devices[index](url,path,translated,timeout)
            if path=='/api/ptk' and payload is None: response['servos']=list(range(5))
            if 'servo' in response and payload is not None:
                response.update(servo=index,gpio=index+4)
            return response
        for index in range(5):
            with self.subTest(servo=index):
                bridge=PtkBridge('http://127.0.0.2',io=io,backup_dir=self.tmp.name,servo=index)
                before=bridge.read()
                self.assertEqual(before['servo'],index)
                written=bridge.write({'gain':12},before['snapshot_id'])
                receipt=json.loads(Path(written['backup']).read_text(encoding='utf-8'))
                self.assertEqual(receipt['servo'],index)
                self.assertTrue(written['verified'])
                restored=bridge.restore(Path(written['backup']).name)
                self.assertTrue(restored['verified'])
                self.assertTrue(all(canonical(device.frame)==canonical(ORIGINAL) for device in devices))
    def test_old_firmware_is_readable_but_never_gets_formal_write(self):
        self.device.formal=False;s=self.bridge.read()
        with self.assertRaises(BridgeError) as ctx:self.bridge.write({'neutral':2056},s['snapshot_id'])
        self.assertEqual(ctx.exception.code,'firmware_write_not_available')
        self.assertFalse(any(p=='/api/ptk-write' for p,_ in self.device.calls))
    def test_commit_backup_readback_and_restore(self):
        s=self.bridge.read();result=self.bridge.write({'neutral':2056,'gain':12},s['snapshot_id'])
        self.assertTrue(result['verified']);self.assertEqual(result['parameters']['neutral'],2056)
        backup=Path(result['backup']);saved=json.loads(backup.read_text(encoding='utf-8'))
        self.assertEqual(bytes.fromhex(saved['before']['raw_frame']),ORIGINAL)
        self.assertTrue(saved['verified']);self.assertTrue(codec.decode_block(self.device.frame)['write_marker'])
        restored=self.bridge.restore(backup.name)
        self.assertTrue(restored['verified']);self.assertEqual(canonical(self.device.frame),canonical(ORIGINAL))
    def test_changed_snapshot_never_overwrites_device(self):
        s=self.bridge.read();self.device.frame=patch_frame(ORIGINAL,{'damping':13})[0]
        with self.assertRaises(BridgeError) as ctx:self.bridge.write({'neutral':2056},s['snapshot_id'])
        self.assertEqual(ctx.exception.code,'snapshot_changed')
        self.assertFalse(any(p=='/api/ptk-write' for p,_ in self.device.calls))
    def test_unknown_channels_fields_types_and_ranges_rejected(self):
        for bad in (0,3,5,True):
            with self.assertRaises(BridgeError):self.bridge.read(bad)
        s=self.bridge.read()
        for patch in ({'unknown':1},{'neutral':True},{'neutral':4000},{'stall_time_ms':123},{'max_power':151}):
            with self.assertRaises(BridgeError):self.bridge.preview(patch,s['snapshot_id'])
        self.assertFalse(any(p=='/api/ptk-write' for p,_ in self.device.calls))
    def test_lost_write_response_not_retried_and_backup_survives(self):
        s=self.bridge.read();self.device.timeout_after_write=True
        with self.assertRaises(TimeoutError):self.bridge.write({'neutral':2056},s['snapshot_id'])
        self.assertEqual(sum(p=='/api/ptk-write' for p,_ in self.device.calls),1)
        saved=json.loads(next(Path(self.tmp.name).glob('*.json')).read_text(encoding='utf-8'))
        self.assertFalse(saved['verified']);self.assertIn('error',saved);self.assertIsNone(self.bridge.snapshot)
    def test_incomplete_ack_does_not_report_success(self):
        s=self.bridge.read();self.device.bad_ack=True
        with self.assertRaises(BridgeError) as ctx:self.bridge.write({'neutral':2056},s['snapshot_id'])
        self.assertEqual(ctx.exception.code,'write_unverified')
    def test_wrong_identity_has_no_mutations(self):
        self.device.identity='another'
        with self.assertRaises(BridgeError):self.bridge.read()
        self.assertFalse(any(payload is not None for _,payload in self.device.calls))
    def test_raw_checksum_validated_before_marker_normalization(self):
        marked=bytearray(ORIGINAL);marked[29]|=0x80;marked[-1]=(sum(marked[:-1])-1)&255
        self.assertEqual(canonical(marked),canonical(ORIGINAL))
        marked[29]^=0x10;marked[-1]=(sum(marked[:-1])-1)&255
        self.assertNotEqual(canonical(marked),canonical(ORIGINAL))
        marked[-1]^=1
        with self.assertRaises(ValueError):canonical(marked)
    def test_production_c_commit_agrees_with_bridge_for_all_fields(self):
        folder=Path(__file__).parent/'tests/fixtures/ptk'
        for name in ('formal_neutral','formal_all_parameters'):
            p=json.loads((folder/(name+'.json')).read_text(encoding='utf-8'))
            original=bytes.fromhex(p['original_hex']);target=bytes.fromhex(p['target_hex'])
            self.assertTrue(p['accepted'] and p['committed']);self.assertFalse(p['restored'])
            changes={key:value for key,value in codec.decode_block(target)['parameters'].items()
                     if codec.decode_block(original)['parameters'][key]!=value}
            self.assertEqual(patch_frame(original,changes)[0],target)


if __name__=='__main__':unittest.main()
