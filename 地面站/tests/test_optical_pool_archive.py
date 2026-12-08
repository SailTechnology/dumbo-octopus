import csv
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

spec=importlib.util.spec_from_file_location('optical_link',Path(__file__).resolve().parents[1]/'optical_link.py')
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)

class PoolArchiveTest(unittest.TestCase):
    def setUp(self):
        base=Path('H:/Temp/Codex/optical-repair-20261208/archive-tests');base.mkdir(parents=True,exist_ok=True)
        self.temp=tempfile.TemporaryDirectory(dir=base);self.addCleanup(self.temp.cleanup);self.root=Path(self.temp.name)
    def test_pool_packet_preserves_ready_time_not_unsynced_source_time(self):
        raw=self.root/'packets.bin';dest=self.root/'packets.csv'
        raw.write_bytes(mod.PACKET_READY.pack(1000000,1160000,100.,.1,0,1234,5678,11,0,0,b'12345678\0\0\0',150000))
        mod.rows_csv('packets',raw,dest,{'bitrate':400,'packet_ready_time_available':True,'source_time_available':False})
        with dest.open(encoding='utf-8') as f:row=next(csv.DictReader(f))
        self.assertEqual(row['source_ms16_unsynced'],'')
        self.assertEqual(row['decode_delay_us'],'150000');self.assertEqual(row['ready_us'],'1310000')
        self.assertEqual(row['wire_hex'],b'12345678'.hex());self.assertEqual(row['x_cm'],'123.4')
    def test_failed_download_keeps_actual_pretransfer_metadata(self):
        meta={'protocol':'optical_link_v1','device_id':'001122334455','boot_id':1,'session_id':1,'state':'frozen',
              'raw_count':1,'raw_size':16,'bitrate':400}
        with patch.object(mod,'status',return_value=meta),patch.object(mod,'request',side_effect=TimeoutError('test transfer interrupted')):
            with self.assertRaises(TimeoutError):mod.download('http://fake',self.root)
        run=next(p for p in self.root.iterdir() if p.is_dir())
        self.assertEqual(json.loads((run/'capture_metadata.partial.json').read_text()),meta)
        self.assertFalse((run/'metadata.json').exists());self.assertFalse((run/'sha256.json').exists())

    def test_verified_download_marks_progress_complete(self):
        meta={'protocol':'optical_link_v1','device_id':'001122334455','boot_id':1,'session_id':1,'state':'frozen'}
        for part,fmt in mod.FORMATS.items():
            meta[part+'_count']=0;meta[part+'_size']=fmt.size
        with patch.object(mod,'status',return_value=meta):
            run=mod.download('http://fake',self.root)
        mod.verify_archive(run,meta)
        self.assertTrue(json.loads((run/'download_progress.json').read_text())['complete'])
        self.assertEqual(json.loads((run/'capture_metadata.json').read_text()),meta)
        self.assertFalse(list(run.glob('*.partial.json')))

    def test_periodic_rescan_rejects_old_receiver_before_post(self):
        meta={'protocol':'optical_link_v1','auto_select_supported':True}
        with patch.object(mod,'status',return_value=meta),patch.object(mod,'request') as request:
            with self.assertRaisesRegex(ValueError,'poolrx4'):
                mod.control('http://fake','start',auto_select=True,rescan_interval_s=10)
        request.assert_not_called()

    def test_crc8_archive_has_seven_wire_bytes(self):
        raw=self.root/'packets.bin';dest=self.root/'packets.csv'
        raw.write_bytes(mod.PACKET_READY.pack(1000000,1140000,100.,.1,0,9000,5000,31,0,0,b'1234567\0\0\0\0',150000))
        mod.rows_csv('packets',raw,dest,{'bitrate':400,'crc_bits':8,'packet_ready_time_available':True,'source_time_available':False})
        with dest.open(encoding='utf-8') as f:row=next(csv.DictReader(f))
        self.assertEqual(row['wire_hex'],b'1234567'.hex());self.assertEqual(row['ready_us'],'1290000')

    def test_crc8_is_not_silently_sent_to_old_receiver(self):
        with patch.object(mod,'status',return_value={'protocol':'optical_link_v1'}),patch.object(mod,'request') as request:
            with self.assertRaisesRegex(ValueError,'CRC8'):
                mod.control('http://fake','start',bitrate=400,crc_bits=8)
        request.assert_not_called()

    def test_crc_mode_is_read_back(self):
        meta={'protocol':'optical_link_v1','device_id':'001122334455','boot_id':1,'session_id':0,'crc8_supported':True}
        wrong={**meta,'session_id':1,'crc_bits':16}
        with patch.object(mod,'status',return_value=meta),patch.object(mod,'request',return_value=(json.dumps(wrong).encode(),{})):
            with self.assertRaisesRegex(ValueError,'readback'):
                mod.control('http://fake','start',bitrate=400,crc_bits=8)

if __name__=='__main__':unittest.main()
