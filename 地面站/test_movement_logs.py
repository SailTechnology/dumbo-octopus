import unittest
from types import SimpleNamespace
from urllib.parse import parse_qs,urlsplit
import json
import os
import subprocess
import tempfile
from pathlib import Path
from zlib import crc32
import movement_logs
import movement_wire

class LogTests(unittest.TestCase):
    def app(self,reset=False,gap=False):
        calls=[]
        def transport(url,path,body=None,timeout=3):
            calls.append((path,body))
            q=parse_qs(urlsplit(path).query);after=int(q.get('after',[0])[0]);kind=q.get('kind',['events'])[0]
            if body:return dict(accepted=True)
            return dict(device_id='test',boot_id=2 if reset and after else 1,storage='psram_volatile',clock_synced=True,utc_offset_ms=100000,
                        rows=[dict(seq=after+1,uptime_ms=after*200,utc_ms=999)],next=after+1,end=2,more=after==0,gap=gap,kind=kind)
        return SimpleNamespace(source='live',device_id='test',server=SimpleNamespace(monitor=SimpleNamespace(url='fixture')),transport=transport),calls
    def test_export_paginates_and_uses_one_clock_anchor(self):
        app,calls=self.app();rows=[json.loads(line) for line in movement_logs.export(app).splitlines()]
        self.assertEqual(len(rows),5);self.assertEqual([r['type'] for r in rows[1:]],['event','event','sample','sample'])
        self.assertTrue(all(r['utc_ms']==r['uptime_ms']+100000 for r in rows[1:]));self.assertFalse(any(body for _,body in calls))
    def test_reset_and_overwrite_abort_export(self):
        for args in (dict(reset=True),dict(gap=True)):
            app,_=self.app(**args)
            with self.assertRaises(RuntimeError):movement_logs.export(app)
    def test_offline_never_reads_hardware(self):
        app,calls=self.app();app.source='offline'
        with self.assertRaises(RuntimeError):movement_logs.fetch(app)
        self.assertFalse(calls)
    def test_sync_is_identity_bound(self):
        app,calls=self.app();movement_logs.sync_clock(app)
        payload=[body for _,body in calls if body][0]
        self.assertEqual((payload['device_id'],payload['boot_id']),('test',1));self.assertGreater(payload['utc_ms'],1577836800000)

    def test_binary_page_rejects_truncation_crc_gap_and_misnumbered_samples(self):
        row=bytearray(movement_wire._ROW.size)
        row[0]=1
        valid=f'DML1,test,1,1,1,1,0,0,1,{crc32(row):08x}'
        self.assertEqual(movement_wire.decode_page(row,valid)['rows'][0]['seq'],1)
        for body,meta in [(row[:-1],valid),(row,valid[:-8]+'00000000'),
                          (row,valid.replace('1,1,1,1,0,0,1,','1,1,2,2,0,0,1,')),
                          (row,valid.replace(',0,0,1,',',0,1,1,')),(row,valid.replace('DML1','DML2'))]:
            with self.assertRaises((RuntimeError,ValueError)):
                movement_wire.decode_page(body,meta)

    def test_growth_reuses_partial_tail_and_rechecks_new_snapshot(self):
        calls=[]
        progress=[]
        app,_=self.app()
        stop=37
        def transport(url,path,timeout):
            q=parse_qs(urlsplit(path).query)
            if q['kind']==['events']:
                return dict(device_id='test',boot_id=8,storage='psram_volatile',clock_synced=False,
                            rows=[],next=0,end=0,more=False,sample_format='DML1',
                            sample_first=1,sample_end=stop)
            after=int(q['after'][0])
            self.assertEqual(int(q['end'][0]),stop)
            calls.append(after)
            cursor=min(stop,after+100)
            raw=b''.join(i.to_bytes(8,'little')+bytes(movement_wire._ROW.size-8)
                         for i in range(after+1,cursor+1))
            return movement_wire.decode_page(raw,
                f'DML1,test,8,1,{stop},{cursor},0,0,{cursor-after},{crc32(raw):08x}')
        transport.movement_binary=True
        app.transport=transport
        with tempfile.TemporaryDirectory() as tmp:
            movement_logs.export(app,cache_dir=tmp)
            self.assertEqual(calls,[0])
            calls.clear()
            stop=154
            data=movement_logs.export(app,cache_dir=tmp,progress=lambda *p:progress.append(p))
            self.assertEqual(calls,[37,137])
            self.assertEqual(progress[-1],(154,154,37,True))
            self.assertEqual([r['seq'] for r in map(json.loads,data.splitlines()) if r['type']=='sample'],
                             list(range(1,155)))
            calls.clear()
            self.assertEqual(movement_logs.export(app,cache_dir=tmp),data)
            self.assertEqual(calls,[])

    @unittest.skipUnless(os.environ.get('R66_LOG_HARNESS'),'host logger required')
    def test_binary_export_recovers_cache_and_preserves_the_original_sensor_samples(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw=subprocess.check_output([os.environ['R66_LOG_HARNESS'],'W2','page.bin'],cwd=tmp)
            header,*pages=map(json.loads,raw.splitlines())
            events={};samples=[]
            for page in pages:
                if 'action' in page['rows'][0]:events[page['rows'][0]['seq']-1]=page
                else:samples.extend(page['rows'])
            wire={}
            with (Path(tmp)/'page.bin').open('rb') as f:
                while line:=f.readline():
                    size,meta=line.decode().split()
                    wire[len(wire)*100]=(f.read(int(size)),meta)
            calls=[]
            def transport(url,path,timeout):
                q=parse_qs(urlsplit(path).query)
                after=int(q['after'][0])
                if q['kind']==['events']:return header if q['limit']==['1'] else events[after]
                self.assertEqual(q['format'],['DML1'])
                calls.append(after)
                return movement_wire.decode_page(*wire[after])
            transport.movement_binary=True
            app,_=self.app()
            app.transport=transport
            buf=movement_logs.export(app,cache_dir=tmp)
            self.assertEqual(calls,list(wire))
            rows=[r for r in map(json.loads,buf.splitlines()) if r['type']=='sample']
            self.assertEqual(len(rows),len(samples))
            self.assertTrue(any(r['imu_calibrated'] and r['imu_sensor_time_us'] for r in rows))
            for r,s in zip(rows,samples):
                self.assertEqual(set(r)-{'type'},set(s))
                for k in ('imu_sensor_time_us','seq','control_ticks','pwm_us','imu_sample','flags'):
                    self.assertEqual(r[k],s[k])
                for k in ('raw_accel_mps2','accel_mps2','linear_accel_world_mps2','attitude_quaternion_wxyz'):
                    for a,b in zip(r[k],s[k]):
                        if b is None:self.assertIsNone(a)
                        else:self.assertAlmostEqual(a,b,12)
                self.assertNotEqual(r['linear_accel_world_mps2'][0],999)
            calls.clear()
            self.assertEqual(movement_logs.export(app,cache_dir=tmp),buf)
            self.assertEqual(calls,[])
            (Path(tmp)/'test-123'/'101.dml1').write_bytes(b'fault')
            self.assertEqual(movement_logs.export(app,cache_dir=tmp),buf)
            self.assertEqual(calls,[100])
