import unittest
from types import SimpleNamespace
from urllib.parse import parse_qs,urlsplit
import json
import movement_logs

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
