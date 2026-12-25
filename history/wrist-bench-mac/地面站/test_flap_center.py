import copy
import threading
import time
import unittest
from types import SimpleNamespace
from flap_center import FlapCenter, center_from_contacts, position_at_pulse

PARAMS=dict(min_angle=680,neutral=2100,max_angle=3416,min_pulse_us=500,max_pulse_us=2500,inversion=1)


class FlapCenterTests(unittest.TestCase):
    def fixture(self, contact=True):
        a=SimpleNamespace(stop=threading.Event(),server=SimpleNamespace(stop_epoch=1,gcs_control=threading.RLock()))
        self.enabled=False;self.pulse=1500;self.writes=[];self.reason='idle';self.commands=[];self.uptime=1000
        def transport(url,path,payload=None,timeout=1):
            if path=='/api/servo':
                self.commands.append(copy.deepcopy(payload))
                if payload['action']=='stop':self.enabled=False;self.reason='manual'
                else:self.pulse=payload['pulse_us'];self.enabled=True;self.reason='active'
                return {'accepted':True}
            self.uptime+=100
            current=.04
            if self.enabled and contact and (self.pulse<=700 or self.pulse>=2300):
                self.enabled=False;self.reason='servo_probe_contact';current=.4
            return {'device_id':'test','uptime_ms':self.uptime,
                'servo_test':{'enabled':self.enabled,'servo':0,'reason':self.reason},
                'power':{'channels':[{'current_a':current,'valid':True,'age_ms':0,'updated_ms':self.uptime}]*5}}
        a.transport=transport;a.remember_ptk=lambda record:None
        job=FlapCenter(a);job.servo=0;job.url='http://fixture';job.device='test';job.epoch=1
        job.started=time.monotonic();job.uptime=1000;job.parameters=copy.deepcopy(PARAMS);job.pulse=1500;job.threshold=.35
        job.cancel=SimpleNamespace(is_set=lambda:False,wait=lambda seconds:False)
        bridge=SimpleNamespace(io=lambda *args,**kwargs:None,snapshot={'snapshot_id':'before'})
        def write(changes,snapshot):
            self.assertFalse(self.enabled);self.writes.append(changes)
            record={'servo':0,'parameters':{**PARAMS,**changes}}
            return {'snapshot':record}
        bridge.write=write;job.bridge=bridge
        return job,a

    def test_both_contacts_save_only_neutral_then_stop(self):
        job,a=self.fixture();job.run()
        self.assertEqual(job.snapshot()['phase'],'complete')
        self.assertEqual(self.writes,[{'neutral':center_from_contacts(PARAMS,[700,2300])}])
        self.assertFalse(self.enabled)
        for c in self.commands:
            if c['action']!='stop':
                self.assertEqual(c['lease_ms'],2200);self.assertTrue(c['probe'])
                self.assertTrue(500<=c['pulse_us']<=2500)

    def test_no_mechanical_contact_never_writes_or_extends_range(self):
        job,a=self.fixture(False);job.run()
        self.assertEqual(job.snapshot()['phase'],'failed');self.assertEqual(self.writes,[])
        self.assertFalse(self.enabled)
        self.assertIn('未检测到机械限位',job.snapshot()['message'])

    def test_cancellation_prevents_any_motion_or_save(self):
        job,a=self.fixture();a.server.stop_epoch=2;job.run()
        self.assertFalse(self.enabled);self.assertEqual(self.writes,[])
        self.assertTrue(all(c['action']=='stop' for c in self.commands))

    def test_invalid_sensor_aborts(self):
        job,a=self.fixture();original=a.transport
        def broken(*args,**kwargs):
            d=original(*args,**kwargs)
            if 'power' in d:d['power']['channels'][0]['valid']=False
            return d
        a.transport=broken;job.run()
        self.assertEqual(job.snapshot()['phase'],'failed');self.assertEqual(self.writes,[])
        self.assertFalse(self.enabled)

    def test_inverse_mapping_respects_inversion_and_asymmetric_neutral(self):
        self.assertEqual(position_at_pulse(PARAMS,500),3416)
        self.assertEqual(position_at_pulse(PARAMS,1500),2100)
        self.assertEqual(position_at_pulse(PARAMS,2500),680)
        self.assertEqual(position_at_pulse({**PARAMS,'inversion':0},500),680)
        with self.assertRaises(RuntimeError):center_from_contacts(PARAMS,[1400,1450])


if __name__=='__main__':unittest.main()
