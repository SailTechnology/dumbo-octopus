"""Ground-station/beacon transaction tests with an offline stateful device."""
import copy
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace

from ground_station import GroundStation, default_draft
from test_ground_station import FakeMonitor


class BeaconFixture:
    def __init__(self):
        self.device_id='beacon-fixture'
        self.posts=[]
        self.cap={'device_id':self.device_id,'protocol':'dumbo_beacons_v1',
            'applied_command_id':0,'active':False,'running':False,'identifying':False,
            'mode':'off','timing_fault':False,'last_stop':'boot',
            'limits':{'run_max_lease_ms':3600000},
            'channels':[{'channel':i,'configured_enabled':i==10,
                'configured_frequency_hz':29,'configured_duty':.5} for i in range(1,11)]}
        self.configure_entered=None
        self.configure_release=None
        self.bad_config_ack=False

    def __call__(self,url,path,payload=None):
        if path=='/api/status':
            return {'device_id':self.device_id,'project':'dumbo_beacon','version':'1.0.1-n8r8',
                'boot_confirmed':True,'timer_healthy':True,'ota_busy':False}
        if payload is None: return copy.deepcopy(self.cap)
        self.posts.append(copy.deepcopy(payload))
        self.cap['applied_command_id']+=1
        action=payload['action']
        if action=='configure':
            if self.configure_entered:
                self.configure_entered.set()
                if not self.configure_release.wait(3): raise RuntimeError('Fixture gate timed out')
            self.cap['channels']=[{'channel':c['channel'],'configured_enabled':c['enabled'],
                'configured_frequency_hz':c['frequency_hz'],'configured_duty':c['duty']} for c in payload['channels']]
        elif action=='start':
            self.cap.update(active=True,running=True,identifying=False,mode='modulation',
                lease_remaining_ms=payload['lease_ms'],phase_start_us=999999999999)
        elif action=='identify': self.cap.update(active=True,identifying=True,mode='identify')
        elif action=='off': self.cap.update(active=False,running=False,identifying=False,mode='off',last_stop='off_command')
        ack={'accepted':True,'device_id':self.device_id,'command_id':self.cap['applied_command_id']}
        if action=='configure' and self.bad_config_ack: ack['command_id']+=1
        return ack


class BeaconLinkTests(unittest.TestCase):
    def setUp(self):
        self.folder=tempfile.TemporaryDirectory(); self.addCleanup(self.folder.cleanup)
        self.device=BeaconFixture(); self.monitor=FakeMonitor()
        self.trial=SimpleNamespace(recording=False)
        self.trial.snapshot=lambda:{'recording':self.trial.recording}
        self.station=GroundStation(self.monitor,self.trial,root=self.folder.name,transport=self.device)
        d=default_draft();d['beacon_device']={'url':'http://172.20.10.13','device_id':self.device.device_id}
        self.station.save_draft(d);self.station.probe_beacon()

    def run_beacon(self):
        return self.station.beacon_command({'action':'run','confirm_setup':True,'duty_percent':10,'lease_ms':10000})

    def test_run_disables_unlisted_channels_and_matches_receiver_without_clock_mixing(self):
        s=self.run_beacon()
        self.assertEqual([p['action'] for p in self.device.posts],['off','configure','start'])
        table=self.device.posts[1]['channels']
        self.assertEqual([(c['channel'],c['frequency_hz']) for c in table if c['enabled']],[(1,8),(2,13)])
        self.assertFalse(table[9]['enabled'])
        self.assertTrue(s['beacon_device']['plan_matches'])
        self.assertEqual(self.monitor.station_decoder['frequencies_hz'],[8,13])
        self.assertTrue(self.monitor.station_decoder['beacon_active'])
        self.assertFalse(self.monitor.station_decoder['active'])
        self.assertNotIn('phase_start_us',self.monitor.station_decoder)

    def test_duplicate_outputs_or_out_of_range_plan_never_posts(self):
        self.station.draft['beacons'][1]['channel']=1
        with self.assertRaises(ValueError): self.run_beacon()
        self.station.draft['beacons'][1]['channel']=2
        self.station.draft['beacons'][0]['frequency_hz']=101
        with self.assertRaises(ValueError): self.run_beacon()
        self.assertEqual(self.device.posts,[])

    def test_unconfirmed_or_invalid_duty_and_lease_never_posts(self):
        for change in ({'confirm_setup':False},{'duty_percent':51},{'lease_ms':0},{'lease_ms':True}):
            payload={'action':'run','confirm_setup':True,'duty_percent':10,'lease_ms':10000,**change}
            with self.subTest(change=change), self.assertRaises(ValueError): self.station.beacon_command(payload)
        self.assertEqual(self.device.posts,[])

    def test_bad_config_ack_never_starts_or_retries_configuration(self):
        self.device.bad_config_ack=True
        with self.assertRaises(RuntimeError): self.run_beacon()
        actions=[p['action'] for p in self.device.posts]
        self.assertEqual(actions.count('configure'),1)
        self.assertNotIn('start',actions)
        self.assertEqual(actions[-1],'off')

    def test_off_remains_available_during_recording_capture_and_stale_probe(self):
        self.trial.recording=True; self.monitor.fusion.state['active']=True
        self.station.capture['state']='running';self.station.beacon_status['checked_at']-=100
        s=self.station.beacon_command({'action':'off'})
        self.assertFalse(s['beacon_device']['capabilities']['active'])
        self.assertTrue(self.station.capture_cancel.is_set())

    def test_off_cancels_a_start_waiting_for_configuration(self):
        entered=threading.Event(); release=threading.Event()
        self.device.configure_entered=entered;self.device.configure_release=release
        failures=[]
        def run():
            try: self.run_beacon()
            except RuntimeError as error: failures.append(str(error))
        worker=threading.Thread(target=run);worker.start()
        self.assertTrue(entered.wait(2))
        stopper=threading.Thread(target=lambda:self.station.beacon_command({'action':'off'}));stopper.start()
        deadline=time.monotonic()+1
        while self.station.beacon_generation==0 and time.monotonic()<deadline: time.sleep(.005)
        self.assertGreater(self.station.beacon_generation,0)
        release.set();worker.join(3);stopper.join(3)
        self.assertFalse(worker.is_alive() or stopper.is_alive())
        self.assertTrue(failures)
        self.assertNotIn('start',[p['action'] for p in self.device.posts])
        self.assertFalse(self.device.cap['active'])

    def test_poll_and_reload_never_send_a_command(self):
        self.station.refresh_beacon();self.station.snapshot()
        self.assertEqual(self.device.posts,[])
        self.device.device_id='different-device'
        s=self.station.refresh_beacon()
        self.assertFalse(s['beacon_device']['connected'])
        self.assertEqual(self.device.posts,[])
        self.assertEqual(s['draft']['beacon_device']['device_id'],'beacon-fixture')

    def test_lease_stop_updates_receiver_epoch_without_restarting_outputs(self):
        self.run_beacon();before=self.monitor.station_decoder['command_id']
        self.device.cap.update(active=False,running=False,mode='off',last_stop='lease_expired')
        self.station.refresh_beacon()
        self.assertFalse(self.monitor.station_decoder['beacon_active'])
        self.assertNotEqual(before,self.monitor.station_decoder['command_id'])
        self.assertEqual([p['action'] for p in self.device.posts],['off','configure','start'])

    def test_saving_a_different_frequency_while_running_is_rejected(self):
        self.run_beacon();d=copy.deepcopy(self.station.draft);d['beacons'][0]['frequency_hz']=9
        with self.assertRaises(RuntimeError): self.station.save_draft(d)
        self.assertEqual(self.station.draft['beacons'][0]['frequency_hz'],8)

    def test_one_connect_identifies_both_endpoints_in_parallel_without_lamp_posts(self):
        gate=threading.Barrier(2)
        def transport(url,path,payload=None):
            if path=='/api/status': gate.wait(timeout=2)
            if url.endswith('.11'): return {'device_id':self.monitor.device_id,'version':'board-fixture'}
            return self.device(url,path,payload)
        self.station.transport=transport
        before=copy.deepcopy(self.station.draft['beacons'])
        result=self.station.connect_devices({'board_url':'172.20.10.11','beacon_url':'172.20.10.13',
            'beacon_device_id':self.device.device_id})
        self.assertTrue(result['connections']['both_connected'])
        self.assertEqual(self.device.posts,[])
        self.assertEqual(self.station.draft['beacons'],before)

    def test_one_failed_connection_does_not_hide_the_other_success(self):
        def transport(url,path,payload=None):
            if url.endswith('.11'): raise TimeoutError('Board unavailable')
            return self.device(url,path,payload)
        self.station.transport=transport
        result=self.station.connect_devices({'board_url':'172.20.10.11','beacon_url':'172.20.10.13',
            'beacon_device_id':self.device.device_id})
        self.assertFalse(result['connections']['both_connected'])
        self.assertFalse(result['connections']['board']['connected'])
        self.assertTrue(result['connections']['beacon']['connected'])
        self.assertEqual(self.device.posts,[])

    def test_two_devices_cannot_be_registered_to_the_same_address(self):
        with self.assertRaises(ValueError):
            self.station.connect_devices({'board_url':'172.20.10.13','beacon_url':'172.20.10.13'})
        self.assertEqual(self.device.posts,[])


if __name__=='__main__': unittest.main()
