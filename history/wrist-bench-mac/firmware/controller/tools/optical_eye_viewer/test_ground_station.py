"""Offline calibration workflow and device boundary checks; no real hardware."""
import copy
import json
import math
from pathlib import Path
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace

from ground_station import GroundStation, default_draft, local_url, quaternion, rotate
from fusion_calibrate import fit_calibration, synthetic_example
from fusion_observations import load_config


class FakeFusion:
    def __init__(self): self.state={'active':False,'recording':False}; self.config=None
    def snapshot(self): return self.state
    def configure(self,c): self.config=load_config(c,require_calibrated=True)
    def clear_configuration(self): self.config=None


class FakeMonitor:
    def __init__(self):
        self.lock=threading.RLock(); self.fusion=FakeFusion(); self.station_decoder=None; self.codes_cursor=[None,None]
        self.url='http://172.20.10.11'; self.device_id='ac276ed30abc'; self.generation=1
        self.board={'device_id':self.device_id}; self.eyes={'board_boot_id':33}
        self.board_time_anchor=0.; self.board_time_received=time.monotonic()
        self.codes=[{},{}]; self.codes_updated=[time.monotonic()]*2; self.imu={}; self.frames=[]


class GroundStationTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(); self.monitor=FakeMonitor(); self.commands=[]
        self.trial=SimpleNamespace(snapshot=lambda:{'recording':False})
        def transport(url,path,payload=None):
            self.commands.append((url,path,payload))
            if path=='/api/status': return {'device_id':'ac276ed30abc','version':'fixture'}
            if path=='/api/beacons': raise RuntimeError('unsupported')
            return {'accepted':True,'command_id':3}
        self.station=GroundStation(self.monitor,self.trial,root=self.tmp.name,transport=transport)
    def tearDown(self): self.tmp.cleanup()

    def measured_draft(self):
        d=default_draft();d['eyes'][1]['enabled']=False
        d['geometry_confirmed']=True;d['geometry_source']='independently surveyed fixture'
        d['eyes'][0].update(position_m=[.02,0,.01],rpy_deg=[0,0,0])
        for i,b in enumerate(d['beacons'][:2]): b['position_m']=[i,.2,1]
        d['initial'].update(position_m=[0,0,0],rpy_deg=[0,0,0],source='surveyed stationary fixture',confirmed=True)
        d['reference']['description']='independent protractor fixture'
        return d

    def test_default_draft_never_enables_fusion_and_does_not_access_hardware(self):
        s=self.station.snapshot();self.assertFalse(s['ready']);self.assertTrue(s['missing']);self.assertEqual(self.commands,[])
        with self.assertRaises(RuntimeError): self.station.activate()
        self.assertIsNone(self.monitor.fusion.config)

    def test_relative_attitude_thresholds_and_gyro_bias_persist_into_generated_config(self):
        d=self.measured_draft()
        d['fusion_options'].update(minimum_amplitude_mv=1.2,minimum_amplitude_snr=12.,maximum_bearing_residual_deg=18.)
        d['initial']['gyro_bias_rps']=[.001,-.002,.003]
        self.station.save_draft(d)
        cfg,_,_=self.station._build()
        self.assertEqual(cfg['fusion']['attitude_mode'],'imu_relative')
        self.assertAlmostEqual(cfg['fusion']['max_bearing_residual_rad'],math.radians(18.))
        self.assertEqual(cfg['optical']['eyes']['eye0']['gates']['minimum_amplitude_v'],.0012)
        self.assertEqual(cfg['optical']['eyes']['eye0']['gates']['minimum_amplitude_snr'],12.)
        self.assertEqual(cfg['initial_state']['bg_rps'],[.001,-.002,.003])
        saved=json.loads((Path(self.tmp.name)/'workspace.json').read_text(encoding='utf8'))['draft']
        self.assertEqual(saved['fusion_options'],d['fusion_options'])
        self.assertEqual(self.commands,[])

    def test_existing_workspace_gets_options_and_invalid_thresholds_do_not_save(self):
        d=default_draft();d.pop('fusion_options');d['initial'].pop('gyro_bias_rps')
        migrated=self.station.save_draft(d)['draft']
        self.assertEqual(migrated['fusion_options']['attitude_mode'],'imu_relative')
        self.assertEqual(migrated['initial']['gyro_bias_rps'],[0.,0.,0.])
        for key,value in [('minimum_amplitude_mv',float('nan')),('minimum_amplitude_snr',0.),
                          ('maximum_bearing_residual_deg',181.),('attitude_mode','unknown')]:
            candidate=copy.deepcopy(migrated);candidate['fusion_options'][key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):self.station.save_draft(candidate)

    def test_saved_unknown_geometry_stays_unknown_and_decoder_can_work_before_calibration(self):
        s=self.station.save_draft(default_draft());self.assertFalse(s['ready'])
        self.assertEqual(self.monitor.station_decoder['frequencies_hz'],[8,13])
        cfg,_,_=self.station._build();self.assertIsNone(cfg['fusion']['eyes']['eye0']['p_body_m'])
        self.assertEqual(self.commands,[])
        self.assertTrue((Path(self.tmp.name)/'workspace.json').exists())
        self.assertTrue(list((Path(self.tmp.name)/'revisions').glob('*.json')))

    def test_modes_have_distinct_coordinates(self):
        d=self.measured_draft();self.station.save_draft(d)
        cfg,_,_=self.station._build();self.assertIn('p_body_m',cfg['fusion']['eyes']['eye0']);self.assertIn('position_world_m',cfg['fusion']['beacons']['beacon1'])
        d['installation']='moving_beacons';self.station.save_draft(d)
        cfg,missing,_=self.station._build();self.assertIn('p_world_m',cfg['fusion']['eyes']['eye0']);self.assertIn('position_body_m',cfg['fusion']['beacons']['beacon1']);self.assertTrue(missing)

    def test_duplicate_frequency_nonfinite_initial_and_unconfirmed_commands_rejected(self):
        d=default_draft();d['beacons'][1]['frequency_hz']=8
        # Existing beacon control allows common frequencies, but those lamps
        # must never become independently associated localization factors.
        state=self.station.save_draft(d)
        self.assertFalse(state['ready'])
        self.assertTrue(any('同频' in reason for reason in state['missing']))
        with self.assertRaises(RuntimeError): self.station.export('config')
        d=default_draft();d['initial']['rpy_deg'][0]=float('nan')
        with self.assertRaises(ValueError): self.station.save_draft(d)
        with self.assertRaises(ValueError): self.station.board_command({'kind':'imu','action':'calibrate'})
        self.assertEqual(self.commands,[])

    def test_gain_change_archives_then_invalidates_evidence(self):
        self.station.points['eye0']=[{'sample_id':'old'}];self.station.bundles['eye0']={'old':True}
        d=default_draft();d['eyes'][0]['gain_signature']='Rf=220k;Cf=4.7nF'
        self.station.save_draft(d)
        self.assertEqual(self.station.points['eye0'],[]);self.assertNotIn('eye0',self.station.bundles)
        old=json.loads(next((Path(self.tmp.name)/'revisions').glob('*.json')).read_text(encoding='utf-8'))
        self.assertEqual(old['points']['eye0'][0]['sample_id'],'old')

    def test_import_does_not_promote_synthetic_points_or_models(self):
        data={'artifact_type':'optical_ground_station_workspace','draft':self.measured_draft(),
            'points':{'eye0':[{'provenance':'synthetic'}]},'bundles':{'eye0':{'provenance':'synthetic'}}}
        self.station.import_workspace(data)
        self.assertFalse(self.station.draft['geometry_confirmed']);self.assertFalse(self.station.draft['initial']['confirmed'])
        self.assertEqual(self.station.points['eye0'],[]);self.assertEqual(self.station.bundles,{})

    def test_known_world_beacon_maps_to_eye_with_full_rotation(self):
        d=self.measured_draft();d['eyes'][0]['position_m']=[.1,0,0];d['beacons'][0]['position_m']=[.1,0,1]
        self.station.save_draft(d)
        ref=self.station._reference({'reference_method':'world_beacon','eye_id':'eye0','code_id':1,
            'known_body_pose':{'position_m':[0,0,0],'rpy_deg':[0,0,0]}})
        self.assertEqual(ref['source_position_eye_m'],[0,0,1])
        v=rotate(quaternion([0,0,90]),[1,0,0]);self.assertAlmostEqual(v[0],0);self.assertAlmostEqual(v[1],1)

    def test_formal_config_requires_measured_bundle_for_every_enabled_eye(self):
        self.station.save_draft(self.measured_draft())
        bundle=fit_calibration(synthetic_example())
        self.station.bundles['eye0']=bundle
        self.assertFalse(self.station.snapshot()['ready'])
        # A measured reference fixture exercises the same fit without relabeling a bundle.
        data=synthetic_example();data['provenance']='measured';data['reference']['kind']='independent_instrument'
        data['gain_generation']=0;data['gain_signature']=self.station.draft['eyes'][0]['gain_signature']
        data['reference']['description']='test fixture only, never persisted to production'
        self.station.bundles['eye0']=fit_calibration(data)
        self.assertTrue(self.station.snapshot()['ready'])
        self.station.activate();self.assertEqual(self.monitor.fusion.config['fusion']['mode'],'moving_eyes')

    def test_busy_run_blocks_mutation_and_board_command_is_one_shot(self):
        self.monitor.fusion.state['recording']=True
        with self.assertRaises(RuntimeError): self.station.save_draft(default_draft())
        self.monitor.fusion.state['recording']=False
        result=self.station.board_command({'kind':'eye','action':'dark','eye':1,'confirm_setup':True})
        self.assertTrue(result['accepted']['accepted']);self.assertEqual(self.commands[-1][2],{'action':'dark','eye':1})
        with self.assertRaises(ValueError): self.station.board_command({'kind':'servo','action':'move','confirm_setup':True})

    def test_beacon_without_contract_cannot_control(self):
        d=default_draft();d['beacon_device']['url']='172.20.10.12';self.station.save_draft(d)
        s=self.station.probe_beacon();self.assertTrue(s['beacon_device']['connected']);self.assertFalse(s['beacon_device']['control_supported'])
        with self.assertRaises(RuntimeError): self.station.beacon_command({'action':'identify','channel':1})
        self.assertFalse(any(p is not None for _,path,p in self.commands if path=='/api/beacons'))

    def test_unsafe_device_urls_rejected(self):
        for url in ('https://172.20.10.12','http://user:secret@172.20.10.12','http://0.0.0.0','http://8.8.8.8','http://172.20.10.12/api/status'):
            with self.subTest(url=url),self.assertRaises(ValueError): local_url(url)

    def test_confirmed_beacon_command_requires_matching_applied_id(self):
        remote={'protocol':'dumbo_beacons_v1','device_id':'beacon-test','applied_command_id':0}
        commands=[]
        def transport(url,path,payload=None):
            if path=='/api/status': return {'device_id':'beacon-test'}
            if payload is None: return dict(remote)
            commands.append(payload);remote['applied_command_id']=42
            return {'accepted':True,'command_id':42}
        self.station.transport=transport
        d=default_draft();d['beacon_device']['url']='172.20.10.12';self.station.save_draft(d)
        self.station.probe_beacon();self.station.beacon_command({'action':'identify','channel':2})
        self.assertEqual(commands,[{'action':'identify','channel':2,'lease_ms':5000}])
        self.station.beacon_status['checked_at']-=31
        with self.assertRaises(RuntimeError): self.station.beacon_command({'action':'identify','channel':2})

    def test_frequency_plan_and_world_geometry_change_invalidate_dependencies(self):
        d=self.measured_draft();self.station.save_draft(d)
        self.station.points['eye0']=[{'sample_id':'direct','reference_method':'angles'},
            {'sample_id':'world','reference_method':'world_beacon'}]
        d['beacons'][0]['position_m'][0]=.1;self.station.save_draft(d)
        self.assertEqual([x['sample_id'] for x in self.station.points['eye0']],['direct'])
        d['beacons'][0]['frequency_hz']=9;self.station.save_draft(d)
        self.assertEqual(self.station.points['eye0'],[])

    def test_reboot_and_cancel_never_persist_a_direction_point(self):
        self.station.draft=self.measured_draft()
        self.station.capture={'state':'running','collected':0,'rejected':{}}
        cancelled=threading.Event();cancelled.set()
        self.station._capture({'eye_id':'eye0','split':'training','code_id':1},self.station.draft['eyes'][0],
            {'angles_deg':[0,0]},1,self.monitor.device_id,33,0,0,cancelled)
        self.assertEqual(self.station.capture['state'],'cancelled');self.assertEqual(self.station.points['eye0'],[])
        self.station._capture({'eye_id':'eye0','split':'training','code_id':1},self.station.draft['eyes'][0],
            {'angles_deg':[0,0]},1,self.monitor.device_id,999,0,0,threading.Event())
        self.assertEqual(self.station.capture['state'],'error');self.assertEqual(self.station.points['eye0'],[])

    def test_capture_keeps_independent_windows_and_two_eye_global_sequences(self):
        self.station.draft=self.measured_draft();self.station.draft['reference']['description']='offline independent fixture'
        packets=[]
        for i in range(5):
            packets.append({'valid':True,'window_start_us':(i+1)*1000000,'window_end_us':(i+2)*1000000,
                'near_rail_fraction_abcd':[0]*4,'ids':[{'id':1,'present':True,'u':.2,'v':-.1,'u_std':.01,'v_std':.01}]})
            for j in range(2):
                self.monitor.frames.append({'eye':0,'seq':i*4+j*2+1,'t_us':(i+1)*1000000+j*100000+1,
                    'counter_ch':[(i*8+j*4+k)%256 for k in range(4)]})
        class Results:
            def __getitem__(self,index): return packets.pop(0)
        self.monitor.codes=Results()
        self.station.capture={'state':'running','collected':0,'rejected':{}}
        p={'eye_id':'eye0','split':'training','code_id':1,'label':'fixture'}
        self.station._capture(p,self.station.draft['eyes'][0],{'angles_deg':[1,2]},1,
            self.monitor.device_id,33,0,0,threading.Event())
        self.assertEqual(self.station.capture['state'],'completed',self.station.capture)
        point=self.station.points['eye0'][0];self.assertEqual(point['independent_windows'],5)
        self.assertTrue((Path(self.tmp.name)/point['raw_file']).exists())
        self.assertAlmostEqual(point['u'],.2)


if __name__=='__main__': unittest.main()
