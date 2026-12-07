import copy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from installation import InstallationService, hardware, preserve_hardware, validate_eyes, HARDWARE_FIELDS
from parameter_contract import defaults, validate
from parameters import ParameterService
from motion import motion_wire_config
from core import Workspace, Store
from data_paths import prepare_data_root


class InstallationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.calls = []
        config = defaults()
        config.update(channel=[3,2,1,0], direction=[-1,1,-1,1], center_us=[1440,1450,1460,1470,1480])
        self.board = dict(device_id='robot-A', boot_id=7, parameter_revision=9, parameter_schema=1,
                          parameters_saved=True, active=False, pwm_enabled=False, config=config)
        self.imu = dict(device_id='robot-A', boot_id=7, saved=True, angles_deg=[0,0,90])
        self.eyes = dict(device_id='robot-A', boot_id=7, revision=3, saved=True,
                        load_error='ESP_OK', eyes=dict(left_eye=1, rpy_deg=[[0,10,90],[0,-10,-90]],
                                                     position_mm=[[-30,0,0],[30,0,0]]))
        draft = dict(left_eye=0, geometry_confirmed=True, eyes=[dict(position_m=[None]*3,rpy_deg=[None]*3) for _ in range(2)])
        station = SimpleNamespace(draft=draft, busy=lambda: None)
        station.save_draft = lambda d: setattr(station, 'draft', copy.deepcopy(d))
        motion = SimpleNamespace(draft=defaults(), accept=lambda *a: None, snapshot=lambda:copy.deepcopy(self.board))
        motion.save=lambda c:setattr(motion,'draft',validate(c))
        self.app = SimpleNamespace(workspace=Workspace(self.root), source='live', device_id='robot-A',
            require_live=lambda:'fixture', busy=lambda:None, motion=motion,
            server=SimpleNamespace(stop_epoch=0, station=station, monitor=SimpleNamespace(url='fixture')))
        def transport(url, path, body=None, timeout=3):
            self.calls.append((path,copy.deepcopy(body)))
            if path=='/api/parameters':
                if body:
                    if body['action']=='apply':
                        self.board.update(config=copy.deepcopy(body['config']),parameter_revision=self.board['parameter_revision']+1)
                    else:self.board['parameters_saved']=True
                return dict(copy.deepcopy(self.board),accepted=True)
            if path=='/api/imu/mount':return copy.deepcopy(self.imu)
            if path=='/api/installation':
                if body:self.eyes.update(eyes=copy.deepcopy(body['eyes']),revision=self.eyes['revision']+1,saved=True)
                return dict(copy.deepcopy(self.eyes),accepted=True)
            raise AssertionError(path)
        self.app.transport=transport
        self.app.parameters=ParameterService(self.app)
        self.service=InstallationService(self.app)

    def command(self, action, value):
        s=self.service.read()
        return dict(action=action,value=value,**{k:s[k] for k in ('device_id','boot_id','revision')})

    def test_read_migrates_existing_values_without_board_write(self):
        s=self.service.read()
        self.assertEqual(s['imu']['angles_deg'],[0,0,90])
        self.assertEqual(s['motion']['channel'],[3,2,1,0])
        self.assertEqual(self.app.server.station.draft['left_eye'],1)
        self.assertEqual(self.app.server.station.draft['eyes'][0]['position_m'],[-.03,0,0])
        self.assertFalse(any(body for _,body in self.calls))

    def test_motion_presets_and_start_keep_device_hardware(self):
        trial=defaults();trial['frequency_hz']=1.25
        result=motion_wire_config(trial,self.board)
        self.assertEqual(hardware(result),hardware(self.board['config']))
        self.assertEqual(result['frequency_hz'],1.25)
        body=dict(action='save_nvs',draft_revision=self.app.parameters.revision(),
                  device_id='robot-A',boot_id=7,parameter_revision=9,config=trial)
        self.app.parameters.command(body)
        self.assertEqual(self.board['config']['center_us'][4],1480)
        self.assertEqual(self.board['config']['frequency_hz'],1.25)

    def test_save_installation_only_changes_hardware(self):
        value=hardware(self.board['config']);value['center_us'][4]=1600;value['flap_total_deg']=100
        result=self.service.command(self.command('save_motion',value))
        self.assertEqual(result['motion']['center_us'][4],1600)
        self.assertEqual(self.board['config']['frequency_hz'],.5)
        self.assertTrue(result['saved']['motion'])

    def test_eye_save_survives_service_restart_and_swaps_only_labels(self):
        value=copy.deepcopy(self.eyes['eyes']);value['left_eye']=0;value['rpy_deg'][0]=[None,0,180]
        self.service.command(self.command('save_eyes',value))
        restarted=InstallationService(self.app).read()
        self.assertEqual(restarted['eyes'],value)
        self.assertEqual(restarted['motion'],hardware(self.board['config']))

    def test_stale_reboot_and_other_device_rejected(self):
        for field,new in [('boot_id',8),('device_id','robot-B')]:
            body=self.command('save_eyes',self.eyes['eyes'])
            body[field]=new
            with self.assertRaisesRegex(RuntimeError,'改变'):self.service.command(body)
        self.assertFalse(any(body for _,body in self.calls))

    def test_changed_parameters_rejected_before_write(self):
        body=self.command('save_eyes',self.eyes['eyes'])
        self.board['config']['center_us'][0]=1510
        with self.assertRaisesRegex(RuntimeError,'改变'):self.service.command(body)
        self.assertFalse(any(body for _,body in self.calls))

    def test_running_rejected(self):
        body=self.command('save_eyes',self.eyes['eyes']);self.board['active']=True
        with self.assertRaisesRegex(RuntimeError,'停止'):self.service.command(body)
        self.assertFalse(any(body for _,body in self.calls))

    def test_unknown_and_invalid_eye_values_rejected(self):
        for key,value in [('left_eye',True),('left_eye',2),('rpy_deg',[[0,0,float('nan')],[0,0,0]]),('position_mm',[[1,2],[3,4]])]:
            data=copy.deepcopy(self.eyes['eyes']);data[key]=value
            with self.assertRaises(ValueError):validate_eyes(data)

    def test_readback_mismatch_is_not_success(self):
        original=self.app.transport
        def transport(url,path,body=None,timeout=3):
            result=original(url,path,body,timeout)
            if path=='/api/installation' and body:self.eyes['eyes']['left_eye']=1-body['eyes']['left_eye']
            return result
        self.app.transport=transport
        body=self.command('save_eyes',self.eyes['eyes'])
        with self.assertRaisesRegex(RuntimeError,'读回'):self.service.command(body)

    def test_profiles_store_only_trial_fields_and_load_old_full_profiles(self):
        self.app.parameters.command(dict(action='profile',name='trial',config=defaults(),draft_revision=self.app.parameters.revision()))
        saved=self.app.workspace.store.load('parameter_profiles',{})['trial']['config']
        self.assertFalse(set(HARDWARE_FIELDS)&set(saved))
        displayed=self.app.parameters.snapshot()['profiles']['trial']['config']
        self.assertEqual(hardware(displayed),hardware(self.board['config']))

    def test_baseline_is_device_bound_and_never_a_live_readback(self):
        import shutil
        target=self.root/'installation_baselines';target.mkdir()
        shutil.copy2(Path(__file__).parent/'baselines/ac276ed30abc.json',target/'robot.json')
        self.assertIsNone(self.service.snapshot()['baseline']) # robot-A is a different board
        self.app.source='offline';self.app.device_id=''
        offline=self.service.snapshot()
        self.assertEqual(offline['device_id'],'')
        self.assertFalse(offline['saved'])
        self.assertEqual(offline['baseline']['eyes']['left_eye'],1)
        self.assertIsNone(offline['imu'])  # A historical value is not a current device read.
        self.assertEqual(offline['baseline']['imu']['angles_deg'],
                         [-0.16687999665737152, -1.8278499841690063, 90])
        evidence=offline['baseline']['provenance']['imu_sessions']
        self.assertEqual(len(evidence),5)
        self.assertTrue(all(row['device_id']=='ac276ed30abc' for row in evidence))
        self.assertEqual(offline['baseline']['servos'][0]['parameters']['neutral'],2930)
        self.assertNotIn('min_us',offline['baseline']['motion'])
        self.assertFalse(self.calls)
        (target/'robot.json').write_text('{broken')
        with self.assertRaisesRegex(RuntimeError,'原文件已保留'):self.service.snapshot()

    def test_nominal_eye_rotation_maps_optical_axes_without_double_flip(self):
        import sys, math
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'firmware/controller/tools/optical_eye_viewer'))
        from ground_station import quaternion, rotate
        record=json.loads((Path(__file__).parent/'baselines/ac276ed30abc.json').read_text(encoding='utf8'))
        self.assertEqual(record['eyes']['position_mm'],[[None]*3,[None]*3])
        for i,(rpy,yaw,sign) in enumerate(zip(record['eyes']['rpy_deg'],[-22.5,22.5],[1,-1])):
            q=quaternion(rpy);a=math.radians(yaw)
            for actual,expected in zip(rotate(q,[0,0,1]),[math.cos(a),math.sin(a),0]):
                self.assertAlmostEqual(actual,expected)
            # Board vertical axis reverses only for eye1; optical axis stays forward.
            for actual,expected in zip(rotate(q,[0,1,0]),[0,0,sign]):
                self.assertAlmostEqual(actual,expected)


class ConfigurationMigrationTests(unittest.TestCase):
    def test_baseline_seed_survives_release_and_preserves_user_record(self):
        with tempfile.TemporaryDirectory() as td:
            base=Path(td);source=base/'release';(source/'baselines').mkdir(parents=True)
            (source/'baselines/robot.json').write_text('{"source":"shipped"}')
            target=prepare_data_root(source,base/'persistent')
            record=target/'installation_baselines/robot.json'
            self.assertEqual(json.loads(record.read_text())['source'],'shipped')
            record.write_text('{"source":"user"}')
            prepare_data_root(source,target)
            self.assertEqual(json.loads(record.read_text())['source'],'user')

    def test_upgrade_copy_once_and_relocation(self):
        with tempfile.TemporaryDirectory() as td:
            base=Path(td); source=base/'release/地面站';old=source/'data';old.mkdir(parents=True)
            (old/'motion.json').write_text(json.dumps(dict(center_us=[1400]*5)))
            optical=source.parent/'outputs/optical_ground_station_20261024';optical.mkdir(parents=True)
            (optical/'workspace.json').write_text('{"draft":{"left_eye":1}}')
            target=prepare_data_root(source,base/'persistent')
            self.assertEqual(Store(target).load('motion',{})['center_us'],[1400]*5)
            self.assertTrue((target/'optical/workspace.json').exists())
            (old/'motion.json').write_text('{"center_us":[1500]}')
            self.assertEqual(prepare_data_root(base/'new-release/地面站',target),target)
            self.assertEqual(Store(target).load('motion',{})['center_us'],[1400]*5)

    def test_corruption_is_visible_and_not_overwritten(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'motion.json';path.write_text('{broken')
            with self.assertRaisesRegex(RuntimeError,'原文件已保留'):Store(td).load('motion',{})
            self.assertEqual(path.read_text(),'{broken')

    def test_conflict_preserves_both_files(self):
        with tempfile.TemporaryDirectory() as td:
            base=Path(td);source=base/'release';(source/'data').mkdir(parents=True);target=base/'persist';target.mkdir()
            (source/'data/motion.json').write_text('{"x":1}');(target/'motion.json').write_text('{"x":2}')
            with self.assertRaisesRegex(RuntimeError,'冲突'):prepare_data_root(source,target)
            self.assertEqual((target/'motion.json').read_text(),'{"x":2}')


if __name__=='__main__':unittest.main()
