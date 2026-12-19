import copy
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from core import Workspace
from parameter_contract import defaults,validate
from parameters import ParameterService

class ParameterTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.calls=[]
        self.current=dict(device_id='test',boot_id=1,parameter_revision=1,parameter_schema=1,config=defaults(),parameters_saved=False,active=False,pwm_enabled=False)
        motion=SimpleNamespace(draft=defaults(),accept=lambda *a:None,snapshot=lambda:copy.deepcopy(self.current))
        motion.save=lambda c:setattr(motion,'draft',validate(c))
        self.app=SimpleNamespace(motion=motion,workspace=Workspace(Path(self.tmp.name)),require_live=lambda:'fixture',device_id='test',server=SimpleNamespace(stop_epoch=0,monitor=SimpleNamespace(url='fixture')))
        def transport(url,path,body=None,timeout=3):
            self.calls.append(copy.deepcopy(body))
            if body:
                if body['action']=='apply':self.current.update(config=copy.deepcopy(body['config']),parameter_revision=self.current['parameter_revision']+1)
                else:self.current['parameters_saved']=True
            return {**copy.deepcopy(self.current),'accepted':True}
        self.app.transport=transport;self.service=ParameterService(self.app)
    def tearDown(self):self.tmp.cleanup()
    def body(self,action,**kwargs):return dict(action=action,draft_revision=self.service.revision(),device_id='test',boot_id=1,parameter_revision=self.current['parameter_revision'],**kwargs)
    def test_probe_parameters_are_temporary(self):
        for trial in (5,6,7):
            for stage in ('waiting_placement','running','centering'):
                self.current.update(pool_trial_id=trial,pool_trial_state=stage)
                for action in ('load_board','save_nvs','apply','save','save_hardware'):
                    with self.assertRaisesRegex(RuntimeError,'临时参数'):
                        self.service.command(self.body(action,config=defaults()))
        self.assertTrue(all(not item for item in self.calls))
        self.current['pool_trial_state']='complete'
        self.assertEqual(self.service.command(self.body('load_board'))['draft'],validate(defaults()))

    def test_load_legacy_board_only_defaults_missing_new_fields(self):
        self.current['config'].pop('pwm_half_span_us');self.current['config'].pop('flap_total_deg')
        self.current['config']['amplitude_us']=42
        result=self.service.command(self.body('load_board'))
        self.assertEqual(result['draft']['amplitude_us'],42)
        self.assertEqual(result['draft']['pwm_half_span_us'],[1000]*4)
        self.assertNotIn('flap_total_deg',result['board']['config'])
        self.assertFalse(any(self.calls))
        for action in ('apply','save'):
            with self.assertRaisesRegex(RuntimeError,'0.8.3-n8r8'):
                self.service.command(self.body(action,config=defaults()))
        self.assertFalse(any(self.calls))

    def test_legacy_recovery_fields_are_local_only(self):
        self.current['yaw_controller_id']='heading-cycle-20261218'
        keys=('unified_yaw_recovery','unified_cruise_refine','unified_yaw_recheck')
        for key in keys:self.current['config'].pop(key)
        draft=self.service.command(self.body('load_board'))['draft']
        self.assertEqual(draft,defaults())
        draft['amplitude_us']=355
        result=self.service.command(self.body('apply',config=draft))
        self.assertEqual(result['draft'],draft)
        self.assertTrue(all(key not in self.current['config'] for key in keys))
        self.calls.clear()
        draft.update(controller_id=3,stabilize=True,depth_hold=True,unified_bench_frame=True,
                     unified_heading_gate=True,unified_yaw_response_dps=-12,
                     unified_yaw_disable_dw=True,unified_yaw_recovery=True)
        with self.assertRaisesRegex(RuntimeError,'1.2.9'):
            self.service.command(self.body('apply',config=draft))
        self.assertFalse(any(self.calls))

    def test_recheck_never_transfers_to_drafts_profiles_or_nvs(self):
        config=self.current['config']
        config.update(controller_id=3,stabilize=True,depth_hold=True,autonomous=True,
                      unified_yaw_disable_dw=True,unified_bench_frame=True,unified_depth_kp=.8,
                      unified_heading_gate=True,unified_yaw_response_dps=12,
                      unified_yaw_recovery=True,unified_yaw_recheck=True)
        self.assertFalse(self.service.command(self.body('load_board'))['draft']['unified_yaw_recheck'])
        for action in ('draft','profile'):
            with self.assertRaisesRegex(ValueError,'单次确认'):
                self.service.command(self.body(action,config=config,name='old'))
        for action in ('apply','save_nvs','save','save_hardware'):
            with self.assertRaisesRegex(RuntimeError,'主动复核'):
                self.service.command(self.body(action,config=defaults()))
        self.assertFalse(any(self.calls))
        self.app.workspace.store.save('parameter_profiles',dict(old=dict(config=config)))
        self.assertFalse(self.service.snapshot()['profiles']['old']['config']['unified_yaw_recheck'])

    def test_apply_readback_and_no_motion_start(self):
        c=defaults();c['amplitude_us']=350;c['phase_deg'][1]=15
        result=self.service.command(self.body('apply',config=c))
        self.assertEqual(result['draft'],c);self.assertEqual([x['action'] for x in self.calls if x],['apply'])
        self.assertIsNone(self.calls[-1]);self.assertFalse(self.current['pwm_enabled'])
    def test_stale_revision_and_boot_rejected_without_writes(self):
        for key in ('boot_id','parameter_revision','draft_revision','device_id'):
            body=self.body('apply',config=defaults());body[key]='wrong'
            with self.assertRaises(RuntimeError):self.service.command(body)
        self.assertFalse(any(self.calls))
    def test_readback_mismatch_not_committed(self):
        original=self.app.transport
        def transport(*args,**kwargs):
            r=original(*args,**kwargs)
            if len(args)>2 and args[2]:self.current['config']['amplitude_us']+=1
            return r
        self.app.transport=transport;c=defaults();c['amplitude_us']=200
        with self.assertRaisesRegex(RuntimeError,'读回'):self.service.command(self.body('apply',config=c))
        self.assertEqual(self.app.motion.draft['amplitude_us'],20)
    def test_save_running_rejected(self):
        self.current['active']=True
        with self.assertRaises(RuntimeError):self.service.command(self.body('save'))
        self.assertFalse(any(self.calls))

    def test_save_nvs_legacy_applies_then_saves_with_readback(self):
        config=defaults();config['amplitude_us']=123
        result=self.service.command(self.body('save_nvs',config=config))
        self.assertEqual([x['action'] for x in self.calls if x],['apply','save'])
        self.assertTrue(result['board']['parameters_saved'])
        self.assertEqual(result['board']['config']['amplitude_us'],123)

    def test_save_nvs_new_sends_one_atomic_apply(self):
        self.app.board_session=SimpleNamespace(mode='new')
        original=self.app.transport
        def transport(url,path,body=None,timeout=3):
            result=original(url,path,body,timeout)
            if body and body.get('save_nvs'):
                self.current['parameters_saved']=True
            return result
        self.app.transport=transport
        config=defaults();config['amplitude_us']=123
        result=self.service.command(self.body('save_nvs',config=config))
        writes=[x for x in self.calls if x]
        self.assertEqual(len(writes),1);self.assertTrue(writes[0]['save_nvs'])
        self.assertTrue(result['board']['parameters_saved'])
    def test_profiles_are_local_and_validation_is_atomic(self):
        self.service.command(self.body('profile',name='A组',config=defaults()))
        self.assertFalse(self.calls)
        self.assertIn('A组',self.service.snapshot()['profiles'])
        c=defaults();c['min_us'][0]=1600
        with self.assertRaises(ValueError):self.service.command(self.body('draft',config=c))
        self.assertEqual(self.app.motion.draft,defaults())
    def test_schema_rejects_nan_unknown_and_wrong_array(self):
        for k,v in [('rate_i',[0,float('nan'),0]),('controller_id',4),('min_us',[0]),('direction',[1,0,1,1]),('unknown',1)]:
            c=defaults();c[k]=v
            with self.assertRaises(ValueError):validate(c)
