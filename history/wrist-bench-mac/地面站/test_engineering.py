"""Evidence adapter, paired trace, and workspace context integration checks."""
import copy
import io
import json
from pathlib import Path
import tempfile
import unittest
import zipfile

import numpy as np

import app
from core import offline_state
from engineering import EngineeringLibrary, CAMPAIGNS


class EngineeringTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.library = EngineeringLibrary(self.root, self.root/'data')
        self.folder = self.library.folder('surface')
        self.folder.mkdir(parents=True)
        self.records = {}
        for method, error, filename in [('original', .1, 'heldout_results.json'),
                                       ('mixture', 3., 'heldout_results.json'),
                                       ('direct_quad', .6, 'control_results.json'),
                                       ('physical_model', .15, 'physical_model_results.json')]:
            trace = np.zeros((960,15))
            trace[:,0] = np.arange(1,961)/20
            trace[:,1] = np.sin(trace[:,0]/8)
            trace[:,4] = trace[:,1]+error
            trace[:,7] = error
            trace[100:200,14] = 1
            path = self.folder/(method+'.npz')
            np.savez_compressed(path,trace=trace,error_200Hz=np.full(9600,error))
            record = {'layout':'original','route':'ellipse','water':'moderate','seed':173,'estimator':method,
                'rmse_m':error,'max_error_m':error,'passed':error<=.2,
                'trace_path':str(path),'config':{'beacons':{'1':{'position_world_m':[1,1,.5]}}}}
            self.records.setdefault(filename,[]).append(record)
        for name,rows in self.records.items():
            (self.folder/name).write_text(json.dumps(rows),encoding='utf-8')

    def tearDown(self):
        self.tmp.cleanup()

    def test_pairing_and_numeric_scores_preserve_failed_runs(self):
        campaign = self.library.campaign('surface')
        self.assertEqual(len(campaign['rows']),4)
        self.assertEqual(sum(r['passed'] for r in campaign['rows']),2)
        selected = campaign['rows'][0]
        paired = self.library.traces('surface',selected['id'])
        self.assertEqual(len(paired['runs']),4)
        for row,run in zip(paired['rows'],paired['runs']):
            self.assertEqual(len(run['frames']),960)
            self.assertEqual(run['score']['samples'],9600)
            self.assertAlmostEqual(run['score']['rmse_m'],row['rmse_m'])
            self.assertAlmostEqual(run['score']['max_error_m'],row['max_error_m'])
        failed = next(r for r in paired['runs'] if r['score']['max_error_m']==3.)
        self.assertEqual(failed['frames'][100]['error_m'],3.)
        self.assertTrue(failed['frames'][100]['prediction_only'])

    def test_changed_seed_does_not_enter_same_condition_comparison(self):
        data=self.records['control_results.json'];data[0]['seed']=179
        (self.folder/'control_results.json').write_text(json.dumps(data),encoding='utf-8')
        campaign=self.library.campaign('surface')
        paired=self.library.traces('surface',campaign['rows'][0]['id'])
        self.assertEqual(len(paired['runs']),3)
        self.assertTrue(all(row['seed']==173 for row in paired['rows']))

    def test_inconsistent_pass_marker_is_rejected(self):
        data=self.records['control_results.json'];data[0]['passed']=True
        (self.folder/'control_results.json').write_text(json.dumps(data),encoding='utf-8')
        with self.assertRaisesRegex(ValueError,'达标判定'):
            self.library.campaign('surface')

    def test_artifact_and_trace_cannot_escape_registered_folder(self):
        (self.root/'secret.json').write_text('{}')
        for name in ('../secret.json','..\\secret.json','/secret.json'):
            with self.assertRaises(ValueError):self.library.artifact('surface',name)
        data=self.records['control_results.json'];data[0]['trace_path']=str(self.root/'secret.npz')
        (self.folder/'control_results.json').write_text(json.dumps(data),encoding='utf-8')
        campaign=self.library.campaign('surface')
        with self.assertRaisesRegex(ValueError,'来源不符'):
            self.library.traces('surface',campaign['rows'][0]['id'])

    def test_trace_change_invalidates_cache(self):
        row=self.library.campaign('surface')['rows'][0]
        first=self.library.traces('surface',row['id'])
        path=self.folder/'original.npz'
        with np.load(path,allow_pickle=False) as z:trace=z['trace'].copy();errors=z['error_200Hz'].copy()
        trace[1,4]+=1;trace[1,1]+=1
        np.savez_compressed(path,trace=trace,error_200Hz=errors)
        second=self.library.traces('surface',row['id'])
        self.assertNotEqual(first['sources'][0]['sha256'],second['sources'][0]['sha256'])
        self.assertNotEqual(first['runs'][0]['frames'][1]['estimate'],second['runs'][0]['frames'][1]['estimate'])

    def test_report_links_resolve_inside_registered_evidence(self):
        target=self.library.folder('recovery');target.mkdir(parents=True)
        (target/'report.html').write_text('<h1>report</h1>',encoding='utf-8')
        path=self.folder/'report.html'
        path.write_text('<a href="../optical_pool_recovery_20261029/report.html">报告</a><a href="../../secret.json">outside</a>',encoding='utf-8')
        html=self.library.artifact_content('surface',path).decode()
        self.assertIn('/gcs/api/engineering/artifact/recovery/report.html',html)
        self.assertNotIn('/gcs/api/engineering/artifact/surface/../../secret.json',html)


class WorkspaceIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.server=app.create_server(0,Path(self.tmp.name));self.a=self.server.app
        self.calls=[]
        def forbidden(*args,**kwargs):
            self.calls.append(args);raise AssertionError('read-only integration touched hardware')
        self.a.transport=forbidden

    def tearDown(self):
        self.a.workspace.record_stop();self.a.stop.set();self.a.retire_monitor();self.server.server_close();self.tmp.cleanup()

    def test_record_context_is_frozen_and_loaded_as_replay_metadata(self):
        original=self.a.workspace.mission['name']
        context=self.a.experiment_context();self.a.workspace.record_start('offline',context)
        context['mission']['name']='modified';self.a.workspace.mission['name']='changed later'
        self.a.workspace.record_sample(offline_state());saved=self.a.workspace.record_stop()
        self.a.workspace.load_replay(self.a.workspace.record_path(saved['name']).read_text(encoding='utf-8'))
        self.assertEqual(self.a.workspace.replay_state()['replay']['context']['name'],original)
        self.assertIn('calibration_draft',self.a.workspace.replay_context)
        self.assertEqual(self.calls,[])

    def test_feature_registry_and_export_use_no_device_transport(self):
        summary=self.a.workbench();self.assertIn('engineering',[f['page'] for f in summary['features']])
        with zipfile.ZipFile(io.BytesIO(self.a.export_workspace())) as archive:
            context=json.loads(archive.read('context.json'))
            self.assertEqual(context['data_source'],'offline')
            self.assertEqual(context['beacons'][0]['position_m'],[None]*3)
            self.assertEqual(json.loads(archive.read('calibration.json'))['artifact_type'],'optical_ground_station_workspace')
        self.assertEqual(self.calls,[])


if __name__=='__main__':unittest.main()
