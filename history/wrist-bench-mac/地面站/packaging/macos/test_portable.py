"""Relocation checks: no physical devices are used."""
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

HERE=Path(__file__).resolve().parent
STATION=HERE.parents[1]
sys.path.insert(0,str(STATION))
import app
from engineering import EngineeringLibrary

class PortablePaths(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(prefix='portable-中文-')
        self.root=Path(self.temp.name)
        self.library=EngineeringLibrary(self.root,self.root/'cache')
        self.folder=self.library.folder('layout')
        self.trace=self.folder/'strict_fov_v1'/'case.npz'
        self.trace.parent.mkdir(parents=True)
        self.trace.write_bytes(b'archive-fixture')
    def tearDown(self):self.temp.cleanup()
    def test_relocated_windows_trace_and_directory_boundaries(self):
        legacy=r'C:\Users\old\项目\outputs\optical_pool_layout_search_20261029\strict_fov_v1\case.npz'
        self.assertEqual(self.library._trace_path('layout',legacy),self.trace.resolve())
        self.assertEqual(self.library._trace_path('layout',str(self.trace)),self.trace.resolve())
        for invalid in (r'C:\other\case.npz',
                r'C:\outputs\optical_pool_recovery_20261029\case.npz',
                r'C:\outputs\optical_pool_layout_search_20261029\..\case.npz',
                r'C:\outputs\optical_pool_layout_search_20261029\strict_fov_v1\missing.npz'):
            with self.subTest(path=invalid),self.assertRaises(ValueError):
                self.library._trace_path('layout',invalid)
    def test_recording_output_follows_explicit_data_directory(self):
        server=app.create_server(0,self.root/'workspace with spaces')
        try:
            self.assertEqual(server.trial._output_root,(self.root/'workspace with spaces/optical_trials').resolve())
            calls=[]
            server.app.transport=lambda *a,**k:calls.append((a,k))
            self.assertEqual(server.app.source,'offline')
            server.app.state()
            self.assertEqual(calls,[])
        finally:
            server.app.stop.set();server.app.retire_monitor();server.server_close()

if __name__=='__main__':unittest.main()
