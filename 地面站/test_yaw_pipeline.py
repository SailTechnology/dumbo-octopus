"""Offline integration: host test_movement_log executable -> JSONL export -> JS."""
import json
import os
from pathlib import Path
import struct
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from urllib.parse import parse_qs, urlsplit

import movement_logs
import movement_wire


@unittest.skipUnless(os.environ.get('R66_LOG_HARNESS'), 'set R66_LOG_HARNESS to built test_movement_log')
class YawPipeline(unittest.TestCase):
    def setUp(self):
        program = os.environ['R66_LOG_HARNESS']
        if os.name == 'nt' and not program.lower().endswith('.exe'):
            self.command = ['wsl.exe', '-e', program]
        else:
            self.command = [str(Path(program).resolve())]

    def export_pages(self, raw, wire=None):
        pages = iter(map(json.loads, raw.splitlines()))
        header = next(pages)
        if wire is not None:
            pages = (p for p in pages if 'action' in p['rows'][0])

        def transport(url, path, timeout):
            query = parse_qs(urlsplit(path).query)
            if query['kind'] == ['events'] and query['limit'] == ['1']:
                return header
            if wire is not None and query['kind'] == ['samples']:
                self.assertEqual(query['format'], ['DML1'])
                size, meta = wire.readline().decode('ascii').split()
                page = movement_wire.decode_page(wire.read(int(size)), meta)
            else:
                self.assertNotIn('format', query)
                page = next(pages)
            self.assertEqual(page['rows'][0]['seq'], int(query['after'][0]) + 1)
            self.assertEqual('action' in page['rows'][0], query['kind'] == ['events'])
            self.assertLessEqual(len(page['rows']), int(query['limit'][0]))
            return page

        transport.movement_binary = wire is not None
        app = SimpleNamespace(source='live', device_id='test', transport=transport,
                              server=SimpleNamespace(monitor=SimpleNamespace(url='fixture')))
        exported = movement_logs.export(app)
        self.assertIsNone(next(pages, None))
        if wire is not None:
            self.assertEqual(wire.read(), b'')
        return exported

    def test_board_to_registration(self):
        for axis in ('EQ', 'DW', 'W1', 'W2', 'DIRECT', 'TASK', 'NOLOG', 'COORD1', 'COORD2'):
            with self.subTest(axis=axis):
                exported = self.export_pages(subprocess.check_output(self.command + [axis]))
                fixture_dir = os.environ.get('R66_WATER_FIXTURE_DIR')
                if fixture_dir and axis in ('W1', 'W2', 'DIRECT', 'COORD1', 'COORD2'):
                    (Path(fixture_dir) / f'{axis}-synthetic.jsonl').write_bytes(exported)
                if axis=='NOLOG':
                    header,*events=map(json.loads,exported.splitlines())
                    self.assertEqual(header['sample_end'],0)
                    self.assertTrue(all(r['type']=='event' for r in events))
                    self.assertTrue(any(r['action']=='water_setup' and 'log=0 ballast_g=45' in r['detail'] for r in events))
                    self.assertTrue(any('motion_complete' in r['detail'] for r in events))
                script = 'test_yaw_registration.mjs' if axis in ('EQ','DW') else 'test_water_review.mjs'
                subprocess.run(['node', script, '--board-pages', axis],
                               cwd=Path(__file__).parent, input=exported, check=True)

    def test_maneuver_to_review(self):
        # cJSON and Python render the same board float with different decimal precision.
        def board_float(value):
            return struct.unpack('<f', struct.pack('<f', float(value)))[0]

        for case in ('MNV15', 'MNV16', 'MNV16F', 'FAST15', 'FAST16F', 'WRIST16', 'VARIABLE16', 'GRASP16', 'PILOT16F'):
            with self.subTest(case=case), tempfile.TemporaryDirectory() as tmp:
                raw = subprocess.check_output(self.command + [case, 'samples.bin'], cwd=tmp)
                plain = self.export_pages(raw)
                with (Path(tmp) / 'samples.bin').open('rb') as wire:
                    binary = self.export_pages(raw, wire)
                left, right = plain.splitlines(), binary.splitlines()
                self.assertEqual(len(left), len(right))
                for i, (a, b) in enumerate(zip(left, right)):
                    x = json.loads(a, parse_float=board_float)
                    y = json.loads(b, parse_float=board_float)
                    if i == 0:
                        self.assertEqual(x.pop('sample_transfer'), 'json')
                        self.assertEqual(y.pop('sample_transfer'), 'DML1')
                    self.assertEqual(x, y, f'{case} JSON/DML1 line {i+1}')
                for data in (plain, binary):
                    subprocess.run(['node', 'test_water_maneuver_pipeline.mjs', '--board-pages', case],
                                   cwd=Path(__file__).parent, input=data, check=True)
