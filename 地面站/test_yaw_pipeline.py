"""Offline integration: host test_movement_log executable -> JSONL export -> JS."""
import json
import os
from pathlib import Path
import subprocess
from types import SimpleNamespace
import unittest
from urllib.parse import parse_qs, urlsplit

import movement_logs


class YawPipeline(unittest.TestCase):
    @unittest.skipUnless(os.environ.get('R66_LOG_HARNESS'), 'set R66_LOG_HARNESS to built test_movement_log')
    def test_board_to_registration(self):
        program = os.environ['R66_LOG_HARNESS']
        command = ['wsl.exe', '-e'] if os.name == 'nt' and not program.lower().endswith('.exe') else []
        command.append(program)
        for axis in ('EQ', 'DW', 'W1', 'W2', 'DIRECT', 'TASK'):
            with self.subTest(axis=axis):
                raw = subprocess.check_output(command + [axis])
                pages = iter(map(json.loads, raw.splitlines()))

                def transport(url, path, timeout):
                    page = next(pages)
                    query = parse_qs(urlsplit(path).query)
                    self.assertEqual(page['rows'][0]['seq'], int(query['after'][0]) + 1)
                    self.assertEqual('action' in page['rows'][0], query['kind'] == ['events'])
                    self.assertLessEqual(len(page['rows']), int(query['limit'][0]))
                    return page

                app = SimpleNamespace(source='live', device_id='test', transport=transport,
                                      server=SimpleNamespace(monitor=SimpleNamespace(url='fixture')))
                exported = movement_logs.export(app)
                self.assertIsNone(next(pages, None))
                script = 'test_yaw_registration.mjs' if axis in ('EQ','DW') else 'test_water_review.mjs'
                subprocess.run(['node', script, '--board-pages', axis],
                               cwd=Path(__file__).parent, input=exported, check=True)
