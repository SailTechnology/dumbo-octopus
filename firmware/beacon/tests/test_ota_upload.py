"""Exercise the production uploader with an offline HTTP fixture; never flash."""
import contextlib
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('beacon_ota_upload', Path(__file__).resolve().parents[1] / 'tools/ota_upload.py')
upload = importlib.util.module_from_spec(spec)
spec.loader.exec_module(upload)


class Response(io.BytesIO):
    def __init__(self, data):
        super().__init__(json.dumps(data).encode())


class OTAUploader(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        root = Path(self.folder.name)
        self.image = root / 'firmware.bin'
        data = bytearray(400)
        data[0] = 0xE9
        data[48:48+len(b'1.0.0-fh4r2')] = b'1.0.0-fh4r2'
        data[80:80+len(b'dumbo_beacon')] = b'dumbo_beacon'
        data[176:208] = bytes(range(32))
        self.image.write_bytes(data)
        self.token = root / 'ota.h'
        self.token.write_text('#define DUMBO_OTA_TOKEN "' + 'a' * 64 + '"\n')
        self.before = {'project': 'dumbo_beacon', 'board_profile': 'fh4r2', 'device_id': 'aabbccddeeff',
            'busy': False, 'boot_confirmed': True, 'credential_configured': True, 'max_image_bytes': 1966080,
            'running_partition': 'ota_0', 'update_partition': 'ota_1', 'version': '0.9.0-fh4r2'}
        self.posts = []

    def run_upload(self, before=None, wrong_after=False):
        before = before or self.before
        owner = self

        class Opener:
            def open(self, request, timeout):
                if not isinstance(request, str):
                    owner.posts.append(request)
                    return Response({'accepted': True})
                if not owner.posts:
                    return Response(before)
                return Response(dict(before, running_partition='ota_1', version='1.0.0-fh4r2',
                    app_elf_sha256='wrong' if wrong_after else bytes(range(32)).hex(), image_state=2, rollback_enabled=True))

        clock = iter(range(0, 200, 50))
        argv = ['ota_upload.py', '--url', 'http://127.0.0.1', '--device-id', 'aabbccddeeff',
                '--image', str(self.image), '--token-file', str(self.token)]
        with patch.object(sys, 'argv', argv), patch.object(upload.urllib.request, 'build_opener', return_value=Opener()), \
                patch.object(upload.time, 'sleep'), patch.object(upload.time, 'monotonic', side_effect=lambda: next(clock)), \
                contextlib.redirect_stdout(io.StringIO()):
            upload.main()

    def test_success_requires_pinned_identity_slot_elf_hash_and_confirmed_boot(self):
        self.run_upload()
        self.assertEqual(len(self.posts), 1)
        request = self.posts[0]
        self.assertEqual(request.data, self.image.read_bytes())
        self.assertEqual(request.get_header('X-device-id'), 'aabbccddeeff')
        self.assertEqual(request.get_header('X-firmware-sha256'), hashlib.sha256(request.data).hexdigest())

    def test_wrong_device_or_project_rejected_before_post(self):
        for change in ({'device_id': '001122334455'}, {'project': 'dumbo_controller'}):
            with self.subTest(change=change), self.assertRaises(RuntimeError):
                self.run_upload(dict(self.before, **change))
        self.assertEqual(self.posts, [])

    def test_wrong_board_or_oversize_or_unconfirmed_rejected_before_post(self):
        for change in ({'board_profile': 'n8r8'}, {'max_image_bytes': 300}, {'boot_confirmed': False}):
            with self.subTest(change=change), self.assertRaises(RuntimeError):
                self.run_upload(dict(self.before, **change))
        self.assertEqual(self.posts, [])

    def test_successful_http_upload_with_wrong_boot_hash_is_not_success(self):
        with self.assertRaisesRegex(RuntimeError, 'did not pass boot verification'):
            self.run_upload(wrong_after=True)
        self.assertEqual(len(self.posts), 1)


if __name__ == '__main__':
    unittest.main()
