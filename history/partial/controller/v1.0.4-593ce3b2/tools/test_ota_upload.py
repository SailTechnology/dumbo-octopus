"""Verify uploader authentication and post-reboot identity/hash/slot gates offline."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import ota_upload


class UploadTests(unittest.TestCase):
    def exercise(self, bad_after=None, rollback=True):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            image = bytearray(300)
            image[0] = 0xe9
            image[48:48+len(b'1.0.0-n8r8')] = b'1.0.0-n8r8'
            image[80:80+len(b'dumbo_controller')] = b'dumbo_controller'
            image[176:208] = bytes(range(32))
            (root/'firmware.bin').write_bytes(image)
            token = 'b'*64  # fixture, never reads the real credential
            (root/'token.h').write_text('#define DUMBO_OTA_TOKEN "'+token+'"\n')
            before = dict(busy=False, boot_confirmed=True, credential_configured=True,
                          rollback_enabled=rollback, image_state=2, device_id='abcdef123456',
                          version='0.9.7-n8r8', max_image_bytes=3145728,
                          running_partition='ota_0', update_partition='ota_1', app_elf_sha256='0'*64)
            after = {**before, 'version':'1.0.0-n8r8', 'running_partition':'ota_1',
                     'app_elf_sha256':bytes(range(32)).hex(), **(bad_after or {})}
            calls = []
            class FakeOpener:
                def open(self, request, timeout):
                    calls.append(request)
                    if request.get_method() == 'POST':
                        return contextlib.closing(io.BytesIO(b'{"accepted":true}'))
                    return contextlib.closing(io.BytesIO(json.dumps(before if len(calls)==1 else after).encode()))
            argv = ['ota_upload.py', '--url', 'http://127.0.0.1:1', '--image', str(root/'firmware.bin'),
                    '--token-file', str(root/'token.h'), '--output', str(root/'result.json')]
            clock = iter((0, 1, 100))
            with patch('sys.argv', argv), patch.object(ota_upload.urllib.request, 'build_opener', return_value=FakeOpener()), \
                    patch.object(ota_upload.time, 'monotonic', side_effect=lambda: next(clock)), \
                    patch.object(ota_upload.time, 'sleep'), contextlib.redirect_stdout(io.StringIO()):
                if bad_after or not rollback:
                    with self.assertRaises(RuntimeError): ota_upload.main()
                else:
                    ota_upload.main()
                    self.assertTrue(json.loads((root/'result.json').read_text())['new_slot_boot_verified'])
            for req in calls:
                self.assertEqual(req.get_header('Authorization'), 'Bearer '+token)
            if rollback:
                self.assertEqual(len(calls), 3)
                self.assertEqual(calls[-1].get_header('X-device-id'), before['device_id'])
            else:
                self.assertEqual(len(calls), 1)

    def test_success(self): self.exercise()
    def test_no_rollback_rejected_before_upload(self): self.exercise(rollback=False)
    def test_post_reboot_gates(self):
        for value in ({'device_id':'other'}, {'version':'old'}, {'app_elf_sha256':'bad'},
                      {'running_partition':'ota_0'}, {'boot_confirmed':False}, {'image_state':1}):
            with self.subTest(value=value): self.exercise(value)


if __name__ == '__main__': unittest.main()
