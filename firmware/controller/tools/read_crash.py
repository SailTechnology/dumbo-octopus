"""只读回收 /api/crash；仅用 SHA256 匹配的 ELF 解码 PC 和返回地址。"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
from urllib.request import ProxyHandler, build_opener


def decode(record, elf, addr2line):
    if not record.get('available'):
        return dict(state='no_retained_panic')
    if not elf:
        return dict(state='matching_elf_required')
    digest = hashlib.sha256(elf.read_bytes()).hexdigest()
    if digest != record.get('elf_sha256'):
        return dict(state='elf_mismatch', local_elf_sha256=digest)
    pc = int(record['pc'])
    # Xtensa windowed ABI keeps window bits in a0; the call is 3 bytes long.
    ra = int(record.get('return_pc', 0))
    addresses = [pc]
    if ra:
        addresses.append(((ra & 0x3fffffff) | 0x40000000) - 3)
    result = subprocess.run([str(addr2line), '-pfiaC', '-e', str(elf),
                             *[hex(p) for p in addresses]], check=True,
                            text=True, errors='replace', capture_output=True)
    return dict(state='decoded', addresses=[hex(p) for p in addresses],
                locations=result.stdout.splitlines(),
                note='仅故障 PC 和 a0 调用位置，不能当作完整调用栈')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument('--url', help='设备地址，例如 http://172.20.10.11')
    source.add_argument('--input', type=Path, help='已保存的 /api/crash JSON')
    p.add_argument('--elf', type=Path)
    p.add_argument('--addr2line', type=Path)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    if a.url:
        opener = build_opener(ProxyHandler({}))
        with opener.open(a.url.rstrip('/')+'/api/crash', timeout=5) as response:
            raw = response.read(16385)
        if len(raw) > 16384:
            raise ValueError('crash response exceeds expected size')
        record = json.loads(raw)
    else:
        record = json.loads(a.input.read_text(encoding='utf-8'))
    addr2line = a.addr2line or shutil.which('xtensa-esp32s3-elf-addr2line')
    if not addr2line:
        addr2line = Path.home()/'.platformio/packages/toolchain-xtensa-esp-elf/bin/xtensa-esp32s3-elf-addr2line.exe'
    result = dict(crash=record, decoding=decode(record, a.elf, addr2line))
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
