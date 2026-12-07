"""Read the explicitly selected USB chip identity/capacity before first install."""
import argparse
from pathlib import Path
import subprocess
import sys
import re


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--device-id', required=True)
    parser.add_argument('--flash-size', required=True, choices=('4MB', '8MB'))
    args = parser.parse_args()
    if not re.fullmatch(r'[0-9a-fA-F]{12}', args.device_id):
        raise RuntimeError('Expected an explicitly confirmed 12-digit MAC')
    esptool = Path.home() / '.platformio/packages/tool-esptoolpy/esptool.py'
    base = [sys.executable, str(esptool), '--chip', 'esp32s3', '--port', args.port]
    mac = subprocess.run(base + ['read_mac'], capture_output=True, text=True, check=True).stdout
    match = re.search(r'MAC:\s*([0-9a-fA-F:]{17})', mac)
    if not match or match[1].replace(':', '').lower() != args.device_id.lower():
        raise RuntimeError('Selected USB chip does not match the confirmed beacon device ID')
    flash = subprocess.run(base + ['flash_id'], capture_output=True, text=True, check=True).stdout
    if not re.search(r'Detected flash size:\s*' + args.flash_size + r'\b', flash):
        raise RuntimeError('Selected board profile does not match detected flash capacity')
    print(f'USB beacon identity and {args.flash_size} capacity confirmed: {args.device_id.lower()}')


if __name__ == '__main__':
    main()
