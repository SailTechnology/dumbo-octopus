"""Find controllers on the attached LAN using read-only, identity-checked HTTP."""
from __future__ import annotations

import concurrent.futures
import copy
import http.client
import ipaddress
import json
import re
import socket
import subprocess
import sys
import threading
import time
from contextlib import nullcontext


PRIVATE_NETWORKS = tuple(ipaddress.ip_network(n) for n in ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))
NETWORK_ERRORS = (OSError, ValueError, RuntimeError, http.client.HTTPException)


def _command(args):
    options = {'creationflags': subprocess.CREATE_NO_WINDOW} if sys.platform == 'win32' else {}
    return subprocess.run(args, capture_output=True, text=True, encoding='utf-8',
                          errors='replace', timeout=8, check=True, **options).stdout


def local_interfaces():
    """Enumerate active LAN interfaces without WMI or a default-gateway requirement."""
    try:
        if sys.platform == 'win32':
            script = ("[System.Net.NetworkInformation.NetworkInterface]::GetAllNetworkInterfaces() | "
                      "Where-Object { $_.OperationalStatus -eq 'Up' -and "
                      "$_.Name -notmatch 'Clash|Mihomo|Tailscale|WireGuard|VMware|VirtualBox|vEthernet|WSL' } | "
                      "ForEach-Object { foreach ($ip in $_.GetIPProperties().UnicastAddresses) { "
                      "if ($ip.Address.AddressFamily -eq 'InterNetwork') { [pscustomobject]@{"
                      "address=$ip.Address.ToString();prefix=$ip.PrefixLength} } } } | ConvertTo-Json -Compress")
            rows = json.loads(_command(['powershell', '-NoProfile', '-Command', script]) or '[]')
            return [rows] if isinstance(rows, dict) else rows
        if sys.platform == 'darwin':
            route = _command(['route', '-n', 'get', 'default'])
            interface = re.search(r'interface:\s+(\S+)', route)[1]
            output = _command(['ifconfig', interface])
            return [{'address': ip, 'prefix': int(mask, 16).bit_count()}
                    for ip, mask in re.findall(r'inet (\d+(?:\.\d+){3}) netmask (0x[0-9a-f]+)', output)]
        routes = json.loads(_command(['ip', '-j', '-4', 'route', 'show', 'default']))
        names = {route['dev'] for route in routes if 'dev' in route}
        return [{'address': a['local'], 'prefix': a['prefixlen']}
                for row in json.loads(_command(['ip', '-j', '-4', 'address', 'show']))
                if row['ifname'] in names for a in row['addr_info'] if a['family'] == 'inet']
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError):
        # UDP connect selects a route without sending a packet.
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.connect(('192.0.2.1', 9))
                return [{'address': sock.getsockname()[0], 'prefix': 24}]
        except OSError:
            return []


def lan_targets(interfaces):
    networks, urls, seen = [], [], set()
    own = {row.get('address') for row in interfaces}
    for row in interfaces:
        try:
            address = ipaddress.IPv4Address(row['address'])
            prefix = int(row['prefix'])
            if not 0 <= prefix <= 32 or not any(address in net for net in PRIVATE_NETWORKS):
                continue
            # A large campus subnet must not turn a reconnect into a campus scan.
            network = ipaddress.ip_network(f'{address}/{max(prefix, 24)}', strict=False)
        except (ValueError, KeyError, TypeError):
            continue
        if str(network) in networks:
            continue
        networks.append(str(network))
        for ip in network.hosts():
            if str(ip) not in own and str(ip) not in seen:
                seen.add(str(ip))
                urls.append(f'http://{ip}')
                if len(urls) >= 512:
                    return networks, urls
    return networks, urls


def probe_controller(transport, url):
    try:
        try:
            status = transport(url, '/api/hello', timeout=1)
        except RuntimeError as error:
            if getattr(error, 'status', None) != 404 and '404' not in str(error):
                return None
            status = transport(url, '/api/ota', timeout=1)
            if (status.get('project') not in (None, '', 'dumbo_controller') or
                    not str(status.get('version', '')).endswith('-n8r8') or
                    not status.get('rollback_enabled') or not status.get('max_image_bytes') or
                    status.get('running_partition') not in ('ota_0', 'ota_1')):
                return None
            status = {**status, 'board': 'Dumbo Mainboard ESP32-S3-N8R8'}
        else:
            if status.get('protocol') != 'dumbo_hello_v1':
                return None
        device = status.get('device_id', '')
        if (not isinstance(device, str) or not re.fullmatch('[0-9a-fA-F]{12}', device) or
                'dumbo mainboard' not in str(status.get('board', '')).lower()):
            return None
        return {'url': url, 'device_id': device, 'version': status.get('version', ''),
                'board': status['board']}
    except NETWORK_ERRORS:
        return None


def udp_candidates(interfaces, duration=.35):
    """Bounded discovery window; advertisements are hints, HTTP verifies identity."""
    networks, urls = lan_targets(interfaces)
    found = set()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            try:
                sock.bind(('', 48870))
            except OSError:
                sock.bind(('', 0))
            sock.settimeout(.05)
            targets = [str(ipaddress.ip_network(n).broadcast_address) for n in networks]
            targets += [u.removeprefix('http://') for u in urls if int(u.rsplit('.', 1)[1]) <= 20]
            for target in targets:
                try:
                    sock.sendto(b'dumbo_probe_v1', (target, 48870))
                except OSError:
                    pass
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                try:
                    raw, peer = sock.recvfrom(1024)
                    data = json.loads(raw)
                    if (data.get('protocol') == 'dumbo_discover_v1' and data.get('role') == 'controller' and
                            any(ipaddress.ip_address(peer[0]) in ipaddress.ip_network(n) for n in networks)):
                        found.add(f'http://{peer[0]}')
                except (socket.timeout, ValueError, TypeError, AttributeError):
                    pass
    except OSError:
        pass
    return sorted(found)


def select_controller(devices, preferred, *, allow_new):
    matches = [d for d in devices if d['device_id'] == preferred]
    if len(matches) == 1:
        return matches[0]
    return devices[0] if not matches and allow_new and len(devices) == 1 else None


class DeviceDiscovery:
    """Compatibility state for the retired automatic board discovery feature.

    Board discovery used to scan the local subnet and UDP candidates. That is
    no longer a valid connection path, so this object deliberately has no
    worker, socket scan, or reconnect behavior. Manual URL connection remains
    handled by ``Application.connect``.
    """

    def __init__(self, app):
        self.app = app
        self.lock = threading.RLock()
        self.generation = 0
        self.enabled = False
        self.result = {
            'searching': False,
            'phase': 'retired',
            'message': '自动搜索主板已停用，请手动输入主板地址',
            'devices': [],
            'networks': [],
            'last_scan_at': None,
        }

    def snapshot(self):
        with self.lock:
            return {**copy.deepcopy(self.result), 'enabled': False, 'retired': True}

    def current(self, generation):
        return False

    def cancel(self):
        with self.lock:
            self.generation += 1
            self.result.update(searching=False, phase='retired',
                               message='自动搜索主板已停用，请手动输入主板地址')

    def connected(self, url, device):
        with self.lock:
            self.result.update(searching=False, phase='connected',
                               message=f'已手动连接主板 · {url}')

    def request_scan(self):
        return {'ok': False, 'retired': True,
                'error': '自动搜索主板功能已停用，请手动输入主板地址',
                'discovery': self.snapshot()}

    def worker(self):
        return
