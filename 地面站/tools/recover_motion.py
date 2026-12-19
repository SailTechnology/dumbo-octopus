"""Wait for a stopped motion session, then archive its board log with resumable GETs."""
import argparse
import hashlib
import json
import sys
import time
from http.client import HTTPException
from pathlib import Path
from types import SimpleNamespace
from urllib.parse import parse_qs, urlsplit
from urllib.request import ProxyHandler, build_opener

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import movement_logs
from movement_wire import decode_page


def save(path, data):
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_bytes(data)
    tmp.replace(path)


def recover(args):
    out = args.output
    pages = out / f'{args.device}-{args.boot}-{args.session}'
    pages.mkdir(parents=True, exist_ok=True)
    opener = build_opener(ProxyHandler({}))

    def get(path, timeout=3):
        with opener.open(args.url.rstrip('/') + path, timeout=timeout) as response:
            if path.startswith('/api/movement-log?') and response.headers.get_content_type()=='application/octet-stream':
                data=decode_page(response.read(65537),response.headers.get('X-Motion-Page'))
            else:
                data = json.load(response)
        if data.get('device_id') != args.device or data.get('boot_id') != args.boot:
            raise RuntimeError('主板或启动编号已改变，保留已下载的分页')
        return data

    def transport(url, path, timeout):
        query = parse_qs(urlsplit(path).query)
        if query['kind'] == ['samples'] and 'format' not in query:
            cached = pages / ('samples-' + query['after'][0] + '.json')
            if cached.exists():
                return json.loads(cached.read_bytes())
        return get(path, timeout)

    transport.movement_binary=True

    def checkpoint(kind, after, page):
        save(pages / f'{kind}-{after}.json', json.dumps(page).encode())
        if page['next'] % 250 == 0 or not page['more']:
            print(kind, page['next'], '/', page['end'], flush=True)

    app = SimpleNamespace(source='live', device_id=args.device, transport=transport,
                          server=SimpleNamespace(monitor=SimpleNamespace(url=args.url)))
    deadline = time.monotonic() + args.wait
    print('Waiting for stopped session', args.boot, args.session, flush=True)
    while time.monotonic() < deadline:
        try:
            motion = get('/api/motion')
            if motion['session_id'] > args.session:
                raise RuntimeError('会话已变更，请复核日志范围')
            if (motion['session_id'] != args.session or motion['active'] is not False
                    or motion['pwm_enabled'] is not False
                    or motion.get('pool_trial_state') in ('waiting_placement', 'running')):
                time.sleep(2)
                continue
            save(pages / 'motion.json', json.dumps(motion).encode())
            data = movement_logs.export(app, checkpoint=checkpoint, cache_dir=pages/'board-log-cache')
            rows = [json.loads(line) for line in data.splitlines()]
            samples = [r for r in rows if r['type']=='sample' and r['session']==args.session]
            if not samples:
                raise RuntimeError('没有该次运动样本')
            last = get('/api/movement-log?kind=samples&limit=1')
            if last['end'] != rows[0]['sample_end']:
                raise RuntimeError('下载期间运动日志新增，请核对会话')
            save(pages / 'board-log.jsonl', data)
            digest = hashlib.sha256(data).hexdigest()
            if hashlib.sha256((pages / 'board-log.jsonl').read_bytes()).hexdigest() != digest:
                raise IOError('回读哈希不一致')
            gaps = [b['uptime_ms']-a['uptime_ms'] for a,b in zip(samples,samples[1:])]
            result = dict(device=args.device, boot=args.boot, session=args.session,
                          samples=len(samples), first=samples[0]['seq'], last=samples[-1]['seq'],
                          span_ms=sum(gaps), max_interval_ms=max(gaps,default=0),
                          wrapped=last['capacity_wrapped'], sha256=digest)
            save(pages / 'verification.json', json.dumps(result, indent=2).encode())
            print(result, flush=True)
            return
        except (OSError, HTTPException, json.JSONDecodeError):
            time.sleep(1)
    raise TimeoutError('等待超时，已校验分页保留在磁盘，可用相同参数继续')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', required=True)
    parser.add_argument('--device', required=True)
    parser.add_argument('--boot', type=int, required=True)
    parser.add_argument('--session', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--wait', type=int, default=600)
    recover(parser.parse_args())
