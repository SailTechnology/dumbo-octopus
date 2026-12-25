"""Portable macOS launcher with automatic controller discovery."""
from __future__ import annotations
import argparse
import contextlib
import json
import os
from pathlib import Path
import platform
import signal
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid

RESOURCES = Path(__file__).resolve().parent
PROJECT = RESOURCES / 'project'
STATION = PROJECT / '地面站'
APP_ID = 'dumbo-ground-station-v1'
PORTABLE_ID = 'dumbo-macos-portable-v1'
DATA = Path(os.environ.get('DUMBO_GCS_DATA_DIR', Path.home()/'Library/Application Support/DumboGroundStation'))
LOGS = Path(os.environ.get('DUMBO_GCS_LOG_DIR', Path.home()/'Library/Logs/DumboGroundStation'))
STATE = DATA / 'portable-service.json'
LOG = LOGS / 'service.log'
OPEN = urllib.request.build_opener(urllib.request.ProxyHandler({}))
sys.dont_write_bytecode = True
os.environ['PYTHONDONTWRITEBYTECODE'] = '1'


def prepare():
    DATA.mkdir(parents=True, exist_ok=True)
    LOGS.mkdir(parents=True, exist_ok=True)
    cache = DATA/'cache'
    cache.mkdir(exist_ok=True)
    os.environ['TMPDIR'] = str(cache)
    os.environ['TEMP'] = str(cache)
    os.environ['TMP'] = str(cache)
    force_kit = Path.home()/'Documents/ChatGPT/小飞象章鱼/outputs/三维力台架_20261211'
    if force_kit.is_dir():
        os.environ.setdefault('DUMBO_FORCE_KIT', str(force_kit))


def probe(state):
    try:
        port = state['port']
        if type(port) is not int or not 1024 <= port <= 65535:
            return None
        with OPEN.open(f'http://127.0.0.1:{port}/__portable/health', timeout=1) as response:
            data = json.load(response)
        if (data.get('portable_id') == PORTABLE_ID and data.get('app_id') == APP_ID
                and data.get('instance') == state.get('instance') and data.get('pid') == state.get('pid')):
            return data
    except (OSError, ValueError, KeyError, urllib.error.URLError):
        pass
    return None


def read_state():
    try:
        return json.loads(STATE.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}


@contextlib.contextmanager
def local_lock(name):
    handle = (DATA/name).open('a+b')
    try:
        if sys.platform == 'win32':
            import msvcrt
            handle.write(b'0'); handle.flush(); handle.seek(0)
            msvcrt.locking(handle.fileno(), msvcrt.LK_LOCK, 1)
        else:
            import fcntl
            fcntl.flock(handle.fileno(), fcntl.LOCK_EX)
        yield
    finally:
        handle.close()


def serve(preferred, instance):
    sys.path.insert(0, str(STATION))
    import app
    import viewer
    viewer.SETTINGS = DATA/'viewer-settings.json'

    class PortableHandler(app.Handler):
        def do_GET(self):
            if self.path == '/__portable/health':
                a = self.server.app
                busy = (a.motion.snapshot().get('active') or a.servo_live.snapshot().get('active')
                        or a.flap_center.snapshot().get('active') or self.server.trial.snapshot().get('recording')
                        or a.workspace.recorder is not None or a.server.monitor.fusion.snapshot().get('active')
                        or a.server.monitor.fusion.snapshot().get('recording')
                        or a.server.station.capture.get('state') == 'running' or a.beacon.continuous
                        or a.beacon.status.get('running') or a.motion.observed.get('active')
                        or a.force_monitor.device().get('active'))
                return self.respond({'portable_id':PORTABLE_ID, 'app_id':APP_ID, 'instance':instance,
                    'pid':os.getpid(), 'port':self.server.server_port, 'version':app.VERSION,
                    'source':a.source, 'busy':bool(busy)})
            return super().do_GET()

    with local_lock('service.lock'):
        if probe(read_state()):
            return
        server = None
        for port in range(preferred, preferred+20):
            try:
                server = app.create_server(port, DATA/'workspace')
                break
            except OSError:
                continue
        if server is None:
            raise RuntimeError('8870 附近没有可用端口，请关闭冲突程序后重试')
        server.RequestHandlerClass = PortableHandler
        state = {'port':server.server_port, 'pid':os.getpid(), 'instance':instance,
                 'version':app.VERSION, 'started_at':time.time()}
        temporary = STATE.with_suffix('.tmp')
        temporary.write_text(json.dumps(state), encoding='utf-8')
        temporary.chmod(0o600)
        temporary.replace(STATE)
        for name in ('worker', 'beacon_worker'):
            threading.Thread(target=getattr(server.app, name), daemon=True).start()
        threading.Thread(target=server.app.discovery.worker, daemon=True).start()
        threading.Thread(target=server.app.pool_sample.worker, daemon=True).start()
        def shutdown(signum, frame):
            threading.Thread(target=server.shutdown, daemon=True).start()
        signal.signal(signal.SIGTERM, shutdown)
        signal.signal(signal.SIGINT, shutdown)
        print(f'Dumbo Ground Station {app.VERSION}; http://127.0.0.1:{server.server_port}; disconnected', flush=True)
        try:
            server.serve_forever(poll_interval=.2)
        finally:
            server.app.force_monitor.shutdown()
            server.app.simulation.cancel()
            server.app.stop.set()
            server.app.retire_monitor()
            server.app.workspace.record_stop()
            server.server_close()
            if read_state().get('instance') == instance:
                STATE.unlink(missing_ok=True)


def open_page(port):
    url = f'http://127.0.0.1:{port}/#overview'
    if sys.platform == 'darwin':
        subprocess.run(['/usr/bin/open', url], check=True)
    else:
        import webbrowser
        webbrowser.open(url)


def start(no_browser=False):
    with local_lock('launcher.lock'):
        state = read_state()
        existing = probe(state)
        if existing:
            if not no_browser: open_page(existing['port'])
            return existing
        instance = uuid.uuid4().hex
        if LOG.exists() and LOG.stat().st_size > 8*1024*1024:
            LOG.replace(LOG.with_suffix('.previous.log'))
        with LOG.open('ab', buffering=0) as output:
            process = subprocess.Popen([sys.executable,'-I','-X','utf8',str(__file__),'--serve','--instance',instance],
                stdin=subprocess.DEVNULL, stdout=output, stderr=output, cwd=str(RESOURCES),
                start_new_session=True, env=os.environ.copy())
        deadline = time.monotonic()+15
        while time.monotonic() < deadline:
            state = read_state()
            health = probe(state) if state.get('instance') == instance else None
            if health:
                if not no_browser: open_page(health['port'])
                return health
            if process.poll() is not None:
                raise RuntimeError(f'地面站启动失败，请打开诊断工具查看日志：{LOG}')
            time.sleep(.15)
        # Do not leave a hidden service launching after reporting failure.
        process.terminate()
        raise RuntimeError(f'地面站启动超时，请打开诊断工具查看日志：{LOG}')


def stop():
    state = read_state()
    health = probe(state)
    if not health:
        return {'running':False, 'message':'地面站当前未运行'}
    if health['busy']:
        raise RuntimeError('请先在地面站结束运动、调参、采集、融合或记录，再退出后台服务')
    os.kill(health['pid'], signal.SIGTERM)
    deadline = time.monotonic()+8
    while time.monotonic() < deadline:
        if not probe(state):
            return {'running':False, 'message':'地面站后台服务已退出'}
        time.sleep(.15)
    raise RuntimeError('后台仍在退出，请稍后再次查看诊断')


def diagnose():
    result = {'platform':sys.platform, 'machine':platform.machine(), 'python':platform.python_version(),
              'data':str(DATA), 'logs':str(LOGS), 'bundle':str(RESOURCES.parent),
              'service':probe(read_state()), 'mac_hardware_tested':False}
    try:
        import numpy
        # Exercises NumPy's native library rather than checking only metadata.
        result['numpy'] = numpy.__version__
        result['numpy_native_check'] = bool(numpy.allclose(numpy.linalg.solve([[2.,0.],[0.,4.]],[4.,8.]),[2.,2.]))
    except Exception as error:
        result['numpy_error'] = str(error)
    if LOG.exists():
        result['recent_log'] = LOG.read_text(encoding='utf-8', errors='replace')[-5000:]
    return result


def notify_error(message):
    if sys.platform == 'darwin':
        script = 'on run argv\n display dialog (item 1 of argv) with title "章鱼地面站" buttons {"好"} default button 1\nend run'
        subprocess.run(['/usr/bin/osascript','-e',script,str(message)], check=False)
    else:
        print(message, file=sys.stderr)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--serve', action='store_true')
    parser.add_argument('--stop', action='store_true')
    parser.add_argument('--diagnose', action='store_true')
    parser.add_argument('--no-browser', action='store_true')
    parser.add_argument('--instance', default='')
    args = parser.parse_args()
    prepare()
    try:
        if args.serve:
            serve(8870, args.instance or uuid.uuid4().hex)
            return
        if args.diagnose: result = diagnose()
        elif args.stop: result = stop()
        else:
            import numpy
            result = start(args.no_browser)
        print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    except Exception as error:
        print(str(error), file=sys.stderr, flush=True)
        if not args.serve and not args.no_browser: notify_error(str(error))
        raise SystemExit(1)

if __name__ == '__main__':
    main()
