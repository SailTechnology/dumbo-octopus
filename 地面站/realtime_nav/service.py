"""Opt-in observer: acquisition, numerical subprocess and UI have separate owners."""
import copy
from dataclasses import dataclass, field
from datetime import datetime
import json
import math
import sys
import os
import queue
import shutil
import subprocess
import threading
import time
import uuid
from pathlib import Path

from .paths import PROJECT, MODEL_SHA, EVIDENCE
from .publication import age_output


@dataclass
class Run:
    process: object
    directory: Path
    generation: int
    session_id: str
    stop: threading.Event = field(default_factory=threading.Event)
    ready: threading.Event = field(default_factory=threading.Event)
    done: threading.Event = field(default_factory=threading.Event)
    inputs: queue.Queue = field(default_factory=lambda: queue.Queue(maxsize=8))
    threads: list = field(default_factory=list)
    connected_at: float = 0.
    boot_id: object = None


class NavigationService:
    def __init__(self, app):
        self.app = app
        self.lock = threading.RLock()
        self.lifecycle_lock = threading.Lock()
        self.collecting = self._running = False
        self.run = None
        self.latest = None
        self.received = 0.
        self.phase = 'STOPPED'
        self.reason = '尚未开始实时定位观测'
        self.capture_status = {}
        self.generation = 0

    @property
    def active(self):
        return self._running

    def _current(self, run):
        return self.run is run

    def start(self, body):
        with self.lifecycle_lock:
            self.app.require_live()
            if self.run is not None and not self.run.done.is_set():
                raise RuntimeError('定位仍在运行或正在停止；请等待会话退出后重新开始')
            if set(body)-{'action', 'experimental_startup'}:
                raise ValueError('未知定位配置字段')
            if type(body.get('experimental_startup', False)) is not bool:
                raise ValueError('experimental_startup必须为布尔值')
            board = self.app.board or {}
            if type(board.get('boot_id')) is not int or board['boot_id'] <= 0 or time.monotonic()-self.app.board_at > 2:
                raise RuntimeError('请先取得当前主板的新鲜boot身份')
            if EVIDENCE.resolve().drive.upper() != 'H:':
                raise RuntimeError('实时记录必须保存到H盘')
            if shutil.disk_usage(PROJECT).free < 1_000_000_000:
                raise RuntimeError('H盘剩余空间不足1GB，未启动记录')
            python = Path(os.environ.get('DUMBO_NAV_PYTHON') or ('H:/Runtimes/plane-capture-py312/python.exe' if Path('H:/Runtimes/plane-capture-py312/python.exe').is_file() else sys.executable))
            if not python.is_file():
                raise RuntimeError('定位Python运行环境不存在')
            session_id = uuid.uuid4().hex
            directory = EVIDENCE/'live_sessions'/(datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+session_id[:8])
            directory.mkdir(parents=True, exist_ok=False)
            (directory/'session.json').write_text(json.dumps(dict(
                session_id=session_id, device_id=self.app.device_id, boot_id=board['boot_id'],
                model_sha256=MODEL_SHA, experimental_startup=body.get('experimental_startup', False),
                hardware_commands='GET only; no actuator, LED, zero, calibration or firmware writes',
                runtime='realtime_nav', independent_accuracy=False), ensure_ascii=False, indent=2), encoding='utf-8')
            env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1',
                       PYTHONDONTWRITEBYTECODE='1', PYTHONUTF8='1',
                       DUMBO_NAV_PREPARE_STARTUP='1' if body.get('experimental_startup', False) else '0')
            with (directory/'worker.stderr.log').open('x', encoding='utf-8') as stderr:
                # The bundled embedded runtime omits cwd from sys.path.
                entry = "import runpy,sys;sys.path.insert(0,sys.argv[1]);runpy.run_module('realtime_nav.worker',run_name='__main__')"
                process = subprocess.Popen([str(python), '-B', '-X', 'utf8', '-c', entry, str(PROJECT/'地面站')],
                    cwd=str(PROJECT/'地面站'), env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                    stderr=stderr, text=True, encoding='utf-8', bufsize=1,
                    creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
            with self.lock:
                self.generation += 1
                run = Run(process, directory, self.generation, session_id, boot_id=board['boot_id'])
                self.run = run
                self.latest = None
                self.received = 0.
                self._running, self.collecting = True, False
                self.phase, self.reason = 'WARMING', '正在预热定位模型'
                self.capture_status = {}
            try:
                for target, name in ((self._read, 'nav-results'), (self._write, 'nav-input'),
                                     (self._watch, 'nav-watchdog')):
                    thread = threading.Thread(target=target, args=(run,), daemon=True, name=name)
                    thread.start()
                    run.threads.append(thread)
                threading.Thread(target=self._coordinate, args=(run, body.get('experimental_startup', False)),
                                 daemon=True, name='nav-capture').start()
            except Exception as exc:
                self._fail(f'启动失败：{exc}', run)
                self._cleanup(run)
                raise
            return self.snapshot()

    def _fail(self, reason, run):
        with self.lock:
            if not self._current(run) or (run.stop.is_set() and self.phase in ('STOPPED', 'INVALID')):
                return
            self.phase, self.reason = 'INVALID', str(reason)
            self.collecting = self._running = False
            self.latest = None
            run.stop.set()

    def _enqueue(self, event, run):
        if not self._current(run) or run.stop.is_set():
            return
        event = dict(event, host_enqueued_s=time.perf_counter())
        try:
            run.inputs.put_nowait(event)
        except queue.Full:
            self._fail('采集队列积压，定位已失效；请重新开始', run)
            raise RuntimeError('bounded input queue overflow')

    def _write(self, run):
        try:
            with (run.directory/'inputs.ndjson').open('x', encoding='utf-8') as log:
                while not run.stop.is_set():
                    try:
                        event = run.inputs.get(timeout=.1)
                    except queue.Empty:
                        continue
                    if time.perf_counter()-event['host_enqueued_s'] > .35:
                        raise RuntimeError('输入排队超过350ms')
                    line = json.dumps(event, ensure_ascii=False, allow_nan=False, separators=(',', ':'))+'\n'
                    log.write(line)
                    log.flush()
                    run.process.stdin.write(line)
                    run.process.stdin.flush()
        except Exception as exc:
            self._fail(f'输入停止：{exc}', run)
        finally:
            try:
                run.process.stdin.close()
            except (OSError, ValueError):
                pass

    def _read(self, run):
        try:
            with (run.directory/'outputs.ndjson').open('x', encoding='utf-8') as log:
                while True:
                    line = run.process.stdout.readline(2_000_001)
                    if not line:
                        break
                    if len(line) > 2_000_000 or not line.endswith('\n'):
                        raise ValueError('工作进程输出行过长或不完整')
                    log.write(line)
                    log.flush()
                    row = json.loads(line, parse_constant=lambda value: (_ for _ in ()).throw(ValueError('non-finite JSON')))
                    self._validate_output(row, run)
                    received = time.perf_counter()
                    with self.lock:
                        if not self._current(run) or run.stop.is_set():
                            continue
                        if row['type'] == 'ready':
                            run.ready.set()
                        elif row['type'] == 'error':
                            raise RuntimeError(row['error'])
                        elif row['type'] == 'initialized':
                            self.phase, self.reason = 'WAIT_INIT', '原始流已接通，等待光学方向与位置'
                        elif row['type'] == 'estimate':
                            self.latest, self.received = row, received
                            self.phase = row['health']['status']
                            self.reason = row['health'].get('reasons', '')
                            if self.phase == 'INVALID':
                                self._fail('定位状态无效：'+str(self.reason), run)
            self._fail('定位进程已结束', run)
        except Exception as exc:
            self._fail(f'输出停止：{exc}', run)
        finally:
            run.process.stdout.close()

    @staticmethod
    def _validate_output(row, run):
        if not isinstance(row, dict) or row.get('type') not in ('ready', 'error', 'initialized', 'estimate'):
            raise ValueError('未知工作进程输出格式')
        if row['type'] in ('initialized', 'estimate'):
            if row.get('session_id') != run.session_id or str(row.get('boot_id')) != str(run.boot_id):
                raise ValueError('工作进程输出会话身份不匹配')
        if row['type'] == 'estimate':
            if row.get('model_sha256') != MODEL_SHA:
                raise ValueError('工作进程模型身份不匹配')
            health = row.get('health')
            if not isinstance(health, dict) or not isinstance(health.get('status'), str) or not isinstance(health.get('reasons', ''), str):
                raise ValueError('工作进程健康状态格式错误')
            stamp = row.get('published_monotonic_s')
            if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not math.isfinite(stamp) or stamp > time.perf_counter()+1:
                raise ValueError('工作进程时间戳无效')
            for key in ('position_age_upper_s', 'position_age_lower_s', 'optical_observation_age_s'):
                value = row.get(key)
                if value is not None and (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0):
                    raise ValueError('工作进程时效格式错误')
            for key in ('time_s', 'optical_age_s', 'imu_age_s', 'pressure_age_s', 'state_age_s'):
                value = health.get(key)
                if value is not None and (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)):
                    raise ValueError('工作进程健康时间格式错误')
            position = row.get('position_cm')
            if position is not None and (not isinstance(position, list) or len(position) != 3 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in position)):
                raise ValueError('工作进程坐标格式错误')
            if type(row.get('position_valid')) is not bool or (row['position_valid'] and position is None):
                raise ValueError('工作进程坐标有效性格式错误')

    def _watch(self, run):
        # Responsive even when acquisition or native compute hangs.
        while not run.stop.wait(.1):
            with self.lock:
                age = time.perf_counter()-self.received if self.received else None
                waiting = run.connected_at and time.perf_counter()-run.connected_at > 3.
                if (age is not None and age > .5) or (age is None and waiting):
                    self._fail('定位输出超时，坐标已清空；请重新开始', run)

    def _coordinate(self, run, experimental):
        try:
            deadline = time.perf_counter()+20
            while not run.ready.wait(.1):
                if run.stop.is_set():
                    return
                if run.process.poll() is not None:
                    raise RuntimeError('定位预热进程退出')
                if time.perf_counter() > deadline:
                    raise RuntimeError('定位预热超时')
            with self.lock:
                if run.stop.is_set():
                    return
                self.collecting = True
                self.phase, self.reason = 'CONNECTING', '正在接入原始IMU、压力和双眼'
                run.connected_at = time.perf_counter()
            from .capture import BoardCapture
            def diagnostics(value):
                with self.lock:
                    if self._current(run) and not run.stop.is_set():
                        self.capture_status = value
            capture = BoardCapture(self.app, run.stop, lambda e: self._enqueue(e, run),
                                   lambda e: self._enqueue(e, run), diagnostics)
            capture.run(experimental, run.session_id)
            self._fail('采集已结束；请重新开始', run)
        except Exception as exc:
            self._fail(str(exc), run)
        finally:
            run.stop.set()
            with self.lock:
                if self._current(run):
                    self.collecting = self._running = False
            self._cleanup(run)

    def _cleanup(self, run):
        try:
            try:
                run.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                run.process.terminate()
                try:
                    run.process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    run.process.kill()
                    run.process.wait(timeout=2)
            for thread in run.threads:
                thread.join(timeout=1)
        except Exception as exc:
            self._fail(f'进程清理失败：{exc}', run)
            return
        run.done.set()

    def stop(self, reason='用户停止实时定位观测'):
        with self.lifecycle_lock, self.lock:
            if self.run is not None:
                self.run.stop.set()
            self.collecting = self._running = False
            self.phase, self.reason, self.latest = 'STOPPED', reason, None
        return self.snapshot()

    def snapshot(self):
        now = time.perf_counter()
        with self.lock:
            row = copy.deepcopy(self.latest)
            phase, reason, active = self.phase, self.reason, self._running
            run = self.run
            received = self.received
            capture = copy.deepcopy(self.capture_status)
            collecting = self.collecting
        if row is not None:
            extra = max(0., now-row.get('published_monotonic_s', received))
            age_output(row, extra)
            phase, reason = row['health']['status'], row['health']['reasons']
            row['host_output_age_s'] = max(0., now-received)
            if not active or row['host_output_age_s'] > .5 or (row.get('position_age_upper_s') or 0) > .5:
                row.update(position_cm=None, height_cm=None, position_time_s=None,
                           position_valid=False, usable_for_display=False)
                if active:
                    phase, reason = 'INVALID', '输出过期；坐标已清空'
                row['health'].update(status=phase, reasons=reason)
        return dict(active=active, collecting=collecting, status=phase, reason=reason, estimate=row,
            capture=capture, log_directory=None if run is None else str(run.directory),
            session_id=None if run is None else run.session_id, generation=self.generation,
            stopping=bool(run is not None and not active and not run.done.is_set()),
            model_sha256=MODEL_SHA, units='cm', frame='pool_bottom_z_up_top_pressure_proxy',
            control_eligible=False, motion_test_ready=False)
