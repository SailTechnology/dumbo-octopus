"""Local live optical/IMU fusion orchestration and bounded joint recording.

This worker only reads the board. A configuration and explicit start are
required to use a known initial pose; resets never reuse an old pose silently.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import threading
import time
import uuid
from collections import deque
from datetime import datetime
from pathlib import Path


ROOT = Path(__file__).resolve().parent
RECORD_ROOT = ROOT.parents[3] / 'outputs' / 'optical_imu_trials'


class FusionRuntime:
    def __init__(self, monitor, *, record_root=None):
        self.monitor = monitor
        self.lock = threading.RLock()
        self.record_root = Path(record_root or RECORD_ROOT)
        self.config = self.adapter = self.engine = None
        self.config_hash = None
        self.config_error = '尚未载入眼—IMU外参、方向标定和初始状态'
        self.armed = self.initializing = False
        self.pending = deque(maxlen=128)
        self.stream = {'supported': False, 'status': 'waiting', 'diagnostics': {}}
        self.last_sample = None
        self.last_received = 0.0
        self.last_engine = None
        self.observation_result = None
        self.runtime_error = ''
        self.samples_received = 0
        self.record_file = self.record_path = None
        self.record_deadline = 0.0
        self.record_counts = {}
        self.last_record = None

    def configure(self, data):
        from fusion_observations import load_config, BearingAdapter
        cfg = load_config(data)
        adapter = BearingAdapter(cfg)
        issue = ''
        try:
            load_config(cfg, require_calibrated=True)
        except ValueError as error:
            issue = str(error)
        with self.lock:
            if self.record_file:
                raise RuntimeError('请先结束联合记录再更换标定配置')
            self.config, self.adapter = cfg, adapter
            self.config_hash = hashlib.sha256(json.dumps(cfg, sort_keys=True).encode()).hexdigest()
            self.config_error = issue
            self._halt('configuration_changed')
            return self.snapshot()

    def decoder_config(self):
        with self.lock:
            cfg = (self.config or {}).get('optical', {}).get('decoder', {})
            if cfg.get('source') != 'configured_beacons':
                return None
            return {'valid': True, 'profile': 'configured_beacons', 'active': False,
                    'frequencies_hz': list(cfg['frequencies_hz']),
                    'window_s': cfg['window_s'], 'update_interval_ms': cfg['update_interval_ms'],
                    'command_id': self.config_hash, 'waveform': 'configured_frequency_ids'}

    def start(self, *, confirm_initial_pose=False):
        from fusion_observations import load_config
        from inertial_fusion import FusionConfig, InertialFusion
        with self.lock:
            if confirm_initial_pose is not True:
                raise ValueError('请确认当前实物姿态和位置与配置的初始状态一致')
            if self.config is None:
                raise ValueError('请先载入实测标定配置')
            cfg = load_config(self.config, require_calibrated=True)
            if not self.stream.get('diagnostics', {}).get('fusion_ready') or time.monotonic()-self.last_received > .5:
                raise RuntimeError('完整IMU数据流或时基尚未就绪')
            self.engine = InertialFusion(FusionConfig.from_dict(cfg['fusion']))
            self.armed = self.initializing = True
            self.pending.clear()
            self.last_engine = None
            self.runtime_error = ''
            self._record('filter_start', {'config_hash': self.config_hash, 'initial_state': cfg['initial_state']})
            return self.snapshot()

    def _halt(self, reason):
        self.armed = self.initializing = False
        self.pending.clear()
        self.engine = None
        self.last_engine = None
        self.runtime_error = reason

    def stop_filter(self, reason='user_stop'):
        with self.lock:
            self._halt(reason)
            self._record('filter_stop', {'reason': reason})
            return self.snapshot()

    def eye_frame(self, frame):
        with self.lock:
            self._record('eye_frame', frame)

    def decoded(self, result, eye_id, board_boot_id):
        with self.lock:
            self._record('optical_decode', {'eye_id': eye_id, 'board_boot_id': board_boot_id, 'decoded': result})
            if not self.armed or not self.adapter or not self.stream.get('epoch'):
                return
            if board_boot_id is None or str(board_boot_id) != str(self.stream.get('boot_id')):
                self.observation_result = {'accepted': 0, 'reason': 'optical_imu_boot_mismatch'}
                return
            configured_id = next((key for key, value in self.config['optical']['eyes'].items()
                                  if value['hardware_eye_index'] == eye_id), None)
            if configured_id is None:
                return
            batch = self.adapter.from_decoded(result, configured_id, self.stream['epoch'])
            if batch.get('time_s') is None:
                self.observation_result = {'accepted': 0, 'reason': batch.get('reason')}
                return
            batch['timing_uncertainty_s'] = self.stream.get('diagnostics', {}).get('timing_uncertainty_s') or .01
            if len(self.pending) == self.pending.maxlen:
                self.observation_result = {'accepted': 0, 'reason': 'optical_queue_overflow'}
                self.pending.popleft()
            self.pending.append(batch)

    def ingest(self, batch):
        """Process a checked high-rate batch; also used by integration replay tests."""
        with self.lock:
            self.stream = {k: copy.deepcopy(v) for k, v in batch.items() if k not in ('samples', 'optical_frames')}
            self._record('imu_metadata', self.stream)
            if batch.get('reset') and self.armed:
                self._halt(batch.get('reset_reason') or 'stream_reset')
            samples = batch.get('samples', [])
            if samples:
                self.last_received = time.monotonic()
                self.samples_received += len(samples)
                self.last_sample = samples[-1]
                self._record('imu_samples', samples)
            if not self.armed or not self.engine:
                return
            if samples and not batch.get('diagnostics', {}).get('fusion_ready'):
                self._halt('imu_timebase_not_ready')
                return
            if not samples and time.monotonic()-self.last_received > .5:
                self._halt('imu_stream_stale')
                return
            for sample in samples:
                if not sample.get('valid', True) or sample.get('saturated', False):
                    self._halt('invalid_or_saturated_imu')
                    return
                if self.initializing:
                    initial = self.config['initial_state']
                    self.engine.initialize(time_s=sample['time_s'], epoch=sample['epoch'],
                        **{key: initial[key] for key in ('p_m', 'v_mps', 'q_wxyz', 'bg_rps', 'ba_mps2', 'covariance_std')})
                    self.initializing = False
                propagation = self.engine.push_imu(sample)
                if not propagation.get('accepted'):
                    self.last_engine = self.engine.snapshot()
                    self.armed = False
                    self.runtime_error = 'imu_continuity_lost_requires_known_pose_restart'
                    return
            newest = samples[-1]['time_s'] if samples else (self.last_sample or {}).get('time_s', -1)
            pending = sorted(self.pending, key=lambda x: x['time_s'])
            self.pending.clear()
            for observation in pending:
                if observation['time_s'] > newest:
                    self.pending.append(observation)
                    continue
                self.observation_result = self.engine.push_bearings(observation)
                self._record('bearing_batch', observation)
            self.last_engine = self.engine.snapshot()
            self._record('estimate', self.last_engine)

    def start_recording(self, duration_s=30):
        if isinstance(duration_s, bool) or not isinstance(duration_s, (int, float)) or not 5 <= duration_s <= 120:
            raise ValueError('记录时长应为5～120秒')
        with self.lock:
            if self.record_file:
                raise RuntimeError('联合记录已经开始')
            if not self.stream.get('supported') or time.monotonic()-self.last_received > .5:
                raise RuntimeError('完整IMU数据流尚未就绪，不能把快照录成融合数据')
            self.record_root.mkdir(parents=True, exist_ok=True)
            name = datetime.now().strftime('%Y%m%d_%H%M%S_') + uuid.uuid4().hex[:8]
            folder = self.record_root / name
            folder.mkdir()
            self.record_path = folder / 'joint.jsonl'
            self.record_file = self.record_path.open('w', encoding='utf-8')
            self.record_counts = {}
            self.record_deadline = time.monotonic()+duration_s
            self._record('header', {'schema_version': 1, 'config': self.config, 'config_hash': self.config_hash,
                'device_id': self.monitor.device_id, 'duration_s': duration_s,
                'note': 'raw inertial samples and optical sweeps; no LED or servo command'})
            return self.snapshot()

    def _record(self, kind, data):
        if self.record_file:
            try:
                self.record_file.write(json.dumps({'type': kind, 'host_monotonic_s': time.monotonic(), 'data': data},
                                                  ensure_ascii=False, allow_nan=False)+'\n')
                self.record_counts[kind] = self.record_counts.get(kind, 0)+1
            except (OSError, ValueError) as error:
                try:
                    self.record_file.close()
                except OSError:
                    pass
                self.record_file = None
                self.runtime_error = 'recording_failed: '+str(error)
                self.last_record = None

    def stop_recording(self):
        with self.lock:
            if self.record_file:
                self._record('footer', {'counts': dict(self.record_counts), 'stream': self.stream})
                self.record_file.close()
                self.record_file = None
                self.last_record = {'path': str(self.record_path), 'counts': dict(self.record_counts),
                    'sha256': hashlib.sha256(self.record_path.read_bytes()).hexdigest()}
                self.record_path.with_name('summary.json').write_text(json.dumps(self.last_record, indent=2, ensure_ascii=False), encoding='utf-8')
            return self.snapshot()

    def export(self):
        with self.lock:
            if self.record_file or not self.last_record:
                raise RuntimeError('记录完成后才能下载')
            return Path(self.last_record['path']).read_bytes()

    def snapshot(self):
        with self.lock:
            age = time.monotonic()-self.last_received if self.last_received else None
            estimate = copy.deepcopy(self.last_engine)
            if estimate and (not self.armed or age is None or age > .5):
                estimate['valid'] = False
                estimate['reason'] = self.runtime_error or 'imu_stream_stale'
            return {'configured': self.config is not None, 'config_ready': bool(self.config) and not self.config_error,
                'config_error': self.config_error, 'config_hash': self.config_hash,
                'mode': (self.config or {}).get('fusion', {}).get('mode'),
                'active': self.armed, 'initializing': self.initializing, 'estimate': estimate,
                'stream': copy.deepcopy(self.stream), 'imu_age_s': age, 'imu_samples_received': self.samples_received,
                'observation_update': copy.deepcopy(self.observation_result), 'error': self.runtime_error,
                'recording': self.record_file is not None,
                'record_remaining_s': max(0, self.record_deadline-time.monotonic()) if self.record_file else 0,
                'record_counts': dict(self.record_counts), 'last_record': self.last_record}

    def run(self):
        from joint_capture import JointCaptureClient
        client = None
        session = None
        try:
            while not self.monitor.stop.is_set():
                started = time.monotonic()
                with self.monitor.lock:
                    identity = (self.monitor.url, self.monitor.generation)
                try:
                    if identity != session:
                        if client is not None:
                            client.close()
                        client = JointCaptureClient(identity[0], self.monitor.device_id, timeout=1.0)
                        if session is not None:
                            self.stop_filter('connection_changed')
                        session = identity
                    self.ingest(client.poll())
                except (OSError, ValueError, KeyError, TypeError, ArithmeticError, RuntimeError) as error:
                    with self.lock:
                        self.runtime_error = str(error)
                        if self.armed:
                            self._halt('stream_error: '+str(error))
                    self.monitor.stop.wait(.5)
                with self.lock:
                    if self.record_file and time.monotonic() >= self.record_deadline:
                        self.stop_recording()
                self.monitor.stop.wait(max(0, .04-(time.monotonic()-started)))
        finally:
            if client is not None:
                client.close()
            self.stop_recording()
