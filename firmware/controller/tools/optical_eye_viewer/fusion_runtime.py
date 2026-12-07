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
    def __init__(self, monitor, *, record_root=None, offline=False):
        self.monitor = monitor
        self.offline = offline
        self.lock = threading.RLock()
        self.record_root = Path(record_root or RECORD_ROOT)
        self.config = self.adapter = self.engine = None
        self.config_hash = None
        self.run_id = None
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
        self.record_started = 0.0
        self.record_counts = {}
        self.last_record = None
        self.hardware_metadata = {}
        self.stream_requested_until = 0.0

    def initialize_synthetic(self, config):
        """Use the production ingestion path in a transport-free offline instance.

        This does not relax start() or its measured-calibration requirement.
        The regular live worker can never use this initialization path.
        """
        from fusion_observations import load_config
        from inertial_fusion import FusionConfig, InertialFusion
        cfg = load_config(config)
        if not self.offline or cfg['provenance'] != 'synthetic':
            raise ValueError('合成初始化只允许离线实例和 synthetic 来源')
        self.configure(cfg)
        self.engine = InertialFusion(FusionConfig.from_dict(cfg['fusion']))
        initial = cfg['initial_state']
        self.engine.initialize(**{k:initial[k] for k in
            ('time_s','epoch','p_m','v_mps','q_wxyz','bg_rps','ba_mps2','covariance_std')})
        self.armed, self.initializing = True, False
        self.run_id = uuid.uuid4().hex
        self.runtime_error = ''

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

    def clear_configuration(self, reason='标定工程已修改，请重新应用已验收配置'):
        with self.lock:
            if self.armed or self.record_file:
                raise RuntimeError('请先停止融合并保存记录，再修改标定工程')
            self.config = self.adapter = self.config_hash = None
            self.config_error = reason
            self._halt('station_configuration_changed')
            self.runtime_error = reason
            return self.snapshot()

    def start(self, *, confirm_initial_pose=False):
        from fusion_observations import load_config
        from inertial_fusion import FusionConfig, InertialFusion
        with self.lock:
            if self.offline:
                raise ValueError('离线实例不能启动实机融合')
            if confirm_initial_pose is not True:
                raise ValueError('请确认当前实物姿态和位置与配置的初始状态一致')
            if self.armed:
                raise RuntimeError('融合已启动；重新确认初态前请先停止融合')
            if self.config is None:
                raise ValueError('请先载入实测标定配置')
            cfg = load_config(self.config, require_calibrated=True)
            if not self.stream.get('diagnostics', {}).get('fusion_ready') or time.monotonic()-self.last_received > .5:
                raise RuntimeError('完整IMU数据流或时基尚未就绪')
            self.engine = InertialFusion(FusionConfig.from_dict(cfg['fusion']))
            self.armed = self.initializing = True
            self.run_id = uuid.uuid4().hex
            self.pending.clear()
            self.last_engine = None
            self.runtime_error = ''
            self._record('filter_start', {'config_hash': self.config_hash, 'initial_state': cfg['initial_state']})
            return self.snapshot()

    def _halt(self, reason):
        if self.engine is not None:
            self.last_engine = self.engine.snapshot()
        self.armed = self.initializing = False
        self.pending.clear()
        self.engine = None
        self.runtime_error = reason
        self._record('filter_stop', {'reason': reason})

    def stop_filter(self, reason='user_stop'):
        with self.lock:
            self._halt(reason)
            return self.snapshot()

    def eye_frame(self, frame):
        with self.lock:
            self._record('eye_frame', frame)

    def metadata(self, kind, data):
        """Cache/record complete LED phase or eye ADC/gain metadata on change.

        The caller may hold monitor.lock: this method never acquires that lock.
        Its input is copied so later monitor updates cannot mutate the record.
        """
        if kind not in ('led_metadata', 'eye_metadata'):
            raise ValueError('metadata kind must be led_metadata or eye_metadata')
        snapshot = copy.deepcopy(data)
        with self.lock:
            if kind in self.hardware_metadata and self.hardware_metadata[kind] == snapshot:
                return False
            self.hardware_metadata[kind] = snapshot
            self._record(kind, snapshot)
            return True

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
            try:
                batch = self.adapter.from_decoded(result, configured_id, self.stream['epoch'])
            except Exception as error:
                # Optical decoding runs on a separate worker. A malformed
                # observation must not kill raw capture or inertial propagation.
                self.observation_result = {'accepted': False, 'reason': 'optical_adapter_error',
                                           'detail': str(error), 'eye_id': configured_id}
                self._record('optical_rejected', self.observation_result)
                return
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
            if self.armed and not batch.get('diagnostics', {}).get('fusion_ready'):
                self._halt('imu_timebase_not_ready')
            if self.armed and not samples and time.monotonic()-self.last_received > .5:
                self._halt('imu_stream_stale')
            if self.armed and self.initializing and samples:
                sample = samples[0]
                try:
                    if not sample.get('valid', True) or sample.get('saturated', False):
                        raise ValueError('invalid_or_saturated_imu')
                    initial = copy.deepcopy(self.config['initial_state'])
                    # The configured spatial pose must be confirmed *now*;
                    # its old example timestamp is never reused on the board.
                    initial.update(time_s=sample['time_s'], epoch=sample['epoch'])
                    self.engine.initialize(**{key: initial[key] for key in
                        ('time_s', 'epoch', 'p_m', 'v_mps', 'q_wxyz', 'bg_rps', 'ba_mps2', 'covariance_std')})
                    self.initializing = False
                    self._record('filter_initialize', {'initial_state': initial,
                        'anchor_sequence': sample['sequence'], 'config_hash': self.config_hash,
                        'confirmed_initial_pose': True})
                except (ValueError, KeyError, TypeError, ArithmeticError) as error:
                    self._halt('initialization_failed: '+str(error))
            # Record after the initialization event, including the anchor
            # sample. This is the exact order consumed by an offline replay.
            if samples:
                self._record('imu_samples', samples)
            if not self.armed or not self.engine:
                return
            for sample in samples:
                if not sample.get('valid', True) or sample.get('saturated', False):
                    self._halt('invalid_or_saturated_imu')
                    return
                propagation = self.engine.push_imu(sample)
                if not propagation.get('accepted'):
                    self._halt('imu_continuity_lost_requires_known_pose_restart: '+propagation.get('reason', 'unknown'))
                    return
            newest = samples[-1]['time_s'] if samples else (self.last_sample or {}).get('time_s', -1)
            pending = sorted(self.pending, key=lambda x: x['time_s'])
            self.pending.clear()
            for observation in pending:
                if observation['window_end_s'] > newest:
                    self.pending.append(observation)
                    continue
                self.observation_result = self.engine.push_bearings(observation)
                self._record('bearing_batch', observation)
            self.last_engine = self.engine.snapshot()
            self._record('estimate', self.last_engine)

    def start_recording(self, duration_s=None):
        if duration_s is not None and (isinstance(duration_s, bool) or not isinstance(duration_s, (int, float)) or not 5 <= duration_s <= 120):
            raise ValueError('记录时长应为5～120秒')
        # Raw acquisition is idle until configuration or an explicit recording
        # request needs it. Warm the real stream before opening a record file.
        with self.lock:
            ready = self.stream.get('supported') and time.monotonic()-self.last_received <= .5
            if not ready:
                self.stream_requested_until = time.monotonic()+4
        if not ready and not self.offline:
            deadline = time.monotonic()+3
            while time.monotonic()<deadline and not self.monitor.stop.wait(.02):
                with self.lock:
                    if self.stream.get('supported') and time.monotonic()-self.last_received <= .5:
                        break
        # Keep the sole lock ordering monitor -> fusion. In particular, never
        # fetch monitor metadata while holding self.lock: viewer workers feed
        # eye frames while holding monitor.lock and could deadlock with that.
        with self.monitor.lock:
            for attribute, kind in (('led', 'led_metadata'), ('eyes', 'eye_metadata')):
                if hasattr(self.monitor, attribute):
                    self.metadata(kind, getattr(self.monitor, attribute))
        with self.lock:
            if self.record_file:
                raise RuntimeError('联合记录已经开始')
            if self.armed:
                raise RuntimeError('为保存完整可重放历史，请先停止融合、开始记录，再确认当前初态并启动融合')
            if not self.stream.get('supported') or time.monotonic()-self.last_received > .5:
                raise RuntimeError('完整IMU数据流尚未就绪，不能把快照录成融合数据')
            self.record_root.mkdir(parents=True, exist_ok=True)
            name = datetime.now().strftime('%Y%m%d_%H%M%S_') + uuid.uuid4().hex[:8]
            folder = self.record_root / name
            folder.mkdir()
            self.record_path = folder / 'joint.jsonl'
            self.record_file = self.record_path.open('w', encoding='utf-8')
            self.record_counts = {}
            self.record_started = time.monotonic()
            self.record_deadline = self.record_started+duration_s if duration_s is not None else 0.0
            self._record('header', {'schema_version': 2, 'config': self.config, 'config_hash': self.config_hash,
                'device_id': self.monitor.device_id, 'duration_s': duration_s,
                'replay_policy': 'record_before_filter_start',
                'note': 'raw inertial samples and optical sweeps; no LED or servo command'})
            for kind, data in self.hardware_metadata.items():
                self._record(kind, data)
            return self.snapshot()

    def _record(self, kind, data):
        if self.record_file:
            try:
                self.record_file.write(json.dumps({'type': kind, 'host_monotonic_s': time.monotonic(), 'data': data},
                                                  ensure_ascii=False, allow_nan=False)+'\n')
                self.record_counts[kind] = self.record_counts.get(kind, 0)+1
            except (OSError, ValueError, TypeError) as error:
                try:
                    self.record_file.close()
                except (OSError, ValueError):
                    pass
                self.record_file = None
                self.runtime_error = 'recording_failed: '+str(error)
                self.last_record = None

    def stop_recording(self):
        with self.lock:
            if self.record_file:
                self._record('footer', {'counts': dict(self.record_counts), 'stream': self.stream})
                # A failed footer write may already have closed the stream.
                if self.record_file is not None:
                    record_file, self.record_file = self.record_file, None
                    try:
                        record_file.close()
                        digest = hashlib.sha256()
                        with self.record_path.open('rb') as source:
                            for chunk in iter(lambda: source.read(1024*1024), b''):
                                digest.update(chunk)
                        result = {'path': str(self.record_path), 'counts': dict(self.record_counts),
                            'sha256': digest.hexdigest()}
                        self.record_path.with_name('summary.json').write_text(
                            json.dumps(result, indent=2, ensure_ascii=False), encoding='utf-8')
                        self.last_record = result
                    except (OSError, ValueError) as error:
                        self.runtime_error = 'recording_failed: '+str(error)
                        self.last_record = None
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
                'attitude_mode': (self.config or {}).get('fusion', {}).get('attitude_mode', 'joint'),
                'max_bearing_residual_deg': math.degrees((self.config or {}).get('fusion', {}).get('max_bearing_residual_rad', math.pi)),
                'optical_gates': {eye_id: {key: opt['gates'][key] for key in ('minimum_amplitude_v','minimum_amplitude_snr')}
                                  for eye_id,opt in (self.config or {}).get('optical',{}).get('eyes',{}).items()},
                'active': self.armed, 'run_id': self.run_id if self.armed else None,
                'initializing': self.initializing, 'estimate': estimate,
                'stream': copy.deepcopy(self.stream), 'imu_age_s': age, 'imu_samples_received': self.samples_received,
                'observation_update': copy.deepcopy(self.observation_result), 'error': self.runtime_error,
                'recording': self.record_file is not None,
                'record_path': str(self.record_path) if self.record_file is not None else None,
                'record_remaining_s': max(0, self.record_deadline-time.monotonic()) if self.record_file and self.record_deadline else None,
                'record_elapsed_s': max(0, time.monotonic()-self.record_started) if self.record_file else 0,
                'record_stop_mode': 'manual' if not self.record_deadline else 'timed',
                'record_counts': dict(self.record_counts), 'last_record': self.last_record}

    def run(self, *, stream_when_configured=True):
        if self.offline:
            raise RuntimeError('离线实例没有设备传输线程')
        from joint_capture import JointCaptureClient
        client = None
        session = None
        try:
            while not self.monitor.stop.is_set():
                started = time.monotonic()
                with self.lock:
                    needed = ((stream_when_configured and self.config is not None) or
                              self.armed or self.initializing or
                              self.record_file is not None or started < self.stream_requested_until)
                if not needed:
                    if client is not None:
                        client.close()
                        client, session = None, None
                    self.monitor.stop.wait(.1)
                    continue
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
                    if self.record_file and self.record_deadline and time.monotonic() >= self.record_deadline:
                        self.stop_recording()
                self.monitor.stop.wait(max(0, .04-(time.monotonic()-started)))
        finally:
            if client is not None:
                client.close()
            self.stop_recording()
