"""Replay a runtime joint.jsonl in recorded arrival order, without hardware.

python fusion_replay.py RECORD --output NEW_DIRECTORY [--beacon-id beacon1]
python fusion_replay.py --demo NEW_DIRECTORY

Truth, if supplied, is scored only AFTER all filters finish and is never fed
to initialization or corrections. Unconfigured/raw-only recordings produce a
quality summary, never an invented position. Synthetic data requires the
explicit --allow-synthetic flag and remains labelled synthetic in every output.
"""
from __future__ import annotations

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import copy
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics


STATE_FIELDS = ('time_s', 'epoch', 'p_m', 'v_mps', 'q_wxyz', 'bg_rps',
                'ba_mps2', 'covariance_std')
VARIANTS = ('imu_only', 'imu_single_beacon', 'imu_all_bearings')


class RecordingError(ValueError):
    pass


def config_digest(config):
    return hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()


def _finite(value):
    return (not isinstance(value, bool) and isinstance(value, (int, float))
            and math.isfinite(value))


def _vector(value, size=3):
    return isinstance(value, list) and len(value) == size and all(_finite(x) for x in value)


def read_recording(path):
    path = Path(path)
    raw = path.read_bytes()
    events = []
    for number, line in enumerate(raw.decode('utf-8-sig').splitlines(), 1):
        if not line.strip():
            continue
        try:
            event = json.loads(line, parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
        except (ValueError, TypeError) as error:
            raise RecordingError(f'line {number}: invalid JSON: {error}') from error
        if not isinstance(event, dict) or not isinstance(event.get('type'), str) or 'data' not in event:
            raise RecordingError(f'line {number}: not a runtime joint event; legacy snapshots are not full IMU streams')
        if not _finite(event.get('host_monotonic_s')):
            raise RecordingError(f'line {number}: missing finite arrival timestamp')
        events.append({**event, 'line': number})
    if not events or events[0]['type'] != 'header':
        raise RecordingError('missing joint recording header; legacy low-rate snapshots cannot be integrated')
    header = events[0]['data']
    if not isinstance(header, dict) or header.get('schema_version') not in (1, 2):
        raise RecordingError('unsupported joint recording schema')
    if sum(e['type'] == 'header' for e in events) != 1:
        raise RecordingError('multiple headers: concatenate neither sessions nor epochs')
    return events, {'source': str(path.resolve()), 'sourceSHA256': hashlib.sha256(raw).hexdigest(),
                    'source_bytes': len(raw), 'schema_version': header['schema_version']}


def quality_summary(events):
    counts = Counter(e['type'] for e in events)
    stats = defaultdict(lambda: {'samples': 0, 'valid_samples': 0, 'sequence_gaps': 0,
                                'time_reversals': 0, 'intervals': [], 'first_time_s': None,
                                'last_time_s': None})
    last_by_epoch = {}
    incomplete = invalid = total = 0
    raw_fields_missing = Counter()
    decode_reasons, observation_reasons = Counter(), Counter()
    resets, metadata_count, ready_metadata_count = [], 0, 0
    timestamp_kinds, timing_uncertainties = set(), []
    fixed_latency_calibrated = []
    for event in events:
        data, kind = event['data'], event['type']
        if kind == 'imu_metadata':
            metadata_count += 1
            if isinstance(data, dict):
                diagnostics = data.get('diagnostics', {})
                ready_metadata_count += bool(data.get('supported') and diagnostics.get('fusion_ready'))
                if diagnostics.get('timestamp_kind'):
                    timestamp_kinds.add(str(diagnostics['timestamp_kind']))
                if _finite(diagnostics.get('timing_uncertainty_s')):
                    timing_uncertainties.append(diagnostics['timing_uncertainty_s'])
                if 'fixed_latency_calibrated' in diagnostics:
                    fixed_latency_calibrated.append(diagnostics['fixed_latency_calibrated'] is True)
                if data.get('reset'):
                    resets.append({'line': event['line'], 'reason': data.get('reset_reason'),
                                   'epoch': data.get('epoch')})
        elif kind == 'imu_samples':
            if not isinstance(data, list):
                raise RecordingError(f"line {event['line']}: imu_samples must be an array")
            for sample in data:
                total += 1
                if not isinstance(sample, dict):
                    raise RecordingError(f"line {event['line']}: invalid IMU sample")
                complete = (_vector(sample.get('accel_mps2')) and _vector(sample.get('gyro_rps'))
                            and isinstance(sample.get('sequence'), int) and not isinstance(sample.get('sequence'), bool)
                            and isinstance(sample.get('epoch'), (int, str)))
                # Original sensor timestamps and all six raw axes distinguish the
                # FIFO stream from a decimated attitude/status snapshot.
                for key in ('sensor_time_us', 'dt_us', 'timebase_ready', 'raw_accel_mps2', 'raw_gyro_rps'):
                    if key not in sample:
                        raw_fields_missing[key] += 1
                        complete = False
                if not _finite(sample.get('sensor_time_us')) or not _finite(sample.get('dt_us')) or sample.get('dt_us', 0) <= 0:
                    complete = False
                if 'raw_accel_mps2' in sample and not _vector(sample['raw_accel_mps2']):
                    complete = False
                if 'raw_gyro_rps' in sample and not _vector(sample['raw_gyro_rps']):
                    complete = False
                incomplete += not complete
                valid = bool(sample.get('valid') and sample.get('timebase_ready')
                             and not sample.get('saturated') and _finite(sample.get('time_s')))
                invalid += not valid
                epoch = str(sample.get('epoch'))
                item = stats[epoch]
                item['samples'] += 1
                item['valid_samples'] += valid
                if not valid:
                    continue
                t, sequence = sample['time_s'], sample.get('sequence')
                if item['first_time_s'] is None:
                    item['first_time_s'] = t
                item['last_time_s'] = t
                previous = last_by_epoch.get(epoch)
                if previous:
                    dt = t - previous[0]
                    if dt <= 0:
                        item['time_reversals'] += 1
                    else:
                        item['intervals'].append(dt)
                    if isinstance(sequence, int) and isinstance(previous[1], int) and sequence != previous[1] + 1:
                        item['sequence_gaps'] += 1
                last_by_epoch[epoch] = (t, sequence)
        elif kind == 'optical_decode' and isinstance(data, dict):
            decoded = data.get('decoded', {})
            decode_reasons[str(decoded.get('reason', 'unspecified'))] += 1
        elif kind == 'bearing_batch' and isinstance(data, dict):
            for observation in data.get('observations', []):
                observation_reasons[str(observation.get('reason', 'valid' if observation.get('valid') else 'invalid'))] += 1
    for item in stats.values():
        intervals = item.pop('intervals')
        item['median_rate_hz'] = 1 / statistics.median(intervals) if intervals else None
        item['max_interval_s'] = max(intervals) if intervals else None
    low_rate = any(s['median_rate_hz'] is not None and s['median_rate_hz'] < 50 for s in stats.values())
    arrival_reversals = sum(b['host_monotonic_s'] < a['host_monotonic_s'] for a, b in zip(events, events[1:]))
    return {'event_counts': dict(counts), 'imu_samples': total, 'invalid_imu_samples': invalid,
            'incomplete_imu_samples': incomplete, 'missing_full_stream_fields': dict(raw_fields_missing),
            'epochs': dict(stats), 'low_rate_snapshot_detected': low_rate,
            'arrival_time_reversals': arrival_reversals, 'resets': resets,
            'metadata_events': metadata_count, 'ready_metadata_events': ready_metadata_count,
            'timestamp_kinds': sorted(timestamp_kinds),
            'max_reported_timing_uncertainty_s': max(timing_uncertainties, default=None),
            'fixed_latency_calibrated': all(fixed_latency_calibrated) if fixed_latency_calibrated else None,
            'complete_sensor_stream': total > 0 and incomplete == 0 and not low_rate,
            'optical_decode_reasons': dict(decode_reasons),
            'bearing_observation_reasons': dict(observation_reasons),
            'footer_present': bool(counts.get('footer'))}


def _configured(header, allow_synthetic):
    from fusion_observations import load_config
    if header.get('config') is None:
        return None, 'missing_measured_calibration'
    try:
        config = load_config(header['config'])
        if config['provenance'] == 'synthetic':
            if not allow_synthetic:
                return None, 'synthetic_requires_explicit_allow_synthetic'
        else:
            load_config(config, require_calibrated=True)
    except (ValueError, KeyError, TypeError) as error:
        return None, 'unusable_calibration: ' + str(error)
    expected = config_digest(header['config'])
    if header.get('config_hash') != expected:
        return None, 'config_hash_mismatch'
    return config, None


def _row(snapshot, event, variant, segment, sequence, provenance, event_kind):
    result = {'variant': variant, 'provenance': provenance, 'segment': segment,
              'event_line': event['line'], 'event_kind': event_kind,
              'arrival_monotonic_s': event['host_monotonic_s'], 'epoch': snapshot['epoch'],
              'time_s': snapshot['time_s'], 'sequence': sequence,
              'mode': snapshot['mode'], 'prediction_only': snapshot['prediction_only'],
              'pose_jacobian_rank': snapshot.get('instantaneous_pose_jacobian_rank'),
              'accepted_imu_count': snapshot['accepted_imu_count'],
              'accepted_bearing_count': snapshot['accepted_bearing_count']}
    for source, names in (('p_m', ('p_x_m', 'p_y_m', 'p_z_m')),
                          ('v_mps', ('v_x_mps', 'v_y_mps', 'v_z_mps')),
                          ('q_wxyz', ('q_w', 'q_x', 'q_y', 'q_z')),
                          ('position_std_m', ('sigma_x_m', 'sigma_y_m', 'sigma_z_m'))):
        result.update(zip(names, snapshot[source]))
    return result


def _run_variant(events, config, variant, beacon_id):
    from inertial_fusion import FusionConfig, InertialFusion
    engine = None
    segment = 0
    pending_anchor = None
    ready = False
    metadata_epoch = None
    rows, segments, decisions = [], [], []
    ignored = Counter()
    original_checks = {'checked': 0, 'mismatches': 0, 'max_state_absolute_difference': 0.0,
                       'applies_to': 'all-bearings variant only; independent truth is separate'}
    sequence = None

    def close(reason, line):
        nonlocal engine, pending_anchor
        if engine is not None:
            segments.append({'segment': segment, 'end_reason': reason, 'end_line': line,
                             'final': engine.snapshot()})
        engine = None
        pending_anchor = None

    for event in events:
        kind, data = event['type'], event['data']
        if kind == 'imu_metadata':
            ready = bool(data.get('supported') and data.get('diagnostics', {}).get('fusion_ready'))
            metadata_epoch = data.get('epoch')
            if data.get('reset'):
                close('stream_reset: ' + str(data.get('reset_reason')), event['line'])
            elif not ready and engine is not None:
                close('imu_stream_not_ready', event['line'])
        elif kind in ('filter_stop', 'filter_reset'):
            close(str(data.get('reason', kind)), event['line'])
        elif kind == 'filter_start':
            # A start request alone never authorizes a guessed time or epoch.
            close('new_filter_start', event['line'])
        elif kind == 'filter_initialize':
            close('new_explicit_initialization', event['line'])
            initial = data.get('initial_state')
            if (data.get('confirmed_initial_pose') is not True or not isinstance(initial, dict)
                    or any(key not in initial for key in STATE_FIELDS)
                    or data.get('config_hash') != events[0]['data']['config_hash']):
                ignored['invalid_initialization_anchor'] += 1
                continue
            pending_anchor = copy.deepcopy(data)
        elif kind == 'imu_samples':
            for sample in data:
                if pending_anchor is not None:
                    initial = pending_anchor['initial_state']
                    matches = (sample.get('sequence') == pending_anchor.get('anchor_sequence')
                               and sample.get('epoch') == initial['epoch']
                               and _finite(sample.get('time_s')) and _finite(initial['time_s'])
                               and abs(sample['time_s'] - initial['time_s']) < 1e-9)
                    if not matches:
                        ignored['anchor_not_first_received_sample'] += 1
                        pending_anchor = None
                        continue
                    if not ready or sample.get('epoch') != metadata_epoch:
                        ignored['anchor_stream_not_ready'] += 1
                        pending_anchor = None
                        continue
                    try:
                        engine = InertialFusion(FusionConfig.from_dict(config['fusion']))
                        engine.initialize(**{key: initial[key] for key in STATE_FIELDS})
                    except (ValueError, TypeError) as error:
                        ignored['invalid_initial_state'] += 1
                        decisions.append({'line': event['line'], 'type': 'initialization_rejected', 'reason': str(error)})
                        engine = None
                    pending_anchor = None
                    if engine is not None:
                        segment += 1
                if engine is None:
                    ignored['imu_without_anchor'] += 1
                    continue
                if (not sample.get('valid') or not sample.get('timebase_ready') or sample.get('saturated')):
                    close('invalid_or_saturated_imu', event['line'])
                    continue
                result = engine.push_imu(sample)
                if not result.get('accepted'):
                    decisions.append({'line': event['line'], 'type': 'imu_rejected', 'result': result})
                    close(result.get('reason', 'imu_rejected'), event['line'])
                    continue
                sequence = sample['sequence']
                rows.append(_row(engine.snapshot(), event, variant, segment, sequence,
                                 config['provenance'], 'imu'))
        elif kind == 'bearing_batch':
            if engine is None:
                ignored['bearing_without_anchor'] += 1
                continue
            if variant == 'imu_only':
                ignored['bearing_excluded_by_variant'] += 1
                continue
            batch = copy.deepcopy(data)
            if variant == 'imu_single_beacon':
                batch['observations'] = [o for o in batch.get('observations', []) if str(o.get('beacon_id')) == beacon_id]
            # No sorting by measurement time: a late factor must be processed as
            # late, using the core's delayed replay and covariance bookkeeping.
            result = engine.push_bearings(batch)
            decisions.append({'line': event['line'], 'type': 'bearing_result', 'result': result,
                              'measurement_time_s': batch.get('time_s'),
                              'arrival_monotonic_s': event['host_monotonic_s']})
            rows.append(_row(engine.snapshot(), event, variant, segment, sequence,
                             config['provenance'], 'bearing'))
        elif kind == 'estimate' and variant == 'imu_all_bearings' and engine is not None:
            actual = engine.snapshot()
            original_checks['checked'] += 1
            comparable = data.get('epoch') == actual['epoch'] and data.get('time_s') == actual['time_s']
            differences = []
            for key in ('p_m', 'v_mps', 'q_wxyz', 'bg_rps', 'ba_mps2', 'covariance_std'):
                expected = data.get(key)
                if not _vector(expected, len(actual[key])):
                    comparable = False
                    continue
                differences.extend(abs(a-b) for a, b in zip(expected, actual[key]))
            maximum = max(differences, default=0.)
            original_checks['max_state_absolute_difference'] = max(original_checks['max_state_absolute_difference'], maximum)
            if not comparable or maximum > 1e-8:
                original_checks['mismatches'] += 1
                decisions.append({'line': event['line'], 'type': 'recorded_estimate_mismatch',
                                  'max_state_absolute_difference': maximum})
    close('end_of_recording', events[-1]['line'])
    counters = Counter()
    rejections = Counter()
    for item in segments:
        final = item['final']
        for key in ('accepted_imu_count', 'accepted_bearing_count', 'accepted_batch_count', 'delayed_replay_count'):
            counters[key] += final.get(key, 0)
        rejections.update(final.get('rejection_counts', {}))
    return rows, {'variant': variant, 'single_beacon_id': beacon_id if variant == 'imu_single_beacon' else None,
                  'segments': segments, 'counts': dict(counters), 'rejection_counts': dict(rejections),
                  'ignored_counts': dict(ignored), 'decisions': decisions, 'output_rows': len(rows),
                  'recorded_estimate_consistency': original_checks}


def score_truth(path, rows_by_variant, max_gap_s=.1):
    """Independent scoring stage. It has no reference to any live filter."""
    path = Path(path)
    raw = path.read_bytes()
    lines = [json.loads(line) for line in raw.decode('utf-8-sig').splitlines() if line.strip()]
    if not lines or lines[0].get('type') != 'truth_header':
        raise RecordingError('truth requires a truth_header with source/frame/units/independent declarations')
    header = lines[0].get('data', {})
    if (header.get('independent') is not True or header.get('frame') != 'configured_world'
            or header.get('units') != 'm' or not isinstance(header.get('source'), str) or not header['source'].strip()):
        raise RecordingError('truth must declare independent=true, configured_world frame, metre units and source')
    groups = defaultdict(list)
    for line in lines[1:]:
        data = line.get('data', {})
        if line.get('type') != 'truth' or not _finite(data.get('time_s')) or not _vector(data.get('p_m')) or 'epoch' not in data:
            raise RecordingError('invalid truth row; explicit epoch/time_s/p_m required')
        groups[str(data['epoch'])].append(data)
    for group in groups.values():
        group.sort(key=lambda row: row['time_s'])
        if any(b['time_s'] <= a['time_s'] for a, b in zip(group, group[1:])):
            raise RecordingError('duplicate truth time within epoch')
    times = {key: [row['time_s'] for row in group] for key, group in groups.items()}
    metrics = {}
    for variant, rows in rows_by_variant.items():
        # Use the final causal estimate at each received IMU time. The bearing
        # correction at that arrival may replace that time's earlier IMU row.
        unique = {(row['segment'], str(row['epoch']), row['time_s']): row for row in rows}
        errors = []
        for (_, epoch, timestamp), row in unique.items():
            group, ticks = groups.get(epoch, []), times.get(epoch, [])
            pos = bisect_left(ticks, timestamp)
            if pos < len(ticks) and abs(ticks[pos] - timestamp) < 1e-9:
                target = group[pos]['p_m']
            elif pos == 0 or pos == len(ticks) or ticks[pos] - ticks[pos-1] > max_gap_s:
                continue
            else:
                alpha = (timestamp - ticks[pos-1]) / (ticks[pos] - ticks[pos-1])
                target = [a+(b-a)*alpha for a, b in zip(group[pos-1]['p_m'], group[pos]['p_m'])]
            errors.append(math.sqrt(sum((row[name]-target[index])**2 for index, name in enumerate(('p_x_m','p_y_m','p_z_m')))))
        metrics[variant] = {'matched_samples': len(errors), 'available_samples': len(unique),
                            'position_rmse_m': math.sqrt(sum(x*x for x in errors)/len(errors)) if errors else None,
                            'position_max_error_m': max(errors) if errors else None}
    return {'source': str(path.resolve()), 'sourceSHA256': hashlib.sha256(raw).hexdigest(),
            'declaration': header, 'verification': 'independence and common frame are source declarations, not verified by replay',
            'max_interpolation_gap_s': max_gap_s, 'alignment_fitted': False,
            'truth_used_for_filter': False, 'metrics': metrics}


def replay(recording, output, *, beacon_id=None, allow_synthetic=False, truth=None):
    events, source = read_recording(recording)
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise RecordingError('output directory is not empty; use a new path to preserve previous evidence')
    output.mkdir(parents=True, exist_ok=True)
    quality = quality_summary(events)
    header = events[0]['data']
    config, config_issue = _configured(header, allow_synthetic)
    issues = []
    if not quality['complete_sensor_stream']:
        issues.append('legacy_or_incomplete_imu_stream_no_integration')
    if not quality['ready_metadata_events']:
        issues.append('missing_ready_joint_stream_metadata')
    if quality['arrival_time_reversals']:
        issues.append('arrival_order_corrupt')
    if config_issue:
        issues.append(config_issue)
    if not quality['event_counts'].get('filter_initialize'):
        issues.append('missing_actual_initialization_anchor')
    summary = {**source, 'status': 'quality_only' if issues else 'replayed', 'issues': issues,
               'quality': quality, 'provenance': (header.get('config') or {}).get('provenance', 'unconfigured'),
               'config_hash': header.get('config_hash'), 'installation_mode': config['fusion']['mode'] if config else None,
               'ordering': 'original file/arrival order; no timestamp sorting of measurements',
               'optical_source': 'recorded bearing_batch after calibrated adapter and runtime queue',
               'raw_optical_policy': 'eye_frame and optical_decode counted for quality; never double-applied as bearings',
               'accuracy_claim': 'none without independent truth; synthetic truth is software evidence only',
               'implementationSHA256': {name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                                        for name in ('fusion_replay.py', 'inertial_fusion.py', 'fusion_observations.py')},
               'variants': {}, 'truth_score': None}
    if not issues:
        keys = sorted(config['fusion']['beacons'])
        beacon_id = str(beacon_id) if beacon_id is not None else keys[0]
        if beacon_id not in keys:
            raise RecordingError('single-beacon comparison id is absent from calibrated beacon coordinates')
        rows_by_variant = {}
        for variant in VARIANTS:
            rows, report = _run_variant(events, config, variant, beacon_id)
            rows_by_variant[variant] = rows
            path = output / (variant + '.csv')
            with path.open('w', newline='', encoding='utf-8-sig') as file:
                if rows:
                    writer = csv.DictWriter(file, fieldnames=list(rows[0]))
                    writer.writeheader()
                    writer.writerows(rows)
            report['csv'] = path.name
            report['csvSHA256'] = hashlib.sha256(path.read_bytes()).hexdigest()
            summary['variants'][variant] = report
        if not any(summary['variants'][key]['segments'] for key in VARIANTS):
            summary['status'] = 'quality_only'
            summary['issues'].append('no_valid_initialization_segment')
        if truth is not None:
            summary['truth_score'] = score_truth(truth, rows_by_variant)
    elif truth is not None:
        summary['issues'].append('truth_not_scored_without_valid_replay')
    (output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    return summary


def demo(output):
    """Make a deterministic, explicitly SYNTHETIC runtime-format recording."""
    from fusion_observations import example_config
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise RecordingError('demo output must be empty')
    output.mkdir(parents=True, exist_ok=True)
    config = example_config('moving_beacons', synthetic=True)
    digest = config_digest(config)
    epoch = 'synthetic_epoch'
    initial = {key: config['initial_state'][key] for key in STATE_FIELDS}
    records, truths = [], []

    def emit(kind, data, arrival):
        records.append({'type': kind, 'host_monotonic_s': arrival, 'data': data})

    emit('header', {'schema_version': 2, 'config': config, 'config_hash': digest,
                    'device_id': 'SYNTHETIC_NO_HARDWARE', 'replay_policy': 'record_before_filter_start'}, 0.)
    emit('filter_start', {'config_hash': digest, 'initial_state': config['initial_state']}, 0.)
    emit('imu_metadata', {'supported': True, 'epoch': epoch, 'reset': False,
                         'diagnostics': {'fusion_ready': True}}, 0.)
    emit('filter_initialize', {'config_hash': digest, 'initial_state': initial,
                              'anchor_sequence': 0, 'confirmed_initial_pose': True}, 0.)
    for sequence in range(401):
        timestamp = sequence / 100.
        sample = {'time_s': timestamp, 'epoch': epoch, 'sequence': sequence,
                  'accel_mps2': [.025, 0., 9.80665], 'gyro_rps': [0., 0., .002],
                  'raw_accel_mps2': [.025, 0., 9.80665], 'raw_gyro_rps': [0., 0., .002],
                  'sensor_time_us': sequence*10000, 'dt_us': 10000, 'timebase_ready': True,
                  'valid': True, 'saturated': False}
        emit('imu_samples', [sample], timestamp)
        truths.append({'type': 'truth', 'data': {'epoch': epoch, 'time_s': timestamp, 'p_m': [0., 0., 2.]}})
        if sequence >= 60 and sequence % 40 == 20:
            measurement = timestamp - .2
            observations = []
            for eye_id, eye in config['fusion']['eyes'].items():
                for beacon_id, beacon in config['fusion']['beacons'].items():
                    ray = [a+b-c for a,b,c in zip([0.,0.,2.], beacon['position_body_m'], eye['p_world_m'])]
                    norm = math.sqrt(sum(x*x for x in ray))
                    observations.append({'eye_id': eye_id, 'beacon_id': beacon_id,
                        'direction_eye': [x/norm for x in ray], 'sigma_rad': .005,
                        'valid': True, 'calibrated': True, 'gain_generation': 0, 'saturated': False})
            # A visible-modality change and an invalid bright-eye observation.
            if 1.0 <= timestamp < 1.8:
                observations = [o for o in observations if o['eye_id'] == 'eye0']
            if 2.0 <= timestamp < 2.8:
                for observation in observations:
                    observation['valid'] = False
                    observation['saturated'] = True
            emit('bearing_batch', {'epoch': epoch, 'time_s': measurement,
                'window_start_s': measurement-.1, 'window_end_s': measurement+.1,
                'timing_uncertainty_s': .0025, 'observations': observations}, timestamp)
    emit('filter_stop', {'reason': 'synthetic_demo_end'}, 4.)
    emit('footer', {'note': 'SYNTHETIC, no energized hardware measurements'}, 4.)
    source = output/'joint.jsonl'
    source.write_text(''.join(json.dumps(row)+'\n' for row in records), encoding='utf-8')
    truth = output/'truth.jsonl'
    truth.write_text(json.dumps({'type': 'truth_header', 'data': {'independent': True,
        'frame': 'configured_world', 'units': 'm', 'source': 'SYNTHETIC stationary analytic truth; not measured'}})+'\n'+
        ''.join(json.dumps(row)+'\n' for row in truths), encoding='utf-8')
    return replay(source, output/'comparison', allow_synthetic=True, truth=truth)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', nargs='?', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--beacon-id')
    parser.add_argument('--allow-synthetic', action='store_true')
    parser.add_argument('--truth', type=Path)
    parser.add_argument('--demo', type=Path)
    args = parser.parse_args()
    try:
        if args.demo:
            if args.recording or args.output or args.truth:
                parser.error('--demo cannot be combined with recording/output/truth')
            result = demo(args.demo)
        else:
            if not args.recording or not args.output:
                parser.error('recording and --output required')
            result = replay(args.recording, args.output, beacon_id=args.beacon_id,
                            allow_synthetic=args.allow_synthetic, truth=args.truth)
    except (RecordingError, OSError, ValueError, ImportError) as error:
        parser.exit(2, f'Replay failed: {error}\n')
    print(json.dumps({'status': result['status'], 'sourceSHA256': result['sourceSHA256'],
                      'issues': result['issues'], 'truth_score': result['truth_score']}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
