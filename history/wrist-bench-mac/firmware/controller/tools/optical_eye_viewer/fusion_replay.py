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
VARIANTS = ('imu_only', 'imu_single_beacon', 'imu_two_beacons', 'imu_all_bearings')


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


def _read_json_evidence(path):
    raw = Path(path).read_bytes()
    value = json.loads(raw.decode('utf-8-sig'))
    if not isinstance(value, dict):
        raise RecordingError('configuration/anchor must be JSON objects')
    return value, {'path':str(Path(path).resolve()),'sha256':hashlib.sha256(raw).hexdigest()}


def prepare_raw_replay(events, source, config_path, anchor_path, allow_synthetic=False):
    """Re-adapt raw decoder output after later calibration, with a declared anchor.

    Recorded live filter starts/stops/estimates/bearings belong to the old model
    and are ignored. Acquisition reset metadata remains authoritative. Exactly
    one independently supplied initial anchor is allowed; a reset never reuses it.
    """
    from fusion_observations import BearingAdapter
    config_raw, config_source = _read_json_evidence(config_path)
    anchor, anchor_source = _read_json_evidence(anchor_path)
    if (anchor.get('schema_version') != 1 or anchor.get('independent') is not True
            or not isinstance(anchor.get('source'),str) or not anchor['source'].strip()
            or anchor.get('confirmed_initial_pose') is not True):
        raise RecordingError('anchor requires schema_version=1, independent=true, source and confirmed_initial_pose=true')
    if anchor.get('source_recording_sha256') != source['sourceSHA256']:
        raise RecordingError('anchor is not bound to this raw recording SHA256')
    initial = anchor.get('initial_state')
    if not isinstance(initial,dict) or any(key not in initial for key in STATE_FIELDS):
        raise RecordingError('anchor must explicitly supply complete initial state, including velocity, biases and covariance')
    if not _finite(initial['time_s']) or not isinstance(initial['epoch'],(str,int)) or isinstance(initial['epoch'],bool):
        raise RecordingError('anchor needs an exact finite sensor time and epoch')
    config_candidate = copy.deepcopy(config_raw)
    config_candidate['initial_state'] = {**{key:initial[key] for key in STATE_FIELDS},'source':anchor['source']}
    config_header = {'config':config_candidate,'config_hash':config_digest(config_candidate)}
    config, issue = _configured(config_header, allow_synthetic)
    if issue:
        raise RecordingError(issue)
    sequence = anchor.get('anchor_sequence')
    if not isinstance(sequence,int) or isinstance(sequence,bool) or sequence < 0:
        raise RecordingError('anchor_sequence must be an explicit nonnegative sensor sequence')
    matches = [sample for event in events if event['type']=='imu_samples' for sample in event['data']
               if sample.get('sequence')==sequence and sample.get('epoch')==initial['epoch']
               and _finite(sample.get('time_s')) and abs(sample['time_s']-initial['time_s']) < 1e-9]
    if len(matches) != 1 or not matches[0].get('valid') or matches[0].get('saturated') or not matches[0].get('timebase_ready'):
        raise RecordingError('anchor must match exactly one valid full-rate sample in this recording')
    # Validate the full independently declared state before deriving any inputs.
    from inertial_fusion import FusionConfig, InertialFusion
    validator = InertialFusion(FusionConfig.from_dict(config['fusion']))
    validator.initialize(**{key:initial[key] for key in STATE_FIELDS})
    adapter = BearingAdapter(config)
    digest = config_digest(config)
    transformed, adapted = [], []
    stats = Counter()
    metadata, pending = {}, []
    active = used_anchor = False
    newest = None

    def emit(event, kind, data):
        transformed.append({**event,'type':kind,'data':copy.deepcopy(data)})

    def flush(event):
        nonlocal pending
        remaining = []
        for batch in pending:
            if newest is not None and batch['window_end_s'] <= newest + 1e-9:
                emit(event,'bearing_batch',batch)
                adapted.append({'source_line':event['line'],'host_monotonic_s':event['host_monotonic_s'],'data':copy.deepcopy(batch)})
                stats['bearing_batches_applied'] += 1
            else:
                remaining.append(batch)
        pending = remaining

    for event in events:
        kind, data = event['type'], event['data']
        if kind == 'header':
            emit(event,kind,{**data,'config':config,'config_hash':digest,'schema_version':2,
                 'replay_policy':'explicit_independent_offline_anchor','derived_from_sourceSHA256':source['sourceSHA256']})
        elif kind == 'imu_metadata':
            metadata = data
            emit(event,kind,data)
            if data.get('reset') or not data.get('diagnostics',{}).get('fusion_ready'):
                active = False
                stats['queued_batches_discarded_on_reset_or_unready'] += len(pending)
                pending.clear()
        elif kind == 'imu_samples':
            for sample in data:
                if (not used_anchor and sample.get('sequence')==sequence and sample.get('epoch')==initial['epoch']
                        and _finite(sample.get('time_s')) and abs(sample['time_s']-initial['time_s']) < 1e-9):
                    if not metadata.get('supported') or not metadata.get('diagnostics',{}).get('fusion_ready') or metadata.get('epoch') != initial['epoch']:
                        raise RecordingError('stream was not ready at the declared offline anchor')
                    emit(event,'filter_start',{'config_hash':digest,'source':anchor['source']})
                    emit(event,'filter_initialize',{'config_hash':digest,'initial_state':initial,
                         'anchor_sequence':sequence,'confirmed_initial_pose':True,'independent_source':anchor['source']})
                    active = used_anchor = True
                emit(event,kind,[sample])
                if active:
                    if (not sample.get('valid') or sample.get('saturated') or not sample.get('timebase_ready')
                            or sample.get('epoch') != initial['epoch']):
                        active = False
                        pending.clear()
                    else:
                        newest = sample['time_s']
                        flush(event)
        elif kind == 'optical_decode':
            stats['raw_decode_events'] += 1
            if not active:
                stats['decode_outside_anchored_segment'] += 1
                continue
            boot = data.get('board_boot_id')
            if boot is None or metadata.get('boot_id') is None or str(boot) != str(metadata['boot_id']):
                stats['optical_imu_boot_mismatch_or_missing'] += 1
                continue
            eye_id = next((key for key,value in config['optical']['eyes'].items()
                           if value['hardware_eye_index']==data.get('eye_id')),None)
            if eye_id is None:
                stats['unconfigured_hardware_eye'] += 1
                continue
            try:
                batch = adapter.from_decoded(data.get('decoded'),eye_id,metadata['epoch'])
            except (ValueError,KeyError,TypeError) as error:
                stats['adapter_error'] += 1
                adapted.append({'source_line':event['line'],'error':str(error)})
                continue
            if batch.get('time_s') is None:
                stats['invalid_decoder_timestamp'] += 1
                continue
            batch['timing_uncertainty_s'] = metadata.get('diagnostics',{}).get('timing_uncertainty_s') or .01
            batch['raw_decode_source_line'] = event['line']
            pending.append(batch)
            flush(event)
        elif kind in ('bearing_batch','estimate','filter_start','filter_initialize','filter_stop','filter_reset'):
            stats['original_'+kind+'_ignored'] += 1
        else:
            emit(event,kind,data)
    stats['future_windows_without_sufficient_imu'] = len(pending)
    if not used_anchor:
        raise RecordingError('offline anchor was never reached')
    return transformed, config, {'config_source':config_source,'anchor_source':anchor_source,
        'config_hash':digest,'anchor':anchor,'config':config,'conversion_counts':dict(stats),
        'optical_source':'raw optical_decode re-adapted once; recorded bearing_batch ignored',
        'anchor_independence':'declared independent known initial state; physical provenance not verified by software',
        'timing_policy':'original arrival order; queued until window end covered by received IMU'}, adapted


def _row(snapshot, event, variant, segment, sequence, provenance, event_kind):
    result = {'variant': variant, 'provenance': provenance, 'segment': segment,
              'event_line': event['line'], 'event_kind': event_kind,
              'arrival_monotonic_s': event['host_monotonic_s'], 'epoch': snapshot['epoch'],
              'time_s': snapshot['time_s'], 'sequence': sequence,
              'mode': snapshot['mode'], 'prediction_only': snapshot['prediction_only'],
              'pose_jacobian_rank': snapshot.get('instantaneous_pose_jacobian_rank'),
              'geometry_measurement_time_span_s':snapshot.get('geometry_measurement_time_span_s'),
              'geometry_time_aligned':snapshot.get('geometry_time_aligned'),
              'accepted_imu_count': snapshot['accepted_imu_count'],
              'accepted_bearing_count': snapshot['accepted_bearing_count']}
    for source, names in (('p_m', ('p_x_m', 'p_y_m', 'p_z_m')),
                          ('v_mps', ('v_x_mps', 'v_y_mps', 'v_z_mps')),
                          ('q_wxyz', ('q_w', 'q_x', 'q_y', 'q_z')),
                          ('position_std_m', ('sigma_x_m', 'sigma_y_m', 'sigma_z_m'))):
        result.update(zip(names, snapshot[source]))
    return result


def _run_variant(events, config, variant, beacon_id, *, eye_ids=None, beacon_ids=None,
                 compare_recorded_estimates=True):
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
    eye_ids = set(eye_ids or config['fusion']['eyes'])
    beacon_ids = list(beacon_ids or sorted(config['fusion']['beacons']))
    allowed_beacons = ({beacon_id} if variant == 'imu_single_beacon' else
                       set(([beacon_id]+[key for key in beacon_ids if key != beacon_id])[:2])
                       if variant == 'imu_two_beacons' else set(beacon_ids))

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
            batch['observations'] = [o for o in batch.get('observations', [])
                                     if str(o.get('eye_id')) in eye_ids and str(o.get('beacon_id')) in allowed_beacons]
            if batch.get('eye_id') is not None and str(batch['eye_id']) not in eye_ids:
                ignored['excluded_eye_batch'] += 1
                continue
            # No sorting by measurement time: a late factor must be processed as
            # late, using the core's delayed replay and covariance bookkeeping.
            result = engine.push_bearings(batch)
            decisions.append({'line': event['line'], 'type': 'bearing_result', 'result': result,
                              'measurement_time_s': batch.get('time_s'),
                              'application_state_time_s': engine.snapshot()['time_s'],
                              'observation_age_at_application_s': engine.snapshot()['time_s']-batch['time_s'],
                              'arrival_monotonic_s': event['host_monotonic_s']})
            rows.append(_row(engine.snapshot(), event, variant, segment, sequence,
                             config['provenance'], 'bearing'))
        elif kind == 'estimate' and variant == 'imu_all_bearings' and compare_recorded_estimates and engine is not None:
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
                  'selected_eye_ids': sorted(eye_ids), 'selected_beacon_ids': sorted(allowed_beacons) if variant != 'imu_only' else [],
                  'segments': segments, 'counts': dict(counters), 'rejection_counts': dict(rejections),
                  'ignored_counts': dict(ignored), 'decisions': decisions, 'output_rows': len(rows),
                  'recorded_estimate_consistency': original_checks,
                  'availability': availability_metrics(rows, decisions)}


def _unique_rows(rows):
    return list({(row['segment'], str(row['epoch']), row['time_s']): row for row in rows}.values())


def availability_metrics(rows, decisions):
    """Integrate causal state labels over received sample time, not HTTP rate."""
    unique = _unique_rows(rows)
    modes, duration, aided = Counter(), 0., 0.
    gaps = []
    groups = defaultdict(list)
    for row in unique:
        groups[(row['segment'], str(row['epoch']))].append(row)
    for (segment, epoch), group in groups.items():
        prior_aided = False
        loss = None
        for index, row in enumerate(group):
            predicted = bool(row['prediction_only'])
            if predicted and prior_aided and loss is None:
                loss = {'segment':segment, 'epoch':epoch, 'loss_time_s':row['time_s']}
            if not predicted:
                if loss is not None:
                    loss.update(reacquired=True, reacquisition_time_s=row['time_s'],
                                duration_s=row['time_s']-loss['loss_time_s'])
                    gaps.append(loss)
                    loss = None
                prior_aided = True
            if index + 1 < len(group):
                dt = group[index+1]['time_s']-row['time_s']
                if dt > 0:
                    duration += dt
                    modes[row['mode']] += dt
                    if not predicted:
                        aided += dt
        if loss is not None:
            loss.update(reacquired=False, reacquisition_time_s=None,
                        duration_s=group[-1]['time_s']-loss['loss_time_s'], right_censored=True)
            gaps.append(loss)
    attempts = [d for d in decisions if d['type'] == 'bearing_result']
    accepted = sum(bool(d['result'].get('accepted')) for d in attempts)
    ages = [d['observation_age_at_application_s'] for d in attempts if _finite(d.get('observation_age_at_application_s'))]
    return {'status':'available' if duration > 0 else 'missing',
            'missing_reason':None if duration > 0 else 'insufficient_state_time_span',
            'evaluated_duration_s':duration if duration > 0 else None,
            'optical_assisted_duration_s':aided if duration > 0 else None,
            'optical_assisted_time_ratio':aided/duration if duration > 0 else None,
            'mode_durations_s':dict(modes), 'bearing_attempts':len(attempts),
            'accepted_batch_ratio':accepted/len(attempts) if attempts else None,
            'optical_observation_age_at_application_s':{
                'status':'available' if ages else 'missing', 'count':len(ages),
                'median':statistics.median(ages) if ages else None, 'maximum':max(ages) if ages else None},
            'loss_definition':'transition from accepted optical assistance to prediction; initial acquisition excluded',
            'loss_intervals':gaps, 'longest_observed_loss_s':max((g['duration_s'] for g in gaps),default=None),
            'reacquisition_count':sum(g['reacquired'] for g in gaps),
            'recovery_stabilization':{'status':'missing','reason':'requires independent truth and a declared error tolerance'}}


def _interpolated_truth(group, ticks, timestamp, max_gap_s):
    pos = bisect_left(ticks,timestamp)
    if pos < len(ticks) and abs(ticks[pos]-timestamp) < 1e-9:
        return group[pos]
    if pos == 0 or pos == len(ticks) or ticks[pos]-ticks[pos-1] > max_gap_s+1e-9:
        return None
    first, second = group[pos-1], group[pos]
    alpha = (timestamp-ticks[pos-1])/(ticks[pos]-ticks[pos-1])
    result = {'time_s':timestamp}
    for key in ('p_m','v_mps'):
        if _vector(first.get(key)) and _vector(second.get(key)):
            result[key] = [a+(b-a)*alpha for a,b in zip(first[key],second[key])]
    if _vector(first.get('q_wxyz'),4) and _vector(second.get('q_wxyz'),4):
        end = second['q_wxyz']
        if sum(a*b for a,b in zip(first['q_wxyz'],end)) < 0:
            end = [-v for v in end]
        q = [a+(b-a)*alpha for a,b in zip(first['q_wxyz'],end)]
        norm = math.sqrt(sum(v*v for v in q))
        if norm > 1e-9:
            result['q_wxyz'] = [v/norm for v in q]
    return result


def _rotate(q, vector):
    w,x,y,z = q
    matrix = [[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
              [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
              [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]
    return [sum(a*b for a,b in zip(row,vector)) for row in matrix]


def _truth_los(truth, config, eye_id, beacon_id):
    if config is None or not _vector(truth.get('q_wxyz'),4):
        return None
    fusion, position, q = config['fusion'], truth['p_m'], truth['q_wxyz']
    eye, beacon = fusion['eyes'][eye_id], fusion['beacons'][beacon_id]
    if fusion['mode'] == 'moving_eyes':
        offset = _rotate(q,eye['p_body_m'])
        ray = [b-p-o for b,p,o in zip(beacon['position_world_m'],position,offset)]
    else:
        offset = _rotate(q,beacon['position_body_m'])
        ray = [p+o-e for p,o,e in zip(position,offset,eye['p_world_m'])]
    norm = math.sqrt(sum(v*v for v in ray))
    return [v/norm for v in ray] if norm > 1e-9 else None


def _error_metrics(vectors):
    if not vectors:
        return {'status':'missing','matched_samples':0,'axis_rmse':None,'axis_max_absolute':None,
                'norm_rmse':None,'norm_max':None}
    n = len(vectors)
    norms = [math.sqrt(sum(x*x for x in vector)) for vector in vectors]
    return {'status':'available','matched_samples':n,
            'axis_rmse':[math.sqrt(sum(v[i]*v[i] for v in vectors)/n) for i in range(3)],
            'axis_max_absolute':[max(abs(v[i]) for v in vectors) for i in range(3)],
            'norm_rmse':math.sqrt(sum(x*x for x in norms)/n),'norm_max':max(norms)}


def score_truth(path, rows_by_variant, max_gap_s=.1, *, config=None, reference_eye_id=None,
                reference_beacon_id=None, recovery_tolerance_m=None, recovery_hold_s=.2):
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
        if 'v_mps' in data and not _vector(data['v_mps']):
            raise RecordingError('truth v_mps must be three finite measured velocity values')
        if 'q_wxyz' in data and (not _vector(data['q_wxyz'],4) or abs(sum(x*x for x in data['q_wxyz'])-1) > .02):
            raise RecordingError('truth attitude must be an independent unit quaternion in configured world')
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
        unique = _unique_rows(rows)
        errors, velocity_errors, radial, transverse = [], [], [], []
        coverage_hits, coverage_n = [0,0,0], [0,0,0]
        scored = []
        starts = {}
        for row in unique:
            epoch, timestamp = str(row['epoch']), row['time_s']
            starts.setdefault((row['segment'],epoch),timestamp)
            group, ticks = groups.get(epoch, []), times.get(epoch, [])
            target = _interpolated_truth(group,ticks,timestamp,max_gap_s)
            if target is None:
                continue
            delta = [row[name]-target['p_m'][index] for index,name in enumerate(('p_x_m','p_y_m','p_z_m'))]
            errors.append(delta)
            norm = math.sqrt(sum(v*v for v in delta))
            scored.append({'segment':row['segment'],'epoch':epoch,'time_s':timestamp,'norm':norm,'delta':delta})
            if _vector(target.get('v_mps')):
                velocity_errors.append([row[name]-target['v_mps'][index] for index,name in enumerate(('v_x_mps','v_y_mps','v_z_mps'))])
            ray = _truth_los(target,config,reference_eye_id,reference_beacon_id) if reference_eye_id and reference_beacon_id else None
            if ray:
                along = sum(a*b for a,b in zip(delta,ray))
                radial.append(along)
                transverse.append(math.sqrt(max(0.,norm*norm-along*along)))
            for index,name in enumerate(('sigma_x_m','sigma_y_m','sigma_z_m')):
                sigma = row.get(name)
                if _finite(sigma) and sigma > 0:
                    coverage_n[index] += 1
                    coverage_hits[index] += abs(delta[index]) <= 1.95996398454*sigma
        position = _error_metrics(errors)
        velocity = _error_metrics(velocity_errors)
        velocity.update(units='m/s',missing_reason=None if velocity_errors else 'no matched independent velocity truth; velocity was not differentiated or inferred')
        availability = availability_metrics(rows,[])
        recoveries = []
        for gap in availability['loss_intervals']:
            assessment = {**gap,'stabilization_status':'missing','stabilization_time_s':None,
                          'reason':'no declared position error tolerance' if recovery_tolerance_m is None else 'no matched truth after reacquisition'}
            relevant = [s for s in scored if s['segment']==gap['segment'] and s['epoch']==gap['epoch']]
            during = [s['norm'] for s in relevant if gap['loss_time_s'] <= s['time_s'] <= gap['loss_time_s']+gap['duration_s']]
            assessment['max_position_error_during_loss_m'] = max(during) if during else None
            if gap['reacquired']:
                reacquired = gap['reacquisition_time_s']
                next_loss = min((g['loss_time_s'] for g in availability['loss_intervals']
                                 if g['segment']==gap['segment'] and g['loss_time_s'] > reacquired),default=math.inf)
                after = [s for s in relevant if reacquired <= s['time_s'] < next_loss]
                assessment['position_error_at_reacquisition_m'] = after[0]['norm'] if after and after[0]['time_s']-reacquired <= max_gap_s else None
                if recovery_tolerance_m is not None and after:
                    stable_since = last_t = None
                    assessment.update(stabilization_status='not_demonstrated',reason='tolerance not held for the required interval')
                    for sample in after:
                        if last_t is not None and sample['time_s']-last_t > max_gap_s+1e-9:
                            stable_since = None
                        last_t = sample['time_s']
                        if sample['norm'] <= recovery_tolerance_m:
                            if stable_since is None:
                                stable_since = sample['time_s']
                            if sample['time_s']-stable_since >= recovery_hold_s-1e-9:
                                assessment.update(stabilization_status='demonstrated',reason=None,
                                    stabilization_time_s=sample['time_s']-reacquired,
                                    stable_interval_start_s=stable_since)
                                break
                        else:
                            stable_since = None
            else:
                assessment['reason'] = 'optical reacquisition not observed before segment end'
            recoveries.append(assessment)
        first30 = [s['delta'] for s in scored if s['time_s']-starts[(s['segment'],s['epoch'])] <= 30.]
        spans = [max(r['time_s'] for r in unique if (r['segment'],str(r['epoch']))==key)-start for key,start in starts.items()]
        metrics[variant] = {'matched_samples':len(errors),'available_samples':len(unique),
            'position_rmse_m':position['norm_rmse'],'position_max_error_m':position['norm_max'],
            'position_error_m':position,'velocity_error_mps':velocity,
            'line_of_sight_error_m':{'status':'available' if radial else 'missing', 'matched_samples':len(radial),
                'reference_eye_id':reference_eye_id,'reference_beacon_id':reference_beacon_id,
                'source':'independent truth attitude/position and calibrated geometry',
                'missing_reason':None if radial else 'requires matched independent attitude truth and nondegenerate reference ray',
                'along_rmse':math.sqrt(sum(v*v for v in radial)/len(radial)) if radial else None,
                'along_max_absolute':max(map(abs,radial)) if radial else None,
                'transverse_rmse':math.sqrt(sum(v*v for v in transverse)/len(transverse)) if transverse else None,
                'transverse_max':max(transverse) if transverse else None},
            'position_95pct_interval_coverage':{'status':'available' if any(coverage_n) else 'missing',
                'axis_sample_counts':coverage_n,
                'axis_coverage_fraction':[coverage_hits[i]/coverage_n[i] if coverage_n[i] else None for i in range(3)],
                'definition':'empirical |position error| <= 1.96 reported sigma; correlated samples are not independent trials'},
            'first_30s_per_segment':{'status':'available' if any(span>=30 for span in spans) else 'partial' if first30 else 'missing',
                'maximum_observed_segment_duration_s':max(spans,default=None),'metrics':_error_metrics(first30)},
            'recovery':{'position_tolerance_m':recovery_tolerance_m,'hold_s':recovery_hold_s,'episodes':recoveries,
                'status':'available' if any(r['stabilization_status']!='missing' for r in recoveries) else 'missing',
                'missing_reason':None if any(r['stabilization_status']!='missing' for r in recoveries) else
                    'no declared position error tolerance' if recovery_tolerance_m is None else
                    'no scored optical reacquisition episode with sufficient independent truth'}}
    return {'source': str(path.resolve()), 'sourceSHA256': hashlib.sha256(raw).hexdigest(),
            'declaration': header, 'verification': 'independence and common frame are source declarations, not verified by replay',
            'max_interpolation_gap_s': max_gap_s, 'alignment_fitted': False,
            'truth_used_for_filter': False, 'metrics': metrics}


def replay(recording, output, *, beacon_id=None, allow_synthetic=False, truth=None,
           config_path=None, anchor_path=None, eye_ids=None, beacon_ids=None,
           recovery_tolerance_m=None, recovery_hold_s=.2):
    events, source = read_recording(recording)
    if bool(config_path) != bool(anchor_path):
        raise RecordingError('--config and --anchor must be supplied together; no implicit initial velocity or pose')
    if recovery_tolerance_m is not None and (not _finite(recovery_tolerance_m) or recovery_tolerance_m <= 0):
        raise RecordingError('recovery tolerance must be finite and positive')
    if not _finite(recovery_hold_s) or recovery_hold_s <= 0:
        raise RecordingError('recovery hold interval must be finite and positive')
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise RecordingError('output directory is not empty; use a new path to preserve previous evidence')
    output.mkdir(parents=True, exist_ok=True)
    quality = quality_summary(events)
    derived, adapted = None, []
    if config_path:
        events, _, derived, adapted = prepare_raw_replay(events,source,config_path,anchor_path,allow_synthetic)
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
    if not any(event['type']=='filter_initialize' for event in events):
        issues.append('missing_actual_initialization_anchor')
    summary = {**source, 'status': 'quality_only' if issues else 'replayed', 'issues': issues,
               'quality': quality, 'provenance': (header.get('config') or {}).get('provenance', 'unconfigured'),
               'config_hash': header.get('config_hash'), 'installation_mode': config['fusion']['mode'] if config else None,
               'ordering': 'original file/arrival order; no timestamp sorting of measurements',
               'optical_source': derived['optical_source'] if derived else 'recorded bearing_batch after calibrated adapter and runtime queue',
               'raw_optical_policy': 'explicit offline config/anchor with one re-adaptation of optical_decode' if derived else
                                     'eye_frame and optical_decode counted for quality; never double-applied as bearings',
               'accuracy_claim': 'none without independent truth; synthetic truth is software evidence only',
               'implementationSHA256': {name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                                        for name in ('fusion_replay.py', 'inertial_fusion.py', 'fusion_observations.py')},
               'variants': {}, 'truth_score': None,'derived_input':None,
               'quality_scope':'original raw recording; filtering may use a later independently declared start anchor'}
    if derived:
        derived_info = {key:value for key,value in derived.items() if key not in ('config','anchor')}
        derived_info['files'] = {}
        for name,value in (('derived_config.json',derived['config']),('derived_anchor.json',derived['anchor'])):
            path = output/name
            path.write_text(json.dumps(value,ensure_ascii=False,indent=2),encoding='utf-8')
            derived_info['files'][name] = hashlib.sha256(path.read_bytes()).hexdigest()
        path = output/'adapted_bearings.jsonl'
        path.write_text(''.join(json.dumps(value,ensure_ascii=False,allow_nan=False)+'\n' for value in adapted),encoding='utf-8')
        derived_info['files'][path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
        summary['derived_input'] = derived_info
    if not issues:
        keys = sorted(config['fusion']['beacons'])
        beacon_ids = list(dict.fromkeys(str(key) for key in (beacon_ids if beacon_ids is not None else keys)))
        eye_ids = list(dict.fromkeys(str(key) for key in (eye_ids if eye_ids is not None else sorted(config['fusion']['eyes']))))
        if not beacon_ids or not set(beacon_ids).issubset(keys):
            raise RecordingError('selected beacon IDs must be a nonempty subset of calibrated beacon coordinates')
        if not eye_ids or not set(eye_ids).issubset(config['fusion']['eyes']):
            raise RecordingError('selected eye IDs must be a nonempty subset of calibrated eye extrinsics')
        beacon_id = str(beacon_id) if beacon_id is not None else beacon_ids[0]
        if beacon_id not in beacon_ids:
            raise RecordingError('single-beacon comparison id must belong to selected beacon IDs')
        summary['comparison_selection'] = {'eye_ids':eye_ids,'beacon_ids':beacon_ids,'single_beacon_id':beacon_id}
        rows_by_variant = {}
        for variant in VARIANTS:
            if variant == 'imu_two_beacons' and len(beacon_ids) < 2:
                summary['variants'][variant] = {'status':'missing','reason':'fewer than two selected calibrated beacons',
                                                'segments':[],'output_rows':0}
                rows_by_variant[variant] = []
                continue
            compare = not derived and set(eye_ids)==set(config['fusion']['eyes']) and set(beacon_ids)==set(keys)
            rows, report = _run_variant(events, config, variant, beacon_id,eye_ids=eye_ids,beacon_ids=beacon_ids,
                                        compare_recorded_estimates=compare)
            report['status'] = 'replayed' if rows else 'missing'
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
            summary['truth_score'] = score_truth(truth,rows_by_variant,config=config,
                reference_eye_id=eye_ids[0],reference_beacon_id=beacon_id,
                recovery_tolerance_m=recovery_tolerance_m,recovery_hold_s=recovery_hold_s)
            for variant,score in summary['truth_score']['metrics'].items():
                if 'availability' in summary['variants'][variant]:
                    recovery = score['recovery']
                    summary['variants'][variant]['availability']['recovery_stabilization'] = {
                        'status':recovery['status'],'reason':recovery['missing_reason'],
                        'position_tolerance_m':recovery['position_tolerance_m'],'hold_s':recovery['hold_s'],
                        'details':f'truth_score.metrics.{variant}.recovery'}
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
        truths.append({'type': 'truth', 'data': {'epoch': epoch, 'time_s': timestamp, 'p_m': [0., 0., 2.],
                                               'v_mps':[0.,0.,0.],'q_wxyz':[1.,0.,0.,0.]}})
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
    result = replay(source,output/'comparison',allow_synthetic=True,truth=truth,
                    recovery_tolerance_m=.05,recovery_hold_s=.2)
    # A second example exercises the actual workflow of collecting before a
    # calibration is available, then supplying independently measured inputs.
    from fusion_observations import synthetic_decoded
    raw_folder = output/'raw_later_calibration'
    raw_folder.mkdir()
    raw_records = []
    for record in records:
        kind, data = record['type'], record['data']
        if kind == 'header':
            raw_records.append({**record,'data':{**data,'config':None,'config_hash':None,
                'note':'SYNTHETIC unconfigured acquisition; calibration supplied later'}})
        elif kind == 'imu_metadata':
            raw_records.append({**record,'data':{**data,'boot_id':77}})
        elif kind == 'bearing_batch':
            for eye_id in config['optical']['eyes']:
                decoded = synthetic_decoded()
                decoded.update(window_start_us=data['window_start_s']*1e6,
                               window_end_us=data['window_end_s']*1e6,
                               measurement_time_us=data['time_s']*1e6)
                entries = []
                observations = [o for o in data['observations'] if o['eye_id']==eye_id]
                for observation in observations:
                    beacon_index = int(observation['beacon_id'].removeprefix('beacon'))-1
                    ray = observation['direction_eye']
                    entry = synthetic_decoded(-ray[0]/ray[2]/.8,-ray[1]/ray[2]/.8)['ids'][beacon_index]
                    entry['saturated'] = observation['saturated']
                    entries.append(entry)
                decoded['ids'] = entries
                if observations and all(o['saturated'] for o in observations):
                    decoded.update(valid=False,reason='saturated',near_rail_fraction_abcd=[1,1,1,1])
                raw_records.append({'type':'optical_decode','host_monotonic_s':record['host_monotonic_s'],
                    'data':{'eye_id':config['optical']['eyes'][eye_id]['hardware_eye_index'],
                            'board_boot_id':77,'decoded':decoded}})
        elif kind not in ('filter_start','filter_initialize','filter_stop','estimate'):
            raw_records.append(record)
    raw_source = raw_folder/'joint.jsonl'
    raw_source.write_text(''.join(json.dumps(value)+'\n' for value in raw_records),encoding='utf-8')
    later_config = copy.deepcopy(config)
    later_config['initial_state'] = None
    later_path = raw_folder/'later_calibration.json'
    later_path.write_text(json.dumps(later_config,indent=2),encoding='utf-8')
    anchor_path = raw_folder/'independent_anchor.json'
    anchor_path.write_text(json.dumps({'schema_version':1,'independent':True,
        'source':'SYNTHETIC stationary starting fixture; independent declaration, not trajectory truth reader',
        'confirmed_initial_pose':True,'source_recording_sha256':hashlib.sha256(raw_source.read_bytes()).hexdigest(),
        'anchor_sequence':0,'initial_state':initial},indent=2),encoding='utf-8')
    replay(raw_source,raw_folder/'comparison',config_path=later_path,anchor_path=anchor_path,
           allow_synthetic=True,truth=truth,recovery_tolerance_m=.05,recovery_hold_s=.2)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', nargs='?', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--beacon-id')
    parser.add_argument('--eye-ids',nargs='+')
    parser.add_argument('--beacon-ids',nargs='+')
    parser.add_argument('--config',type=Path)
    parser.add_argument('--anchor',type=Path)
    parser.add_argument('--recovery-tolerance-m',type=float)
    parser.add_argument('--recovery-hold-s',type=float,default=.2)
    parser.add_argument('--allow-synthetic', action='store_true')
    parser.add_argument('--truth', type=Path)
    parser.add_argument('--demo', type=Path)
    args = parser.parse_args()
    try:
        if args.demo:
            if any((args.recording,args.output,args.truth,args.config,args.anchor,args.beacon_id,
                    args.eye_ids,args.beacon_ids,args.recovery_tolerance_m)):
                parser.error('--demo generates its own inputs; do not combine it with recording/config/anchor/truth/selections')
            result = demo(args.demo)
        else:
            if not args.recording or not args.output:
                parser.error('recording and --output required')
            result = replay(args.recording, args.output, beacon_id=args.beacon_id,
                            allow_synthetic=args.allow_synthetic, truth=args.truth,
                            config_path=args.config,anchor_path=args.anchor,eye_ids=args.eye_ids,beacon_ids=args.beacon_ids,
                            recovery_tolerance_m=args.recovery_tolerance_m,recovery_hold_s=args.recovery_hold_s)
    except (RecordingError, OSError, ValueError, ImportError) as error:
        parser.exit(2, f'Replay failed: {error}\n')
    metrics = (result.get('truth_score') or {}).get('metrics',{})
    print(json.dumps({'status':result['status'],'sourceSHA256':result['sourceSHA256'],
        'issues':result['issues'],'output':str((args.demo or args.output).resolve()),
        'truth_metrics':{key:{'matched_samples':value['matched_samples'],'position_rmse_m':value['position_rmse_m'],
                             'velocity_rmse_mps':value['velocity_error_mps']['norm_rmse']}
                         for key,value in metrics.items()}},ensure_ascii=False,indent=2))


if __name__ == '__main__':
    main()
