"""Compare complete, pre-aligned position records without fitting task truth.

Inputs are metres and seconds. This is an offline scoring tool: it neither
reads the board nor supplies reference data to the running navigator. Reported
maxima cover the two piecewise-linear recorded curves, not unknown intersample
physical motion. See MOTION_EVALUATION.md for the protocol and error bounds.
"""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import math
import sys

import numpy as np


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def number(value, name, *, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{name}: expected a finite number')
    value = float(value)
    if not math.isfinite(value) or (positive and value <= 0):
        raise ValueError(f'{name}: invalid value')
    return value


def keys(obj, allowed, name):
    if not isinstance(obj, dict):
        raise ValueError(f'{name}: expected an object')
    extra = set(obj)-set(allowed)
    if extra:
        raise ValueError(f'{name}: unknown fields {sorted(extra)}')


def array(value, shape, name):
    result = np.asarray(value, dtype=np.float64)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f'{name}: expected finite shape {shape}')
    return result


def read_stream(spec, base, label):
    keys(spec, ['csv', 'time_column', 'position_columns', 'max_gap_s',
                'clock_scale', 'source_time_origin_s', 'task_time_origin_s',
                'rotation_to_comparison', 'translation_to_comparison_m',
                'time_basis', 'frame_basis', 'initial_sample'], label)
    for field in ['time_basis', 'frame_basis']:
        if not isinstance(spec[field], str) or not spec[field].strip():
            raise ValueError(f'{label}.{field}: explain the fixed registration')
    path = (base/spec['csv']).resolve()
    columns = [spec.get('time_column', 'time_s'),
               *spec.get('position_columns', ['px_m', 'py_m', 'pz_m'])]
    if len(columns) != 4 or any(not isinstance(c, str) for c in columns) or len(set(columns)) != 4:
        raise ValueError(f'{label}: expected four distinct time/position columns')
    with path.open(encoding='utf-8-sig', newline='') as source:
        reader = csv.reader(source)
        header = next(reader, [])
        if len(set(header)) != len(header) or any(c not in header for c in columns):
            raise ValueError(f'{label}: duplicate header or missing columns')
        indices = [header.index(c) for c in columns]
        rows = []
        for line, row in enumerate(reader, 2):
            if not row:
                continue
            if len(row) != len(header):
                raise ValueError(f'{label}: malformed CSV at line {line}')
            try:
                rows.append([float(row[i]) for i in indices])
            except ValueError as error:
                raise ValueError(f'{label}: nonnumeric data at line {line}') from error
    data = np.asarray(rows, dtype=np.float64)
    if data.ndim != 2 or data.shape[0] < 2 or not np.isfinite(data).all():
        raise ValueError(f'{label}: need at least two finite rows')
    if np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError(f'{label}: timestamps must strictly increase; no automatic sorting/deduplication')
    csv_rows = len(data)
    if 'initial_sample' in spec:
        initial = spec['initial_sample']
        keys(initial, ['source_time_s', 'position_m', 'basis'], label+'.initial_sample')
        if not isinstance(initial['basis'], str) or not initial['basis'].strip():
            raise ValueError(f'{label}: initial sample needs an independent basis')
        first_time = number(initial['source_time_s'], label+'.initial_sample.source_time_s')
        first_p = array(initial['position_m'], (3,), label+'.initial_sample.position_m')
        if first_time >= data[0, 0]:
            raise ValueError(f'{label}: explicit initial sample must precede CSV')
        data = np.vstack([np.r_[first_time, first_p], data])
    scale = number(spec.get('clock_scale', 1.), label+'.clock_scale', positive=True)
    origin = number(spec.get('source_time_origin_s', 0.), label+'.source_time_origin_s')
    task_origin = number(spec.get('task_time_origin_s', 0.), label+'.task_time_origin_s')
    times = (data[:, 0]-origin)*scale+task_origin
    if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError(f'{label}: clock conversion lost timestamp precision')
    rotation = array(spec.get('rotation_to_comparison', np.eye(3)), (3, 3), label+'.rotation')
    if not np.allclose(rotation.T@rotation, np.eye(3), rtol=0., atol=1e-8) or abs(np.linalg.det(rotation)-1) > 1e-8:
        raise ValueError(f'{label}: frame transform must be a proper unit-scale rotation')
    shift = array(spec.get('translation_to_comparison_m', [0., 0., 0.]), (3,), label+'.translation')
    positions = data[:, 1:]@rotation.T+shift
    if not np.isfinite(positions).all():
        raise ValueError(f'{label}: nonfinite transformed position')
    gap = number(spec['max_gap_s'], label+'.max_gap_s', positive=True)
    info = {'path': str(path), 'sha256': digest(path), 'csv_rows': csv_rows,
            'explicit_initial_sample': 'initial_sample' in spec,
            'time_range_s': [float(times[0]), float(times[-1])],
            'columns': columns, 'fixed_clock_scale': scale,
            'time_basis': spec['time_basis'], 'frame_basis': spec['frame_basis']}
    return times, positions, gap, info


def covered_stream(stream, start, end, label):
    times, positions, max_gap, info = stream
    if times[0] > start or times[-1] < end:
        raise ValueError(f'{label}: missing task boundary; extrapolation is forbidden')
    left = max(0, int(np.searchsorted(times, start, side='right'))-1)
    right = min(len(times), int(np.searchsorted(times, end, side='left'))+1)
    times, positions = times[left:right], positions[left:right]
    actual_gap = float(np.max(np.diff(times)))
    if actual_gap > max_gap*(1+1e-10):
        raise ValueError(f'{label}: {actual_gap:.9g}s gap exceeds {max_gap:.9g}s limit')
    info = dict(info, largest_used_gap_s=actual_gap, allowed_gap_s=max_gap)
    return times, positions, info


def interpolate(times, positions, grid):
    return np.column_stack([np.interp(grid, times, positions[:, i]) for i in range(3)])


def curve_metrics(grid, error, limit):
    """Exact integrals and threshold intervals of a piecewise-linear error."""
    widths = np.diff(grid)
    before, after = error[:-1], error[1:]
    norms = np.linalg.norm(error, axis=1)
    squared_integral = np.sum(widths*(np.einsum('ij,ij->i', before, before)
                                    + np.einsum('ij,ij->i', before, after)
                                    + np.einsum('ij,ij->i', after, after))/3)
    if not np.isfinite(norms).all() or not math.isfinite(float(squared_integral)):
        raise ValueError('position magnitudes exceed scoring arithmetic range')
    outside = 0.
    first = float(grid[0]) if norms[0] > limit else None
    for i, (e0, e1, width) in enumerate(zip(before, after, widths)):
        if norms[i] <= limit and norms[i+1] <= limit:
            continue  # Convexity: this entire linear segment is within the ball.
        delta = e1-e0
        a = float(delta@delta)
        if a == 0.:
            outside += width if norms[i] > limit else 0.
            continue
        b = 2*float(e0@delta)
        c = float((norms[i]-limit)*(norms[i]+limit))
        discriminant = b*b-4*a*c
        if discriminant <= 0.:
            outside += width
            roots = (0., 0.)
        else:
            # Avoid cancellation when one endpoint is very close to the limit.
            q = -.5*(b+math.copysign(math.sqrt(discriminant), b))
            roots = sorted((q/a, c/q))
            inside = max(0., min(1., roots[1])-max(0., roots[0]))
            outside += width*(1-inside)
        if first is None and norms[i+1] > limit:
            first = float(grid[i]+width*max(0., min(1., roots[1])))
    peak = int(np.argmax(norms))
    return {'max_error_m': float(norms[peak]), 'peak_time_s': float(grid[peak]),
            'endpoint_error_m': float(norms[-1]),
            'time_weighted_rmse_m': math.sqrt(max(0., float(squared_integral))/(grid[-1]-grid[0])),
            'max_horizontal_error_m': float(np.max(np.linalg.norm(error[:, :2], axis=1))),
            'max_vertical_error_m': float(np.max(np.abs(error[:, 2]))),
            'first_limit_crossing_s': first,
            'time_above_limit_s': float(min(grid[-1]-grid[0], max(0., outside)))}


def score(protocol_path):
    protocol_path = Path(protocol_path).resolve()
    protocol = json.loads(protocol_path.read_text(encoding='utf-8-sig'))
    keys(protocol, ['schema_version', 'description', 'evidence_kind', 'reference_point',
                    'task_start_s', 'duration_s', 'limit_m', 'estimate', 'reference',
                    'comparison_error_bound_m', 'runtime_conditions'], 'protocol')
    if protocol['schema_version'] != 1 or protocol['evidence_kind'] not in ['synthetic', 'physical']:
        raise ValueError('unsupported schema_version or evidence_kind')
    for field in ['description', 'reference_point', 'runtime_conditions']:
        if not isinstance(protocol[field], str) or not protocol[field].strip():
            raise ValueError(f'protocol.{field}: a nonempty explanation is required')
    start = number(protocol.get('task_start_s', 0.), 'task_start_s')
    duration = number(protocol.get('duration_s', 30.), 'duration_s', positive=True)
    limit = number(protocol.get('limit_m', .1), 'limit_m', positive=True)
    end = start+duration
    if not math.isfinite(end) or end <= start:
        raise ValueError('task time range lost precision')
    estimate = read_stream(protocol['estimate'], protocol_path.parent, 'estimate')
    reference = read_stream(protocol['reference'], protocol_path.parent, 'reference')
    te, pe, estimate_info = covered_stream(estimate, start, end, 'estimate')
    tr, pr, reference_info = covered_stream(reference, start, end, 'reference')
    grid = np.unique(np.r_[start, te[(te > start) & (te < end)],
                           tr[(tr > start) & (tr < end)], end])
    estimated = interpolate(te, pe, grid)
    actual = interpolate(tr, pr, grid)
    error = estimated-actual
    if not np.isfinite(error).all():
        raise ValueError('position subtraction overflowed')
    metrics = curve_metrics(grid, error, limit)
    within = metrics['max_error_m'] <= limit
    bound = protocol.get('comparison_error_bound_m')
    bounded_verdict = 'not_evaluated'
    if bound is not None:
        bound = number(bound, 'comparison_error_bound_m')
        if bound < 0:
            raise ValueError('comparison_error_bound_m must be nonnegative')
        if metrics['max_error_m']+bound <= limit:
            bounded_verdict = 'within_limit_conditional_on_supplied_bound'
        elif metrics['max_error_m']-bound > limit:
            bounded_verdict = 'exceeds_limit_even_with_supplied_bound'
        else:
            bounded_verdict = 'inconclusive_at_requested_limit'
    horizons = {}
    for elapsed in [1., 5., 10., 20., 30., 60.]:
        if elapsed > duration:
            continue
        boundary = start+elapsed
        hg = np.r_[grid[grid < boundary], boundary]
        he = interpolate(grid, error, hg)
        horizons[f'{elapsed:g}s'] = curve_metrics(hg, he, limit)
    result = {'schema_version': 1, 'description': protocol['description'],
              'evidence_kind_declared': protocol['evidence_kind'],
              'reference_point_declared': protocol['reference_point'],
              'runtime_conditions_declared': protocol['runtime_conditions'],
              'task': {'start_s': start, 'duration_s': duration, 'limit_m': limit},
              'covers_at_least_30s': duration >= 30.,
              'recorded_curve_verdict': 'within_limit' if within else 'exceeds_limit',
              'metrics': metrics, 'horizons': horizons, 'comparison_knots': len(grid),
              'comparison_error_bound_m_supplied': bound, 'bounded_verdict': bounded_verdict,
              'estimate': estimate_info, 'reference': reference_info,
              'protocol_path': str(protocol_path), 'protocol_sha256': digest(protocol_path),
              'scorer_sha256': digest(__file__),
              'task_alignment_or_clock_fit_performed': False,
              'automatic_initial_position_insertion': False,
              'physical_requirement_automatically_certified': False,
              'metric_scope': 'Complete piecewise-linear recorded curves in fixed frames and clocks; physical intersample error and pure-IMU provenance require independent evidence.'}
    return result, grid, estimated, actual, error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--curve', type=Path)
    args = parser.parse_args()
    try:
        result, grid, estimate, reference, error = score(args.protocol)
        protected = {Path(result[k]['path']).resolve() for k in ['estimate', 'reference']}
        protected.update([args.protocol.resolve(), Path(__file__).resolve()])
        destinations = [args.output.resolve()]+([args.curve.resolve()] if args.curve else [])
        if len(set(destinations)) != len(destinations) or any(p in protected for p in destinations):
            raise ValueError('output files must be distinct from each other and all inputs')
        if args.curve:
            args.curve.parent.mkdir(parents=True, exist_ok=True)
            np.savetxt(args.curve, np.column_stack([grid, estimate, reference, error, np.linalg.norm(error, axis=1)]),
                       delimiter=',', header='time_s,estimate_x_m,estimate_y_m,estimate_z_m,reference_x_m,reference_y_m,reference_z_m,error_x_m,error_y_m,error_z_m,error_norm_m', comments='', fmt='%.17g')
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8')
        print(json.dumps({'recorded_curve_verdict': result['recorded_curve_verdict'],
                          **result['metrics'], 'output': str(args.output)}, ensure_ascii=False, allow_nan=False))
        return 0 if result['recorded_curve_verdict'] == 'within_limit' else 3
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as error:
        print(f'Invalid evaluation: {error}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
