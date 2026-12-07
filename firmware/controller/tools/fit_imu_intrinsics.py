"""Offline accelerometer + gyro intrinsic calibration from static/move data.

Independent multi-position implementation following Tedaldi et al., ICRA 2014,
DOI 10.1109/ICRA.2014.6907297. This estimates an upper-triangular accelerometer
matrix first, then maps gyro measurements into the SAME canonical frame.
The upper-triangular constraint fixes an unobservable common rotation gauge.
It does not identify the mechanical robot frame or absolute north.

Reads raw_ax/raw_ay/raw_az from controller CSV; never reapplies the existing
six-face calibration. 0.4.4 time_s is already corrected: use time-scale=1.
No NVS write, runtime rest update, firmware upload or device command occurs.
"""
from pathlib import Path
import argparse
import hashlib
import json
import numpy as np
from scipy.optimize import least_squares
from fit_gyro_calibration import candidate_static_intervals, fit_arrays as fit_gyro

GRAVITY = 9.80665


def read_raw_csv(path):
    with Path(path).open(encoding='utf-8-sig') as stream:
        header = stream.readline().strip().split(',')
        data = np.loadtxt(stream, delimiter=',')
    raw_gyro_names = ['raw_gx_rps', 'raw_gy_rps', 'raw_gz_rps']
    if any(k in header for k in raw_gyro_names) and not all(k in header for k in raw_gyro_names):
        raise ValueError('incomplete raw gyro columns')
    gyro_names = raw_gyro_names if all(k in header for k in raw_gyro_names) else ['gx_rps', 'gy_rps', 'gz_rps']
    names = ['time_s', 'raw_ax_mps2', 'raw_ay_mps2', 'raw_az_mps2']+gyro_names
    if data.ndim != 2 or data.shape[1] != len(header):
        raise ValueError('incomplete IMU CSV')
    values = data[:, [header.index(k) for k in names]]
    validate_series(values[:, 0], values[:, 1:4], values[:, 4:7])
    return values[:, 0], values[:, 1:4], values[:, 4:7]


def validate_series(t, accel, gyro):
    if (t.ndim != 1 or accel.shape != (len(t), 3) or gyro.shape != accel.shape
            or len(t) < 100 or not np.isfinite(t).all()
            or not np.isfinite(accel).all() or not np.isfinite(gyro).all()):
        raise ValueError('invalid or non-finite IMU arrays')
    dt = np.diff(t)
    if np.any(dt <= 0) or np.max(dt) > 1.5*np.median(dt):
        raise ValueError('non-monotonic time or a timestamp gap')


def read_csv_clock_contract(path):
    with Path(path).open(encoding='utf-8-sig') as stream:
        header = stream.readline().strip().split(',')
        names = ['time_s', 'dt_us', 'raw_time_s', 'raw_dt_us']
        data = np.loadtxt(stream, delimiter=',', usecols=[header.index(k) for k in names])
    if data.ndim != 2 or len(data) < 100 or not np.isfinite(data).all() or np.any(data[:, [1, 3]] <= 0):
        raise ValueError('invalid CSV clock columns')
    ratio = data[:, 1]/data[:, 3]
    scale = float(np.median(ratio))
    if not .95 <= scale <= 1.05 or np.max(np.abs(ratio-scale)) > 1e-9:
        raise ValueError('CSV time scale is not frozen or plausible')
    corrected_error = float(np.max(np.abs(data[:, 0]-np.cumsum(data[:, 1])*1e-6)))
    raw_error = float(np.max(np.abs(data[:, 2]-np.cumsum(data[:, 3])*1e-6)))
    if corrected_error > 1.1e-6 or raw_error > 1.1e-6:
        raise ValueError('CSV times do not match accumulated sample intervals')
    return {'timebase_scale': scale, 'corrected_time_max_error_s': corrected_error,
            'raw_time_max_error_s': raw_error, 'consistent': True}


def unpack_accel(x, gravity=GRAVITY):
    matrix = np.diag(np.exp(x[:3]))
    matrix[0, 1], matrix[0, 2], matrix[1, 2] = x[3:6]
    return matrix, x[6:9]*gravity


def fit_accel_poses(poses, *, gravity=GRAVITY):
    """Fit 9 norm-identifiable parameters, reserving every fourth pose.

    Held-out norms validate only this model's internal consistency. They do
    not prove directional accuracy, absolute gravity or navigation accuracy.
    """
    poses = np.asarray(poses, dtype=float)
    if (poses.ndim != 2 or poses.shape[1] != 3 or len(poses) < 18
            or not np.isfinite(poses).all()):
        raise ValueError('need at least eighteen finite static pose means')
    if not np.isfinite(gravity) or not 9 < gravity < 10.5:
        raise ValueError('invalid assumed gravity')
    norms = np.linalg.norm(poses, axis=1)
    if np.any((norms < 8.5) | (norms > 11)):
        raise ValueError('static pose gravity magnitude implausible')
    directions = poses/norms[:, None]
    coverage = np.linalg.eigvalsh(np.cov(directions.T))
    if coverage[0] < .04:
        raise ValueError('static gravity directions do not cover three dimensions')
    train = np.arange(len(poses)) % 4 != 3
    validation = ~train
    scaled = poses/gravity

    def residual(x, values):
        matrix, _ = unpack_accel(x, gravity)
        corrected = (values-x[6:9])@matrix.T
        return np.linalg.norm(corrected, axis=1)-1

    lower = np.r_[np.full(3, np.log(.95)), np.full(3, -.05), np.full(3, -.5/gravity)]
    upper = np.r_[np.full(3, np.log(1.05)), np.full(3, .05), np.full(3, .5/gravity)]
    result = least_squares(residual, np.zeros(9), args=(scaled[train],),
        bounds=(lower, upper), xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=100)
    matrix, bias = unpack_accel(result.x, gravity)
    singular = np.linalg.svd(result.jac, compute_uv=False)
    rank = int(np.sum(singular > singular[0]*1e-6))
    condition = float(singular[0]/max(singular[-1], 1e-30))
    train_errors = residual(result.x, scaled[train])*gravity
    val_errors = residual(result.x, scaled[validation])*gravity
    baseline_errors = norms[validation]-gravity
    corrected = (poses-bias)@matrix.T
    baseline_rms = float(np.sqrt(np.mean(baseline_errors**2)))
    val_rms = float(np.sqrt(np.mean(val_errors**2)))
    passed = bool(result.success and rank == 9 and condition < 1e4
        and np.max(np.abs(val_errors)) < .003 and val_rms < baseline_rms
        and np.linalg.norm(matrix-np.eye(3), ord=2) < .1)
    return {'status': 'candidate' if passed else 'rejected',
        'numeric_fit_quality_passed': passed,
        'reason': None if passed else 'rank, conditioning, held-pose residual or plausibility failed',
        'correction_matrix': matrix.tolist(), 'raw_bias_mps2': bias.tolist(),
        'formula': 'canonical_accel = matrix @ (raw_accel - raw_bias)',
        'matrix_gauge': 'upper triangular with positive diagonal; common triad rotation is not observable from gravity norms',
        'assumed_gravity_mps2': gravity,
        'absolute_scale_depends_on_assumed_gravity': True,
        'robot_frame_alignment_identified': False,
        'pose_count': len(poses), 'training_pose_indices': np.flatnonzero(train).tolist(),
        'validation_pose_indices': np.flatnonzero(validation).tolist(),
        'training_norm_errors_mps2': train_errors.tolist(),
        'validation_norm_errors_mps2': val_errors.tolist(),
        'baseline_validation_norm_rms_mps2': baseline_rms,
        'validation_norm_rms_mps2': val_rms,
        'corrected_pose_norms_mps2': np.linalg.norm(corrected, axis=1).tolist(),
        'jacobian_singular_values': singular.tolist(), 'jacobian_rank': rank,
        'jacobian_condition': condition, 'gravity_coverage_eigenvalues': coverage.tolist(),
        'physical_parameters_validated': False, 'navigation_accuracy_validated': False}


def fit_inertial_arrays(t, raw_accel, gyro, intervals=None, *, time_scale=1., gravity=GRAVITY):
    """Return a candidate with explicit frame/time conventions; never apply it."""
    report = {'status': 'rejected', 'numeric_fit_quality_passed': False,
        'physical_parameters_validated': False, 'navigation_accuracy_validated': False,
        'device_nvs_written': False,
        'method': 'gravity-norm full accelerometer calibration followed by gyro endpoint calibration in the same canonical frame'}
    try:
        t = np.asarray(t, dtype=float); raw_accel = np.asarray(raw_accel, dtype=float)
        gyro = np.asarray(gyro, dtype=float)
        validate_series(t, raw_accel, gyro)
        report['sample_count'] = len(t)
        report['csv_end_time_s'] = float(t[-1])
        if not np.isfinite(time_scale) or not .95 <= time_scale <= 1.05:
            raise ValueError('time scale must be finite and within 0.95..1.05')
        physical_t = t[0]+(t-t[0])*time_scale
        if intervals is None:
            intervals = candidate_static_intervals(physical_t, raw_accel, gyro)
        if (any(a < 0 or b > len(t) or a >= b for a, b in intervals)
                or any(intervals[i][1] > intervals[i+1][0] for i in range(len(intervals)-1))):
            raise ValueError('invalid, overlapping or unordered static intervals')
        for a, b in intervals:
            if (physical_t[b-1]-physical_t[a] < .9
                    or np.max(np.std(raw_accel[a:b], axis=0)) >= .05
                    or np.max(np.std(gyro[a:b], axis=0)) >= .004):
                raise ValueError('static intervals must contain at least 0.9s of stable protocol data')
        poses = np.array([raw_accel[a:b].mean(0) for a, b in intervals])
        acc_fit = fit_accel_poses(poses, gravity=gravity)
        report['accelerometer'] = acc_fit
        if not acc_fit['numeric_fit_quality_passed']:
            report['reason'] = 'accelerometer model rejected'
            return report
        matrix = np.asarray(acc_fit['correction_matrix']); bias = np.asarray(acc_fit['raw_bias_mps2'])
        corrected = (raw_accel-bias)@matrix.T
        gyr_fit = fit_gyro(t, corrected, gyro, intervals, time_scale=time_scale)
        passed = gyr_fit['numeric_fit_quality_passed']
        report.update({'status': 'candidate' if passed else 'rejected',
            'numeric_fit_quality_passed': passed, 'gyroscope': gyr_fit,
            'reason': None if passed else 'gyroscope model rejected',
            'fitted_dt_scale_from_csv': float(time_scale),
            'canonical_frame_shared_by_both_triads': True,
            'static_intervals_are_operator_protocol_assumptions': True,
            'static_intervals_csv_s': [[float(t[a]), float(t[b-1])] for a, b in intervals],
            'runtime_contract': 'Apply accel matrix to RAW accel. Gyro matrix maps into the same canonical frame; subtract a fresh raw gyro bias BEFORE the gyro matrix. Use matching time scale. Mechanical robot-frame alignment remains separate.',
            'runtime_dense_matrix_scalar_operations_per_sample': {'multiplications': 18, 'additions': 12},
            'operation_count_is_not_a_device_benchmark': True})
    except ValueError as error:
        report['reason'] = str(error)
    return report


def build_runtime_model(fit, metadata):
    """Prepare a model only with matching complete capture and ESP time units.

    This prepares coefficients for an explicit later validation/install request;
    numerical fitting and this metadata contract are not physical acceptance.
    """
    if not fit.get('numeric_fit_quality_passed'):
        raise ValueError('fit rejected')
    if fit['fitted_dt_scale_from_csv'] != 1.:
        raise ValueError('runtime payload requires already-corrected ESP32-relative CSV time with time-scale=1')
    nav = metadata['navigation']; device = metadata.get('device_id', '')
    if len(device) != 12 or any(c not in '0123456789abcdef' for c in device):
        raise ValueError('capture metadata has no valid device identity')
    if (not nav.get('csv_time_basis', '').startswith('ESP32-relative corrected') or
            nav['state'] != 'complete' or nav['recording'] or nav['record_count'] != fit['sample_count'] or
            abs(nav['elapsed_seconds']-fit['csv_end_time_s']) > 1e-5):
        raise ValueError('complete capture, row count or corrected time does not match metadata')
    scale = nav['record_timebase_scale']; temperature = nav['calibration_temperature_c']
    if not np.isfinite(scale) or not .95 <= scale <= 1.05 or not np.isfinite(temperature) or not -40 <= temperature <= 85:
        raise ValueError('invalid capture clock or temperature metadata')
    csv_clock = fit.get('csv_clock_contract', {})
    if not csv_clock.get('consistent') or abs(csv_clock['timebase_scale']-scale) > 1e-8:
        raise ValueError('raw/corrected CSV clock columns do not match capture metadata')
    return {'version': 1, 'frame': 'accel_upper_triangular_v1',
        'time_reference': 'esp32_relative', 'source_device_id': device,
        'accel_matrix': fit['accelerometer']['correction_matrix'],
        'gyro_matrix': fit['gyroscope']['correction_matrix'],
        'raw_accel_bias_mps2': fit['accelerometer']['raw_bias_mps2'],
        'timebase_scale_at_calibration': float(scale), 'calibration_temperature_c': float(temperature)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--intervals', type=Path, help='Operator-protocol JSON [[start_s,end_s],...] in CSV time')
    parser.add_argument('--time-scale', type=float, default=1.)
    parser.add_argument('--gravity', type=float, default=GRAVITY)
    parser.add_argument('--metadata', type=Path, help='Matching after_recording.json for an optional runtime payload')
    args = parser.parse_args()
    t, a, w = read_raw_csv(args.input); intervals = None
    if args.intervals:
        ranges = json.loads(args.intervals.read_text(encoding='utf-8-sig'))
        intervals = [(int(np.searchsorted(t, a)), int(np.searchsorted(t, b, side='right')))
                     for a, b in ranges]
    report = fit_inertial_arrays(t, a, w, intervals,
                               time_scale=args.time_scale, gravity=args.gravity)
    if args.metadata:
        try:
            report['csv_clock_contract'] = read_csv_clock_contract(args.input)
            report['runtime_model'] = build_runtime_model(report, json.loads(args.metadata.read_text(encoding='utf-8-sig')))
        except (ValueError, KeyError) as error:
            report['runtime_model_unavailable_reason'] = str(error)
    report.update({'source_csv': str(args.input.resolve()),
        'source_csv_sha256': hashlib.sha256(args.input.read_bytes()).hexdigest(),
        'script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest()})
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()
