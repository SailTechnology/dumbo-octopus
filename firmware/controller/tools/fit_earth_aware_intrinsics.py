"""Offline Earth-consistent full-IMU calibration study, never a device installer.

Requires raw six-axis columns and frozen clock columns from 0.4.5-style CSV,
plus explicitly declared static intervals. Fits Ma first and then Mg/bias with
Earth precession/transport consistency. No heading/latitude input is required.
The output intentionally has no runtime_model: Earth reference uncertainty
and physical motion accuracy have not been validated on this board.
"""
from pathlib import Path
import argparse
import hashlib
import json
import numpy as np
from fit_imu_intrinsics import GRAVITY, read_raw_csv, read_csv_clock_contract, fit_accel_poses, validate_series
from gyro_earth_calibration import fit_calibration, reconstruct_reference


def fit_arrays(t, raw_accel, raw_gyro, intervals, *, gravity=GRAVITY):
    """Conditional numerical report; accelerometer uncertainty is not propagated."""
    t, raw_accel, raw_gyro = np.asarray(t, float), np.asarray(raw_accel, float), np.asarray(raw_gyro, float)
    validate_series(t, raw_accel, raw_gyro)
    # The gyro fitter performs full series/protocol validation below. Validate
    # ranges here before indexing them for the accelerometer fit.
    if (len(intervals) < 18 or any(a < 0 or b > len(t) or a >= b for a, b in intervals)
            or any(intervals[i][1] > intervals[i+1][0] for i in range(len(intervals)-1))):
        raise ValueError('eighteen or more ordered, non-overlapping static intervals required')
    poses = np.array([raw_accel[a:b].mean(0) for a, b in intervals])
    accel = fit_accel_poses(poses, gravity=gravity)
    report = {'status': 'rejected', 'numeric_fit_quality_passed': False, 'accelerometer': accel,
              'physical_parameters_validated': False, 'navigation_accuracy_validated': False,
              'runtime_payload_exported': False, 'device_nvs_written': False,
              'method': 'full accelerometer gauge followed by joint gyro matrix/bias with Earth consistency'}
    if not accel['numeric_fit_quality_passed']:
        report['reason'] = 'accelerometer model rejected'
        return report
    ma = np.array(accel['correction_matrix'])
    ba = np.array(accel['raw_bias_mps2'])
    calibrated_accel = (raw_accel-ba)@ma.T
    gyro = fit_calibration(t, calibrated_accel, raw_gyro, intervals)
    reference = reconstruct_reference(t, raw_gyro, intervals, gyro)
    passed = gyro['numeric_fit_quality_passed']
    report.update({'status': 'candidate' if passed else 'rejected',
                   'numeric_fit_quality_passed': passed,
                   'reason': None if passed else 'gyro fit or held-pose consistency rejected',
                   'gyroscope': gyro, 'transported_earth_reference': reference,
                   'earth_reference_status': 'uncertain',
                   'earth_reference_uncertainty_includes_accelerometer_model': False,
                   'gyro_holdout_scope': 'gyro parameters conditional on the supplied accelerometer model; not an independent full-IMU motion test',
                   'formulas': {'accel': 'Ma @ (raw_accel - ba)',
                                'inertial_gyro': 'Mg @ (raw_gyro - raw_sensor_bias)',
                                'earth_reference': 'end-of-calibration body frame; invalid after untracked motion/reboot'},
                   'runtime_contract': 'This report cannot be installed by upload_imu_intrinsics.py. Current firmware does not consume an Earth reference. Do not replace a fresh startup mean with this old bias without a matching Earth-aware initializer.',
                   'limits': ['Estimated accelerometer model uncertainty is not propagated into gyro/reference covariance',
                             'Constant raw gyro bias, adequate static protocol and complete sample timing assumed',
                             'No statement of centimeter accuracy, measured board motion improvement or MCU runtime cost']})
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--intervals', type=Path, required=True,
                        help='Operator-protocol JSON [[start_s,end_s],...] in corrected CSV seconds')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--gravity', type=float, default=GRAVITY)
    args = parser.parse_args()
    if args.output.resolve() in [args.input.resolve(), args.intervals.resolve()]:
        parser.error('output must differ from input CSV and interval file')
    report = {'status': 'rejected', 'numeric_fit_quality_passed': False,
              'runtime_payload_exported': False, 'device_nvs_written': False,
              'physical_parameters_validated': False, 'navigation_accuracy_validated': False}
    try:
        with args.input.open(encoding='utf-8-sig') as source:
            header = source.readline().strip().split(',')
        required = ['raw_ax_mps2', 'raw_ay_mps2', 'raw_az_mps2',
                    'raw_gx_rps', 'raw_gy_rps', 'raw_gz_rps',
                    'time_s', 'dt_us', 'raw_time_s', 'raw_dt_us']
        if any(name not in header for name in required):
            raise ValueError('raw six-axis and frozen clock columns from 0.4.5-style CSV required')
        clock = read_csv_clock_contract(args.input)
        t, raw_a, raw_w = read_raw_csv(args.input)
        ranges = np.asarray(json.loads(args.intervals.read_text(encoding='utf-8-sig')), float)
        if (ranges.ndim != 2 or ranges.shape[1] != 2 or not np.isfinite(ranges).all()
                or np.any(ranges[:, 1] <= ranges[:, 0])
                or ranges[0, 0] < t[0]-.51*np.median(np.diff(t))
                or ranges[-1, 1] > t[-1]+.51*np.median(np.diff(t))):
            raise ValueError('invalid or out-of-record protocol time ranges')
        intervals = [(int(np.searchsorted(t, a)), int(np.searchsorted(t, b, side='right')))
                     for a, b in ranges]
        report = fit_arrays(t, raw_a, raw_w, intervals, gravity=args.gravity)
        report.update({'csv_clock_contract': clock, 'sample_count': len(t), 'input_column_count': len(header),
                       'csv_time_scale_reapplied': False, 'static_intervals_csv_s': ranges.tolist(),
                       'source_csv': str(args.input.resolve()),
                       'source_csv_sha256': hashlib.sha256(args.input.read_bytes()).hexdigest(),
                       'source_intervals_sha256': hashlib.sha256(args.intervals.read_bytes()).hexdigest()})
    except (ValueError, OSError, KeyError) as error:
        report.update({'status': 'rejected', 'numeric_fit_quality_passed': False, 'reason': str(error)})
    report['source_sha256'] = {name: hashlib.sha256((Path(__file__).parent/name).read_bytes()).hexdigest()
                              for name in ['fit_earth_aware_intrinsics.py', 'gyro_earth_calibration.py',
                                           'fit_imu_intrinsics.py', 'fit_gyro_calibration.py']}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'numeric_fit_quality_passed': report['numeric_fit_quality_passed'],
                      'earth_reference_status': report.get('earth_reference_status'),
                      'reason': report.get('reason'), 'runtime_payload_exported': False,
                      'output': str(args.output.resolve())}, indent=2), flush=True)
    return 0 if report['numeric_fit_quality_passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
