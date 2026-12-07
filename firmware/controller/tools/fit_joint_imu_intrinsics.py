"""Experimental offline joint Ma/Mg/bias calibration; never a device installer.

Reads raw six-axis and frozen-clock columns plus operator-declared static
intervals. Default jointly optimizes existing gravity/Earth factors. Optional
velocity closure is a research ablation and has not consistently improved
continuous-motion diagnostics. No heading, latitude or planned angle is read.
"""
from pathlib import Path
import argparse
import hashlib
import json
import numpy as np

from fit_imu_intrinsics import read_raw_csv, read_csv_clock_contract
from fit_earth_aware_intrinsics import fit_arrays
from joint_imu_calibration import fit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--intervals', type=Path, required=True,
                        help='Declared pre-mission static CSV time ranges [[start_s,end_s],...]')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--use-velocity-closure', action='store_true',
                        help='Experimental fit factor; endpoints must really be stopped before the mission')
    args = parser.parse_args()
    if args.output.resolve() in [args.input.resolve(), args.intervals.resolve()]:
        parser.error('output must differ from both source files')
    report = {'status': 'rejected', 'numeric_fit_quality_passed': False,
              'runtime_payload_exported': False, 'device_nvs_written': False,
              'physical_parameters_validated': False, 'navigation_accuracy_validated': False,
              'earth_reference_status': 'uncertain'}
    try:
        with args.input.open(encoding='utf-8-sig') as source:
            columns = source.readline().strip().split(',')
        required = ['raw_ax_mps2','raw_ay_mps2','raw_az_mps2',
                    'raw_gx_rps','raw_gy_rps','raw_gz_rps',
                    'time_s','dt_us','raw_time_s','raw_dt_us']
        if any(name not in columns for name in required):
            raise ValueError('raw six-axis and frozen-clock columns required')
        clock = read_csv_clock_contract(args.input)
        t, raw_a, raw_w = read_raw_csv(args.input)
        ranges = np.asarray(json.loads(args.intervals.read_text(encoding='utf-8-sig')), float)
        step = np.median(np.diff(t))
        if (ranges.ndim != 2 or ranges.shape[1] != 2 or len(ranges) < 18
                or not np.isfinite(ranges).all() or np.any(ranges[:,1] <= ranges[:,0])
                or np.any(ranges[1:,0] < ranges[:-1,1])
                or ranges[0,0] < t[0]-.51*step or ranges[-1,1] > t[-1]+.51*step):
            raise ValueError('at least eighteen ordered, non-overlapping in-record static ranges required')
        intervals = [(int(np.searchsorted(t, a)), int(np.searchsorted(t, b, side='right')))
                     for a,b in ranges]
        initial = fit_arrays(t, raw_a, raw_w, intervals)
        fitted = fit(t, raw_a, raw_w, intervals, initial, velocity=args.use_velocity_closure)
        report.update(fitted)
        report.update({'initial_sequential_numeric_passed': initial['numeric_fit_quality_passed'],
                       'method': 'experimental joint upper-triangular Ma / full Mg / constant raw bias with Earth consistency',
                       'csv_clock_contract': clock, 'csv_time_scale_reapplied': False,
                       'input_column_count': len(columns), 'sample_count': len(t),
                       'source_csv': str(args.input.resolve()),
                       'source_csv_sha256': hashlib.sha256(args.input.read_bytes()).hexdigest(),
                       'source_intervals_sha256': hashlib.sha256(args.intervals.read_bytes()).hexdigest(),
                       'declared_static_ranges_s': ranges.tolist(),
                       'runtime_contract': 'No runtime_model. Do not upload this constant bias in place of a fresh startup mean containing Earth rotation.',
                       'limits': ['Static endpoint truth must be provided by the operator before the mission',
                                  'Block weights and joint residual covariance are not calibrated confidence',
                                  'Held-out screens do not certify a 30 s position bound',
                                  'No physical motion, temperature, g-sensitivity or underwater validation',
                                  'No installable Earth reference or current firmware compatibility claim']})
    except (ValueError, OSError, KeyError) as error:
        report.update(status='rejected', numeric_fit_quality_passed=False, reason=str(error))
    report['source_sha256'] = {name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                              for name in ['fit_joint_imu_intrinsics.py','joint_imu_calibration.py',
                                           'fit_earth_aware_intrinsics.py','gyro_earth_calibration.py',
                                           'fit_imu_intrinsics.py','fit_gyro_calibration.py']}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({'status': report['status'], 'numeric_fit_quality_passed': report['numeric_fit_quality_passed'],
                      'velocity_closure_used_in_fit': args.use_velocity_closure,
                      'runtime_payload_exported': False, 'reason': report.get('reason'),
                      'output': str(args.output.resolve())},indent=2))
    return 0 if report['numeric_fit_quality_passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
