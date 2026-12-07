"""Research-only batch intrinsics with pre-mission endpoint velocity closure.

Not a reproduction of the 2023/2025 Kalman filters. Static endpoints must be
declared by an operator before the mission. No in-mission zero-velocity
observation, known motion angle, position, latitude or heading is supplied.
Only synthetic validation is available; no runtime installation is exported.
"""
import time

import numpy as np
from scipy.optimize import least_squares

from fit_imu_intrinsics import GRAVITY, unpack_accel, validate_series
from fit_gyro_calibration import multiply, normalize, rotate
from gyro_earth_calibration import OMEGA, mean_covariance, quaternion_from_vector


def prepare(t, raw_a, raw_w, intervals):
    t, raw_a, raw_w = np.asarray(t, float), np.asarray(raw_a, float), np.asarray(raw_w, float)
    validate_series(t, raw_a, raw_w)
    if (len(intervals) < 18 or any(a < 0 or b > len(t) or b <= a for a, b in intervals)
            or any(intervals[i][1] > intervals[i+1][0] for i in range(len(intervals)-1))):
        raise ValueError('at least eighteen ordered declared static endpoint intervals required')
    for a, b in intervals:
        if (t[b-1]-t[a] < .9 or np.max(np.std(raw_a[a:b], axis=0)) >= .05
                or np.max(np.std(raw_w[a:b], axis=0)) >= .004):
            raise ValueError('unstable or short declared endpoint interval')
    mean_a = np.array([raw_a[a:b].mean(0) for a, b in intervals])
    mean_w = np.array([raw_w[a:b].mean(0) for a, b in intervals])
    unit_a = normalize(mean_a)
    held = np.arange(len(intervals)) % 4 == 3
    held[-1] = True
    training = ~held
    if min(np.linalg.eigvalsh(np.cov(unit_a[training].T))) < .04:
        raise ValueError('three-dimensional gravity coverage required')
    b0 = mean_w[training].mean(0)
    median_dt = float(np.median(np.diff(t)))
    block = max(2, round(.1/median_dt))
    cov_a = np.array([mean_covariance(raw_a[a:b], block) for a, b in intervals])
    cov_w = np.array([mean_covariance(raw_w[a:b], block) for a, b in intervals])
    # Scalar long-run-variance envelopes inferred from static means. This is
    # only a conditional weighting approximation, not a calibrated confidence.
    count = np.array([b-a for a, b in intervals])
    lrv_a = np.trace(cov_a, axis1=1, axis2=2)*count/3
    lrv_w = np.trace(cov_w, axis1=1, axis2=2)*count/3
    ranges = [(intervals[i][1]-1, intervals[i+1][0]) for i in range(len(intervals)-1)]
    nstep = max(b-a for a, b in ranges)
    dt = np.zeros((len(ranges), nstep))
    elapsed = np.zeros((len(ranges), nstep+1))
    pack_a = np.empty((len(ranges), nstep+1, 3))
    pack_w = np.empty_like(pack_a)
    for i, (a, b) in enumerate(ranges):
        n = b-a
        dt[i, :n] = np.diff(t[a:b+1])
        elapsed[i] = np.r_[0., np.cumsum(dt[i])]
        pack_a[i] = raw_a[b]
        pack_w[i] = raw_w[b]
        pack_a[i, :n+1] = raw_a[a:b+1]
        pack_w[i, :n+1] = raw_w[a:b+1]
    pair_train = training[:-1] & training[1:]
    pair_held = ~pair_train
    if sum(pair_train) < 8 or sum(pair_held) < 3:
        raise ValueError('insufficient independent training/held transitions')
    duration = dt.sum(axis=1)
    tilt_var = (np.trace(cov_a[:-1], axis1=1, axis2=2)
                + np.trace(cov_a[1:], axis1=1, axis2=2))/GRAVITY**2
    wvar = .5*(lrv_w[:-1]+lrv_w[1:])
    avar = .5*(lrv_a[:-1]+lrv_a[1:])
    rot_sigma = np.sqrt(np.maximum(tilt_var+wvar*median_dt*duration, 1e-12))
    earth_sigma = np.sqrt(np.maximum(np.trace(cov_w[:-1]+cov_w[1:], axis1=1, axis2=2)
                                     + OMEGA**2*rot_sigma**2, 1e-16))
    velocity_sigma = np.sqrt(np.maximum(avar*median_dt*duration
        + GRAVITY**2*wvar*median_dt*duration**3/3
        + np.trace(cov_a[:-1], axis1=1, axis2=2)*duration**2, 1e-10))
    return dict(t=t, mean_a=mean_a, mean_w=mean_w, b0=b0, cov_a=cov_a, cov_w=cov_w,
                train=training, held=held, pair_train=pair_train, pair_held=pair_held,
                a=pack_a, w=pack_w, dt=dt, elapsed=elapsed, duration=duration,
                rot_sigma=rot_sigma, earth_sigma=earth_sigma,
                velocity_sigma=velocity_sigma,
                norm_a_sigma=np.sqrt(np.maximum(np.trace(cov_a, axis1=1, axis2=2)/3, 1e-10)),
                norm_w_sigma=np.sqrt(np.maximum(np.trace(cov_w, axis1=1, axis2=2), 1e-16)))


def initial_parameters(initial, b0):
    ma = np.array(initial['accelerometer']['correction_matrix'])
    ba = np.array(initial['accelerometer']['raw_bias_mps2'])
    gyro = initial.get('gyroscope')
    mg = np.array(gyro['correction_matrix']) if gyro else np.eye(3)
    bg = np.array(gyro['raw_sensor_bias_rps']) if gyro else b0
    return np.r_[np.log(np.diag(ma)), ma[[0, 0, 1], [1, 2, 2]], ba/GRAVITY,
                 mg.ravel(), (bg-b0)/OMEGA]


def unpack(x, b0):
    ma, ba = unpack_accel(x[:9])
    return ma, ba, x[9:18].reshape(3, 3), b0+OMEGA*x[18:21]


def errors(x, data, *, velocity=True):
    ma, ba, mg, bg = unpack(x, data['b0'])
    mean_a = (data['mean_a']-ba)@ma.T
    direction = normalize(mean_a)
    earth_poses = (data['mean_w']-bg)@mg.T
    earth = earth_poses[:-1]
    w = (data['w']-bg)@mg.T
    specific = (data['a']-ba)@ma.T
    gravity = GRAVITY*direction[:-1]
    q = np.tile([1., 0., 0., 0.], (len(earth), 1))
    v = np.zeros((len(earth), 3))
    before_force = specific[:, 0]-gravity
    for i in range(data['dt'].shape[1]):
        h = data['dt'][:, i:i+1]
        left, right = w[:, i], w[:, i+1]
        vector = .5*(left+right)*h+np.cross(left, right)*h*h/12
        q = normalize(multiply(q, quaternion_from_vector(vector)))
        earth_q = quaternion_from_vector(-earth*data['elapsed'][:, i+1:i+2])
        local_q = multiply(earth_q, q)
        if velocity:
            force = rotate(local_q, specific[:, i+1])-gravity
            # Implicit trapezoid for dv/dt = force - 2*Earth x v.
            d = earth*h
            rhs = v-np.cross(d, v)+.5*h*(before_force+force)
            v = (rhs-np.cross(d, rhs)+d*np.sum(d*rhs, axis=1, keepdims=True))/(1+np.sum(d*d, axis=1, keepdims=True))
            before_force = force
    inverse_local = local_q.copy()
    inverse_local[:, 1:] *= -1
    inverse_inertial = q.copy()
    inverse_inertial[:, 1:] *= -1
    return dict(norm_a=np.linalg.norm(mean_a, axis=1)-GRAVITY,
                gravity_end=rotate(inverse_local, direction[:-1])-direction[1:],
                earth_end=rotate(inverse_inertial, earth)-earth_poses[1:],
                earth_norm=np.linalg.norm(earth_poses, axis=1)-OMEGA,
                velocity_end=v)


def fit(t, raw_a, raw_w, intervals, initial, *, velocity=False, max_nfev=45):
    started = time.perf_counter()
    data = prepare(t, raw_a, raw_w, intervals)
    x0 = initial_parameters(initial, data['b0'])
    low_mg = np.full((3, 3), -.1)
    high_mg = np.full((3, 3), .1)
    np.fill_diagonal(low_mg, .9)
    np.fill_diagonal(high_mg, 1.1)
    low = np.r_[np.full(3, np.log(.95)), np.full(3, -.05), np.full(3, -.5/GRAVITY),
                low_mg.ravel(), [-4.]*3]
    high = np.r_[np.full(3, np.log(1.05)), np.full(3, .05), np.full(3, .5/GRAVITY),
                 high_mg.ravel(), [4.]*3]
    x0 = np.clip(x0, low+1e-10, high-1e-10)

    def residual(x):
        e = errors(x, data, velocity=velocity)
        pose, pair = data['train'], data['pair_train']
        parts = [(e['norm_a'][pose]/data['norm_a_sigma'][pose]),
                 (e['gravity_end'][pair]/data['rot_sigma'][pair, None]).ravel(),
                 (e['earth_end'][pair]/data['earth_sigma'][pair, None]).ravel(),
                 e['earth_norm'][pose]/data['norm_w_sigma'][pose]]
        if velocity:
            parts.append((e['velocity_end'][pair]/data['velocity_sigma'][pair, None]).ravel())
        return np.concatenate(parts)

    opt = least_squares(residual, x0, bounds=(low, high), x_scale='jac', max_nfev=max_nfev,
                        xtol=1e-9, ftol=1e-9, gtol=1e-9)
    ma, ba, mg, bg = unpack(opt.x, data['b0'])
    e = errors(opt.x, data, velocity=True)
    sv = np.linalg.svd(opt.jac, compute_uv=False)
    rank = int(np.sum(sv > sv[0]*1e-7))
    degrees = np.rad2deg(2*np.arcsin(np.minimum(1, np.linalg.norm(e['gravity_end'], axis=1)/2)))
    held_max = float(np.max(degrees[data['pair_held']]))
    norm_max = float(np.max(np.abs(e['norm_a'][data['held']])))
    active_bounds = np.flatnonzero(opt.active_mask).tolist()
    condition = float(sv[0]/max(sv[-1], 1e-30))
    basic_passed = bool(opt.success and rank == 21 and not active_bounds
                        and condition < 1e8 and held_max < .02 and norm_max < .003)
    quality = heldout_quality(e, data)
    passed = basic_passed and quality['all_heldout_screens_passed']
    return {'status': 'offline_candidate' if passed else 'rejected',
            'numeric_fit_quality_passed': passed,
            'basic_numeric_fit_quality_passed': basic_passed,
            'velocity_closure_used_in_fit': velocity,
            'accelerometer': {'correction_matrix': ma.tolist(), 'raw_bias_mps2': ba.tolist()},
            'gyroscope': {'correction_matrix': mg.tolist(), 'raw_sensor_bias_rps': bg.tolist()},
            'optimizer_success': bool(opt.success), 'optimizer_nfev': opt.nfev,
            'optimizer_cost': float(opt.cost), 'active_bounds': active_bounds,
            'jacobian_rank': rank, 'jacobian_condition': condition,
            'held_gravity_max_deg': held_max, 'held_norm_max_mps2': norm_max,
            'held_velocity_max_mps': float(np.max(np.linalg.norm(e['velocity_end'][data['pair_held']], axis=1))),
            'all_endpoint_velocity_mps': e['velocity_end'].tolist(),
            'training_pose_indices': np.flatnonzero(data['train']).tolist(),
            'held_pose_indices': np.flatnonzero(data['held']).tolist(),
            'training_transition_indices': np.flatnonzero(data['pair_train']).tolist(),
            'held_transition_indices': np.flatnonzero(data['pair_held']).tolist(),
            'heldout_quality': quality,
            'weights_are_conditional_static_block_approximations': True,
            'joint_residual_cross_covariance_modeled': False,
            'physical_navigation_accuracy_validated': False,
            'earth_reference_status': 'uncertain',
            'runtime_payload_exported': False,
            'elapsed_s': time.perf_counter()-started}


def heldout_quality(e, data):
    """Conservative engineering screens, never a position-confidence bound."""
    held, pair = data['held'], data['pair_held']
    consistency = np.r_[(e['gravity_end'][pair]/data['rot_sigma'][pair, None]).ravel(),
                        (e['earth_end'][pair]/data['earth_sigma'][pair, None]).ravel(),
                        e['earth_norm'][held]/data['norm_w_sigma'][held]]
    consistency_rms = float(np.sqrt(np.mean(consistency**2)))
    velocity = e['velocity_end'][pair]
    velocity_max = float(np.max(np.linalg.norm(velocity, axis=1)))
    velocity_rms = float(np.sqrt(np.mean((velocity/data['velocity_sigma'][pair, None])**2)))
    velocity_passed = bool(velocity_max < .003 and velocity_rms < 4)
    return {'weighted_gravity_and_earth_rms': consistency_rms,
            'gravity_and_earth_consistency_passed': consistency_rms < 4,
            'held_velocity_max_mps': velocity_max,
            'held_velocity_weighted_rms': velocity_rms,
            'held_velocity_max_limit_mps': .003,
            'velocity_holdout_passed': velocity_passed,
            'all_heldout_screens_passed': bool(consistency_rms < 4 and velocity_passed),
            'screen_is_not_a_30s_position_bound': True}


def assess_heldout(t, raw_a, raw_w, intervals, model):
    """Inspect an available model without refitting or contacting a device."""
    data = prepare(t, raw_a, raw_w, intervals)
    if 'gyroscope' not in model:
        return {'all_heldout_screens_passed': False, 'reason': 'no gyro model'}
    x = initial_parameters(model, data['b0'])
    return heldout_quality(errors(x, data), data)
