"""Research-only gyro matrix/bias fit with a consistent Earth model.

Inputs are already-calibrated accelerometer triads, raw gyro, and explicit
pre-mission static intervals. No heading, latitude, true attitudes, positions
or rate table are supplied. This does not produce an installable runtime
payload. Sensor noise is estimated conditionally from short static blocks;
unmodeled drift/motion invalidates those uncertainty assumptions.
"""
import math
import numpy as np
from scipy.optimize import least_squares
from fit_gyro_calibration import multiply, normalize, rotate, packed

OMEGA = 7.292115e-5


def mean_covariance(samples, block):
    means = np.array([samples[a:a+block].mean(0)
                      for a in range(0, len(samples)-block+1, block)])
    if len(means) < 5:
        raise ValueError('static intervals need at least five complete noise-estimation blocks')
    block_cov = np.cov(means.T)/len(means)
    sample_cov = np.cov(samples.T)/len(samples)
    # A conservative scalar envelope avoids assuming independent samples at
    # sensor ODR. It still does not identify long-duration drift or vibration.
    variance = max(float(np.max(np.linalg.eigvalsh(block_cov))),
                   float(np.max(np.linalg.eigvalsh(sample_cov))), 1e-16)
    return np.eye(3)*variance


def quaternion_from_vector(vector):
    angle = np.linalg.norm(vector, axis=1, keepdims=True)
    return np.column_stack([np.cos(angle[:, 0]/2), .5*np.sinc(angle/(2*np.pi))*vector])


def inertial_endpoint(matrix, bias_delta, pack):
    gyro, dt, _, _ = pack
    w = (gyro-bias_delta)@matrix.T
    q = np.tile([1., 0., 0., 0.], (len(w), 1))
    for step in range(dt.shape[1]):
        h = dt[:, step:step+1]
        a, b = w[:, step], w[:, step+1]
        vector = .5*(a+b)*h+np.cross(a, b)*h*h/12
        q = normalize(multiply(q, quaternion_from_vector(vector)))
    return q


def fit_calibration(t, acc, gyro, intervals):
    """Return conditional offline estimates; no board command/import payload."""
    t, acc, gyro = np.asarray(t, float), np.asarray(acc, float), np.asarray(gyro, float)
    if (t.ndim != 1 or acc.shape != (len(t), 3) or gyro.shape != acc.shape
            or len(t) < 100 or not all(np.isfinite(a).all() for a in [t, acc, gyro])):
        raise ValueError('invalid finite six-axis series')
    dt = np.diff(t)
    if np.any(dt <= 0) or np.max(dt) > 1.5*np.median(dt):
        raise ValueError('timestamp gap or non-monotonic time')
    if len(intervals) < 18:
        raise ValueError('at least eighteen declared static poses required')
    if (any(a < 0 or b > len(t) or b <= a for a, b in intervals)
            or any(intervals[i][1] > intervals[i+1][0] for i in range(len(intervals)-1))):
        raise ValueError('invalid or overlapping static intervals')
    if any(t[b-1]-t[a] < .9 or np.max(np.std(acc[a:b], axis=0)) >= .05
           or np.max(np.std(gyro[a:b], axis=0)) >= .004 for a, b in intervals):
        raise ValueError('unstable or short static protocol interval')
    mean_a = np.array([acc[a:b].mean(0) for a, b in intervals])
    directions = normalize(mean_a)
    held = (np.arange(len(intervals)) % 4 == 3)
    held[-1] = True  # Last Earth body-vector measurement remains independent.
    training = ~held
    coverage = np.linalg.eigvalsh(np.cov(directions[training].T))
    if coverage[0] < .04:
        raise ValueError('true three-dimensional gravity coverage required')
    means = np.array([gyro[a:b].mean(0) for a, b in intervals])
    b0 = means[training].mean(0)
    block = max(2, round(.1/np.median(dt)))
    cov_w = np.array([mean_covariance(gyro[a:b], block) for a, b in intervals])
    cov_a = np.array([mean_covariance(acc[a:b], block) for a, b in intervals])
    var_w = np.array([float(np.max(np.var(gyro[a:b], axis=0, ddof=1))) for a, b in intervals])
    pairs, train_indices, held_indices = [], [], []
    rotation_sigmas, earth_sigmas = [], []
    for i in range(len(intervals)-1):
        if directions[i]@directions[i+1] > np.cos(np.deg2rad(12)):
            continue
        start, end = intervals[i][1]-1, intervals[i+1][0]
        pairs.append({'gyro': gyro[start:end+1]-b0, 'dt': np.diff(t[start:end+1]),
                      'start': directions[i], 'end': directions[i+1], 'indices': (i, i+1)})
        target = train_indices if training[i] and training[i+1] else held_indices
        target.append(len(pairs)-1)
        duration = t[end]-t[start]
        angle_variance = (np.trace(cov_a[i])/np.linalg.norm(mean_a[i])**2
                          + np.trace(cov_a[i+1])/np.linalg.norm(mean_a[i+1])**2
                          + (var_w[i]+var_w[i+1])*np.median(dt)*duration)
        rotation_sigmas.append(np.sqrt(max(angle_variance, 1e-12)))
        earth_sigmas.append(np.sqrt(max(float(np.trace(cov_w[i]+cov_w[i+1]))
                                          + OMEGA**2*angle_variance, 1e-16)))
    if len(train_indices) < 8 or len(held_indices) < 3:
        raise ValueError('insufficient independent training and held-pose transitions')
    pack = packed(pairs)
    pair_index = np.array([p['indices'] for p in pairs])
    durations = pack[1].sum(axis=1)
    rotation_sigmas, earth_sigmas = np.array(rotation_sigmas), np.array(earth_sigmas)
    norm_sigmas = np.sqrt(np.trace(cov_w, axis1=1, axis2=2))

    def unpack(x):
        return x[:9].reshape(3, 3), OMEGA*x[9:12]

    def errors(x):
        matrix, delta = unpack(x)
        earth_poses = (means-b0-delta)@matrix.T
        q = inertial_endpoint(matrix, delta, pack)
        inv = q.copy()
        inv[:, 1:] *= -1
        earth_start = earth_poses[pair_index[:, 0]]
        earth_end = earth_poses[pair_index[:, 1]]
        # C_bn = Q_inertial^-1 * exp(E_start*duration). Earth-axis
        # precession is applied before transporting the starting gravity.
        advanced_gravity = rotate(quaternion_from_vector(earth_start*durations[:, None]), pack[2])
        gravity_error = rotate(inv, advanced_gravity)-pack[3]
        earth_error = rotate(inv, earth_start)-earth_end
        norm_error = np.linalg.norm(earth_poses, axis=1)-OMEGA
        return gravity_error, earth_error, norm_error

    def residual(x):
        ge, ee, ne = errors(x)
        return np.r_[(ge[train_indices]/rotation_sigmas[train_indices, None]).ravel(),
                     (ee[train_indices]/earth_sigmas[train_indices, None]).ravel(),
                     ne[training]/norm_sigmas[training]]

    lower = np.full((3, 3), -.1)
    upper = np.full((3, 3), .1)
    np.fill_diagonal(lower, .9)
    np.fill_diagonal(upper, 1.1)
    initial = np.r_[np.eye(3).ravel(), np.zeros(3)]
    result = least_squares(residual, initial,
                           bounds=(np.r_[lower.ravel(), [-4.]*3], np.r_[upper.ravel(), [4.]*3]),
                           x_scale='jac', max_nfev=60, xtol=1e-10, ftol=1e-10, gtol=1e-10)
    matrix, delta = unpack(result.x)
    ge, ee, ne = errors(result.x)
    _, sv, vh = np.linalg.svd(result.jac, full_matrices=False)
    rank = int(np.sum(sv > sv[0]*1e-7))
    condition = float(sv[0]/max(sv[-1], 1e-30))
    degrees = np.rad2deg(2*np.arcsin(np.minimum(1, np.linalg.norm(ge, axis=1)/2)))
    weighted_held = np.r_[(ge[held_indices]/rotation_sigmas[held_indices, None]).ravel(),
                          (ee[held_indices]/earth_sigmas[held_indices, None]).ravel(),
                          ne[held]/norm_sigmas[held]]
    held_rms = float(np.sqrt(np.mean(weighted_held**2)))
    inverse_variance = 1/np.maximum(sv, sv[0]*1e-12)**2
    covariance = (vh.T*inverse_variance)@vh*max(1., result.fun@result.fun/max(1, len(result.fun)-12))
    last_raw_centered = means[-1]-b0-delta
    derivative = np.zeros((3, 12))
    for axis in range(3):
        derivative[axis, 3*axis:3*axis+3] = last_raw_centered
    derivative[:, 9:] = -matrix*OMEGA
    last_covariance = derivative@covariance@derivative.T+matrix@cov_w[-1]@matrix.T
    sigma_earth = float(np.sqrt(max(0, np.trace(last_covariance))))
    budget = 9.80665*30**3/6*6*sigma_earth
    noise_variance = float(np.mean(np.trace(cov_w[training], axis1=1, axis2=2)))
    scatter_variance = float(np.trace(np.cov(means[training].T)))
    snr = max(0., scatter_variance-noise_variance)/max(noise_variance, 1e-30)
    passed = bool(result.success and rank == 12 and condition < 1e8
                  and held_rms < 4 and np.max(degrees[held_indices]) < .02)
    return {'status': 'candidate' if passed else 'rejected', 'numeric_fit_quality_passed': passed,
            'correction_matrix': matrix.tolist(), 'raw_sensor_bias_rps': (b0+delta).tolist(),
            'last_pose_earth_body_rps': (matrix@last_raw_centered).tolist(),
            'earth_reference_status': 'conditional_candidate' if passed and snr >= 4 and budget < .1 else 'uncertain',
            'conditional_earth_only_3sigma_30s_geometry_budget_m': budget,
            'conditional_last_earth_std_norm_rps': sigma_earth,
            'static_earth_scatter_to_estimated_noise_ratio': snr,
            'training_pose_indices': np.flatnonzero(training).tolist(),
            'held_pose_indices': np.flatnonzero(held).tolist(),
            'training_transition_indices': train_indices, 'held_transition_indices': held_indices,
            'endpoint_errors_deg': degrees.tolist(), 'held_weighted_residual_rms': held_rms,
            'optimizer_success': bool(result.success), 'jacobian_rank': rank, 'jacobian_condition': condition,
            'matrix_parameter_conditional_std': np.sqrt(np.maximum(0, np.diag(covariance)[:9])).reshape(3, 3).tolist(),
            'raw_bias_parameter_conditional_std_rps': (OMEGA*np.sqrt(np.maximum(0, np.diag(covariance)[9:]))).tolist(),
            'static_protocol_required': True, 'absolute_heading_or_latitude_input': False,
            'held_last_pose_not_used_in_parameter_fit': True,
            'physical_parameters_validated': False, 'runtime_payload_exported': False,
            'limits': ['Known accurate accelerometer model and fixed raw gyro bias assumed',
                      'Conditional covariance uses short static-block noise; does not cover model error, long drift or true vibration',
                      'No prior guarantees for sensor g-sensitivity, temperature changes or mounting errors',
                      'End-pose Earth reference is invalid after untracked motion or restart']}


def inertial_quaternion_history(t, gyro):
    """Endpoint/coning propagation in initial inertial axes, without Earth subtraction."""
    dt = np.diff(t)[:, None]
    rv = .5*(gyro[:-1]+gyro[1:])*dt+np.cross(gyro[:-1], gyro[1:])*dt*dt/12
    increments = quaternion_from_vector(rv)
    history = np.empty((len(t), 4))
    history[0] = [1., 0., 0., 0.]
    w, x, y, z = history[0]
    for i, (a, b, c, d) in enumerate(increments, 1):
        nw = w*a-x*b-y*c-z*d
        nx = w*b+x*a+y*d-z*c
        ny = w*c-x*d+y*a+z*b
        nz = w*d+x*c-y*b+z*a
        inverse_norm = 1/math.sqrt(nw*nw+nx*nx+ny*ny+nz*nz)
        w, x, y, z = nw*inverse_norm, nx*inverse_norm, ny*inverse_norm, nz*inverse_norm
        history[i] = [w, x, y, z]
    return history


def reconstruct_reference(t, raw_gyro, intervals, fit):
    """Multi-pose point estimate; shared-data uncertainty is not yet calibrated."""
    matrix = np.array(fit['correction_matrix'])
    bias = np.array(fit['raw_sensor_bias_rps'])
    calibrated = (raw_gyro-bias)@matrix.T
    history = inertial_quaternion_history(t, calibrated)
    block = max(2, round(.1/np.median(np.diff(t))))
    vectors, weights = [], []
    for i in fit['training_pose_indices']:
        a, b = intervals[i]
        values = rotate(history[a:b], calibrated[a:b])
        vectors.append(values.mean(0))
        weights.append(1/max(float(np.trace(mean_covariance(values, block))), 1e-16))
    weights = np.array(weights)
    weights /= np.sum(weights)
    vectors = np.array(vectors)
    mean = weights@vectors
    norm = float(np.linalg.norm(mean))
    if not np.isfinite(norm) or norm < .1*OMEGA:
        raise ValueError('no resolved common direction in transported Earth observations')
    projected = mean*(OMEGA/norm)
    last_inverse = history[-1].copy()
    last_inverse[1:] *= -1
    earth_last = rotate(last_inverse[None, :], projected[None, :])[0]
    return {'last_pose_earth_body_rps': earth_last.tolist(),
            'unprojected_inertial_mean_rps': mean.tolist(),
            'unprojected_mean_magnitude_over_earth_rate': norm/OMEGA,
            'inertial_pose_observations_rps': vectors.tolist(),
            'relative_weights': weights.tolist(), 'source_pose_indices': fit['training_pose_indices'],
            'complete_gyro_history_required': True,
            'absolute_heading_or_latitude_input': False,
            'uncertainty_verified': False, 'physical_parameters_validated': False,
            'limits': ['Fitted parameters and transported observations share data; no independent-average confidence claim',
                      'Fixed raw bias, accurate triads and continuous gyro history required',
                      'Untracked motion or reboot invalidates the final body-frame reference']}
