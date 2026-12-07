"""Offline, orientation-assisted relative optical mapping. Never writes hardware/NVS.

Outputs are research candidates in arbitrary units, never formal fusion configs.
Gyro orientation, eye mounting and a local affine direction model are assumptions;
accelerometer translation, full refractive calibration and time-offset fitting
are not implemented. See RELATIVE_SELFCAL.md before recording real data.
"""
from __future__ import annotations
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp


def load(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def save_new(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)


def unit(a):
    a = np.asarray(a, float)
    return a / np.maximum(np.linalg.norm(a, axis=-1, keepdims=True), 1e-12)


def matrix(q):
    q = np.asarray(q, float)
    if q.shape != (4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1) > 1e-3:
        raise ValueError('Require a unit quaternion [w,x,y,z]')
    return Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix()


def prepare(record, config):
    """Decode saved raw eye sweeps; integrate valid high-rate gyro in one epoch."""
    from optical_codes import decode
    events = [json.loads(s) for s in Path(record).read_text(encoding='utf-8-sig').splitlines() if s.strip()]
    if not events or events[0].get('type') != 'header' or events[-1].get('type') != 'footer':
        raise ValueError('Require a complete joint.jsonl with header and footer')
    if sum(e['type'] == 'header' for e in events) != 1:
        raise ValueError('Do not concatenate recording sessions')
    imu = [s for e in events if e['type'] == 'imu_samples' for s in e['data']]
    frames = [e['data'] for e in events if e['type'] == 'eye_frame']
    if len(imu) < 100 or not frames:
        raise ValueError('Missing high-rate IMU/raw eye data; status snapshots are insufficient')
    if len({s['epoch'] for s in imu}) != 1 or any(not s.get('valid', False) or s.get('saturated', True)
                                               or not s.get('timebase_ready', False) for s in imu):
        raise ValueError('IMU epoch change, invalid data or saturation')
    t = np.array([s['time_s'] for s in imu], float)
    dt = np.diff(t)
    if not np.isfinite(t).all() or np.any(dt <= 0) or np.max(dt) > .02 or any(
            b['sequence'] != a['sequence']+1 for a, b in zip(imu, imu[1:])):
        raise ValueError('IMU sequence/time gap: split or reacquire; do not interpolate lost IMU')
    if len({f['boot_id'] for f in frames}) != 1 or len({f.get('board_boot_id') for f in frames}) != 1:
        raise ValueError('Eye stream restarted')
    for f in frames:
        times, counters = f['read_us_ch'], f['counter_ch']
        if len(times) != 4 or len(counters) != 4 or any(b <= a for a,b in zip(times,times[1:])) or any(
                (b-a)%256 != 1 for a,b in zip(counters,counters[1:])):
            raise ValueError('Incomplete or misordered four-quadrant sweep')
    # Switching gains/direction calibrations within one mapping run is invalid.
    gain_states = set()
    for event in events:
        if event['type'] == 'eye_metadata':
            gain_states.add(json.dumps([(e.get('address'), e.get('calibration')) for e in event['data'].get('eyes',[])],sort_keys=True))
    if len(gain_states) > 1:
        raise ValueError('Eye calibration changed during recording; split the sessions')
    board_ids = {e['data'].get('board_boot_id') for e in events if e['type'] == 'imu_metadata'} - {None}
    if board_ids and board_ids != {frames[0].get('board_boot_id')}:
        raise ValueError('IMU and eyes belong to different board boots')
    still_s = float(config['declared_initial_still_s'])
    if still_s < 1:
        raise ValueError('Declare at least 1 s actually held still at recording start')
    g = np.array([s['gyro_rps'] for s in imu], float)
    acc = np.array([s['accel_mps2'] for s in imu], float)
    mask = t < t[0]+still_s
    if mask.sum() < 100 or t[-1]-t[0] <= still_s+2:
        raise ValueError('Recording too short')
    if not np.isfinite(g).all() or not np.isfinite(acc).all():
        raise ValueError('Non-finite IMU')
    if np.max(np.std(g[mask], axis=0)) > .015 or np.max(np.std(acc[mask], axis=0)) > .15:
        raise ValueError('Declared stationary prefix is not sufficiently quiet')
    bias = g[mask].mean(axis=0)
    rotations = [Rotation.identity()]
    for i, step in enumerate(dt, 1):
        rotations.append(rotations[-1]*Rotation.from_rotvec((g[i]-bias)*step))
    slerp = Slerp(t, Rotation.concatenate(rotations))
    windows, rejected = [], Counter()
    window = float(config['window_s'])
    if not .1 <= window <= 2:
        raise ValueError('window_s must be 0.1..2')
    for eye_id, eye in config['eyes'].items():
        selected = [f for f in frames if f['eye'] == eye['hardware_eye_index']]
        last_end = -np.inf
        last_attempt = -np.inf
        for k, frame in enumerate(selected):
            end = frame['read_us_ch'][-1]*1e-6
            if end-window < max(last_end, t[0]+still_s) or end > t[-1] or end-last_attempt < window:
                continue
            last_attempt = end  # Failed windows must not trigger an expensive fit at every ADC frame.
            batch = [f for f in selected[max(0, k-3000):k+1] if f['read_us_ch'][-1] >= (end-window)*1e6]
            # Validate global sequence using the corresponding interleaved stream.
            if not batch:
                continue
            subset = [f for f in frames if batch[0]['seq'] <= f['seq'] <= batch[-1]['seq']]
            result = decode(subset, eye=eye['hardware_eye_index'], window_s=window,
                            frequencies=config['frequencies_hz'])
            if not result['valid']:
                rejected[result['reason']] += 1
                continue
            start = result['window_start_us']*1e-6
            center = result['measurement_time_us']*1e-6
            if start < t[0] or end > t[-1]:
                continue
            rotation_window = slerp(np.linspace(start, end, 9))
            movement = np.degrees((slerp(center).inv()*rotation_window).magnitude()).max()
            if movement > config.get('maximum_window_rotation_deg', 3.):
                rejected['rotation_within_window'] += 1
                continue
            obs = [dict(eye=eye_id, beacon=str(x['id']), uv=[x['u'], x['v']]) for x in result['ids']
                   if x['present'] and np.hypot(x['u'], x['v']) >= config.get('minimum_uv_radius', .05)
                   and max(x['u_std'], x['v_std']) <= .05]
            if len(obs) < 3:
                rejected['fewer_than_three_ids'] += 1
                continue
            q = slerp(center).as_quat()
            windows.append(dict(time_s=center, q_wxyz=q[[3, 0, 1, 2]].tolist(), observations=obs))
            last_end = end
    windows.sort(key=lambda v: v['time_s'])
    if len(windows) > 120:
        windows = [windows[i] for i in np.linspace(0, len(windows)-1, 120).astype(int)]
    return dict(schema=1, provenance='recorded_unvalidated', eyes=config['eyes'], views=windows,
                acquisition=dict(source_sha256=hashlib.sha256(Path(record).read_bytes()).hexdigest(),
                                 gyro_bias_rps=bias.tolist(), rejected=dict(rejected),
                                 orientation='gyro_integrated_no_translation_or_gravity_update',
                                 maximum_gyro_drift_not_independently_measured=True))


def solve(data, max_nfev=150):
    if data.get('schema') != 1 or data.get('provenance') not in ('synthetic', 'recorded_unvalidated'):
        raise ValueError('Require explicit schema and provenance')
    views, eyes = data['views'], data['eyes']
    if len(views) < 20 or not 1 <= len(eyes) <= 2:
        raise ValueError('Need >=20 accepted views, and 1 or 2 configured eyes')
    if any(b['time_s'] <= a['time_s'] for a, b in zip(views, views[1:])):
        raise ValueError('View times must increase strictly')
    eye_ids = sorted(eyes)
    er = {e: matrix(eyes[e]['q_body_eye_wxyz']) for e in eyes}
    nominal = np.array([eyes[e]['tangent_matrix'] for e in eye_ids], float)
    if nominal.shape != (len(eyes), 2, 3) or not np.isfinite(nominal).all():
        raise ValueError('Need rough finite 2x3 tangent matrices per eye')
    # Re-anchor orientation at the first accepted optical view; no absolute yaw.
    r0 = matrix(views[0]['q_wxyz'])
    R = [r0.T@matrix(v['q_wxyz']) for v in views]
    # Whole temporal blocks are held out, not adjacent overlapping samples.
    held = [i for i in range(len(views)) if (i//2)%5 == 4]
    train = [i for i in range(len(views)) if i not in held]
    lamps = sorted({o['beacon'] for i in train for o in views[i]['observations']})
    if len(lamps) < 4:
        raise ValueError('Need >=4 uniquely identified lamps for map checks')
    li = {b: i for i, b in enumerate(lamps)}
    ei = {e: i for i, e in enumerate(eye_ids)}
    vi = {v: i for i, v in enumerate(train)}
    rows = []
    for i in train:
        seen = set()
        for o in views[i]['observations']:
            key = (o['eye'], o['beacon'])
            uv = np.array(o['uv'], float)
            if key in seen or o['eye'] not in ei or uv.shape != (2,) or not np.isfinite(uv).all() or np.max(abs(uv)) > 1:
                raise ValueError('Duplicate/unknown/non-finite observation')
            seen.add(key)
            rows.append((vi[i], li[o['beacon']], ei[o['eye']], np.r_[uv, 1.]))
    nv, nb, ne = len(train), len(lamps), len(eye_ids)
    rotations = np.array([R[i] for i in train])
    for e in range(ne):
        uv = np.array([x[3][:2] for x in rows if x[2] == e])
        if len(uv) < 20 or np.linalg.eigvalsh(np.cov(uv.T)).min() < .001:
            raise ValueError('Insufficient two-dimensional optical coverage')
    motion = Rotation.from_matrix(rotations).as_rotvec()
    if np.linalg.svd(motion-motion.mean(axis=0), compute_uv=False)[1] < .1:
        raise ValueError('Need rotation about >=2 independent axes')
    # Orientation-known bearing SfM: p0=0 removes global translation. The
    # smallest right singular vector supplies a scale-free initial map.
    size = 3*(nv-1+nb)
    A = np.zeros((3*len(rows), size))
    for k, (v, b, e, uv) in enumerate(rows):
        ray = rotations[v]@er[eye_ids[e]]@unit(np.r_[nominal[e]@uv, 1.])
        P = np.eye(3)-np.outer(ray, ray)
        A[3*k:3*k+3, 3*(nv-1+b):3*(nv+b)] = P
        if v:
            A[3*k:3*k+3, 3*(v-1):3*v] = -P
    _, singular, vh = np.linalg.svd(A, full_matrices=False)
    if len(singular) < size or singular[-2]/max(singular[0], 1e-12) < 1e-5:
        raise ValueError('Disconnected/degenerate geometry; translate and reconnect visible IDs')
    initial = vh[-1]
    def unpack_geometry(x):
        return np.vstack([np.zeros(3), x[:3*(nv-1)].reshape(-1, 3)]), x[3*(nv-1):size].reshape(-1, 3)
    p, b = unpack_geometry(initial)
    depths = [(rotations[v]@er[eye_ids[e]]).T@(b[j]-p[v]) for v,j,e,_ in rows]
    if np.median([x[2] for x in depths]) < 0:
        initial *= -1
    _, b = unpack_geometry(initial)
    baseline = np.linalg.norm(b[1]-b[0])
    if baseline < 1e-8:
        raise ValueError('Unresolved scale baseline')
    initial /= baseline
    # Refine local affine optics along with positions. Mounting rotations are
    # fixed rough inputs, not claimed to be automatically calibrated.
    x0 = np.r_[initial, nominal.ravel()]
    obs_v = np.array([r[0] for r in rows]); obs_b = np.array([r[1] for r in rows])
    obs_e = np.array([r[2] for r in rows]); uv = np.array([r[3] for r in rows])
    eye_world = np.array([rotations[v]@er[eye_ids[e]] for v,_,e,_ in rows])
    def residual(x, priors=True):
        p, b = unpack_geometry(x)
        model = x[size:].reshape(ne, 2, 3)
        observed = unit(np.column_stack([np.einsum('nij,nj->ni', model[obs_e], uv), np.ones(len(rows))]))
        predicted = unit(np.einsum('nji,nj->ni', eye_world, b[obs_b]-p[obs_v]))
        result = ((predicted-observed)/.01).ravel()
        if priors:
            result = np.r_[result, (np.linalg.norm(b[1]-b[0])-1)*100,
                           ((model-nominal)/.25).ravel()]
        return result
    from scipy.sparse import lil_matrix
    sparsity = lil_matrix((3*len(rows)+1+ne*6, len(x0)), dtype=int)
    for k, (v, b, e, _) in enumerate(rows):
        if v: sparsity[3*k:3*k+3, 3*(v-1):3*v] = 1
        sparsity[3*k:3*k+3, 3*(nv-1+b):3*(nv+b)] = 1
        sparsity[3*k:3*k+3, size+6*e:size+6*(e+1)] = 1
    sparsity[3*len(rows), 3*(nv-1):3*(nv+1)] = 1
    sparsity[3*len(rows)+1:, size:] = np.eye(ne*6)
    fit = least_squares(residual, x0, jac_sparsity=sparsity.tocsr(), loss='soft_l1', max_nfev=max_nfev,
                        ftol=1e-7, xtol=1e-7, gtol=1e-7)
    p, b = unpack_geometry(fit.x); model = fit.x[size:].reshape(ne, 2, 3)
    # Co-located eye approximation: do not silently treat mechanical baselines
    # as measured. Its near-field error is a known limitation of this prototype.
    held_errors, held_positions = [], []
    for i in held:
        obs = [o for o in views[i]['observations'] if o['beacon'] in li]
        if len({o['beacon'] for o in obs}) < 3:
            continue
        test_id = sorted({o['beacon'] for o in obs})[i % len({o['beacon'] for o in obs})]
        M, y = [], []
        for o in obs:
            if o['beacon'] == test_id: continue
            ray = R[i]@er[o['eye']]@unit(np.r_[model[ei[o['eye']]]@np.r_[o['uv'], 1.], 1.])
            P = np.eye(3)-np.outer(ray, ray); M.append(P); y.append(P@b[li[o['beacon']]])
        M, y = np.vstack(M), np.concatenate(y)
        if np.linalg.cond(M) > 100: continue
        pos = np.linalg.lstsq(M, y, rcond=None)[0]
        held_positions.append(dict(view=i, position=pos.tolist()))
        for o in obs:
            if o['beacon'] != test_id: continue
            observed = unit(np.r_[model[ei[o['eye']]]@np.r_[o['uv'], 1.], 1.])
            predicted = unit((R[i]@er[o['eye']]).T@(b[li[test_id]]-pos))
            held_errors.append(float(np.degrees(np.arccos(np.clip(predicted@observed, -1, 1)))))
    chord = residual(fit.x, False).reshape(-1, 3)*.01
    train_deg = np.degrees(2*np.arcsin(np.clip(np.linalg.norm(chord, axis=1)/2, 0, 1)))
    cheirality = np.mean([((rotations[v]@er[eye_ids[e]]).T@(b[j]-p[v]))[2] > 0 for v,j,e,_ in rows])
    validation_rms = float(np.sqrt(np.mean(np.square(held_errors)))) if held_errors else None
    checks = dict(optimizer_converged=bool(fit.success), positive_depth_fraction=float(cheirality),
                  holdout_count=len(held_errors), holdout_rms_deg=validation_rms,
                  train_rms_deg=float(np.sqrt(np.mean(train_deg**2))),
                  bootstrap_nullspace_ratio=float(singular[-2]/max(singular[-1], 1e-12)))
    passed = bool(fit.success and cheirality > .98 and len(held_errors) >= 4 and validation_rms < 3 and checks['train_rms_deg'] < 3)
    return dict(schema=1, provenance=data['provenance'], status='relative_candidate' if passed else 'rejected_candidate',
                internal_checks_passed=passed, formal_fusion_ready=False, independently_validated=False,
                units='arbitrary; distance between first two sorted beacon IDs = 1',
                origin='first accepted training optical pose', axes='first accepted IMU orientation; yaw is arbitrary',
                assumptions=['gyro orientation supplied, not optimized', 'eye mounting rotations fixed at supplied rough values',
                             'eye optical centers approximated as co-located', 'local affine tangent model only',
                             'no refraction/multipath/delay calibration; no independent position truth'],
                checks=checks, beacons={name:b[i].tolist() for i,name in enumerate(lamps)},
                training_trajectory=[dict(view=i, time_s=views[i]['time_s'], position=p[k].tolist()) for k,i in enumerate(train)],
                heldout_trajectory=held_positions,
                direction_candidates={name:dict(coefficients=model[i].tolist(), calibrated=False) for i,name in enumerate(eye_ids)},
                input_sha256=hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest())


def demo_data():
    rng = np.random.default_rng(42)
    model = np.array([[-.8, 0, 0], [0, -.8, 0.]])
    beacons = np.array([[x, y, z] for x in (-1., 1.) for y in (-.7, .7) for z in (3., 4.)])
    views = []
    for i in range(40):
        a = i*.24
        pos = np.array([.45*np.sin(a), .3*np.cos(a), .2*np.sin(a*.6)])
        rot = Rotation.from_rotvec([.13*np.sin(a*.7), .16*np.cos(a*.8), .1*np.sin(a)])
        obs = []
        for j, lamp in enumerate(beacons):
            ray = rot.inv().apply(lamp-pos)
            uv = (ray[:2]/ray[2])/-.8+rng.normal(0, .0005, 2)
            obs.append(dict(eye='eye0', beacon=str(j+1), uv=uv.tolist()))
        q = rot.as_quat()
        views.append(dict(time_s=i, q_wxyz=q[[3,0,1,2]].tolist(), observations=obs))
    return dict(schema=1, provenance='synthetic', eyes={'eye0':dict(q_body_eye_wxyz=[1,0,0,0],
                tangent_matrix=model.tolist(), hardware_eye_index=0)}, views=views)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='action', required=True)
    s = sub.add_parser('demo'); s.add_argument('--output', required=True)
    s = sub.add_parser('template'); s.add_argument('--output', required=True)
    s = sub.add_parser('prepare'); s.add_argument('record'); s.add_argument('--config', required=True); s.add_argument('--output', required=True)
    s = sub.add_parser('solve'); s.add_argument('input'); s.add_argument('--output', required=True)
    s = sub.add_parser('run'); s.add_argument('record'); s.add_argument('--config', required=True); s.add_argument('--output', required=True)
    a = p.parse_args()
    if a.action == 'template':
        result = dict(frequencies_hz=[8,13,18], window_s=.75, declared_initial_still_s=2,
                      maximum_window_rotation_deg=3, minimum_uv_radius=.05,
                      eyes={'eye0':dict(hardware_eye_index=0, q_body_eye_wxyz=None, tangent_matrix=None)},
                      note='Fill actual frequencies, rough eye-to-IMU rotation and rough affine tangent response. No automatic hardware commands.')
    elif a.action == 'demo':
        result = dict(input=demo_data(), result=solve(demo_data()))
    elif a.action == 'prepare':
        result = prepare(a.record, load(a.config))
    elif a.action == 'run':
        folder = Path(a.output)
        folder.mkdir(parents=True, exist_ok=False)
        try:
            prepared = prepare(a.record, load(a.config))
            save_new(folder/'prepared.json', prepared)
            result = solve(prepared)
            save_new(folder/'relative_map.json', result)
        except (ValueError, KeyError, TypeError, np.linalg.LinAlgError) as error:
            save_new(folder/'failure.json', dict(status='rejected', reason=str(error), formal_fusion_ready=False))
            raise
        print(json.dumps(dict(output=str(folder.resolve()),status=result['status']),ensure_ascii=False))
        return
    else:
        result = solve(load(a.input))
    save_new(a.output, result)
    print(json.dumps(dict(output=str(Path(a.output).resolve()), status=result.get('status', a.action)), ensure_ascii=False))


if __name__ == '__main__':
    main()
