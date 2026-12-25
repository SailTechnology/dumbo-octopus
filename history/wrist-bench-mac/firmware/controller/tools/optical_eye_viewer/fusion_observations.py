"""Calibrated per-eye/per-ID bearings for the optical--IMU estimator.

No inferred range or legacy ``xyz_mm`` is passed to the estimator.  A nominal
aperture inverse is useful for a demo but never becomes a calibrated update.
All observation times are board-clock seconds; the caller supplies its epoch.
This module uses only the standard library and can fit/validate an affine
direction model from independent measured training and holdout data.
"""
from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path

from optical_geometry import OpticalGeometry


class ConfigurationError(ValueError):
    """Configuration is incomplete, inconsistent, or unsafe to interpret."""


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _number(value, name, minimum=None, maximum=None, positive=False):
    if not _finite(value) or (minimum is not None and value < minimum) or (
            maximum is not None and value > maximum) or (positive and value <= 0):
        raise ConfigurationError(f"{name}: invalid finite number")
    return float(value)


def _string(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ConfigurationError(f"{name}: nonempty string required")
    return value


def _vector(value, size, name):
    if not isinstance(value, (list, tuple)) or len(value) != size or not all(_finite(x) for x in value):
        raise ConfigurationError(f"{name}: finite vector of length {size} required")
    return [float(x) for x in value]


def _object(value, name, required=(), allowed=None):
    if not isinstance(value, dict):
        raise ConfigurationError(f"{name}: object required")
    if set(required) - value.keys():
        raise ConfigurationError(f"{name}: missing {sorted(set(required) - value.keys())}")
    if allowed is not None and value.keys() - set(allowed):
        raise ConfigurationError(f"{name}: unknown fields {sorted(value.keys() - set(allowed))}")
    return value


def _norm(vector):
    return math.sqrt(sum(x*x for x in vector))


def _unit(vector):
    length = _norm(vector)
    if length <= 1e-12:
        raise ConfigurationError("zero direction")
    return [x/length for x in vector]


def _quaternion(value, name):
    q = _vector(value, 4, name)
    if abs(_norm(q)-1) > 1e-5:
        raise ConfigurationError(f"{name}: unit wxyz quaternion required")


def _generation(value, name):
    if not isinstance(value, int) or isinstance(value, bool) or value < 0:
        raise ConfigurationError(f"{name}: nonnegative integer required")
    return value


def _cross2(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def _hull(points):
    points = sorted(set(tuple(p) for p in points))
    if len(points) < 3:
        raise ConfigurationError("direction training points do not span two dimensions")
    sides = []
    for values in (points, list(reversed(points))):
        side = []
        for p in values:
            while len(side) >= 2 and _cross2(side[-2], side[-1], p) <= 1e-12:
                side.pop()
            side.append(p)
        sides.append(side)
    result = sides[0][:-1]+sides[1][:-1]
    if len(result) < 3:
        raise ConfigurationError("direction training points are collinear")
    return [list(p) for p in result]


def _inside(point, polygon):
    signs = [_cross2(a, b, point) for a, b in zip(polygon, polygon[1:]+polygon[:1])]
    return all(x >= -1e-10 for x in signs) or all(x <= 1e-10 for x in signs)


def _singular_values(columns):
    a, b = columns
    aa, ab, bb = sum(x*x for x in a), sum(x*y for x,y in zip(a,b)), sum(x*x for x in b)
    disc = math.sqrt(max(0, (aa-bb)**2+4*ab*ab))
    return math.sqrt(max(0, (aa+bb-disc)/2)), math.sqrt(max(0, (aa+bb+disc)/2))


def _affine_direction(model, u, v):
    matrix = model['coefficients']
    tangents = [row[0]*u+row[1]*v+row[2] for row in matrix]
    unnormalized = [*tangents, 1.0]
    length = _norm(unnormalized)
    ray = [x/length for x in unnormalized]
    columns = []
    for index in (0, 1):
        derivative = [matrix[0][index], matrix[1][index], 0.0]
        projection = sum(a*b for a,b in zip(ray,derivative))
        columns.append([(d-r*projection)/length for d,r in zip(derivative,ray)])
    smallest, largest = _singular_values(columns)
    return ray, columns, smallest, largest


DEFAULT_GATES = {
    'minimum_amplitude_v': .0004,
    'minimum_amplitude_snr': 6.0,
    'maximum_residual_rms_v': .05,
    'maximum_uv_std': .10,
    'minimum_quadrant_fraction': .01,
    'minimum_sensitivity_uv_per_rad': .05,
    'maximum_jacobian_condition': 30.0,
    'sigma_floor_rad': .005,
    'window_motion_sigma_rad': .02,
    'maximum_sigma_rad': .15,
    'frequency_tolerance_hz': .05,
}


def _check_model(model, name, provenance):
    shared = {'kind', 'calibrated', 'calibration_id', 'gain_generation', 'gain_signature'}
    _object(model, name, shared)
    if not isinstance(model['calibrated'], bool):
        raise ConfigurationError(f'{name}.calibrated: boolean required')
    _generation(model['gain_generation'], f'{name}.gain_generation')
    _string(model['gain_signature'], f'{name}.gain_signature')
    if model['kind'] == 'nominal_air':
        _object(model, name, shared | {'aperture_mm', 'gap_mm', 'max_angle_deg'},
                shared | {'aperture_mm', 'gap_mm', 'max_angle_deg'})
        if model['calibrated'] or model['calibration_id'] is not None:
            raise ConfigurationError(f'{name}: nominal_air must remain uncalibrated')
        _number(model['aperture_mm'], f'{name}.aperture_mm', positive=True)
        _number(model['gap_mm'], f'{name}.gap_mm', positive=True)
        _number(model['max_angle_deg'], f'{name}.max_angle_deg', 5, 60)
        return
    if model['kind'] != 'affine_tangent':
        raise ConfigurationError(f'{name}.kind: expected affine_tangent or nominal_air')
    _object(model, name, shared | {'coefficients', 'validation', 'valid_domain'},
            shared | {'coefficients', 'validation', 'valid_domain'})
    _string(model['calibration_id'], f'{name}.calibration_id')
    if model['calibrated'] is not True or provenance == 'unconfigured':
        raise ConfigurationError(f'{name}: affine model requires measured or synthetic provenance')
    matrix = model['coefficients']
    if not isinstance(matrix, list) or len(matrix) != 2:
        raise ConfigurationError(f'{name}.coefficients: 2 by 3 matrix required')
    for row in matrix:
        _vector(row, 3, f'{name}.coefficients')
    if abs(matrix[0][0]*matrix[1][1]-matrix[0][1]*matrix[1][0]) <= 1e-10:
        raise ConfigurationError(f'{name}: singular direction calibration')
    validation = _object(model['validation'], f'{name}.validation',
        {'independent', 'fit_dataset_id', 'validation_dataset_id', 'sample_count',
         'rms_error_deg', 'max_error_deg', 'accepted_rms_error_deg', 'accepted_max_error_deg',
         'coverage_uv_polygon'})
    if validation['independent'] is not True:
        raise ConfigurationError(f'{name}: independent holdout validation required')
    fit_id = _string(validation['fit_dataset_id'], f'{name}.fit_dataset_id')
    held_id = _string(validation['validation_dataset_id'], f'{name}.validation_dataset_id')
    if fit_id == held_id:
        raise ConfigurationError(f'{name}: fit and validation dataset IDs must differ')
    count = _generation(validation['sample_count'], f'{name}.sample_count')
    if count < 5:
        raise ConfigurationError(f'{name}: at least five independent holdout directions required')
    rms = _number(validation['rms_error_deg'], f'{name}.rms_error_deg', 0)
    maximum = _number(validation['max_error_deg'], f'{name}.max_error_deg', rms)
    if rms > _number(validation['accepted_rms_error_deg'], f'{name}.accepted_rms_error_deg', positive=True):
        raise ConfigurationError(f'{name}: holdout RMS exceeds declared acceptance')
    if maximum > _number(validation['accepted_max_error_deg'], f'{name}.accepted_max_error_deg', positive=True):
        raise ConfigurationError(f'{name}: holdout maximum exceeds declared acceptance')
    domain = _object(model['valid_domain'], f'{name}.valid_domain',
        {'uv_polygon', 'dead_zone_center_uv', 'dead_zone_radius_uv', 'max_incidence_deg'})
    polygon = domain['uv_polygon']
    if not isinstance(polygon, list) or len(polygon) < 3:
        raise ConfigurationError(f'{name}: at least three UV polygon vertices required')
    for p in polygon:
        _vector(p, 2, f'{name}.uv_polygon')
        if any(abs(x) > 1 for x in p):
            raise ConfigurationError(f'{name}: UV polygon exceeds normalized quadrant bounds')
    hull = _hull(polygon)
    if len(hull) != len(polygon) or any(not _inside(p, polygon) for p in hull):
        raise ConfigurationError(f'{name}: UV polygon must be ordered and strictly convex')
    coverage = validation['coverage_uv_polygon']
    if not isinstance(coverage,list) or len(coverage) < 3:
        raise ConfigurationError(f'{name}: independent validation coverage must span two dimensions')
    for p in coverage:
        _vector(p,2,f'{name}.validation.coverage_uv_polygon')
    coverage_hull = _hull(coverage)
    if len(coverage_hull) != len(coverage) or any(not _inside(p,coverage) for p in coverage_hull):
        raise ConfigurationError(f'{name}: validation coverage polygon must be ordered and convex')
    if any(not _inside(p,coverage) for p in polygon):
        raise ConfigurationError(f'{name}: valid domain exceeds independent validation coverage')
    _vector(domain['dead_zone_center_uv'], 2, f'{name}.dead_zone_center_uv')
    _number(domain['dead_zone_radius_uv'], f'{name}.dead_zone_radius_uv', 0, 2)
    _number(domain['max_incidence_deg'], f'{name}.max_incidence_deg', 1, 80)


def load_config(source, require_calibrated=False):
    """Load and strictly validate a fusion configuration without touching hardware.

    A template with null geometry is accepted only while unconfigured.  Formal
    use requires measured provenance, independent direction checks, extrinsics,
    beacon geometry, and an explicit initial state.  Synthetic configs are
    executable for offline tests, but their provenance remains visible.
    """
    if isinstance(source, (str, Path)):
        with open(source, encoding='utf-8-sig') as handle:
            config = json.load(handle, parse_constant=lambda text: (_ for _ in ()).throw(
                ConfigurationError(f'nonfinite JSON number {text}')))
    else:
        config = copy.deepcopy(source)
    _object(config, 'config', {'schema_version', 'provenance', 'description', 'fusion', 'initial_state', 'optical'},
            {'schema_version', 'provenance', 'description', 'fusion', 'initial_state', 'optical'})
    if config['schema_version'] != 1 or isinstance(config['schema_version'], bool):
        raise ConfigurationError('schema_version: expected 1')
    provenance = config['provenance']
    if provenance not in ('unconfigured', 'measured', 'synthetic'):
        raise ConfigurationError('provenance: expected unconfigured, measured, or synthetic')
    _string(config['description'], 'description')
    fusion = _object(config['fusion'], 'fusion', {'mode', 'calibration_id', 'gravity_world_mps2', 'eyes', 'beacons', 'noise'},
        {'mode', 'calibration_id', 'gravity_world_mps2', 'eyes', 'beacons', 'noise',
         'history_s', 'max_imu_gap_s', 'gate_chi2', 'optical_timeout_s', 'max_bearing_correction_rad',
         'attitude_mode', 'max_bearing_residual_rad'})
    if fusion['mode'] not in ('moving_eyes', 'moving_beacons'):
        raise ConfigurationError('fusion.mode: unknown installation topology')
    if fusion.get('attitude_mode', 'joint') not in ('joint', 'imu_relative'):
        raise ConfigurationError('fusion.attitude_mode: expected joint or imu_relative')
    if 'max_bearing_residual_rad' in fusion:
        _number(fusion['max_bearing_residual_rad'], 'fusion.max_bearing_residual_rad', positive=True, maximum=math.pi)
    moving_eyes = fusion['mode'] == 'moving_eyes'
    gravity = _vector(fusion['gravity_world_mps2'], 3, 'fusion.gravity_world_mps2')
    if not 1 < _norm(gravity) < 20:
        raise ConfigurationError('fusion.gravity_world_mps2: implausible magnitude or wrong units')
    if provenance != 'unconfigured':
        _string(fusion['calibration_id'], 'fusion.calibration_id')
    elif fusion['calibration_id'] is not None:
        raise ConfigurationError('unconfigured calibration_id must be null')
    for key in ('eyes', 'beacons'):
        if not _object(fusion[key], f'fusion.{key}'):
            raise ConfigurationError(f'fusion.{key}: must not be empty')
    for eye_id, eye in fusion['eyes'].items():
        _string(eye_id, 'eye_id')
        pos = 'p_body_m' if moving_eyes else 'p_world_m'
        rot = 'q_body_eye_wxyz' if moving_eyes else 'q_world_eye_wxyz'
        _object(eye, f'fusion.eyes.{eye_id}', {'calibrated', pos, rot}, {'calibrated', pos, rot, 'gain_generations'})
        if not isinstance(eye['calibrated'], bool):
            raise ConfigurationError(f'{eye_id}.calibrated: boolean required')
        if eye['calibrated']:
            _vector(eye[pos], 3, f'{eye_id}.{pos}')
            _quaternion(eye[rot], f'{eye_id}.{rot}')
        elif eye[pos] is not None or eye[rot] is not None:
            raise ConfigurationError(f'{eye_id}: unmeasured extrinsics must be null')
        if 'gain_generations' in eye:
            generations = eye['gain_generations']
            if not isinstance(generations,list) or not generations:
                raise ConfigurationError(f'{eye_id}.gain_generations: nonempty list required')
            for generation in generations:
                _generation(generation,f'{eye_id}.gain_generations')
            if len(set(generations)) != len(generations):
                raise ConfigurationError(f'{eye_id}.gain_generations: duplicate generations')
    beacon_pos = 'position_world_m' if moving_eyes else 'position_body_m'
    for beacon_id, beacon in fusion['beacons'].items():
        _string(beacon_id, 'beacon_id')
        _object(beacon, f'beacons.{beacon_id}', {beacon_pos}, {beacon_pos})
        if beacon[beacon_pos] is not None:
            _vector(beacon[beacon_pos], 3, f'{beacon_id}.{beacon_pos}')
        elif provenance != 'unconfigured':
            raise ConfigurationError(f'{beacon_id}: measured beacon geometry missing')
    noise_names = {'accel_noise_density', 'gyro_noise_density', 'accel_bias_rw', 'gyro_bias_rw'}
    noise = _object(fusion['noise'], 'fusion.noise', noise_names, noise_names)
    for key, value in noise.items():
        _number(value, f'fusion.noise.{key}', positive=True)
    for key in ('history_s', 'max_imu_gap_s', 'gate_chi2', 'optical_timeout_s', 'max_bearing_correction_rad'):
        if key in fusion:
            _number(fusion[key], f'fusion.{key}', positive=True)
    state = config['initial_state']
    if state is not None:
        _object(state, 'initial_state', {'time_s', 'p_m', 'v_mps', 'q_wxyz', 'bg_rps', 'ba_mps2',
                 'covariance_std', 'epoch', 'source'},
                {'time_s', 'p_m', 'v_mps', 'q_wxyz', 'bg_rps', 'ba_mps2', 'covariance_std', 'epoch', 'source'})
        _number(state['time_s'], 'initial_state.time_s', 0)
        for key in ('p_m', 'v_mps', 'bg_rps', 'ba_mps2'):
            _vector(state[key], 3, f'initial_state.{key}')
        _quaternion(state['q_wxyz'], 'initial_state.q_wxyz')
        deviations = _vector(state['covariance_std'], 15, 'initial_state.covariance_std')
        if any(x <= 0 for x in deviations):
            raise ConfigurationError('initial_state: every standard deviation must be positive')
        _epoch(state['epoch'])
        _string(state['source'], 'initial_state.source')
    optical = _object(config['optical'], 'optical', {'decoder', 'maximum_window_s', 'eyes'},
                      {'decoder', 'maximum_window_s', 'eyes'})
    decoder = _object(optical['decoder'], 'optical.decoder',
        {'source', 'frequencies_hz', 'window_s', 'update_interval_ms'},
        {'source', 'frequencies_hz', 'window_s', 'update_interval_ms'})
    if decoder['source'] not in ('board_led_profile', 'configured_beacons'):
        raise ConfigurationError('decoder.source: unsupported source')
    frequencies = decoder['frequencies_hz']
    if not isinstance(frequencies, list) or not frequencies:
        raise ConfigurationError('decoder.frequencies_hz: nonempty list required')
    for hz in frequencies:
        _number(hz, 'decoder.frequencies_hz', positive=True)
    if len(set(frequencies)) != len(frequencies):
        raise ConfigurationError('decoder.frequencies_hz: distinct frequencies required')
    _number(decoder['window_s'], 'decoder.window_s', positive=True)
    _number(decoder['update_interval_ms'], 'decoder.update_interval_ms', positive=True)
    maximum_window = _number(optical['maximum_window_s'], 'optical.maximum_window_s', positive=True)
    if decoder['window_s'] > maximum_window:
        raise ConfigurationError('decoder.window_s exceeds optical.maximum_window_s')
    optical_eyes = _object(optical['eyes'], 'optical.eyes')
    if optical_eyes.keys() != fusion['eyes'].keys():
        raise ConfigurationError('fusion.eyes and optical.eyes must name the same eyes')
    hardware_indices = []
    all_calibrated = True
    for eye_id, eye in optical_eyes.items():
        prefix = f'optical.eyes.{eye_id}'
        _object(eye, prefix, {'hardware_eye_index', 'direction_model', 'id_mapping', 'gates', 'gain'},
                {'hardware_eye_index', 'direction_model', 'direction_models', 'id_mapping', 'gates', 'gain'})
        hardware_indices.append(_generation(eye['hardware_eye_index'], f'{prefix}.hardware_eye_index'))
        mapping = _object(eye['id_mapping'], f'{prefix}.id_mapping')
        if not mapping or len(set(mapping.values())) != len(mapping):
            raise ConfigurationError(f'{prefix}: distinct mapped beacon IDs required')
        for code, beacon_id in mapping.items():
            if not isinstance(code, str) or not code.isdigit() or str(int(code)) != code or not 1 <= int(code) <= len(frequencies):
                raise ConfigurationError(f'{prefix}: ID must be one-based frequency index')
            if beacon_id not in fusion['beacons']:
                raise ConfigurationError(f'{prefix}: unknown beacon {beacon_id}')
        gain = _object(eye['gain'], f'{prefix}.gain', {'mode', 'generation', 'signature'},
                       {'mode', 'generation', 'signature'})
        if gain['mode'] not in ('fixed_hardware', 'reported'):
            raise ConfigurationError(f'{prefix}.gain.mode: unsupported mode')
        _generation(gain['generation'], f'{prefix}.gain.generation')
        _string(gain['signature'], f'{prefix}.gain.signature')
        _check_model(eye['direction_model'], f'{prefix}.direction_model', provenance)
        if eye['direction_model']['gain_generation'] != gain['generation'] or eye['direction_model']['gain_signature'] != gain['signature']:
            raise ConfigurationError(f'{prefix}: base direction model and hardware gain disagree')
        extra_models = _object(eye.get('direction_models', {}), f'{prefix}.direction_models')
        for generation, model in extra_models.items():
            _check_model(model, f'{prefix}.direction_models.{generation}', provenance)
            if generation != str(model['gain_generation']):
                raise ConfigurationError(f'{prefix}: direction_models key must equal model gain generation')
        accepted_generations = fusion['eyes'][eye_id].get('gain_generations')
        model_generations = {eye['direction_model']['gain_generation']} | {x['gain_generation'] for x in extra_models.values()}
        if accepted_generations is not None and not model_generations.issubset(set(accepted_generations)):
            raise ConfigurationError(f'{prefix}: direction calibration generation excluded by fusion eye')
        gates = _object(eye['gates'], f'{prefix}.gates', set(DEFAULT_GATES), set(DEFAULT_GATES))
        for key, value in gates.items():
            _number(value, f'{prefix}.gates.{key}', positive=True)
        if gates['minimum_quadrant_fraction'] >= .25 or gates['maximum_uv_std'] > 1 or gates['maximum_jacobian_condition'] < 1:
            raise ConfigurationError(f'{prefix}: invalid quality gate range')
        if gates['sigma_floor_rad'] > gates['maximum_sigma_rad']:
            raise ConfigurationError(f'{prefix}: sigma floor exceeds acceptance limit')
        all_calibrated = all_calibrated and eye['direction_model']['calibrated'] and fusion['eyes'][eye_id]['calibrated']
    if len(set(hardware_indices)) != len(hardware_indices):
        raise ConfigurationError('hardware_eye_index must be unique')
    if require_calibrated and (provenance != 'measured' or not all_calibrated or state is None):
        raise ConfigurationError('formal fusion requires measured calibration, geometry, and explicit initial state')
    return config


def _epoch(value):
    if isinstance(value, bool) or not isinstance(value, (str, int)) or value == '' or (isinstance(value, int) and value < 0):
        raise ConfigurationError('epoch: nonempty board/session identity required')
    return value


class BearingAdapter:
    def __init__(self, config):
        self.config = load_config(config)

    def from_decoded(self, decoded, eye_id, epoch, gain_generation=None):
        """Convert one eye's demodulated window; invalid IDs remain diagnostic.

        ``gain_generation`` can default only for an explicitly fixed resistor
        configuration.  A switched range needs measured generation metadata;
        mixed generations invalidate the whole eye/window.  A missing ID does
        not discard another usable ID, nor does a saturated eye discard its peer.
        """
        _epoch(epoch)
        if eye_id not in self.config['optical']['eyes']:
            raise ConfigurationError(f'unknown configured eye {eye_id}')
        if not isinstance(decoded, dict):
            raise ValueError('decoded must be an object')
        eye = self.config['optical']['eyes'][eye_id]
        batch = {'time_s': None, 'window_start_s': None, 'window_end_s': None, 'epoch': epoch,
                 'observations': [], 'valid': False, 'reason': 'invalid_timestamp',
                 'provenance': self.config['provenance'], 'eye_id': eye_id}
        timing = [decoded.get(k) for k in ('window_start_us', 'measurement_time_us', 'window_end_us')]
        if not all(_finite(t) and t >= 0 for t in timing) or not timing[0] <= timing[1] <= timing[2] or timing[0] == timing[2]:
            return batch
        start, center, end = [t/1e6 for t in timing]
        batch.update(time_s=center, window_start_s=start, window_end_s=end)
        window_failure = None
        if abs(center-(start+end)/2) > 1e-6:
            window_failure = 'invalid_window_center'
        if end-start > self.config['optical']['maximum_window_s']+1e-6:
            window_failure = 'window_too_long'
        if 'epoch' in decoded and decoded['epoch'] != epoch:
            window_failure = 'epoch_mismatch'
        generation = gain_generation if gain_generation is not None else decoded.get('gain_generation')
        if generation is None and eye['gain']['mode'] == 'fixed_hardware':
            generation = eye['gain']['generation']
        generation_ok = isinstance(generation, int) and not isinstance(generation, bool) and generation >= 0
        mixed = decoded.get('gain_mixed') is True
        generations = decoded.get('gain_generations')
        if generations is not None:
            if not isinstance(generations, list) or not generations or any(not isinstance(x,int) or isinstance(x,bool) or x < 0 for x in generations):
                generation_ok = False
            else:
                mixed = mixed or len(set(generations)) > 1 or (generation_ok and set(generations) != {generation})
        if gain_generation is not None and decoded.get('gain_generation') not in (None, gain_generation):
            mixed = True
        model = eye['direction_models'].get(str(generation)) if 'direction_models' in eye else None
        if model is None and generation == eye['direction_model']['gain_generation']:
            model = eye['direction_model']
        if not generation_ok:
            window_failure = 'gain_unknown'
        elif mixed:
            window_failure = 'gain_mixed'
        elif model is None:
            window_failure = 'gain_uncalibrated'
        elif decoded.get('gain_signature') not in (None, model['gain_signature']):
            window_failure = 'gain_signature_mismatch'
        if decoded.get('range_settling') is True:
            window_failure = 'range_settling'
        rails = decoded.get('near_rail_fraction_abcd')
        rails_known = isinstance(rails, (list,tuple)) and len(rails) == 4 and all(_finite(x) and 0 <= x <= 1 for x in rails)
        saturated = decoded.get('saturated') is True or decoded.get('reason') == 'saturated' or (rails_known and any(x > 0 for x in rails))
        if not rails_known and not saturated:
            window_failure = window_failure or 'saturation_status_unknown'
        if saturated:
            window_failure = 'saturated'
        if decoded.get('valid') is not True:
            window_failure = window_failure or decoded.get('reason', 'decoder_invalid')
        if decoded.get('occluded') is True:
            window_failure = 'occluded'
        residuals = decoded.get('residual_rms_abcd_v')
        residual_known = isinstance(residuals, (list,tuple)) and len(residuals) == 4 and all(_finite(x) and x >= 0 for x in residuals)
        if not window_failure and (not residual_known or max(residuals) > eye['gates']['maximum_residual_rms_v']):
            window_failure = 'noise_high' if residual_known else 'noise_status_unknown'
        entries = copy.deepcopy(decoded.get('ids', []))
        if not isinstance(entries, list) or any(not isinstance(entry,dict) for entry in entries):
            entries = []
            window_failure = 'invalid_ids'
        ids = [str(entry.get('id')) for entry in entries]
        duplicates = {value for value in ids if ids.count(value) > 1}
        present_ids = set(ids)
        entries += [{'id':int(code), 'present':False} for code in eye['id_mapping'] if code not in present_ids]
        for entry in entries:
            code = str(entry.get('id'))
            beacon_id = eye['id_mapping'].get(code)
            observation = {'eye_id': eye_id, 'beacon_id': beacon_id or f'unmapped:{code}',
                'direction_eye': None, 'sigma_rad': None, 'valid': False, 'saturated': bool(saturated),
                'calibrated': False, 'gain_generation': generation if generation_ok else None,
                'gain_mixed': mixed, 'code_id': entry.get('id'), 'reason': 'unknown_id',
                'candidate_valid': False, 'calibration_id': model.get('calibration_id') if model else None}
            if beacon_id is None:
                batch['observations'].append(observation)
                continue
            reason = window_failure
            if code in duplicates:
                reason = 'duplicate_id'
            if entry.get('saturated') is True:
                observation['saturated'] = True
                reason = 'saturated'
            if not reason and entry.get('occluded') is True:
                reason = 'occluded'
            if not reason and entry.get('present') is not True:
                reason = 'not_detected'
            if not reason:
                frequency = self.config['optical']['decoder']['frequencies_hz'][int(code)-1]
                reason = self.evaluate_local(observation, entry, model, eye, frequency)
            if not reason:
                extrinsics = self.config['fusion']['eyes'][eye_id]['calibrated']
                key = 'position_world_m' if self.config['fusion']['mode'] == 'moving_eyes' else 'position_body_m'
                geometry = self.config['fusion']['beacons'][beacon_id][key] is not None
                observation['calibrated'] = bool(model['calibrated'] and extrinsics and geometry)
                if not observation['calibrated']:
                    reason = 'uncalibrated_direction' if not model['calibrated'] else 'uncalibrated_geometry'
            observation['reason'] = reason or 'ok'
            observation['valid'] = not bool(reason)
            batch['observations'].append(observation)
        batch['valid'] = any(entry['valid'] for entry in batch['observations'])
        batch['reason'] = 'ok' if batch['valid'] else window_failure or 'no_usable_bearings'
        return batch

    @staticmethod
    def evaluate_local(observation, entry, model, eye, frequency):
        """Apply the optical inverse only; caller must qualify the window, gain and model first.

        Never registers the eye in a body/world frame or sets fusion validity.
        """
        gates = eye['gates']
        if not _finite(entry.get('frequency_hz')) or abs(entry['frequency_hz']-frequency) > gates['frequency_tolerance_hz']:
            return 'id_frequency_mismatch'
        amplitude, snr = entry.get('sum_amplitude_v'), entry.get('amplitude_to_uncertainty')
        if not _finite(amplitude) or amplitude < gates['minimum_amplitude_v']:
            return 'signal_weak'
        if not _finite(snr) or snr < gates['minimum_amplitude_snr']:
            return 'snr_low'
        u, v, us, vs = [entry.get(key) for key in ('u', 'v', 'u_std', 'v_std')]
        if not all(_finite(x) for x in (u,v,us,vs)) or abs(u) >= 1 or abs(v) >= 1 or min(us,vs) < 0:
            return 'invalid_uv'
        if max(us,vs) > gates['maximum_uv_std']:
            return 'uv_noise_high'
        amplitudes = entry.get('amplitude_abcd_v')
        if not isinstance(amplitudes, (list,tuple)) or len(amplitudes) != 4 or not all(_finite(x) and x >= 0 for x in amplitudes):
            return 'invalid_quadrants'
        total = sum(amplitudes)
        if total <= 0 or abs(total-amplitude) > max(1e-9, total*1e-4):
            return 'amplitude_inconsistent'
        a,b,c,d = amplitudes
        if abs((a+b-c-d)/total-u) > 1e-5 or abs((b+c-a-d)/total-v) > 1e-5:
            return 'quadrant_mapping_inconsistent'
        if min(amplitudes)/total < gates['minimum_quadrant_fraction']:
            return 'edge_low_signal'
        if model['kind'] == 'nominal_air':
            geometry = OpticalGeometry(model['aperture_mm'], model['gap_mm'], model['max_angle_deg'])
            result = geometry.inverse(u,v)
            if not result.get('valid'):
                return result.get('reason','nominal_inverse_failed')
            observation.update(direction_eye=result['ray'], sigma_rad=gates['maximum_sigma_rad'],
                               candidate_valid=True, direction_model='nominal_air', diagnostics=result)
            return 'uncalibrated_direction'
        domain = model['valid_domain']
        if not _inside([u,v], domain['uv_polygon']):
            return 'outside_calibration_domain'
        if domain['dead_zone_radius_uv'] > 0 and math.hypot(u-domain['dead_zone_center_uv'][0], v-domain['dead_zone_center_uv'][1]) <= domain['dead_zone_radius_uv']:
            return 'center_ambiguous'
        ray, jacobian, smallest, largest = _affine_direction(model,u,v)
        incidence = math.degrees(math.atan2(math.hypot(*ray[:2]),ray[2]))
        if incidence > domain['max_incidence_deg']:
            return 'incidence_outside_calibration'
        condition = largest/smallest if smallest > 0 else math.inf
        sensitivity = 1/largest if largest > 0 else 0
        if smallest <= 1e-12 or sensitivity < gates['minimum_sensitivity_uv_per_rad'] or condition > gates['maximum_jacobian_condition']:
            return 'edge_low_sensitivity'
        # u and v share the same quadrant data. Without their cross covariance,
        # the sum of standard deviations is a conservative correlation bound.
        propagated_sigma = _norm(jacobian[0])*us + _norm(jacobian[1])*vs
        model_sigma = math.radians(model['validation']['rms_error_deg'])
        sigma = math.sqrt(propagated_sigma**2 + model_sigma**2 + gates['sigma_floor_rad']**2 + gates['window_motion_sigma_rad']**2)
        observation.update(direction_eye=ray, sigma_rad=sigma, direction_model='affine_tangent',
            diagnostics={'incidence_deg':incidence, 'sensitivity_uv_per_rad':sensitivity,
                'jacobian_condition':condition, 'amplitude_v':amplitude, 'amplitude_snr':snr,
                'sigma_assumption':'unknown_uv_correlation_bound_plus_holdout_rms_and_motion_floor'})
        if sigma > gates['maximum_sigma_rad']:
            return 'direction_noise_high'
        observation['candidate_valid'] = True
        return None


def merge_batches(batches, time_tolerance_s=1e-6):
    """Combine genuinely simultaneous eye windows; never hide a time offset.

    Normally push each eye's batch at its own center time.  Core correlation
    gating must be per eye so the second eye is not treated as a duplicate.
    """
    if not batches:
        raise ValueError('at least one batch required')
    result = copy.deepcopy(batches[0])
    result.pop('eye_id', None)
    pairs = {(x['eye_id'],x['beacon_id']) for x in result['observations']}
    for batch in batches[1:]:
        if batch['epoch'] != result['epoch']:
            raise ValueError('cannot merge different epochs')
        for key in ('time_s','window_start_s','window_end_s'):
            if not _finite(batch.get(key)) or not _finite(result.get(key)) or abs(batch[key]-result[key]) > time_tolerance_s:
                raise ValueError('cannot merge different observation times or windows')
        for observation in batch['observations']:
            pair = (observation['eye_id'],observation['beacon_id'])
            if pair in pairs:
                raise ValueError('duplicate eye/beacon observation')
            pairs.add(pair)
            result['observations'].append(copy.deepcopy(observation))
    result['valid'] = any(x['valid'] for x in result['observations'])
    result['reason'] = 'ok' if result['valid'] else 'no_usable_bearings'
    return result


def _solve3(matrix, rhs):
    a = [list(row)+[value] for row,value in zip(matrix,rhs)]
    for k in range(3):
        p = max(range(k,3), key=lambda i:abs(a[i][k]))
        if abs(a[p][k]) <= 1e-10:
            raise ConfigurationError('direction calibration training geometry is singular')
        a[k],a[p] = a[p],a[k]
        scale = a[k][k]
        a[k] = [x/scale for x in a[k]]
        for i in range(3):
            if i != k:
                scale = a[i][k]
                a[i] = [x-scale*y for x,y in zip(a[i],a[k])]
    return [row[-1] for row in a]


def fit_affine_direction(training, holdout, *, calibration_id, fit_dataset_id,
                         validation_dataset_id, gain_signature, gain_generation=0,
                         dead_zone_radius_uv=.03, max_incidence_deg=50,
                         accepted_rms_error_deg=2.0, accepted_max_error_deg=5.0):
    """Fit tan(x), tan(y) = affine(u,v), then score independent known directions.

    Each input record is {sample_id, u, v, direction_eye:[x,y,z]}.  Reference
    directions must be measured independently of this optical inverse.  The
    implementation checks IDs/domain/errors, but cannot prove physical truth
    or independence of user-supplied measurements.
    """
    if not isinstance(training,list) or len(training) < 6 or not isinstance(holdout,list) or len(holdout) < 5:
        raise ConfigurationError('at least six training and five holdout records required')
    if fit_dataset_id == validation_dataset_id:
        raise ConfigurationError('independent dataset identities required')
    ids = []
    checked = []
    for records in (training,holdout):
        current = []
        for record in records:
            _object(record,'calibration sample',{'sample_id','u','v','direction_eye'})
            ids.append(_string(record['sample_id'],'sample_id'))
            u,v = [_number(record[k],k,-1,1) for k in ('u','v')]
            ray = _unit(_vector(record['direction_eye'],3,'direction_eye'))
            if ray[2] <= 0:
                raise ConfigurationError('calibration reference must face the eye (+z)')
            current.append((u,v,ray))
        checked.append(current)
    if len(ids) != len(set(ids)):
        raise ConfigurationError('training and holdout sample IDs must be unique and disjoint')
    train, held = checked
    training_polygon = _hull([[u,v] for u,v,_ in train])
    polygon = _hull([[u,v] for u,v,_ in held])
    rows = [[u,v,1.0] for u,v,_ in train]
    gram = [[sum(row[i]*row[j] for row in rows) for j in range(3)] for i in range(3)]
    matrix = []
    for axis in (0,1):
        targets = [ray[axis]/ray[2] for _,_,ray in train]
        rhs = [sum(row[i]*y for row,y in zip(rows,targets)) for i in range(3)]
        matrix.append(_solve3(gram,rhs))
    model = {'kind':'affine_tangent','calibrated':True,'calibration_id':calibration_id,
        'gain_generation':gain_generation,'gain_signature':gain_signature,'coefficients':matrix,
        'valid_domain':{'uv_polygon':polygon,'dead_zone_center_uv':[0,0],
            'dead_zone_radius_uv':dead_zone_radius_uv,'max_incidence_deg':max_incidence_deg}}
    errors = []
    for u,v,truth in held:
        if not _inside([u,v],training_polygon):
            raise ConfigurationError('holdout point outside fitted calibration domain')
        if dead_zone_radius_uv > 0 and math.hypot(u,v) <= dead_zone_radius_uv:
            raise ConfigurationError('holdout point lies inside excluded optical dead zone')
        ray = _affine_direction(model,u,v)[0]
        angle = math.degrees(math.acos(max(-1,min(1,sum(a*b for a,b in zip(ray,truth))))))
        errors.append(angle)
    model['validation'] = {'independent':True,'fit_dataset_id':fit_dataset_id,
        'validation_dataset_id':validation_dataset_id,'sample_count':len(held),
        'coverage_uv_polygon':copy.deepcopy(polygon),
        'rms_error_deg':math.sqrt(sum(x*x for x in errors)/len(errors)), 'max_error_deg':max(errors),
        'accepted_rms_error_deg':accepted_rms_error_deg,'accepted_max_error_deg':accepted_max_error_deg}
    _check_model(model,'fitted_model','measured')
    return model


def example_config(mode='moving_beacons', synthetic=False):
    """Return an unconfigured field template or explicitly synthetic demo.

    Synthetic coordinates below describe an invented laboratory fixture, never
    a measurement of the current PCB, eye holder, or IMU installation.
    """
    if mode not in ('moving_eyes','moving_beacons'):
        raise ConfigurationError('unknown example topology')
    moving_eyes = mode == 'moving_eyes'
    position_key = 'p_body_m' if moving_eyes else 'p_world_m'
    rotation_key = 'q_body_eye_wxyz' if moving_eyes else 'q_world_eye_wxyz'
    beacon_key = 'position_world_m' if moving_eyes else 'position_body_m'
    fusion_eyes, optical_eyes = {}, {}
    for index in (0,1):
        eye_id = f'eye{index}'
        fusion_eyes[eye_id] = {'calibrated':synthetic,
            position_key:[(-.03 if index == 0 else .03),0,0] if synthetic else None,
            rotation_key:[1,0,0,0] if synthetic else None}
        signature = 'SYNTHETIC_LINEAR_RESPONSE' if synthetic else 'Rf=22M;Cf=47pF;post=1k+3.3uF;manual_fixed'
        model = {'kind':'nominal_air','calibrated':False,'calibration_id':None,
            'gain_generation':0,'gain_signature':signature,
            'aperture_mm':7.0,'gap_mm':3.9,'max_angle_deg':45.0}
        if synthetic:
            model = {'kind':'affine_tangent','calibrated':True,'calibration_id':f'synthetic_{eye_id}_v1',
                'gain_generation':0,'gain_signature':signature,
                'coefficients':[[-.8,0,0],[0,-.8,0]],
                'valid_domain':{'uv_polygon':[[-.8,-.8],[.8,-.8],[.8,.8],[-.8,.8]],
                    'dead_zone_center_uv':[0,0],'dead_zone_radius_uv':.03,'max_incidence_deg':50},
                'validation':{'independent':True,'fit_dataset_id':'synthetic_training',
                    'validation_dataset_id':'synthetic_holdout','sample_count':20,
                    'coverage_uv_polygon':[[-.8,-.8],[.8,-.8],[.8,.8],[-.8,.8]],
                    'rms_error_deg':.25,'max_error_deg':.7,'accepted_rms_error_deg':2.0,'accepted_max_error_deg':5.0}}
        optical_eyes[eye_id] = {'hardware_eye_index':index,'direction_model':model,
            'id_mapping':{'1':'beacon1','2':'beacon2'},'gates':copy.deepcopy(DEFAULT_GATES),
            'gain':{'mode':'fixed_hardware','generation':0,'signature':signature}}
    config = {'schema_version':1,'provenance':'synthetic' if synthetic else 'unconfigured',
        'description':('SYNTHETIC fixture for software testing; not measured hardware.' if synthetic else
            '未标定模板；null外参/灯位/初态必须实测填写，名义空气方向不得用作正式融合。'),
        'fusion':{'mode':mode,'calibration_id':'synthetic_fixture_v1' if synthetic else None,
            'attitude_mode':'joint' if synthetic else 'imu_relative',
            'max_bearing_residual_rad':math.pi if synthetic else math.radians(20.),
            'gravity_world_mps2':[0,0,-9.80665],'eyes':fusion_eyes,
            'beacons':{f'beacon{i+1}':{beacon_key:([(-.2 if i == 0 else .2),.1,2.0] if moving_eyes else
                [(-.1 if i == 0 else .1),.05,0]) if synthetic else None} for i in (0,1)},
            'noise':{'accel_noise_density':.04,'gyro_noise_density':.004,'accel_bias_rw':.001,'gyro_bias_rw':.0001},
            'history_s':3.0,'max_imu_gap_s':.05,'gate_chi2':9.21,'optical_timeout_s':1.5},
        'initial_state':{'time_s':0.0,'p_m':[0,0,0] if moving_eyes else [0,0,2],
            'v_mps':[0,0,0],'q_wxyz':[1,0,0,0],'bg_rps':[0,0,0],'ba_mps2':[0,0,0],
            'covariance_std':[.1]*3+[.1]*3+[.05]*3+[.01]*3+[.05]*3,
            'epoch':'synthetic_epoch','source':'invented synthetic ground-truth initial state'} if synthetic else None,
        'optical':{'decoder':{'source':'board_led_profile','frequencies_hz':[8.0,13.0],
            'window_s':.75,'update_interval_ms':100},'maximum_window_s':1.0,'eyes':optical_eyes}}
    return load_config(config)


def synthetic_decoded(u=.2, v=.1, start_s=0.0):
    """Invented demodulated data for interface examples; not a bench recording."""
    amplitude = .02
    fractions = [(1+u-v)/4,(1+u+v)/4,(1-u+v)/4,(1-u-v)/4]
    ids = [{'id':index+1,'frequency_hz':hz,'present':True,'u':u,'v':v,'u_std':.003,'v_std':.003,
            'amplitude_abcd_v':[amplitude*x for x in fractions],'sum_amplitude_v':amplitude,
            'amplitude_to_uncertainty':30.0} for index,hz in enumerate((8.0,13.0))]
    return {'valid':True,'reason':'ok','window_start_us':start_s*1e6,
        'window_end_us':(start_s+.75)*1e6,'measurement_time_us':(start_s+.375)*1e6,
        'near_rail_fraction_abcd':[0]*4,'residual_rms_abcd_v':[.0001]*4,'ids':ids}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--example',choices=('moving_eyes','moving_beacons'))
    action.add_argument('--demo',choices=('moving_eyes','moving_beacons'))
    action.add_argument('--validate',metavar='CONFIG_JSON')
    action.add_argument('--fit',metavar='CALIBRATION_JSON')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--require-calibrated',action='store_true')
    args = parser.parse_args()
    if args.example:
        result = example_config(args.example)
    elif args.demo:
        config = example_config(args.demo,synthetic=True)
        adapter = BearingAdapter(config)
        good = adapter.from_decoded(synthetic_decoded(),'eye0','synthetic_epoch')
        bad = synthetic_decoded()
        bad.update(valid=False,reason='saturated',near_rail_fraction_abcd=[.1,0,0,0])
        result = {'provenance':'synthetic','mode':args.demo,'config':config,
            'batch':merge_batches([good,adapter.from_decoded(bad,'eye1','synthetic_epoch')])}
    elif args.validate:
        config = load_config(args.validate,require_calibrated=args.require_calibrated)
        try:
            load_config(config,require_calibrated=True)
            formal_ready = True
        except ConfigurationError:
            formal_ready = False
        result = {'valid':True,'provenance':config['provenance'],'mode':config['fusion']['mode'],
                  'formal_ready':formal_ready}
    else:
        data = json.loads(Path(args.fit).read_text(encoding='utf-8-sig'))
        result = fit_affine_direction(**data)
    text = json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n'
    if args.output:
        if args.output.exists():
            raise SystemExit(f'不会覆盖已有文件：{args.output}')
        args.output.write_text(text,encoding='utf-8')
        print(str(args.output.resolve()))
    else:
        print(text,end='')


if __name__ == '__main__':
    main()
