"""Offline optical direction calibration with explicit provenance and holdout data.

This command never operates hardware or guesses extrinsics/initial pose.  A
successful direction fit is a partial calibration, not a navigation certificate.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys

from fusion_observations import ConfigurationError, fit_affine_direction, load_config


def _number(value, name, minimum=None, maximum=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ConfigurationError(f'{name}: finite number required')
    if minimum is not None and value < minimum or maximum is not None and value > maximum:
        raise ConfigurationError(f'{name}: outside permitted range')
    return float(value)


def _text(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ConfigurationError(f'{name}: nonempty string required')
    return value


def _unit(values, name):
    if not isinstance(values, list) or len(values) != 3:
        raise ConfigurationError(f'{name}: three components required')
    vector = [_number(x, name) for x in values]
    length = math.sqrt(sum(x*x for x in vector))
    if length == 0 or vector[2] <= 0:
        raise ConfigurationError(f'{name}: nonzero direction facing +z required')
    return [x/length for x in vector]


def _ray(sample):
    keys = [k for k in ('direction_eye', 'source_position_eye_m', 'angles_deg') if k in sample]
    if len(keys) != 1:
        raise ConfigurationError('sample: supply exactly one of direction_eye, source_position_eye_m, angles_deg')
    key = keys[0]
    if key != 'angles_deg':
        return _unit(sample[key], key)
    values = sample[key]
    if not isinstance(values, list) or len(values) != 2:
        raise ConfigurationError('angles_deg: [atan(x/z), atan(y/z)] in degrees required')
    angles = [_number(x, 'angles_deg', -80, 80) for x in values]
    return _unit([math.tan(math.radians(angles[0])), math.tan(math.radians(angles[1])), 1.0], key)


def _hull(points):
    points = sorted(set(tuple(p) for p in points))
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    lower, upper = [], []
    for p in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return [list(p) for p in lower[:-1]+upper[:-1]]


def _area(polygon):
    return abs(sum(a[0]*b[1]-a[1]*b[0] for a, b in zip(polygon, polygon[1:]+polygon[:1])))/2


def _angle(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, sum(x*y for x, y in zip(a, b))))))


def _statistics(records, model):
    coefficients = model['coefficients']
    residuals, incidences = [], []
    for sample in records:
        row = [sample['u'], sample['v'], 1.0]
        predicted = _unit([sum(x*y for x,y in zip(axis,row)) for axis in coefficients]+[1.0], 'prediction')
        ray = sample['direction_eye']
        error = _angle(predicted, ray)
        incidences.append(math.degrees(math.acos(max(-1.0, min(1.0, ray[2])))))
        residuals.append({'sample_id':sample['sample_id'], 'u':sample['u'], 'v':sample['v'],
                          'angular_error_deg':error, 'reference_direction_eye':ray,
                          'predicted_direction_eye':predicted})
    polygon = _hull([[r['u'], r['v']] for r in records])
    return {'count':len(records), 'rms_error_deg':math.sqrt(sum(r['angular_error_deg']**2 for r in residuals)/len(records)),
            'max_error_deg':max(r['angular_error_deg'] for r in residuals),
            'coverage_uv_polygon':polygon, 'coverage_uv_area':_area(polygon),
            'u_range':[min(r['u'] for r in records), max(r['u'] for r in records)],
            'v_range':[min(r['v'] for r in records), max(r['v'] for r in records)],
            'reference_incidence_deg_range':[min(incidences), max(incidences)], 'residuals':residuals}


def fit_calibration(data):
    """Return a provenance-bearing model/report package; never a complete config."""
    if not isinstance(data, dict) or data.get('schema_version') != 1 or isinstance(data.get('schema_version'), bool):
        raise ConfigurationError('calibration input schema_version must be 1')
    provenance = data.get('provenance')
    if provenance not in ('measured', 'synthetic'):
        raise ConfigurationError('input provenance must explicitly be measured or synthetic')
    reference = data.get('reference')
    if not isinstance(reference, dict) or reference.get('independent_of_optical') is not True:
        raise ConfigurationError('reference.independent_of_optical must be true')
    _text(reference.get('description'), 'reference.description')
    allowed = ('measured_angles', 'measured_positions', 'independent_instrument')
    if provenance == 'synthetic' and reference.get('kind') != 'synthetic':
        raise ConfigurationError('synthetic input requires synthetic reference')
    if provenance == 'measured' and reference.get('kind') not in allowed:
        raise ConfigurationError('measured input requires an independently measured reference')
    reference_uncertainty = _number(reference.get('uncertainty_deg'), 'reference.uncertainty_deg', 0)
    eye_id = _text(data.get('eye_id'), 'eye_id')
    generation = data.get('gain_generation')
    if isinstance(generation, bool) or not isinstance(generation, int) or generation < 0:
        raise ConfigurationError('gain_generation must be a nonnegative integer')
    signature = _text(data.get('gain_signature'), 'gain_signature')
    normalized, recording_ids = {}, {}
    for split, minimum in (('training', 6), ('holdout', 5)):
        records = data.get(split)
        if not isinstance(records, list) or len(records) < minimum:
            raise ConfigurationError(f'{split}: at least {minimum} independent point records required')
        normalized[split], recording_ids[split] = [], set()
        for sample in records:
            if not isinstance(sample, dict):
                raise ConfigurationError('calibration sample must be an object')
            for key, expected in (('eye_id',eye_id), ('gain_generation',generation), ('gain_signature',signature)):
                if key in sample and sample[key] != expected:
                    raise ConfigurationError(f'sample {key} does not match this calibration')
            if sample.get('saturated', False) is not False or sample.get('valid', True) is not True:
                raise ConfigurationError('invalid or saturated calibration sample')
            if 'provenance' in sample and sample['provenance'] != provenance:
                raise ConfigurationError('sample provenance mismatch')
            if 'recording_id' in sample:
                recording_ids[split].add(_text(sample['recording_id'], 'recording_id'))
            normalized[split].append({'sample_id':_text(sample.get('sample_id'), 'sample_id'),
                'u':_number(sample.get('u'), 'u', -1, 1), 'v':_number(sample.get('v'), 'v', -1, 1),
                'direction_eye':_ray(sample)})
    if recording_ids['training'] & recording_ids['holdout']:
        raise ConfigurationError('training and holdout must not reuse the same recording_id')
    settings = data.get('settings', {})
    if not isinstance(settings, dict):
        raise ConfigurationError('settings must be an object')
    valid_settings = {'dead_zone_radius_uv', 'max_incidence_deg', 'accepted_rms_error_deg', 'accepted_max_error_deg'}
    if set(settings)-valid_settings:
        raise ConfigurationError('unknown calibration settings: '+', '.join(sorted(set(settings)-valid_settings)))
    if settings.get('dead_zone_radius_uv', .03) == 0 and data.get('center_sensitivity_verified') is not True:
        raise ConfigurationError('zero dead zone requires explicit center_sensitivity_verified evidence declaration')
    if reference_uncertainty > _number(settings.get('accepted_rms_error_deg', 2.0), 'accepted_rms_error_deg', 0):
        raise ConfigurationError('reference uncertainty exceeds the declared RMS acceptance; improve the independent reference')
    model = fit_affine_direction(normalized['training'], normalized['holdout'],
        calibration_id=_text(data.get('calibration_id'), 'calibration_id'),
        fit_dataset_id=_text(data.get('fit_dataset_id'), 'fit_dataset_id'),
        validation_dataset_id=_text(data.get('validation_dataset_id'), 'validation_dataset_id'),
        gain_signature=signature, gain_generation=generation, **settings)
    statistics = {split:_statistics(records, model) for split,records in normalized.items()}
    return {'schema_version':1, 'artifact_type':'optical_direction_calibration', 'provenance':provenance,
        'eye_id':eye_id, 'gain_generation':generation, 'gain_signature':signature,
        'reference':copy.deepcopy(reference), 'direction_model':model,
        'report':{'accepted':True, 'formal_fusion_ready':False, 'training':statistics['training'],
            'holdout':statistics['holdout'],
            'holdout_to_training_uv_area_ratio':statistics['holdout']['coverage_uv_area']/statistics['training']['coverage_uv_area'],
            'reference_uncertainty_deg':reference_uncertainty,
            'minimum_sigma_floor_rad':math.radians(reference_uncertainty),
            'valid_domain':copy.deepcopy(model['valid_domain']),
            'limitations':['仅验证声明的独立参考与局部方向模型，软件无法证明参考数据来自实测。',
                '独立留出凸包以外及中心死区仍不可用；视场范围不得靠外推扩大。',
                '方向标定不包含眼/IMU外参、灯位、初始姿态、时间延迟或真实定位精度。',
                '残差包含参考误差；安装时将方向噪声下限提高到至少参考角度不确定度，仍需另行建立完整误差预算。']}}


def apply_calibration(bundle, source_config):
    """Install only into a compatible config; unknown geometry remains unknown."""
    if not isinstance(bundle,dict) or bundle.get('artifact_type') != 'optical_direction_calibration' or bundle.get('schema_version') != 1:
        raise ConfigurationError('expected optical_direction_calibration package')
    config = load_config(source_config)
    if config['provenance'] == 'unconfigured':
        raise ConfigurationError('direction-only package: complete measured geometry first; null fields must not be guessed')
    if bundle.get('provenance') != config['provenance']:
        raise ConfigurationError('calibration/config provenance mismatch; synthetic data must never become measured')
    if not isinstance(bundle.get('report'),dict) or bundle['report'].get('accepted') is not True:
        raise ConfigurationError('calibration package must report accepted validation')
    reference = bundle.get('reference')
    if not isinstance(reference,dict):
        raise ConfigurationError('calibration package reference missing')
    reference_uncertainty = _number(reference.get('uncertainty_deg'), 'reference.uncertainty_deg', 0)
    eye_id = bundle.get('eye_id')
    if eye_id not in config['optical']['eyes']:
        raise ConfigurationError('calibration eye_id absent from configuration')
    model = copy.deepcopy(bundle.get('direction_model'))
    if not isinstance(model,dict):
        raise ConfigurationError('direction_model missing')
    for key in ('gain_generation', 'gain_signature'):
        if bundle.get(key) != model.get(key):
            raise ConfigurationError(f'calibration package {key} mismatch')
    eye = config['optical']['eyes'][eye_id]
    eye['direction_model'] = model
    eye['gain']['generation'] = model['gain_generation']
    eye['gain']['signature'] = model['gain_signature']
    eye['gates']['sigma_floor_rad'] = max(eye['gates']['sigma_floor_rad'],math.radians(reference_uncertainty))
    eye.get('direction_models',{}).pop(str(model['gain_generation']),None)
    fusion_eye = config['fusion']['eyes'][eye_id]
    if 'gain_generations' in fusion_eye and model['gain_generation'] not in fusion_eye['gain_generations']:
        fusion_eye['gain_generations'].append(model['gain_generation'])
    return load_config(config)


def template(eye_id='eye0', gain_generation=0, gain_signature='填写实装阻容和罩体版本'):
    return {'schema_version':1, 'provenance':'measured', 'eye_id':eye_id,
        'gain_generation':gain_generation, 'gain_signature':gain_signature,
        'calibration_id':'填写唯一标定版本', 'fit_dataset_id':'填写训练记录ID',
        'validation_dataset_id':'填写另一次独立复测记录ID',
        'reference':{'kind':'measured_positions', 'description':'填写量尺/角度夹具、孔径原点、距离、环境灯和参考方法',
                     'independent_of_optical':True, 'uncertainty_deg':None},
        'center_sensitivity_verified':False,
        'settings':{'dead_zone_radius_uv':.03,'max_incidence_deg':30,
                    'accepted_rms_error_deg':2.0,'accepted_max_error_deg':5.0},
        'training':[{'sample_id':f'train_{i+1:02d}', 'recording_id':'训练记录ID',
                     'u':None,'v':None,'source_position_eye_m':[None,None,None]} for i in range(9)],
        'holdout':[{'sample_id':f'holdout_{i+1:02d}', 'recording_id':'另一次复测记录ID',
                    'u':None,'v':None,'source_position_eye_m':[None,None,None]} for i in range(8)]}


def synthetic_example():
    data = template(gain_signature='SYNTHETIC_ONLY_NOT_HARDWARE')
    data.update(provenance='synthetic',calibration_id='synthetic_cli_fixture',
                fit_dataset_id='synthetic_train',validation_dataset_id='synthetic_holdout')
    data['reference'] = {'kind':'synthetic','description':'人为构造的仿射响应；只检查软件，不是当前眼板实测。',
                         'independent_of_optical':True,'uncertainty_deg':0.0}
    data['settings']['max_incidence_deg'] = 50
    locations = {'training':[(u,v) for u in (-.7,0,.7) for v in (-.7,0,.7)],
                 'holdout':[(-.6,-.6),(0,-.6),(.6,-.6),(.6,0),(.6,.6),(0,.6),(-.6,.6),(-.6,0)]}
    for split, points in locations.items():
        data[split] = [{'sample_id':f'{split}_{i}', 'recording_id':f'synthetic_{split}', 'u':u,'v':v,
            'direction_eye':[-.6*u+.03*v+.01,.02*u-.65*v-.01,1]} for i,(u,v) in enumerate(points)]
    return data


def _read(path):
    raw = Path(path).read_bytes()
    data = json.loads(raw.decode('utf-8-sig'), parse_constant=lambda x:(_ for _ in ()).throw(ConfigurationError('nonfinite JSON: '+x)))
    return data, hashlib.sha256(raw).hexdigest()


def _write(path, data):
    path = Path(path)
    with path.open('x',encoding='utf-8') as handle:
        json.dump(data, handle, ensure_ascii=False, indent=2, allow_nan=False)
        handle.write('\n')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest='action',required=True)
    for name in ('template','demo'):
        command = actions.add_parser(name)
        command.add_argument('--output',type=Path,required=True)
        if name == 'template':
            command.add_argument('--eye-id',default='eye0')
            command.add_argument('--gain-generation',type=int,default=0)
            command.add_argument('--gain-signature',default='填写实装阻容和罩体版本')
    command = actions.add_parser('fit')
    command.add_argument('input',type=Path)
    command.add_argument('--output',type=Path,required=True)
    command.add_argument('--config',type=Path,help='Attach a validated unchanged base config and installation status')
    command = actions.add_parser('apply')
    command.add_argument('calibration',type=Path)
    command.add_argument('--config',type=Path,required=True)
    command.add_argument('--output',type=Path,required=True)
    args = parser.parse_args(argv)
    try:
        if args.action == 'template':
            result = template(args.eye_id,args.gain_generation,args.gain_signature)
        elif args.action == 'demo':
            result = synthetic_example()
        elif args.action == 'fit':
            data, digest = _read(args.input)
            result = fit_calibration(data)
            result['input_file_sha256'] = digest
            result['input_file'] = str(args.input.resolve())
            if args.config:
                config = load_config(args.config)
                result['base_config'] = config
                try:
                    updated = apply_calibration(result,config)
                    try:
                        load_config(updated,require_calibrated=True)
                        formal_ready = True
                    except ConfigurationError:
                        formal_ready = False
                    result['installation'] = {'status':'compatible','formal_fusion_ready':formal_ready,
                        'message':'Use apply to write a separate configuration; the original is unchanged.'}
                except ConfigurationError as exc:
                    result['installation'] = {'status':'pending','formal_fusion_ready':False,'message':str(exc)}
        else:
            bundle, _ = _read(args.calibration)
            result = apply_calibration(bundle,args.config)
        _write(args.output,result)
        print(json.dumps({'ok':True,'action':args.action,'output':str(args.output.resolve()),
                          'provenance':result.get('provenance'),'formal_fusion_started':False},ensure_ascii=False))
        return 0
    except (ConfigurationError,ValueError,TypeError,OSError) as exc:
        print(json.dumps({'ok':False,'error':str(exc)},ensure_ascii=False),file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
