"""Read-only capture of the live fusion settings and the displayed CAD eyes."""
import copy
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OPTICAL = ROOT.parent/'firmware/controller/tools/optical_eye_viewer'
ENGINE_REVISION = 'runtime-window-cad-v2'


def file_source(path):
    return {'path':path.relative_to(ROOT.parent).as_posix(),
            'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}


def cad_geometry():
    manifest_path=ROOT/'web/model-manifest.json'
    metadata_path=ROOT/'web/model.json'
    manifest=json.loads(manifest_path.read_text(encoding='utf-8'))
    metadata=json.loads(metadata_path.read_text(encoding='utf-8'))
    center=metadata['center_cad_m']
    # The exported mesh is centered. The body convention is X=CAD Z,
    # Y=CAD X, Z=CAD Y, with a synthetic IMU at the displayed mesh center.
    perm=(2,0,1)
    eyes={}
    for index in range(2):
        name=f'光学眼_承托定位模块-{index+1}/光学眼PCB_PDA5927-1'
        component=next(c for c in manifest['source']['components'] if c['name']==name)
        t=component['transform']
        R_cad=[[t[k*3+j] for k in range(3)] for j in range(3)]
        # The existing CAD audit locates the active detector plane 1.6 mm
        # above the PCB origin and the aperture entrance 5.5 mm above it.
        active=[t[9+j]+R_cad[j][2]*.0016-center[j] for j in range(3)]
        entrance=[t[9+j]+R_cad[j][2]*.0055-center[j] for j in range(3)]
        eyes[f'eye{index}']={'label':['左眼 / 眼0','右眼 / 眼1'][index],
            'hardware_eye_index':index,'p_body_m':[active[j] for j in perm],
            'entrance_body_m':[entrance[j] for j in perm],
            'R_body_eye':[R_cad[j] for j in perm], 'component':name}
    return {'eyes':eyes,'source':'current_displayed_CAD', 'measured':False,
        'reference':'当前显示模型中心；假设 IMU 与其重合，尚非实测 IMU 外参',
        'sources':[file_source(manifest_path),file_source(metadata_path)]}


def capture_context(app=None):
    template=json.loads((OPTICAL/'fusion_config.example.json').read_text(encoding='utf-8'))
    context={'engine_revision':ENGINE_REVISION,'imu_rate_hz':800,
        'configuration':None,'configuration_source':'未配置正式融合',
        'decoder':copy.deepcopy(template['optical']['decoder']),
        'cad':cad_geometry(), 'station_draft':None}
    if app is not None:
        with app.server.monitor.fusion.lock:
            runtime=app.server.monitor.fusion
            if runtime.config and not runtime.config_error and runtime.config['fusion']['mode']=='moving_eyes':
                context['configuration']=copy.deepcopy(runtime.config)
                context['configuration_source']='当前正式融合配置'
        with app.server.station.lock:
            station=app.server.station
            context['station_draft']=copy.deepcopy(station.draft)
            context['decoder']=copy.deepcopy(station.draft['decoder'])
            built,missing,ready=station._build()
            if context['configuration'] is None and ready and built['fusion']['mode']=='moving_eyes':
                context['configuration']=copy.deepcopy(built)
                context['configuration_source']='当前已验收标定工程'
            draft=station.draft
            if (context['configuration'] is None and draft['installation']=='moving_eyes'
                    and draft.get('geometry_confirmed') and draft.get('geometry_source','').strip()):
                from ground_station import quaternion
                candidates=[e for e in draft['eyes'] if e['enabled']]
                known=all(all(type(v) in (int,float) and math.isfinite(v) for v in e['position_m']+e['rpy_deg']) for e in candidates)
                if candidates and known:
                    context['station_eye_geometry']={e['id']:{'p_body_m':copy.deepcopy(e['position_m']),
                        'q_body_eye_wxyz':quaternion(e['rpy_deg'])} for e in candidates}
                    context['configuration_source']='当前工程中确认的安装外参；方向模型仍为合成'
    context['sources']=[file_source(OPTICAL/name) for name in
        ('inertial_fusion.py','fusion_geometry.py','fusion_observations.py','fusion_runtime.py','fusion_config.example.json')]
    context['sources'] += [file_source(ROOT/name) for name in ('simulation_engine.py','simulation_context.py')]
    context['sources'] += context['cad']['sources']
    context['sha256']=hashlib.sha256(json.dumps(context,sort_keys=True,ensure_ascii=False).encode()).hexdigest()
    return context
