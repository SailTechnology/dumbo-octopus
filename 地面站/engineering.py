"""Read-only adapters for the project's registered offline experiments."""
from __future__ import annotations

import copy
import hashlib
import json
import math
import re
import statistics
import subprocess
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CAMPAIGNS = {
    'layout': {'title': '泳池灯位与严格无共视', 'folder': 'optical_pool_layout_search_20261029',
        'results': ['strict_fov_results.json'], 'report': '详尽仿真与验证报告.html',
        'description': '同一批严格无共视条件下比较六灯布局。',
        'note': '灯位统计只在本批条件内比较；不同批次的基线不同。'},
    'recovery': {'title': '失视恢复与深度辅助', 'folder': 'optical_pool_recovery_20261029',
        'results': ['heldout_results.json', 'pressure_feasibility_results.json'], 'report': '改进思路与验证.html',
        'description': '高位/中位灯、方向门限与假设深度计的完整对照。',
        'note': '深度观测是增配假设，尚未接入真实深度传感器；硬门限方案未成为默认融合。'},
    'surface': {'title': '水面镜像联合观测', 'folder': 'optical_surface_compensation_20261029',
        'results': ['heldout_results.json', 'control_results.json', 'physical_model_results.json'],
        'report': '水面镜像预测补偿_验证报告.html',
        'description': '原方向、四路直达、自由镜像拟合与物理比例模型的配对比较。',
        'note': '镜像模型为离线原型；高散射条件仍未达标，未替代正式实机融合。'},
}
METHODS = {'original': '原方向 ESKF', 'geometry_guard': '角度硬门限',
           'pressure_only': '假设深度辅助', 'pressure_guard': '深度辅助 + 硬门限',
           'direct_quad': '四路直达模型', 'mixture': '直达/镜像自由拟合', 'physical_model': '物理比例水面模型'}
ROUTES = {'ellipse': '椭圆', 'figure8': '八字', 'rounded_rectangle': '圆角矩形', 'hover_turn': '定点转向'}
WATERS = {'low': '低散射', 'moderate': '中散射', 'high': '高散射'}
REFERENCE_FOLDERS = {'transport':'optical_pool_transport_20261028', 'pool6':'optical_pool6_sim_20261028',
                     'polarization':'optical_polarization_check_20261029'}


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def evidence_url(campaign, filename):
    from urllib.parse import quote
    return '/gcs/api/engineering/artifact/' + campaign + '/' + quote(filename)


class EngineeringLibrary:
    def __init__(self, project, cache):
        self.project = Path(project).resolve()
        self.cache = Path(cache) / 'engineering-cache'
        self.lock = threading.RLock()
        self.loaded = {}

    def folder(self, key):
        if key in REFERENCE_FOLDERS:
            return self.project / 'outputs' / REFERENCE_FOLDERS[key]
        if key not in CAMPAIGNS:
            raise ValueError('工程试验批次不存在')
        return self.project / 'outputs' / CAMPAIGNS[key]['folder']

    def artifact(self, key, name):
        folder = self.folder(key).resolve()
        if not isinstance(name, str) or '/' in name or '\\' in name or name in ('.', '..'):
            raise ValueError('资料文件名无效')
        path = (folder / name).resolve()
        if path.parent != folder or path.suffix.lower() not in ('.html', '.md', '.svg', '.png', '.json', '.csv') or not path.is_file():
            raise ValueError('资料文件不存在')
        return path

    def artifact_content(self, key, path):
        if path.suffix.lower() != '.html':
            return path.read_bytes()
        from urllib.parse import urlsplit, unquote
        folders = {k:self.folder(k).resolve() for k in (*CAMPAIGNS,*REFERENCE_FOLDERS)}
        def rewrite(match):
            prefix, quote, address = match.groups()
            url=urlsplit(address)
            if url.scheme or url.netloc or not url.path:return match.group(0)
            target=(path.parent/unquote(url.path)).resolve()
            target_key=next((k for k,folder in folders.items() if target.parent==folder),None)
            if target_key is None:return match.group(0)
            try:self.artifact(target_key,target.name)
            except ValueError:return match.group(0)
            return prefix+quote+evidence_url(target_key,target.name)+('#'+url.fragment if url.fragment else '')+quote
        return re.sub(r'(\b(?:href|src)=)(["\'])([^"\']*)\2',rewrite,path.read_text(encoding='utf-8')).encode('utf-8')

    def campaign(self, key):
        with self.lock:
            return self._campaign(key)

    def _campaign(self, key):
        folder = self.folder(key)
        spec = CAMPAIGNS[key]
        paths = [folder / name for name in spec['results']]
        signature = tuple((p.name, p.stat().st_mtime_ns, p.stat().st_size) for p in paths if p.is_file())
        cached = self.loaded.get(key)
        if cached and cached[0] == signature:
            return copy.deepcopy(cached[1])
        rows, raw, missing, sources = [], {}, [], []
        conditions=set()
        for path in paths:
            if not path.is_file():
                missing.append(path.name)
                continue
            payload = path.read_bytes()
            sources.append({'path': path.relative_to(self.project).as_posix(),
                            'sha256': hashlib.sha256(payload).hexdigest()})
            records = json.loads(payload)
            if not isinstance(records, list):
                raise ValueError('试验指标格式无效：' + path.name)
            for index, record in enumerate(records):
                identity = [key, path.name, index, record.get('layout'), record.get('estimator', 'original'),
                            record.get('route'), record.get('water'), record.get('seed')]
                rid = hashlib.sha256(json.dumps(identity).encode()).hexdigest()[:20]
                rmse, maximum = record.get('rmse_m'), record.get('max_error_m')
                if any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in (rmse, maximum)):
                    raise ValueError('试验指标包含无效误差')
                passed = rmse <= .2 and maximum <= .5
                if record.get('passed') is not passed:
                    raise ValueError('存档达标判定与原门限不一致')
                row = {k: record.get(k) for k in ('layout', 'route', 'water', 'seed', 'rmse_m', 'max_error_m',
                    'final_error_m', 'prediction_only_fraction', 'longest_interval_without_accepted_update_s',
                    'accepted_batches', 'rejections', 'window', 'fs', 'photons')}
                row.update(id=rid, estimator=record.get('estimator', 'original'), passed=passed)
                condition=tuple(row.get(k) for k in ('layout','estimator','route','water','seed','window','fs','photons'))
                if condition in conditions:raise ValueError('试验条件重复，不能重复计入统计')
                conditions.add(condition)
                rows.append(row)
                raw[rid] = record
        groups = []
        for layout, method in sorted({(r['layout'], r['estimator']) for r in rows}):
            subset = [r for r in rows if (r['layout'], r['estimator']) == (layout, method)]
            groups.append({'layout': layout, 'estimator': method, 'n': len(subset),
                'passed': sum(r['passed'] for r in subset), 'median_rmse_m': statistics.median(r['rmse_m'] for r in subset),
                'over_5m': sum(r['max_error_m'] > 5 for r in subset),
                'waters': {w: {'n': len(rs), 'passed': sum(r['passed'] for r in rs)}
                           for w in WATERS if (rs := [r for r in subset if r['water'] == w])}})
        data = {'id': key, 'title': spec['title'], 'description': spec['description'], 'note': spec['note'],
                'evidence': 'synthetic_not_hardware', 'duration_s': 48, 'score_hz': 200,
                'thresholds': {'rmse_m': .2, 'max_error_m': .5}, 'rows': rows, 'groups': groups,
                'sources': sources, 'missing': missing, 'report_url': evidence_url(key, spec['report'])}
        self.loaded[key] = (signature, data, raw)
        return copy.deepcopy(data)

    def catalog(self):
        campaigns = []
        for key, spec in CAMPAIGNS.items():
            data = self.campaign(key)
            campaigns.append({k: v for k, v in data.items() if k != 'rows'})
        return {'campaigns': campaigns, 'methods': METHODS, 'routes': ROUTES, 'waters': WATERS,
                'scenes': self.scenes(), 'evidence': 'synthetic_not_hardware'}

    def scenes(self):
        sources = [('perimeter', '外围六灯候选', 'optical_pool_layout_search_20261029', 'selected_layout.json'),
                   ('mid_height', '中位错层六灯候选', 'optical_pool_recovery_20261029', 'selected_low_layout.json')]
        scenes = []
        for key, label, folder, name in sources:
            path = self.project / 'outputs' / folder / name
            if not path.is_file():
                continue
            data = read_json(path)
            scenes.append({'id': key, 'label': label, 'name': data['name'], 'beacons_m': data['beacons_m'],
                'axes': data['axes'], 'beam': data['profile'], 'surface_z_m': 1.5,
                'bounds': {'x_min': 0, 'x_max': 5, 'y_min': 0, 'y_max': 3},
                'source': path.relative_to(self.project).as_posix(), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                'note': '5×3 m 泳池，假设水面 Z=1.5 m。几何预演只检查视场与惯导；真实光传播对照在工程试验中查看。'})
        return scenes

    def scene(self, key):
        scene = next((s for s in self.scenes() if s['id'] == key), None)
        if not scene:
            raise ValueError('预演场景不存在')
        from core import mission_defaults, validate_mission, Workspace
        mission = mission_defaults()
        mission.update(name=scene['label'] + ' / 几何预演', origin='池底为 Z=0，场地 X=0..5 m，Y=0..3 m')
        mission['limits'].update(scene['bounds'], max_depth_m=1.5, max_speed_mps=.4)
        mission['points'] = []
        for i in range(17):
            angle = 2*math.pi*i/16
            mission['points'].append({'id': f'scene{i}', 'action': 'waypoint', 'x': 2.5+1.85*math.cos(angle),
                'y': 1.5+.9*math.sin(angle), 'depth_m': 1.5-(.7+.18*math.sin(2*angle)),
                'speed_mps': .25, 'heading_deg': None, 'hold_s': 0})
        # Six-carrier assignments are inherited research assumptions, never a device plan.
        beacons = [{'id': f'research{i+1}', 'channel': i+1, 'enabled': True, 'label': f'研究灯 {i+1}',
            'frequency_hz': 8+5*i, 'duty': .25, 'position_m': p} for i, p in enumerate(scene['beacons_m'])]
        layout = {'schema': 1, 'origin': mission['origin'], 'bounds': scene['bounds'],
                  'robot_position_m': [mission['points'][0]['x'], mission['points'][0]['y'], .7], 'robot_yaw_deg': 90, 'snap_m': .1}
        return {'mission': validate_mission(mission), 'beacons': beacons, 'layout': Workspace.validate_layout(layout),
                'settings': {'surface_z_m': 1.5}, 'research': scene,
                'evidence': 'synthetic_not_hardware', 'geometry_only': True}

    def _trace_path(self, key, recorded):
        """Resolve registered archives after moving a project across platforms."""
        folder = self.folder(key).resolve()
        if not isinstance(recorded, str) or not recorded:
            raise ValueError('存档轨迹路径无效')
        path = Path(recorded).resolve()
        if not path.is_relative_to(folder):
            # Historical reports use absolute Windows paths. Rebase only an
            # unambiguous outputs/<registered batch>/... suffix; keep the
            # containment check after resolving symlinks.
            parts = recorded.replace('\\', '/').split('/')
            anchors = [i for i in range(len(parts)-1)
                       if parts[i:i+2] == ['outputs', folder.name]]
            if len(anchors) != 1 or '..' in parts:
                raise ValueError('存档轨迹缺失或来源不符')
            tail = parts[anchors[0]+2:]
            if not tail or any(part in ('', '.') for part in tail):
                raise ValueError('存档轨迹路径无效')
            path = folder.joinpath(*tail).resolve()
        if not path.is_relative_to(folder) or path.suffix != '.npz' or not path.is_file():
            raise ValueError('存档轨迹缺失或来源不符')
        return path

    def traces(self, key, rid):
        with self.lock:
            data = self._campaign(key)
            if rid not in self.loaded[key][2]:
                raise ValueError('轨迹样本不存在')
            selected = next(r for r in data['rows'] if r['id'] == rid)
            condition = tuple(selected[k] for k in ('layout', 'route', 'water', 'seed'))
            paired = [r for r in data['rows'] if tuple(r[k] for k in ('layout', 'route', 'water', 'seed')) == condition]
            requests = []
            for row in paired:
                record = self.loaded[key][2][row['id']]
                path = self._trace_path(key, record['trace_path'])
                requests.append({'id': row['id'], 'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
            token = hashlib.sha256(json.dumps({'traces':requests,'metrics':data['sources']}, sort_keys=True).encode()).hexdigest()
            target = self.cache / (token + '.json')
            if target.is_file():
                return read_json(target)
            self.cache.mkdir(parents=True, exist_ok=True)
            input_path = self.cache / (token + '.input.json')
            input_path.write_text(json.dumps({'runs': requests}), encoding='utf-8')
            runtime = next((p for p in [ROOT/'runtime/python.exe',
                Path.home()/'.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe',
                Path(sys.executable)] if p.is_file()), None)
            result = subprocess.run([str(runtime), '-X', 'utf8', str(ROOT/'engineering_trace.py'), str(input_path)],
                capture_output=True, text=True, encoding='utf-8', creationflags=0x08000000 if sys.platform=='win32' else 0)
            if result.returncode:
                raise RuntimeError('轨迹读取失败：' + result.stderr.strip().splitlines()[-1])
            traces = json.loads(result.stdout)
            for row,run in zip(paired,traces['runs']):
                if row['id']!=run['id'] or any(not math.isclose(row[name],run['score'][name],rel_tol=1e-7,abs_tol=1e-9) for name in ('rmse_m','max_error_m')):
                    raise ValueError('轨迹评分与登记指标不一致')
            payload = {'campaign': key, 'condition': {k: selected[k] for k in ('layout', 'route', 'water', 'seed')},
                'evidence': 'synthetic_not_hardware', 'rows': paired, 'runs': traces['runs'],
                'beacons': self.loaded[key][2][rid]['config']['beacons'], 'sources': requests,
                'note': '轨迹为存档 20 Hz 状态；误差评分来自完整 200 Hz 输入。部分状态无协方差，界面不补造 3σ。'}
            temp = target.with_suffix('.tmp')
            temp.write_text(json.dumps(payload, ensure_ascii=False, allow_nan=False), encoding='utf-8')
            temp.replace(target)
            return payload
