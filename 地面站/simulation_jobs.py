"""Cancellable offline ESKF jobs, isolated from all device transports."""
import copy
import json
from pathlib import Path
import os
import subprocess
import sys
import threading
import time
import uuid
from simulation_context import capture_context, ENGINE_REVISION

def example_scene():
    from core import mission_defaults
    mission=mission_defaults();mission['name']='合成示例 / 含 6～9 秒人工失视'
    mission['points']=[{'id':f'p{i}','action':'waypoint','x':x,'y':y,'depth_m':.5,
        'speed_mps':.15,'heading_deg':0,'hold_s':0} for i,(x,y) in enumerate([(0,0),(.4,0),(.4,.3),(0,.3)])]
    beacons=[{'id':f'beacon{i}','label':f'示例灯{i}','channel':i,'enabled':True,'frequency_hz':8 if i==1 else 13,
        'duty':.25,'position_m':[1.2,y,-.15]} for i,y in [(1,-.45),(2,.45)]]
    return mission,beacons

class SimulationJobs:
    def __init__(self,app):
        self.app=app;self.lock=threading.Lock();self.state={'state':'idle','message':'尚未生成预演'};self.result_path=None
        self.process=None;self.cancel_requested=threading.Event();self.folder=None
        saved=sorted((app.workspace.store.root/'simulations').glob('*/result.json'),key=lambda p:p.stat().st_mtime,reverse=True)
        for path in saved[:5]:
            try:
                result=json.loads(path.read_text(encoding='utf-8'))
                current_context=capture_context(app)
                current_sources=current_context['sources']
                if (result.get('schema')==2 and result.get('engine_revision')==ENGINE_REVISION
                        and result.get('source_context',{}).get('sources')==current_sources
                        and result.get('source_context',{}).get('sha256')==current_context['sha256']
                        and result.get('evidence')=='synthetic_not_hardware'):
                    self.result_path=path;self.state={'state':'complete','message':'已载入上次合成预演','frames':len(result['frames'])};break
                self.state={'state':'stale','message':'旧版预演与当前融合源码或眼位不一致，请重新生成；旧文件已保留'}
            except (OSError,ValueError,KeyError):pass

    def snapshot(self):
        with self.lock:
            state=copy.deepcopy(self.state);folder=self.folder
            state['result_id']=str(self.result_path) if self.result_path else None
        if state['state'] in ('running','cancelling') and folder:
            try:state.update(json.loads((folder/'progress.json').read_text(encoding='utf-8')))
            except (OSError,ValueError):pass
            state['elapsed_s']=round(time.time()-state['started'],1)
        return state

    def cancel(self):
        with self.lock:
            if self.state['state'] not in ('running','cancelling'):return copy.deepcopy(self.state)
            self.cancel_requested.set();self.state.update(state='cancelling',message='正在取消预演，保留输入配置…')
            if self.process and self.process.poll() is None:self.process.terminate()
        return self.snapshot()

    def start(self,payload):
        if not isinstance(payload.get('settings'),dict):raise ValueError('仿真参数无效')
        with self.lock:
            if self.state['state'] in ('running','cancelling'):raise RuntimeError('已有离线仿真正在计算，可手动取消')
            example=payload.get('example') is True
            scene=payload.get('scene')
            from core import validate_mission, Workspace
            if scene is not None and not isinstance(scene,dict):raise ValueError('预演场景无效')
            if example:mission,plan=example_scene();layout=copy.deepcopy(self.app.workspace.layout)
            elif scene is not None:
                mission=validate_mission(scene.get('mission'));plan=scene.get('beacons')
                layout=Workspace.validate_layout(scene.get('layout'))
                if not isinstance(plan,list) or not plan:raise ValueError('请先布置信标')
                channels=set()
                for b in plan:
                    if type(b.get('channel')) is not int or not 1<=b['channel']<=10 or b['channel'] in channels:raise ValueError('信标通道无效或重复')
                    channels.add(b['channel'])
                    if not isinstance(b.get('enabled'),bool) or not isinstance(b.get('position_m'),list) or len(b['position_m'])!=3:raise ValueError('信标坐标无效')
                    from core import finite
                    for value in b['position_m']:
                        if value is not None:finite(value,'信标坐标',-1000,1000)
            else:mission=copy.deepcopy(self.app.workspace.mission);plan=self.app.beacon.plan();layout=copy.deepcopy(self.app.workspace.layout)
            if len(mission['points'])<2:raise ValueError('请在任务规划中设置至少两个航点')
            active=[b for b in plan if b['enabled']]
            if not active or any(any(v is None for v in b['position_m']) for b in active):raise ValueError('先为全部启用信标保存完整 XYZ，或取消启用缺失的通道')
            folder=self.app.workspace.store.root/'simulations'/uuid.uuid4().hex[:12];folder.mkdir(parents=True)
            sim_settings=copy.deepcopy(payload['settings'])
            if example:sim_settings.update(blackout_start_s=6,blackout_end_s=9)
            data={'settings':sim_settings,'mission':mission,'beacons':plan,'layout':layout,
                  'evidence':'synthetic_not_hardware','example_scene':example,
                  'runtime_context':capture_context(self.app)}
            if not example and scene and scene.get('geometry_only') is True:
                data['scene_origin']={'geometry_only':True,'research':copy.deepcopy(scene.get('research',{}))}
            (folder/'input.json').write_text(json.dumps(data,ensure_ascii=False,allow_nan=False),encoding='utf-8')
            self.state={'state':'running','message':'正在传播合成 IMU、计算视场与光学 ESKF…','started':time.time()}
            self.folder=folder;self.cancel_requested.clear()
        threading.Thread(target=self.worker,args=(folder,),daemon=True).start()
        return self.snapshot()

    def worker(self,folder):
        root=Path(__file__).resolve().parent
        process=None
        candidates=[root/'runtime/python.exe',Path.home()/'.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe',Path(sys.executable)]
        runtime=next((p for p in candidates if p.is_file()),None)
        try:
            env=dict(os.environ);env['OPENBLAS_NUM_THREADS']='1';env['OMP_NUM_THREADS']='1'
            with self.lock:
                if self.cancel_requested.is_set():
                    self.state={'state':'cancelled','message':'预演已取消，输入已保留'};return
                process=subprocess.Popen([str(runtime),'-X','utf8',str(root/'simulation_engine.py'),str(folder/'input.json'),str(folder/'result.json'),str(folder/'progress.json')],
                    stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,encoding='utf-8',env=env,creationflags=0x08000000 if os.name=='nt' else 0)
                self.process=process
            stdout,stderr=process.communicate()
            (folder/'run.log').write_text(stdout+'\n'+stderr,encoding='utf-8')
            if self.cancel_requested.is_set():
                with self.lock:self.state={'state':'cancelled','message':'预演已取消，输入已保留'}
                return
            if process.returncode:raise RuntimeError(stderr.strip().splitlines()[-1] if stderr.strip() else '仿真进程失败')
            data=json.loads((folder/'result.json').read_text(encoding='utf-8'))
            with self.lock:self.result_path=folder/'result.json';self.state={'state':'complete','message':'预演完成；结果为合成数据','frames':len(data['frames'])}
            self.app.workspace.event('合成视野与 ESKF 预演完成',detail=data['metrics']['conclusion'])
        except (OSError,ValueError,RuntimeError) as error:
            with self.lock:self.state={'state':'failed','message':str(error)}
        finally:
            with self.lock:
                if self.process is process:self.process=None
