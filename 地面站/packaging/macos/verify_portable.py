"""Exercise the staged portable app on the build host, using no devices."""
import importlib.util
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import urllib.parse
import urllib.request
from html.parser import HTMLParser

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('macbuild',HERE/'build_macos.py')
build=importlib.util.module_from_spec(spec);spec.loader.exec_module(build)
launcher=build.RES/'portable_launcher.py'
base=Path('H:/Temp/Codex/章鱼界面动效/portable smoke 中文')
data=base/'data';logs=base/'logs';base.mkdir(parents=True,exist_ok=True)
env=os.environ.copy();env.update(DUMBO_GCS_DATA_DIR=str(data),DUMBO_GCS_LOG_DIR=str(logs),PYTHONDONTWRITEBYTECODE='1')
client=urllib.request.build_opener(urllib.request.ProxyHandler({}))
report={'mac_executed':False,'hardware_io':False,'checks':[]}

def command(*args):
    result=subprocess.run([sys.executable,'-I','-X','utf8',str(launcher),*args],env=env,capture_output=True,text=True,encoding='utf-8',timeout=35)
    if result.returncode:raise RuntimeError(result.stderr+'\n'+result.stdout)
    return json.loads(result.stdout)

def get(port,path,json_data=True):
    with client.open(f'http://127.0.0.1:{port}'+path,timeout=20) as response:
        content=response.read()
        return json.loads(content) if json_data else content

reservation=socket.socket()
try:
    reservation.bind(('127.0.0.1',8870));reservation.listen()
except OSError:
    reservation.close();reservation=None
started=None
try:
    health=command('--no-browser');started=health
    assert health['source']=='offline' and health['version']==build.VERSION and health['busy'] is False
    assert health['port']!=8870
    report['checks'].extend(['start_disconnected','port_collision_fallback'])
    duplicate=command('--no-browser')
    assert duplicate['pid']==health['pid'] and duplicate['instance']==health['instance']
    report['checks'].append('duplicate_launch_reuses_service')
    port=health['port']
    state=get(port,'/gcs/api/state')
    assert state['source']=='offline' and state['telemetry']['rpy'] is None and state['link']['connected'] is False
    report['checks'].append('unknown_telemetry_preserved')
    class Assets(HTMLParser):
        def __init__(self):super().__init__();self.paths=[]
        def handle_starttag(self,tag,attrs):
            for k,v in attrs:
                if k in ('src','href') and v and not v.startswith(('#','http:','https:','data:')):
                    self.paths.append(urllib.parse.urljoin('/',v))
    parser=Assets();parser.feed(get(port,'/',False).decode())
    for asset in parser.paths:assert get(port,asset,False)
    report['checks'].append('html_linked_assets_respond')
    for route in ('/gcs/api/workbench','/gcs/api/pool-test','/gcs/api/engineering','/api/fusion/example'):
        assert get(port,route)
    for campaign in ('layout','recovery','surface'):
        result=get(port,'/gcs/api/engineering/campaign?id='+campaign)
        assert result['rows'] and not result['missing']
        rid=result['rows'][0]['id']
        traces=get(port,'/gcs/api/engineering/traces?campaign='+campaign+'&id='+rid)
        assert traces['runs'] and traces['evidence']=='synthetic_not_hardware'
        report['checks'].append('relocated_'+campaign+'_traces_and_scores')
    diagnostics=command('--diagnose')
    assert diagnostics['numpy_native_check'] and diagnostics['service']['instance']==health['instance']
    report['checks'].append('host_numpy_native_self_check')
    draft=get(port,'/api/station/status')['draft']
    request=urllib.request.Request(f'http://127.0.0.1:{port}/api/station/draft',
        data=json.dumps(draft).encode('utf-8'),headers={'Content-Type':'application/json'})
    with client.open(request,timeout=10) as response: assert response.status==200
    assert (data/'workspace/optical/workspace.json').is_file()
    report['checks'].append('user_data_outside_bundle')
    report['service']={'port':port,'pid':health['pid'],'version':health['version']}
    if os.environ.get('DUMBO_KEEP_SMOKE_SERVICE')=='1':
        report['kept_running_for_browser_check']=True
    else:
        stopped=command('--stop');assert stopped['running'] is False
        report['checks'].append('stop_own_service')
        started=None
finally:
    if reservation:reservation.close()
    if started and os.environ.get('DUMBO_KEEP_SMOKE_SERVICE')!='1':
        try:command('--stop')
        except Exception:pass
(base/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
build.DIST.mkdir(parents=True,exist_ok=True)
(build.DIST/'便携服务验证.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(report,ensure_ascii=False,indent=2))
