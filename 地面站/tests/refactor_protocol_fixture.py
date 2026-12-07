"""Browser integration fixture: real Handler and business services, fake device transport only."""
import copy
import json
import os
import sys
import threading
import time
from pathlib import Path

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))
import app
from parameter_contract import defaults
from test_ptk_bridge import FakeDevice

scratch = Path(os.environ.get('DUMBO_TEST_SCRATCH', r'H:\Temp\Codex\小飞象章鱼仿生\refactor_20261130'))
server = app.create_server(18870, scratch / 'protocol-fixture-data')
a = server.app
device = FakeDevice()
identity = device.identity
baseline = json.loads((root/'baselines/ac276ed30abc.json').read_text(encoding='utf-8'))
baseline.update(device_id=identity, source='仅测试：匹配 fixture 的历史基准')
baseline_root = server.app.workspace.store.root/'installation_baselines'
baseline_root.mkdir(parents=True, exist_ok=True)
(baseline_root/'fixture.json').write_text(json.dumps(baseline,ensure_ascii=False),encoding='utf-8')
board_config = defaults()
motion = dict(device_id=identity, protocol='dumbo_motion_v1', boot_id=31, session_id=2,
              internal_imu_mount_available=True,
              server_ms=100, accepted=True, active=False, pwm_enabled=False,
              unrestricted_motion_available=True, variable_frequency_available=True,
              attitude_targets_available=True, parameter_schema=1, parameter_revision=1,
              parameters_saved=False, pose_valid=True, pose_age_ms=0, body_rpy_deg=[1,2,3],
              body_rate_dps=[0,0,0], pulse_us=[1500]*5, config=board_config)
depth = dict(device_id=identity, boot_id=31, pressure_pa=101325, temperature_c=20,
             depth_m=None, valid=True, zeroed=False, age_ms=20, started=True,
             rate_hz=10, rate_hz_options=[5, 10, 50])
imu_mount = dict(device_id=identity, boot_id=31, angles_deg=[0,0,90], saved=True)
installation = dict(device_id=identity, boot_id=31, revision=1, saved=True, load_error='ESP_OK',
                    eyes=dict(left_eye=0, rpy_deg=[[0,10,0],[0,-10,0]],
                              position_mm=[[-30,0,0],[30,0,0]]))

def io(url, path, payload=None, timeout=3, **kwargs):
    if path == '/api/imu/mount':
        if payload:imu_mount.update(angles_deg=copy.deepcopy(payload['angles_deg']), saved=True)
        return dict(copy.deepcopy(imu_mount), accepted=True)
    if path == '/api/installation':
        if payload:
            assert payload['device_id']==identity and payload['boot_id']==31
            assert payload['revision']==installation['revision']
            installation.update(eyes=copy.deepcopy(payload['eyes']), revision=installation['revision']+1)
        return dict(copy.deepcopy(installation), accepted=True)
    if path == '/api/motion':
        if payload:
            action = payload['action']
            if action == 'start': motion.update(active=True, pwm_enabled=True, config=copy.deepcopy(payload['config']))
            elif action == 'stop': motion.update(active=False, pwm_enabled=False)
            elif action == 'set_frequency': motion['target_frequency_hz']=payload['frequency_hz']
        motion['server_ms']+=1
        return copy.deepcopy(motion)
    if path == '/api/parameters':
        if payload and payload['action']=='apply':
            motion.update(config=copy.deepcopy(payload['config']),parameter_revision=motion['parameter_revision']+1,parameters_saved=False)
        elif payload and payload['action']=='save': motion['parameters_saved']=True
        motion['server_ms']+=1
        return copy.deepcopy(motion)
    if path == '/api/depth':
        if payload and payload['action']=='zero':depth.update(zeroed=True,depth_m=0)
        if payload and payload['action']=='config':
            depth.update((k, payload[k]) for k in ('rate_hz','density_kg_m3','timeout_ms') if k in payload)
        return copy.deepcopy(depth)
    if path == '/api/servos':
        return {'device_id':identity,'accepted':True,'protection':{'current_limit_a':payload.get('current_limit_a',[5]*5),'enabled':payload.get('enabled',True)},'enabled':False}
    return device(url,path,payload,timeout)

a.transport=io
a.source='live';a.device_id=identity;a.board={'device_id':identity,'boot_id':31,'servo_test':{'profile_storage_supported':False}}
a.board_at=time.monotonic();server.monitor.url='http://127.0.0.1:18871';server.monitor.device_id=identity
a.capability={'device_id':identity,'servo':4,'servos':[0,1,2,3,4], 'read_only':True,'actions':'block scan session',
              'parameter_write_supported':True,'parameter_write_action':'set'}
a.motion.accept(motion,server.monitor)

def refresh():
    while not a.stop.wait(.1):
        with a.lock:a.board_at=time.monotonic()
        a.motion.accept(motion,server.monitor)
threading.Thread(target=refresh,daemon=True).start()
print('READY',flush=True)
try:server.serve_forever()
finally:a.stop.set();server.server_close()
