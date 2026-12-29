"""Production C telemetry -> station compact1 decoder interoperability."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--cc',type=Path,required=True)
p.add_argument('--output',type=Path,required=True)
a=p.parse_args();root=Path(__file__).resolve().parents[1];out=a.output.resolve();sdk=out/'sdk'
for name in ('esp_err.h','esp_http_server.h','driver/gpio.h','driver/ledc.h','esp_log.h','esp_timer.h',
             'esp_sleep.h','esp_app_desc.h','freertos/FreeRTOS.h','freertos/semphr.h','freertos/task.h'):
    f=sdk/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_text('/* Host harness declarations. */\n')
env=dict(os.environ,PATH=str(a.cc.parent)+os.pathsep+os.environ.get('PATH',''))
exe=out/'telemetry.exe'
subprocess.run([str(a.cc),'-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-variable',
    '-I',str(sdk),'-I',str(root/'include'),str(root/'tests/test_telemetry_runtime.c'),'-lm','-o',str(exe)],check=True,env=env)
run=subprocess.run([str(exe)],check=True,env={**env,'R66_RECOVERY_FIXTURE':'1'},capture_output=True,text=True)
wire,active,water,wrist,variable,grasp=run.stdout.strip().splitlines();data=json.loads(wire)
sys.path.insert(0,str(root.parents[1]/'地面站'))
from board_session import normalize_compact1
decoded=normalize_compact1(data)
assert decoded['protection']['enabled'] is True and decoded['protection']['overcurrent_stop_supported'] is False
delayed=normalize_compact1(dict(json.loads(wrist),wrist_progress=['delay',0,500,70]))
assert delayed['motion']['water_progress']['wrist_phase']=='delay'
recovery=normalize_compact1(json.loads(active))['motion']
lock=normalize_compact1(json.loads(water))['motion']
assert lock['pool_trial_id']==13 and lock['yaw_feedback_enabled'] and lock['depth_hold_active']
assert lock['water_progress']==dict(wrist=2,step=0,gain_dps=12,effective_dps=13,updates=2,trim_mn=-4)
assisted=normalize_compact1(json.loads(wrist))['motion']
assert assisted['pool_trial_id']==16 and assisted['depth_target_m']==.20
assert assisted['water_progress']==dict(wrist=2,step=0,gain_dps=0,effective_dps=16,updates=0,trim_mn=0,
                                        wrist_phase='recover',wrist_strokes=4,wrist_pwm_us=500,wrist_trim_mn=78.52)
varied=normalize_compact1(json.loads(variable))['motion']
carrying=normalize_compact1(json.loads(grasp))['motion']
assert carrying['water_progress']==dict(assisted['water_progress'],wrist_phase='lift',wrist_strokes=1,
                                       wrist_pwm_us=500,wrist_trim_mn=85.5)
assert varied['water_progress']==dict(assisted['water_progress'],wrist_close_ms=326,
                                     wrist_cycle_ms=1126,wrist_stroke_pct=51.8)
assert recovery['yaw_lost'] and recovery['yaw_recovery_state']==2 and recovery['yaw_losses']==3
assert recovery['yaw_capped'] and recovery['yaw_limit_n']==.064 and recovery['yaw_weak_cycles']==2
assert recovery['cruise_refine_enabled'] and not recovery['cruise_refined']
assert recovery['yaw_recheck_enabled'] and recovery['yaw_recheck_state']==2
assert recovery['yaw_recheck_step']==6 and recovery['yaw_recheck_drive_dps']==-4
assert 'yaw_recheck_enabled' not in decoded['motion']
assert 'yaw_recovery_enabled' not in decoded['motion']
assert decoded['pool_sample']['session_id']==99
assert decoded['pool_sample']['counts']==[48000,6200,6200]
assert decoded['imu']['pose_valid'] is True
assert decoded['eyes']['online']==[True,False]
assert decoded['actuators']['pwm_enabled'] is False
result={'body_bytes':len(wire.encode()),'body_bytes_per_second_5hz':len(wire.encode())*5,
        'recovery_body_bytes':len(active.encode()),'recovery_motion':recovery,
        'water_body_bytes':len(water.encode()),'water_motion':lock,
        'wrist_body_bytes':len(wrist.encode()),'wrist_motion':assisted,
        'variable_body_bytes':len(variable.encode()),'variable_motion':varied,
        'grasp_body_bytes':len(grasp.encode()),'grasp_motion':carrying,
        'wire':data,'decoded':decoded,'scope':'host_C_serialization_not_radio_throughput'}
(out/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print('PASS C -> Python compact1; body bytes:',len(wire.encode()),'; 5Hz bytes/s:',len(wire.encode())*5)
