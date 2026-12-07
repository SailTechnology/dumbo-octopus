"""Command and parameter tables for clients; unknown servo defaults stay unknown."""
import copy
import json
from pathlib import Path
from core import FIELDS
from ptk_bridge import FIELD_LIMITS
from parameter_contract import SCHEMA

SCHEMA_CONTROL=json.loads((Path(__file__).with_name('control_schema.json')).read_text(encoding='utf-8'))
COMMANDS=SCHEMA_CONTROL['commands']
LOOKUP={(c['route'],c['action']):c for c in COMMANDS}
ROUTES={c['route'] for c in COMMANDS}

def operation(endpoint,payload):
    if endpoint not in ROUTES:return None
    action=payload.get('action','save' if endpoint=='/api/imu/mount' else None)
    if action=='stop':return LOOKUP[('/api/servo','stop')]
    return LOOKUP.get((endpoint,action))

def catalog():
    servo=[]
    for key,(label,unit,low,high) in FIELDS.items():
        low,high=FIELD_LIMITS.get(key,(low,high))
        group='位置与行程' if key in ('min_angle','neutral','max_angle','min_pulse_us','max_pulse_us','inversion') else '响应与保护'
        servo.append(dict(key=key,label=label,unit=unit,type='int',min=low,max=high,
            default=None,group=group,live=False,storage='servo',step=100 if key=='stall_time_ms' else 1))
    return {**copy.deepcopy(SCHEMA_CONTROL),'families':{
        'servo':{'label':'舵机内部参数','parameters':servo,'readback_required':True},
        'motion':{'label':'板载运动参数','parameters':copy.deepcopy(SCHEMA['parameters']),'storage':['ram','nvs']},
        'sweep':{'label':'往复任务','parameters':[dict(key='half_period_s',label='单程时间',unit='s',type='float',min=.02,max=None,default=2,live=True,storage='ram')]}}}
