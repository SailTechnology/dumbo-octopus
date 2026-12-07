"""Shared generated parameter contract; no network or hardware side effects."""
import copy
import json
import math
from pathlib import Path

SCHEMA=json.loads(Path(__file__).with_name('parameter_schema.json').read_text(encoding='utf-8'))
FIELDS={p['key']:p for p in SCHEMA['parameters']}
def defaults():return {k:copy.deepcopy(p['default']) for k,p in FIELDS.items()}

def validate(config):
    if not isinstance(config,dict) or set(config)!=set(FIELDS):
        raise ValueError('参数字段不完整或含未知字段')
    for key,p in FIELDS.items():
        value=config[key]
        if isinstance(p['default'],list):
            if not isinstance(value,list) or len(value)!=len(p['default']):raise ValueError(key+' 长度无效')
            values=value
        else:values=[value]
        for v in values:
            if p['type']=='bool':
                if type(v) is not bool:raise ValueError(key+' 需要布尔值')
            elif type(v) not in (int,float) or not math.isfinite(v) or not p['min']<=v<=p['max']:
                raise ValueError(key+' 数值超出有效范围')
            elif p['type']!='float' and (type(v) is not int):raise ValueError(key+' 需要整数')
    if len(set(config['channel']))!=4:raise ValueError('四个鳍轴不能重复使用通道')
    if any(v not in (-1,1) for v in config['direction']):raise ValueError('方向只能为 -1 或 1')
    for i in range(5):
        if not config['min_us'][i]<=config['center_us'][i]+config['trim_us'][i]<=config['max_us'][i]:
            raise ValueError(f'S{i} 中位加整体偏移必须在输出下限与上限之间')
    if config['inertial_assist'] and not config['stabilize']:raise ValueError('惯性辅助需要启用控制器')
    result=copy.deepcopy(config)
    for k in ('frequency_slew_hz_s','slew_us_s','ramp_s','duration_s'):result[k]=0
    return result

def same(a,b):
    if type(a) is dict:return type(b) is dict and set(a)==set(b) and all(same(a[k],b[k]) for k in a)
    if type(a) is list:return type(b) is list and len(a)==len(b) and all(same(x,y) for x,y in zip(a,b))
    if type(a) in (int,float) and type(b) in (int,float):return math.isclose(a,b,rel_tol=2e-6,abs_tol=2e-5)
    return a==b
