"""A55 / R66 四档步态台架工具。默认离线；inspect/upload/arm/collect才联网。"""
from __future__ import annotations
import argparse
import copy
import csv
import hashlib
import json
import math
import shutil
import sys
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path
from urllib.parse import urlsplit
import numpy as np

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
LEGACY = HERE / 'frozen/步态控制总控_20261115/台架步态实验_20261204/九鳍离线台架'
sys.path.insert(0, str(LEGACY))
from a55_motion import evaluate, REF, FEATHER, JOINTS
from campaign import digest, filehash, require, read
from station import Shore
from measure import close_config

PLAN = HERE / 'plan_four_frequency.json'
VERTICAL_PLAN = HERE / 'plan_four_frequency_vertical_auxiliary.json'
VERTICAL_AUXILIARY_SPECS = (
    ('C074', 12.0, 8.0),
    ('C075', -12.0, -8.0),
    ('C076', 12.0, -8.0),
    ('C077', -12.0, 8.0),
)
R66_GEOMETRY = HERE / 'r66_geometry.json'
FIN_IDS = ('A55','R66')
REHEARSAL_CONDITIONS = ('C002','C001','C003','C004')
FRAME_COLUMNS = ['frame_index','time_us',*[f's{i}_us' for i in range(5)]]
POWER_COLUMNS = ['observed_us','adc_sample_ms','pack_v','cell0_v','cell1_v','valid_mask',
                 *[x for i in range(5) for x in (f's{i}_sample_ms',f's{i}_bus_v',f's{i}_current_a')]]
EVENT_COLUMNS = ['observed_us','event_type','group','value','nominal_group_us']
IMU_COLUMNS = ['time_us','roll_cdeg','pitch_cdeg','yaw_cdeg','gyro_x_ddeg_s','gyro_y_ddeg_s','gyro_z_ddeg_s',
               'accel_x_mm_s2','accel_y_mm_s2','accel_z_mm_s2']
NOTES = {
 'C068':'180度侧相位抵消公式侧2的负号，两侧关节指令同号同相；不能仅凭指令推出空间鳍运动或力矩方向。仍保留在圆周相位轴。',
 'C069':'270度等价-90度；反号相位对照为C067的90度，不是C066的45度。',
 'C052':'顺桨激活1.1576751267605396秒（第2基拍）；有效窗2–5.333333333秒，即第4–8拍。',
 'C053':'顺桨激活1.1576751267605396秒（第2基拍）；有效窗2–5.333333333秒，即第4–8拍。'
}

def save(path, obj, indent=2):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x',encoding='utf-8') as f:
        json.dump(obj,f,ensure_ascii=False,indent=indent,allow_nan=False)
        f.write('\n')

def csv_write(path, columns, rows):
    with Path(path).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(columns);w.writerows(rows)

def output_dir(path):
    path=Path(path).resolve()
    if sys.platform=='win32':
        require(path.drive.upper()=='H:','工作数据只写H盘')
    path.mkdir(parents=True,exist_ok=False)
    return path

def default_config():
    return {p['key']:p['default'] for p in read(PROJECT/'firmware/controller/config/parameters.json')['parameters']}

def release_template(fin_id='A55'):
    evidence=('joint_calibration','full_motion_envelope','supply_and_stop')
    geometry=read(R66_GEOMETRY) if fin_id=='R66' else {}
    if geometry:
        evidence+=('r66_installation',)
    return dict(schema='a55_batch_release_v1',mode='real',device_id=None,board_snapshot=None,
        dt_ms=None,operator=None,hardware_ready=False,
        setup=dict(fin_id=fin_id,fin_variant='背偏圆耳' if geometry else None,
                   wrist_state='entire_wrist_removed',support='H6',body='fixed_inverted',
                   external_flow_m_s=0,immersion_mm=None,tank_dimensions_mm=None,water_temperature_C=None,
                   fixture_reinstall_id=None,geometry_inventory_sha256=geometry.get('geometry_inventory_sha256')),
        supply=dict(mode='external_regulated',setpoint_v=None,lo_v=None,hi_v=None),
        calibration={j:dict(channel=None,q_geometry_deg=None,pwm_us=None) for j in JOINTS},
        actuator_limits=dict(angle_deg=None,speed_deg_s=None,accel_deg_s2=None,pwm_min_us=None,pwm_max_us=None),
        evidence={k:dict(path=None,sha256=None) for k in evidence},
        sensor=dict(model=None,settings_record=None,same_clock_marker_verified=False))

def synthetic_release(dt=20,fin_id='A55'):
    r=release_template(fin_id);cfg=default_config()
    cfg['channel']=[0,1,2,3];cfg['center_us']=[1500]*5;cfg['trim_us']=[0]*5
    cfg['min_us']=[500]*5;cfg['max_us']=[2500]*5;cfg['pwm_half_span_us']=[1000]*4
    cfg.update(stabilize=False,autonomous=False,inertial_assist=False,amplitude_us=0,twist_us=0)
    r.update(mode='synthetic',device_id='SIMULATED_ONLY',dt_ms=dt,operator='OFFLINE_TEST',config=cfg)
    r['supply'].update(setpoint_v=8.,lo_v=7.7,hi_v=8.3)
    r['calibration']={j:dict(channel=i,q_geometry_deg=[-90.,0.,90.],pwm_us=[1000.,1500.,2000.]) for i,j in enumerate(JOINTS)}
    r['actuator_limits']=dict(angle_deg=[90,60,90,60],speed_deg_s=[600]*4,accel_deg_s2=[8000]*4,pwm_min_us=[500]*5,pwm_max_us=[2500]*5)
    return r

def conditions(plan):
    return {x['condition_id']:x for x in [*plan['conditions'],plan['static_control']]}

def build_vertical_auxiliary_plan():
    base=read(PLAN)
    require(base['condition_count']==73 and len(base['conditions'])==73 and len(base['sequence'])==83,
            '垂向辅助计划必须从冻结的73/83主计划派生')
    require([x['condition_id'] for x in base['sequence'][-2:]]==['C001','Z000'],
            '主计划末尾参考复测/静止基线不符')
    base_conditions=conditions(base)
    template=base_conditions['C001']
    plan=copy.deepcopy(base)
    plan['conditions']=[*plan['conditions']]
    auxiliary_sequence=[]
    for condition_id,a_bias,b_bias in VERTICAL_AUXILIARY_SPECS:
        cond=copy.deepcopy(template)
        label=f'垂向辅助筛选 A偏置{a_bias:+g}°/B偏置{b_bias:+g}°'
        cond.update(condition_id=condition_id,category='V',label=label)
        law=cond['recipe']['law']
        law['A_bias_deg']=[a_bias,a_bias]
        law['B_bias_deg']=[b_bias,b_bias]
        plan['conditions'].append(cond)
        seq=copy.deepcopy(base['sequence'][1])
        seq.update(condition_id=condition_id,role='垂向辅助筛选',label=label)
        auxiliary_sequence.append(seq)
    plan['sequence']=[*base['sequence'][:-2],*auxiliary_sequence,*base['sequence'][-2:]]
    for run_index,seq in enumerate(plan['sequence'],start=1):
        seq['run_index']=run_index
    added_s=sum(template['timing']['stop_ack_earliest_s']+10 for _ in VERTICAL_AUXILIARY_SPECS)
    plan['condition_count']=len(plan['conditions'])
    plan['run_count']=len(plan['sequence'])
    plan['planned_total_s']=round(base['planned_total_s']+added_s,1)
    plan['remaining_to_30min_s']=round(base['remaining_to_30min_s']-added_s,1)
    plan['vertical_auxiliary_screen']=dict(
        schema='a55_vertical_auxiliary_v1',
        derived_from_plan_sha256=filehash(PLAN),
        condition_ids=[x[0] for x in VERTICAL_AUXILIARY_SPECS],
        baseline_condition='C001',
        frequency_Hz=1.0,
        A_amplitude_deg=45.0,
        B_amplitude_deg=40.0,
        A_phase_deg=-30.0,
        bias_combinations=[dict(condition_id=cid,A_bias_deg=a,B_bias_deg=b)
                           for cid,a,b in VERTICAL_AUXILIARY_SPECS],
        added_nominal_s=added_s,
        role='辅助筛选，不纳入Fx主排名',
        direction='Fz需结合传感器轴向、reaction_sign和倒置安装姿态校准后解释为世界向下力')
    return plan

def verify_plan(plan):
    if 'vertical_auxiliary_screen' in plan:
        require(digest(plan)==digest(build_vertical_auxiliary_plan()),'垂向辅助计划与冻结主计划/四组定义不符')
    else:
        require(plan['condition_count']==73 and len(plan['conditions'])==73 and len(plan['sequence'])==83 and plan['run_count']==83,
                '不是批准的原四档73/83计划')
    require(plan['motion_source_sha256']==filehash(LEGACY/'a55_motion.py') and plan['reference_sha256']==filehash(REF),'冻结运动源/参考发生变化')
    require([x['condition_id'] for x in plan['sequence'][-2:]]==['C001','Z000'],'末尾参考/静止基线不符')
    hz={x['recipe']['law']['frequency_Hz'] for x in plan['conditions']}
    require(hz=={.75,1.,1.25,1.5},'原四档丢失')

def compile_condition(cond,r,cfg):
    dt=r['dt_ms'];w=cond['timing'];end=w['stop_ack_earliest_s'];step=dt/1000
    n=math.ceil(end/step-1e-10)+1;t=np.arange(n)*step
    q=evaluate(cond['recipe'],t,end)
    dense_t=np.linspace(0,end,math.ceil(end/.0025)+1);dense=evaluate(cond['recipe'],dense_t,end)
    vel=np.gradient(dense,dense_t,axis=0);acc=np.gradient(vel,dense_t,axis=0)
    peaks=[np.max(np.abs(x),axis=0) for x in (dense,vel,acc)]
    lim=r['actuator_limits']
    for key,peak in zip(('angle_deg','speed_deg_s','accel_deg_s2'),peaks):
        limits=np.asarray(lim[key],dtype=float)
        require(limits.shape==(4,) and np.all(np.isfinite(limits)) and np.all(limits>0) and np.all(peak<=limits+1e-6),f'{cond["condition_id"]}超过{key}，不能裁剪')
    require(np.all(peaks[0]<=[90.000001,60.000001,90.000001,60.000001]) and max(peaks[1])<=600 and max(peaks[2])<=8000,'超出本批研究域')
    centers=np.asarray(cfg['center_us'])+np.asarray(cfg['trim_us'])
    require(centers.shape==(5,) and np.all(centers==np.rint(centers)) and len(set(cfg['channel']))==4,'板上中位/通道无效')
    rows=np.tile(centers,(n,1)).astype(float)
    for j,name in enumerate(JOINTS):
        c=r['calibration'][name];ch=c['channel'];deg=np.asarray(c['q_geometry_deg'],float);pwm=np.asarray(c['pwm_us'],float)
        require(ch==cfg['channel'][j] and 0<=ch<5 and len(deg)==len(pwm)>=3 and np.all(np.diff(deg)>0) and
                (np.all(np.diff(pwm)>0) or np.all(np.diff(pwm)<0)),'需要逐轴实测单调标定')
        require(np.all(np.isfinite(deg)) and np.all(np.isfinite(pwm)) and deg[0]<0<deg[-1],'标定包含非有限值或未覆盖零位')
        require(abs(np.interp(0,deg,pwm)-centers[ch])<.01,'几何零位与板上中位不符')
        require(dense[:,j].min()>=deg[0] and dense[:,j].max()<=deg[-1],'标定没有覆盖完整动作，禁止外推')
        rows[:,ch]=np.interp(q[:,j],deg,pwm)
    rows=np.rint(rows)
    for j,ch in enumerate(cfg['channel']):
        require(np.max(np.abs(rows[:,ch]-centers[ch]))<=cfg['pwm_half_span_us'][j],'超出板上逐轴行程')
    require(np.all(rows>=np.asarray(lim['pwm_min_us'])) and np.all(rows<=np.asarray(lim['pwm_max_us'])) and
            np.all(rows>=np.asarray(cfg['min_us'])) and np.all(rows<=np.asarray(cfg['max_us'])) and
            np.all(rows>=0) and np.all(rows<=4096) and np.all(rows<dt*1000),'PWM越界')
    require(np.array_equal(rows[0],centers) and np.array_equal(rows[-1],centers),'首末帧不是中位')
    return rows.astype('<u2'),q,dict(sampled_only=True,wet_qualified=False,dt_s=.0025,
                                   peaks={k:v.tolist() for k,v in zip(('q_deg','v_deg_s','a_deg_s2'),peaks)})

def r66_side_tracks(q,geometry,reference):
    indexes=np.linspace(0,len(q)-1,min(len(q),240),dtype=int)
    angles=np.deg2rad(q[indexes]+reference['joint_offsets_deg'])
    tip=np.asarray(geometry['tip_local_mm'])/1000

    def rotate(v,joint,rad):
        axis=np.asarray(joint['axis']);origin=np.asarray(joint['origin_m'])
        d=v-origin;cos=np.cos(rad)[:,None];sin=np.sin(rad)[:,None]
        return origin+d*cos+np.cross(axis,d)*sin+(d@axis)[...,None]*axis*(1-cos)

    tracks=[]
    for mount in reversed(geometry['mounts']):  # CAD +Y is the robot's left (side 2).
        side=mount['side'];a=reference['joints_saved'][f'A{side}'];b=reference['joints_saved'][f'B{side}']
        saved=np.asarray(mount['origin_m'])+np.asarray(mount['rotation'])@tip
        moved=rotate(rotate(saved,b,angles[:,2*side-1]),a,angles[:,2*side-2])
        tracks.append(np.round(moved[:,[0,2]]*[1000,-1000],4).tolist())
    return tracks

def compile_batch(out,release,plan_path=PLAN,release_base=None,rehearsal=False):
    plan_path=Path(plan_path).resolve()
    try:plan_path.relative_to(PROJECT)
    except ValueError:raise ValueError('计划文件必须位于H盘项目目录内')
    p=read(plan_path);verify_plan(p);r=copy.deepcopy(release);dt=r['dt_ms']
    setup=r['setup'];fin_id=setup['fin_id']
    require(fin_id in FIN_IDS,'未识别的鳍型')
    geometry=read(R66_GEOMETRY) if fin_id=='R66' else None
    if geometry:
        require(setup['geometry_inventory_sha256']==geometry['geometry_inventory_sha256'] and
                setup['body']=='fixed_inverted' and setup['wrist_state']=='entire_wrist_removed' and
                setup['support']=='H6' and geometry['reference_sha256']==filehash(REF),'R66 几何或装夹身份不符')
    reference=read(REF) if geometry else None
    require(dt in (5,10,20),'需要板上实际PWM周期5/10/20ms；不自动改载波')
    evidence_files=[];snapshot=None
    if r['mode']=='synthetic':cfg=copy.deepcopy(r['config'])
    else:
        require(r['mode']=='real' and release_base is not None,'模式无效')
        snap=read((Path(release_base)/r['board_snapshot']).resolve());snapshot=snap;cfg=copy.deepcopy(snap['motion']['config'])
        require(snap['batch']['device_id']==r['device_id'] and snap['batch']['dt_ms']==dt,'读回设备/周期不符')
        require(snap['ota']['version']=='1.1.4-bench1-n8r8','快照不是专用测试固件')
        r['board_snapshot']='board_snapshot.json'
        for key,e in r['evidence'].items():
            if not e.get('path'):continue
            src=(Path(release_base)/e['path']).resolve();require(src.is_file() and filehash(src)==e['sha256'],'证据缺失或哈希不符: '+key)
            name='evidence/'+key+src.suffix;evidence_files.append((src,name));e['path']=name
    cfg.update(stabilize=False,autonomous=False,inertial_assist=False,amplitude_us=0,twist_us=0)
    sequence=p['sequence']
    if rehearsal:
        sequence=[next(seq for seq in sequence if seq['condition_id']==cid) for cid in REHEARSAL_CONDITIONS]
    cmap=conditions(p);cache={};compiled=[];wave=[];commands=[];side_cache={};side_groups=[];offset=0
    for index,seq in enumerate(sequence):
        cid=seq['condition_id'];cond=cmap[cid]
        if cid not in cache:cache[cid]=compile_condition(cond,r,cfg)
        rows,q,diag=cache[cid];w=cond['timing']
        activation=1.1576751267605396 if cid in ('C052','C053') else 0.
        group=dict(index=index,condition=int(cid[1:]),offset=offset,count=len(rows),
                   begin_us=round(w['effective_start_s']*1e6),end_us=round(w['effective_end_s']*1e6),
                   period_us=round((w['superperiod_s'] or 0)*1e6),activation_us=round(activation*1e6))
        compiled.append(dict(**group,condition_id=cid,role=seq['role'],label=seq['label'],category=cond.get('category','Z'),
                             recipe_sha256=digest(cond['recipe']),wave_sha256=hashlib.sha256(rows.tobytes()).hexdigest(),
                             timing=w,diagnostic=diag,note=NOTES.get(cid,''),frequency_hz=cond['recipe']['law']['frequency_Hz']))
        wave.append(rows)
        commands.extend((offset+i,index+1,i*dt,*q[i]) for i in range(len(rows)))
        if geometry:
            if cid not in side_cache:
                side_cache[cid]=r66_side_tracks(q,geometry,reference)
            side_groups.append(side_cache[cid])
        offset+=len(rows)
    require(offset<=160000,'超过固件波形容量，不能删帧')
    data=np.concatenate(wave).astype('<u2').tobytes()
    source_paths=[Path(__file__),HERE/'analysis.py',plan_path,LEGACY/'a55_motion.py',LEGACY/'campaign.py',LEGACY/'station.py',LEGACY/'measure.py',REF,FEATHER]
    manifest=dict(schema='a55_batch_manifest_v1',mode=r['mode'],created=datetime.now(timezone.utc).isoformat(),
        run_id=uuid.uuid4().hex,device_id=r['device_id'],firmware='1.1.4-bench1-n8r8',dt_ms=dt,count=offset,groups=compiled,
        plan_sha256=filehash(plan_path),wave_sha256=hashlib.sha256(data).hexdigest(),calibration_sha256=digest(r['calibration']),
        reference_sha256=filehash(REF),motion_source_sha256=filehash(LEGACY/'a55_motion.py'),release_sha256=digest(r),config=cfg,
        geometry_inventory_sha256=r['setup'].get('geometry_inventory_sha256'),source_release_sha256=digest(release),
        firmware_elf_sha256=snapshot['ota']['app_elf_sha256'] if snapshot else None,
        sources={str(path.relative_to(PROJECT)):filehash(path) for path in source_paths},
        command_feedback=False,planned_total_s_10s_prelude=p['planned_total_s'],
        waveform_active_s=sum((g['count']-1)*dt/1000 for g in compiled),power_snapshot_interval_ms=100,
        volatile_logs=True,tail='最后组停PWM后10秒仅测力尾段与同步，不再启动下一组')
    manifest['fin_id']=fin_id
    manifest['rehearsal']=rehearsal
    if rehearsal:
        manifest['planned_total_s']=sum((g['count']-1)*dt/1000+10 for g in compiled)
    manifest['wrist_state']=setup['wrist_state']
    root=output_dir(out)
    if geometry:
        manifest['geometry_step_sha256']=geometry['step_sha256']
        side=root/'side_view.json'
        save(side,dict(schema='fin_side_xz_mm_v1',wave_sha256=manifest['wave_sha256'],fin_id=fin_id,
                       geometry_step_sha256=geometry['step_sha256'],source='cad_command',
                       axes=['forward','tank_up'],tracks=['left','right'],groups=side_groups),indent=None)
        manifest['side_view_sha256']=filehash(side)
        source_paths.append(R66_GEOMETRY)
    save(root/'manifest.json',manifest);save(root/'release.json',r)
    if snapshot:save(root/'board_snapshot.json',snapshot)
    for src,name in evidence_files:
        target=root/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,target)
    shutil.copy2(plan_path,root/'plan.json');(root/'wave.u16le').write_bytes(data)
    reference_groups=[g['index']+1 for g in compiled if g['role']=='参考复测']
    auxiliary_groups=[g['index']+1 for g in compiled if g['role']=='垂向辅助筛选']
    save(root/'notes.json',dict(claude_corrections=NOTES,reference_groups=reference_groups,
        vertical_auxiliary_groups=auxiliary_groups,
        vertical_auxiliary='仅作探索性Fz筛选，不进入Fx主排名；世界向下方向须结合传感器轴向、反力符号和倒置安装姿态核定',
        reference_at_group=next((g['index']+1 for g in compiled if g['role']=='参考复测'),None),
        five_cycles='同一次运行的连续5周期，不是5次独立重复',phase='指令周期，非实测机械相位',yaw='三轴力不直接给真实yaw力矩'))
    csv_write(root/'command_angles.csv',['frame_index','group','nominal_ms',*JOINTS],commands)
    csv_write(root/'execution.csv',['group','condition','role','label','hz','effective_start_s','effective_end_s','cycles','nominal_stop_s','note'],
        ((g['index']+1,g['condition_id'],g['role'],g['label'],g['frequency_hz'],g['timing']['effective_start_s'],
          g['timing']['effective_end_s'],g['timing']['cycles'],(g['count']-1)*dt/1000,g['note']) for g in compiled))
    for path in source_paths:
        target=root/'sources'/path.relative_to(PROJECT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(path,target)
    return dict(root=str(root),groups=len(compiled),conditions=len(cache)-(not rehearsal),frames=offset,dt_ms=dt,mode=r['mode'],
                fin_id=fin_id,physical_experiment=False)

def bundle(root):
    root=Path(root);m=read(root/'manifest.json');r=read(root/'release.json')
    require(m['schema']=='a55_batch_manifest_v1' and digest(r)==m['release_sha256'] and filehash(root/'wave.u16le')==m['wave_sha256'] and
            filehash(root/'plan.json')==m['plan_sha256'],'封存包哈希不符')
    if m.get('side_view_sha256'):
        require(filehash(root/'side_view.json')==m['side_view_sha256'],'侧视轨迹哈希不符')
    return m,r

def inspect(url,out):
    api=Shore(url);result={k:api.request(path) for k,path in [('batch','/api/fin-batch'),('motion','/api/motion'),('control','/api/control'),('ota','/api/ota')]}
    require(result['batch']['protocol']=='fin_batch_v1','未安装专用测试固件')
    save(out,result);return result['batch']

def api_packet(api,m,action,*,status=None,**kw):
    # No POST retry. A lost ACK is an unknown outcome, not permission to start twice.
    s=status if status is not None else api.request('/api/fin-batch')
    require(s['device_id']==m['device_id'] and s['protocol']=='fin_batch_v1','设备不符')
    return api.request('/api/fin-batch',dict(device_id=s['device_id'],boot_id=s['boot_id'],
        expected_revision=s['control_revision'],run_id=m['run_id'],action=action,**kw))

def verify_ready(s,m,root):
    require(s['run_id']==m['run_id'] and s['manifest_sha256']==filehash(Path(root)/'manifest.json') and s['wave_sha256']==m['wave_sha256'] and
            s['sealed'] and s['received']==m['count'] and s['dt_ms']==m['dt_ms'] and s['loaded_groups']==len(m['groups']),'板端批次不符')
    records=s.get('group_records',[])
    require(len(records)==len(m['groups']),'未读回完整组表')
    for row,g in zip(records,m['groups']):
        require(row[:4]==[g['index']+1,g['condition'],g['offset'],g['count']] and
                row[7:]==[g[k] for k in ('begin_us','end_us','period_us','activation_us')],'板端组表发生变化')
    require(close_config(s['config'],m['config']),'板端安装/运动配置发生变化')

def upload(root,url):
    root=Path(root);m,r=bundle(root);require(m['mode']=='real','合成波形禁止联板')
    api=Shore(url);s=api.request('/api/fin-batch');motion=api.request('/api/motion')
    ota=api.request('/api/ota')
    require(ota['version']==m['firmware'] and ota['app_elf_sha256']==m['firmware_elf_sha256'],'板上固件版本/ELF与编译时快照不符')
    require(s['state'] in ('empty','archived') and s['device_id']==m['device_id'] and s['dt_ms']==m['dt_ms'],'板端未清账/身份/载波不符')
    cfg=copy.deepcopy(motion['config']);cfg.update(stabilize=False,autonomous=False,inertial_assist=False,amplitude_us=0,twist_us=0)
    require(close_config(cfg,m['config']),'板端配置与编译时不同；重新编译')
    save(root/'upload_intent.json',dict(device_id=m['device_id'],boot_id=s['boot_id'],manifest_sha256=filehash(root/'manifest.json')))
    api_packet(api,m,'begin',manifest_sha256=filehash(root/'manifest.json'),wave_sha256=m['wave_sha256'],dt_ms=m['dt_ms'],count=m['count'],groups=len(m['groups']))
    for g in m['groups']:
        api_packet(api,m,'group',**{k:g[k] for k in ('index','offset','count','condition','begin_us','end_us','period_us','activation_us')})
    rows=np.frombuffer((root/'wave.u16le').read_bytes(),dtype='<u2').reshape(-1,5)
    for off in range(0,len(rows),64):api_packet(api,m,'chunk',offset=off,rows=rows[off:off+64].tolist())
    s=api_packet(api,m,'seal');verify_ready(s,m,root);save(root/'uploaded.json',s)
    return dict(state=s['state'],allocated_bytes=s['allocated_bytes'],PWM_started=False)

def hardware_check(root,r,m):
    require(r['mode']=='real' and r['hardware_ready'] is True and r['operator'],'尚未完成实物标定、装夹及供电核对')
    require(r['supply']['mode']=='external_regulated' and 3<=r['supply']['lo_v']<r['supply']['setpoint_v']<r['supply']['hi_v']<=12,'外部供电窗未确定')
    setup=r['setup']
    require(setup['fin_id'] in FIN_IDS and setup['wrist_state']=='entire_wrist_removed' and setup['support']=='H6',
            '本批只限 A55/R66 整腕拆除、H6 工装')
    require(setup['geometry_inventory_sha256'] and setup['fixture_reinstall_id'],'装夹和几何身份缺失')
    depth = setup['immersion_mm']
    require(type(depth) in (int, float) and math.isfinite(depth) and
            (depth > 0 or (depth == 0 and m.get('rehearsal') is True)),
            '请填写实测浸深（mm）；仅四组岸测允许填写 0')
    required=release_template(setup['fin_id'])['evidence']
    require(required.keys()<=r['evidence'].keys(),'放行记录缺必需实物证据')
    for key,e in r['evidence'].items():
        require(e.get('path') and e.get('sha256'),'缺实物证据 '+key)
        path=(Path(root)/e['path']).resolve()
        require(path.is_file() and filehash(path)==e['sha256'],'实物证据哈希不符 '+key)
    if setup['fin_id']=='R66':
        cad=read(R66_GEOMETRY)
        proof=read(Path(root)/r['evidence']['r66_installation']['path'])
        expected=dict(fin_id='R66',wrist_state='entire_wrist_removed',support='H6',body='fixed_inverted',
                      fixture_reinstall_id=setup['fixture_reinstall_id'],geometry_step_sha256=cad['step_sha256'],
                      wave_sha256=m['wave_sha256'],joint_calibration_sha256=r['evidence']['joint_calibration']['sha256'],
                      full_motion_envelope_sha256=r['evidence']['full_motion_envelope']['sha256'])
        require(m.get('fin_id')=='R66' and m.get('geometry_step_sha256')==cad['step_sha256'] and
                m.get('geometry_inventory_sha256')==cad['geometry_inventory_sha256'] and m.get('side_view_sha256') and
                all(proof.get(k)==v for k,v in expected.items()) and proof.get('verified') is True,
                '缺少与 R66 实装、标定和本批波形一致的行程验收')

def arm(root,url,delay,force_monitor=None,force_session=None):
    root=Path(root);m,r=bundle(root);hardware_check(root,r,m);api=Shore(url)
    if r['setup']['fin_id']=='R66':
        require(bool(force_monitor) and force_session==root.resolve().parent.name and root.name=='批次',
                'R66 批次须绑定同一实验会话的本机 USB 采集')
    s=api.request('/api/fin-batch');verify_ready(s,m,root)
    require(s['state']=='ready' and s['boot_id']==read(root/'uploaded.json')['boot_id'],'板端不在本次上传的ready状态')
    require(s.get('free_spiram_bytes',0)>=256*1024 and s.get('largest_spiram_block',0)>=128*1024,
            '批次预留后 PSRAM 余量不足')
    require(bool(force_monitor)==bool(force_session),'同时指定地面站地址和测力会话')
    force=None
    if force_monitor:
        require(urlsplit(force_monitor).hostname in ('127.0.0.1','localhost'),'测力地面站须在 ARM 同一台电脑')
        force=Shore(force_monitor).request('/gcs/api/force-monitor/device')
        require(force.get('active') and force.get('session')==force_session and force.get('fresh'),
                '指定会话的 USB 力采集未稳定更新')
    save(root/'arm_intent.json',dict(run_id=m['run_id'],boot_id=s['boot_id'],delay_s=delay,
                                   at=datetime.now(timezone.utc).isoformat(),one_attempt_only=True))
    before_ns=time.time_ns()
    before_mono_ns=time.monotonic_ns()
    s=api_packet(api,m,'arm',status=s,delay_s=delay,supply_lo_v=r['supply']['lo_v'],supply_hi_v=r['supply']['hi_v'])
    after_mono_ns=time.monotonic_ns()
    after_ns=time.time_ns()
    save(root/'arm_ack.json',s)
    require(s['state']=='delay' and s['durable'],'没有取得ARM持久回执；禁止重发')
    require(type(s.get('armed_us')) is int and s['armed_us']>0,'ARM 回执缺少板端启动时间')
    duration_ns=after_mono_ns-before_mono_ns
    require(abs(after_ns-before_ns-duration_ns)<=20_000_000,'ARM 已发送，检测到电脑时钟跳变；请保留日志')
    clock=dict(schema='a55_arm_clock_v1',run_id=m['run_id'],boot_id=s['boot_id'],delay_s=s['delay_s'],
               board_armed_us=s['armed_us'],board_start_us=s['armed_us']+s['delay_s']*1_000_000,
               host_before_unix_ns=before_ns,host_after_unix_ns=after_ns,
               host_midpoint_unix_ns=before_ns+duration_ns//2,
               host_midpoint_monotonic_ns=before_mono_ns+duration_ns//2,round_trip_ms=duration_ns/1e6,
               uncertainty_s=duration_ns/2e9,phase_metrics_available=False)
    if force:
        clock['force']=dict(source=str(Path(force['file'])/'metadata.json'),session=force_session)
    save(root/'arm_clock.json',clock)
    return dict(state=s['state'],run_id=m['run_id'],arm_clock_uncertainty_s=clock['uncertainty_s'],
                next='水下脱机执行。采集结束后保持供电，出水回收。')

def collect(root,url):
    root=Path(root);m,r=bundle(root);require(m['mode']=='real','合成包不能读真实设备')
    api=Shore(url);s=api.request('/api/fin-batch')
    require(s['device_id']==m['device_id'] and s['run_id']==m['run_id'] and s['wave_sha256']==m['wave_sha256'] and
            s['state'] in ('complete','failed','archived'),'本批尚未结束或身份不符')
    dest=root/'collected'
    if dest.exists():
        old=read(dest/'board.json')
        stable=('device_id','boot_id','trial_boot','run_id','wave_sha256','manifest_sha256','frames','power_rows','event_rows','imu_rows','group_records','marker_us')
        require(all(old[k]==s[k] for k in stable),'回收中板端数据发生变化；保留已有文件')
    else:
        dest=output_dir(dest);save(dest/'board.json',s)
    require(s['trace_available'],'重启/断电使PSRAM数据丢失，保留失败票，不推测补齐')
    for kind,key,columns in [('frames','frames',FRAME_COLUMNS),('power','power_rows',POWER_COLUMNS),
                             ('events','event_rows',EVENT_COLUMNS),('imu','imu_rows',IMU_COLUMNS)]:
        if (dest/(kind+'.csv')).exists():
            with (dest/(kind+'.csv')).open(encoding='utf-8-sig',newline='') as f:
                reader=csv.reader(f);require(next(reader)==columns and sum(1 for _ in reader)==s[key],'已回收文件不完整；保留并更名后再回收')
            continue
        rows=[]
        for off in range(0,s[key],64):
            page=api.request(f'/api/fin-batch-log?kind={kind}&offset={off}&count=64')
            require(page['run_id']==m['run_id'] and page['boot_id']==s['boot_id'] and page['wave_sha256']==m['wave_sha256'] and
                    page['offset']==off and page['total']==s[key] and len(page['rows'])==min(64,s[key]-off),'日志页身份/计数不符')
            rows.extend(page['rows'])
        csv_write(dest/(kind+'.csv'),columns,rows)
    receipt=dict(run_id=m['run_id'],files={p.name:filehash(p) for p in dest.iterdir() if p.is_file() and p.name!='manifest.json'})
    if (dest/'manifest.json').exists():require(read(dest/'manifest.json')==receipt,'回收文件已变化')
    else:save(dest/'manifest.json',receipt)
    return dict(state=s['state'],saved=str(dest),frames=s['frames'],imu_rows=s.get('imu_rows'),archive='确认回收后用archive命令清账；不要先断电')

def archive(root,url):
    root=Path(root);m,r=bundle(root);require(m['mode']=='real','合成包不联板')
    receipt=read(root/'collected/manifest.json')
    require(receipt['run_id']==m['run_id'] and all(filehash(root/'collected'/name)==h for name,h in receipt['files'].items()),'完整回收文件未验真')
    result=api_packet(Shore(url),m,'archive');save(root/'archive_ack.json',result);return result['state']

def discard(root,url,reason):
    root=Path(root);m,r=bundle(root);require(m['mode']=='real' and reason.strip(),'需要明确写下弃用原因')
    api=Shore(url);s=api.request('/api/fin-batch')
    require(s['run_id']==m['run_id'] and s['state'] in ('loading','ready','failed'),'只能弃用未开始或失败批次；完整数据先collect')
    save(root/'discard_intent.json',dict(reason=reason,board=s))
    result=api_packet(api,m,'archive');save(root/'discard_ack.json',result);return result['state']

def main():
    ap=argparse.ArgumentParser(description=__doc__);sp=ap.add_subparsers(dest='cmd',required=True)
    for name in ('template','format-template','derive-vertical-plan','compile','demo-compile','inspect','upload','arm','collect','archive','discard','analyze'):
        a=sp.add_parser(name)
        if name in ('template','format-template','compile','demo-compile','inspect'):a.add_argument('--out',type=Path,required=True)
        if name=='derive-vertical-plan':a.add_argument('--out',type=Path,default=VERTICAL_PLAN)
        if name=='compile':a.add_argument('--release',type=Path,required=True)
        if name in ('compile','demo-compile'):a.add_argument('--plan',type=Path,default=PLAN)
        if name in ('compile','demo-compile'):a.add_argument('--rehearsal',action='store_true')
        if name in ('template','demo-compile'):a.add_argument('--fin',choices=FIN_IDS,default='A55')
        if name=='demo-compile':a.add_argument('--dt-ms',type=int,choices=[5,10,20],default=20)
        if name in ('upload','arm','collect','archive','discard','analyze'):a.add_argument('--root',type=Path,required=True)
        if name in ('inspect','upload','arm','collect','archive','discard'):a.add_argument('--board',required=True)
        if name=='discard':a.add_argument('--reason',required=True)
        if name=='arm':
            a.add_argument('--delay',type=int,default=60)
            a.add_argument('--force-monitor')
            a.add_argument('--force-session')
        if name=='analyze':
            a.add_argument('--force',type=Path,required=True);a.add_argument('--format',type=Path,required=True);a.add_argument('--anchors',type=Path)
    a=ap.parse_args()
    if a.cmd=='template':save(a.out,release_template(a.fin));return str(a.out)
    if a.cmd=='derive-vertical-plan':
        plan=build_vertical_auxiliary_plan();verify_plan(plan);save(a.out,plan)
        return dict(plan=str(a.out),conditions=plan['condition_count'],groups=plan['run_count'],
                    planned_total_s=plan['planned_total_s'],remaining_to_30min_s=plan['remaining_to_30min_s'])
    if a.cmd=='format-template':
        from analysis import format_template
        save(a.out,format_template());return str(a.out)
    if a.cmd=='compile':return compile_batch(a.out,read(a.release),a.plan,release_base=a.release.parent,rehearsal=a.rehearsal)
    if a.cmd=='demo-compile':return compile_batch(a.out,synthetic_release(a.dt_ms,a.fin),a.plan,rehearsal=a.rehearsal)
    if a.cmd=='inspect':return inspect(a.board,a.out)
    if a.cmd=='upload':return upload(a.root,a.board)
    if a.cmd=='arm':return arm(a.root,a.board,a.delay,a.force_monitor,a.force_session)
    if a.cmd=='collect':return collect(a.root,a.board)
    if a.cmd=='archive':return archive(a.root,a.board)
    if a.cmd=='discard':return discard(a.root,a.board,a.reason)
    if a.cmd=='analyze':
        from analysis import analyze_batch
        return analyze_batch(a.root,a.force,a.format,a.anchors)

if __name__=='__main__':
    try:print(json.dumps(main(),ensure_ascii=False,indent=2,allow_nan=False))
    except Exception as e:
        print(f'未完成：{e}。如果已经发送ARM，不可重发；先读取板端状态。',file=sys.stderr);sys.exit(2)
