"""Manufacturer CSV stays untouched. Preserve DC; never invent phase or yaw feedback."""
import csv
import html
import json
import math
import shutil
from pathlib import Path
import numpy as np
from batch import (bundle, read, save, csv_write, output_dir, require, filehash, conditions,
                   FRAME_COLUMNS, POWER_COLUMNS, EVENT_COLUMNS)
from measure import parse_force

def format_template():
    return dict(encoding='utf-8-sig',delimiter=',',skip_lines=0,time='Time',time_unit='s',axes=['Fx','Fy','Fz'],unit='N',
        body_from_sensor=[[1,0,0],[0,1,0],[0,0,1]],reaction_sign=1,clip_abs_native=[10,10,10],
        marker=None,threshold=None,
        verified=False,note='以上列名/单位/量程/轴向是待替换模板，不代表当前传感器',
        sync=dict(mode='coarse',anchor_group=2,anchor_start_force_s=None,uncertainty_s=None),
        quality=dict(clock_ppm=5000,sync_error_s=.02,max_anchor_gap_s=120,max_gap_s=.05,points_per_cycle=40,
                     max_zero_drift_mN=3,max_zero_sd_mN=3,stationarity_absolute_mN=3,stationarity_relative=.3))

def read_numeric(path, columns, allow_missing=False):
    with Path(path).open(encoding='utf-8-sig',newline='') as f:
        r=csv.DictReader(f);require(r.fieldnames==columns,'日志表头不符: '+str(path));rows=[[float(row[k]) if row[k] else math.nan for k in columns] for row in r]
    a=np.array(rows,dtype=float);require(a.ndim==2 and (allow_missing or np.all(np.isfinite(a))),'日志为空/含非有限值: '+str(path));return a

def fit_clock(board, source, quality):
    board=np.asarray(board,float);source=np.asarray(source,float)
    require(len(board)==len(source)>=5 and np.all(np.diff(board)>0) and np.all(np.diff(source)>0),'至少5个按序同步沿，覆盖整批')
    x=source-source.mean();y=board-board.mean();scale=float(x@y/(x@x));offset=float(board.mean()-scale*source.mean())
    residual=board-(scale*source+offset)
    require(abs(scale-1)*1e6<=quality['clock_ppm'] and max(abs(residual))<=quality['sync_error_s'],'同步残差或时钟漂移超限；不剔除坏点掩盖')
    require(max(np.diff(board))<=quality['max_anchor_gap_s'],'同步锚点中间缺口过长')
    return dict(scale=scale,offset_s=offset,residual_s=residual.tolist(),max_residual_s=float(max(abs(residual))),
                ppm=(scale-1)*1e6,verified=True,uncertainty_s=quality['sync_error_s'],anchor_range=[float(board[0]),float(board[-1])])

def cut(t,y,a,z):
    require(t[0]<=a<z<=t[-1],'力数据未覆盖窗口')
    lo=np.searchsorted(t,a,side='right');hi=np.searchsorted(t,z,side='left')
    return np.r_[a,t[lo:hi],z],np.r_[np.interp(a,t,y),y[lo:hi],np.interp(z,t,y)]

def integrate(t,y):
    # Divide every zero-crossing interval exactly before splitting signed area.
    dt=np.diff(t);x=y[:-1];z=y[1:];cross=x*z<0;v=dt*(x+z)/2
    pos=float(np.sum(np.maximum(v[~cross],0)));neg=float(np.sum(np.minimum(v[~cross],0)))
    if np.any(cross):
        d=dt[cross];xx=x[cross];zz=z[cross];f=abs(xx)/(abs(xx)+abs(zz))
        for area in (d*f*xx/2,d*(1-f)*zz/2):pos+=float(np.maximum(area,0).sum());neg+=float(np.minimum(area,0).sum())
    return pos,neg

def mean(t,y,a,z):
    tx,v=cut(t,y,a,z);p,n=integrate(tx,v);return (p+n)/(z-a)

def validate_board(root,m):
    folder=root/'collected';board=read(folder/'board.json')
    if m['mode']=='real':
        receipt=read(folder/'manifest.json');armed=read(root/'arm_ack.json')
        require(receipt['run_id']==m['run_id'] and all(filehash(folder/name)==sha for name,sha in receipt['files'].items()),'回收文件校验失败')
        require(board['device_id']==m['device_id'] and board['boot_id']==board['trial_boot']==armed['boot_id'],'设备/启动身份不符')
    require(board['protocol']=='fin_batch_v1' and board['run_id']==m['run_id'] and board['wave_sha256']==m['wave_sha256'] and
            board['manifest_sha256']==filehash(root/'manifest.json'),'板端回执与封存包不符')
    group_count=len(m['groups'])
    require(board['state']=='complete' and board['reason']=='all_groups_pwm_off' and board['durable'] is True and
            board['trace_available'] is True and board['completed_groups']==group_count and board['drop_count']==0,
            '批次未完整完成，先保留故障日志，禁止补齐排名')
    frames=read_numeric(folder/'frames.csv',FRAME_COLUMNS);power=read_numeric(folder/'power.csv',POWER_COLUMNS,True);events=read_numeric(folder/'events.csv',EVENT_COLUMNS)
    require(np.all(np.isfinite(power[:,[0,1,2,5,*range(6,21)]])),'必需电气通道缺失；外部电源只允许单节电池列为空')
    require(len(frames)==m['count']==board['frames'] and np.array_equal(frames[:,0],np.arange(len(frames))) and np.all(np.diff(frames[:,1])>0),'PWM索引/时间不连续')
    wave=np.frombuffer((root/'wave.u16le').read_bytes(),dtype='<u2').reshape(-1,5)
    require(np.array_equal(wave,frames[:,2:]),'实际成功写入PWM与冻结波形不符')
    require(len(power)==board['power_rows'] and len(events)==board['event_rows'] and np.all(np.diff(power[:,0])>0),'电气/事件日志不完整')
    records=board['group_records'];require(len(records)==group_count,'组数不符')
    for i,(row,g) in enumerate(zip(records,m['groups'])):
        require(row[:4]==[i+1,g['condition'],g['offset'],g['count']] and row[6]==g['count'] and row[7:]==[g[k] for k in ('begin_us','end_us','period_us','activation_us')],'组描述/帧数失配')
        f=frames[g['offset']:g['offset']+g['count']];relative=f[:,1]-f[0,1];expected=np.arange(len(f))*m['dt_ms']*1000
        require(row[4]==f[0,1] and row[5]>=f[-1,1] and row[5]-f[-1,1]<=200000 and
                np.all(relative>=expected) and np.all(relative<expected+2*m['dt_ms']*1000),'PWM写入时间/停止确认不符')
        if i:require(row[4]-records[i-1][5]>=10000000,'组间未确认停PWM满10秒')
        ge=events[events[:,2]==i+1]
        require(sum(ge[:,1]==2)==1 and sum(ge[:,1]==7)==1 and sum(ge[:,1]==3)==1 and sum(ge[:,1]==5)==1,'启动/停止/有效窗口事件缺失')
        if g['period_us']:require(np.array_equal(ge[ge[:,1]==4,3],np.arange(6)),'5周期边界事件不完整')
        if g['activation_us']:require(sum(ge[:,1]==6)==1,'顺桨激活事件缺失')
    return board,frames,power,events

def analyze_batch(root,force,fmt_path,anchors=None):
    root=Path(root);m,r=bundle(root);fmt=read(fmt_path)
    require(fmt.get('verified') is True,'先核对真实CSV的单位、三轴方向、量程和时间列；模板值不能直接使用')
    board,frames,power,events=validate_board(root,m)
    ts,body,detected=parse_force(force,fmt,None);ts=np.asarray(ts);body=np.array(body);marks=np.asarray(board['marker_us'])/1e6
    expected_markers=len(m['groups'])+2
    require(len(marks)==expected_markers and np.all(np.diff(marks)>0),f'板端{expected_markers}个同步沿不完整')
    quality=fmt['quality'];sync=fmt['sync'];matched=False
    if sync['mode']=='markers':
        if anchors:
            with Path(anchors).open(encoding='utf-8-sig',newline='') as f:ar=list(csv.DictReader(f))
            ids=[int(x['marker_id']) for x in ar];source=[float(x['force_clock_s']) for x in ar]
            require(ids==sorted(set(ids)) and ids[0]>=0 and ids[-1]<expected_markers and all(x['source'].strip() for x in ar),'同步旁证ID/来源无效')
        else:
            require(len(detected)==expected_markers,f'力时钟同步沿不是{expected_markers}个；不能猜测缺失沿的位置')
            ids=list(range(expected_markers));source=detected
        clock=fit_clock(marks[ids],source,quality);matched=True
    else:
        anchor=sync.get('anchor_group',2)
        require(isinstance(anchor,int) and 1<=anchor<=len(m['groups']),'粗对齐组号无效；第2组是首次拍动')
        require(sync['mode']=='coarse' and isinstance(sync.get('anchor_start_force_s'),(int,float)) and
                isinstance(sync.get('uncertainty_s'),(int,float)) and 0<sync['uncertainty_s']<=2,'粗对齐须填实际观察的第一组启动时刻及误差，不按电脑壁钟猜')
        clock=dict(scale=1.,offset_s=board['group_records'][anchor-1][4]/1e6-sync['anchor_start_force_s'],verified=False,
                   uncertainty_s=sync['uncertainty_s'],ppm=None,max_residual_s=None,
                   note='单点粗对齐；误差仅为输入估计，未测全程漂移。整批标签/均值为暂定，不能分析拍内相位或正负冲量。')
    t=ts*clock['scale']+clock['offset_s'];out=[];cycles=[];phase=[]
    for g,row in zip(m['groups'],board['group_records']):
        idx=g['index'];f=frames[g['offset']:g['offset']+g['count']];nom=np.arange(len(f))*m['dt_ms']/1000
        actual=f[:,1]/1e6;start,stop=row[4]/1e6,row[5]/1e6
        # Sub-frame boundaries are interpolated command times, never measured mechanical phase.
        a,z=np.interp([g['timing']['effective_start_s'],g['timing']['effective_end_s']],nom,actual)
        pre=(start-3,start-1);post=(stop+3,stop+5);issues=[]
        lag_ms=(f[:,1]-f[0,1])/1000-np.arange(len(f))*m['dt_ms']
        overdue=int(np.count_nonzero(lag_ms>=m['dt_ms']))
        if overdue:issues.append('pwm_frame_interval_overrun')
        if matched:require(clock['anchor_range'][0]<=pre[0] and post[1]<=clock['anchor_range'][1],'有效/零点窗口落在同步范围外')
        lo=max(0,np.searchsorted(t,pre[0])-1);hi=min(len(t),np.searchsorted(t,post[1])+1)
        local_t=t[lo:hi];local=body[:,lo:hi]
        require(len(local_t)>3 and local_t[0]<=pre[0] and local_t[-1]>=post[1],'缺少该组前后原始力记录')
        gap=float(max(np.diff(local_t)))
        if gap>min(quality['max_gap_s'],1/(quality['points_per_cycle']*g['frequency_hz'])):issues.append('force_sampling_insufficient')
        if not matched:issues.append('coarse_time_alignment')
        result=dict(group=idx+1,condition=g['condition_id'],category=g['category'],label=g['label'],role=g['role'],frequency_hz=g['frequency_hz'],
                    start_s=start,window_start_s=float(a),window_end_s=float(z),stop_s=stop,command_phase_only=True,
                    Jpos_mNs=None,Jneg_mNs=None,recoil_pct=None,max_gap_s=gap,note=g['note'],
                    pwm_max_lag_ms=float(lag_ms.max()),pwm_overdue_frames=overdue)
        corrected=[]
        for j,key in enumerate(('Fx','Fy','Fz')):
            y=local[j];zero0=mean(local_t,y,*pre);zero1=mean(local_t,y,*post);drift=zero1-zero0
            baseline=zero0+drift*(local_t-sum(pre)/2)/(sum(post)/2-sum(pre)/2);v=y-baseline;corrected.append(v)
            sd=max(float(np.std(cut(local_t,y,*pre)[1])),float(np.std(cut(local_t,y,*post)[1])))
            if abs(drift)>quality['max_zero_drift_mN'] or sd>quality['max_zero_sd_mN']:issues.append(key+'_rest_not_quiet')
            result[key+'_mN']=mean(local_t,v,a,z);result[key+'_zero_drift_mN']=drift
            result[key+'_raw_mN']=mean(local_t,y,a,z)
        period=g['timing']['superperiod_s'];count=g['timing']['cycles']
        if count:
            boundaries=np.interp(g['timing']['effective_start_s']+np.arange(count+1)*period,nom,actual)
            vals=[]
            for i,(aa,zz) in enumerate(zip(boundaries,boundaries[1:])):
                means=[mean(local_t,v,aa,zz) for v in corrected];vals.append(means[0])
                cycles.append([idx+1,g['condition_id'],i+1,aa,zz,*means,'command_period' if matched else 'provisional_time'])
            delta=float(np.mean(vals[-2:])-np.mean(vals[:2]));result['late_minus_early_mN']=delta
            if abs(delta)>max(quality['stationarity_absolute_mN'],quality['stationarity_relative']*abs(result['Fx_mN'])):issues.append('five_cycle_drift')
            if matched and not overdue and 'force_sampling_insufficient' not in issues:
                pos,neg=integrate(*cut(local_t,corrected[0],a,z));result.update(Jpos_mNs=pos/count,Jneg_mNs=neg/count,recoil_pct=(-100*neg/pos if pos>1e-9 else None))
                grid=np.linspace(0,1,101);waves=np.array([np.interp(aa+grid*(zz-aa),local_t,corrected[0]) for aa,zz in zip(boundaries,boundaries[1:])])
                phase.extend([idx+1,g['condition_id'],float(x),float(y),float(sd)] for x,y,sd in zip(grid,waves.mean(0),waves.std(0)))
        psel=power[(power[:,0]/1e6>=a)&(power[:,0]/1e6<=z)]
        require(len(psel)>=2,'缺电气记录')
        valid=psel[:,5].astype(int)
        if np.any((valid&125)!=125):issues.append('power_samples_invalid')
        bus=psel[:,[7,10,13,16,19]];pack=psel[:,2]
        result.update(pack_mean_v=float(pack.mean()),pack_min_v=float(pack.min()),pack_max_v=float(pack.max()),
                      bus_min_v=float(bus.min()),bus_max_v=float(bus.max()))
        if pack.min()<r['supply']['lo_v'] or pack.max()>r['supply']['hi_v'] or bus.min()<r['supply']['lo_v'] or bus.max()>r['supply']['hi_v']:issues.append('voltage_outside_window')
        if max(np.diff(psel[:,0]))>200000:issues.append('power_log_gap')
        result['issues']=sorted(set(issues));result['qualified']=not issues;out.append(result)
    folder=output_dir(root/'analysis')
    raw=folder/'source';raw.mkdir();shutil.copy2(force,raw/'manufacturer.csv');shutil.copy2(fmt_path,raw/'format.json')
    if anchors:shutil.copy2(anchors,raw/'anchors.csv')
    receipt=dict(mode=m['mode'],run_id=m['run_id'],fin_id=r['setup']['fin_id'],
                 wrist_state=r['setup']['wrist_state'],force_sha256=filehash(force),format_sha256=filehash(fmt_path),
                 anchors_sha256=filehash(anchors) if anchors else None,clock=clock,rows=out,
                 interpretation='静水固定体的支座反力；5周期快筛；未测机械相位；三轴力不能直接提供真实yaw力矩。',
                 firmware_manifest_sha256=filehash(root/'manifest.json'),analysis_source_sha256=filehash(Path(__file__)))
    save(folder/'results.json',receipt)
    columns=['group','condition','role','category','label','frequency_hz','Fx_mN','Fy_mN','Fz_mN','Jpos_mNs','Jneg_mNs','recoil_pct',
             'pack_mean_v','pack_min_v','bus_min_v','bus_max_v','pwm_max_lag_ms','pwm_overdue_frames','qualified','issues']
    csv_write(folder/'results.csv',columns,([json.dumps(x[k],ensure_ascii=False) if k=='issues' else x[k] for k in columns] for x in out))
    csv_write(folder/'cycles.csv',['group','condition','cycle','start_s','end_s','Fx_mN','Fy_mN','Fz_mN','phase_source'],cycles)
    csv_write(folder/'phase_average.csv',['group','condition','command_phase','Fx_mean_mN','Fx_sd_mN'],phase)
    reference_fz=[x['Fz_mN'] for x in out if x['condition']=='C001' and x['role']=='参考复测' and x['qualified']]
    reference_fz_median=float(np.median(reference_fz)) if reference_fz else None
    vertical_rows=[]
    for row in out:
        if row['role']!='垂向辅助筛选':continue
        delta=row['Fz_mN']-reference_fz_median if reference_fz_median is not None else None
        vertical_rows.append(dict(group=row['group'],condition=row['condition'],label=row['label'],
            Fz_body_mN=row['Fz_mN'],Fz_raw_mN=row['Fz_raw_mN'],Fz_zero_drift_mN=row['Fz_zero_drift_mN'],
            delta_from_reference_median_mN=delta,qualified=row['qualified'],issues=row['issues']))
    vertical_summary=dict(screening_only=True,fx_ranking_included=False,
        Fz_definition='按format.json中的body_from_sensor和reaction_sign变换后的机器人+Z轴支座反力',
        world_down_direction='需结合传感器轴向、reaction_sign及倒置安装姿态实测校准',
        reference_condition='C001',reference_Fz_median_mN=reference_fz_median,rows=vertical_rows)
    save(folder/'vertical_auxiliary.json',vertical_summary)
    csv_write(folder/'vertical_auxiliary.csv',
        ['group','condition','label','Fz_body_mN','Fz_raw_mN','Fz_zero_drift_mN',
         'delta_from_reference_median_mN','qualified','issues'],
        ([x[k] if k!='issues' else json.dumps(x[k],ensure_ascii=False) for k in
          ('group','condition','label','Fz_body_mN','Fz_raw_mN','Fz_zero_drift_mN',
           'delta_from_reference_median_mN','qualified','issues')] for x in vertical_rows))
    ordered=sorted([x for x in out if x['qualified'] and x['condition']!='Z000' and
                    x['role'] not in ('参考复测','垂向辅助筛选')],key=lambda x:x['Fx_mN'],reverse=True)
    save(folder/'ranking.json',dict(scope=f"同一{receipt['fin_id']}静水/电压窗，只有质量检查合格组",ranking=ordered,
                                   provisional=sorted([x for x in out if not x['qualified']],key=lambda x:x['Fx_mN'],reverse=True)))
    # A command/force training table retains the original force clock and raw channels.
    training=[]
    for g,row in zip(m['groups'],board['group_records']):
        f=frames[g['offset']:g['offset']+g['count']];mask=(t>=row[4]/1e6)&(t<=row[5]/1e6)
        tt=t[mask];ix=np.clip(np.searchsorted(f[:,1]/1e6,tt,side='right')-1,0,len(f)-1)
        training.extend((g['index']+1,g['condition_id'],float(src),float(bt),*y,*f[i,2:],int(out[g['index']]['qualified']))
                        for src,bt,y,i in zip(ts[mask],tt,body[:,mask].T,ix))
    csv_write(folder/'aligned_samples.csv',['group','condition','force_clock_s','board_clock_s','Fx_raw_mN','Fy_raw_mN','Fz_raw_mN',
              *[f's{i}_command_us' for i in range(5)],'group_quality_pass'],training)
    receipt['vertical_auxiliary_summary']=vertical_summary
    report(folder/'report.html',receipt,phase)
    return dict(report=str(folder/'report.html'),groups=len(out),qualified=len(ordered),synchronization=clock,
                measured_data=m['mode']=='real')

def report(path,result,phase):
    # Inline SVGs and self-contained selectors; no CDN, no network, no plotting dependencies.
    payload=json.dumps(dict(result=result,phase=phase),ensure_ascii=False,allow_nan=False).replace('<','\\u003c')
    page='''<!doctype html><html lang="zh"><meta charset="utf-8"><title>步态快筛</title>
<style>body{font:15px system-ui,"Microsoft YaHei";margin:32px;background:#f5f7fa;color:#1c2936}section{background:white;padding:20px;margin:18px 0;border-radius:10px}svg{width:100%;height:290px}table{border-collapse:collapse;width:100%;font-size:13px}td,th{border-bottom:1px solid #ddd;padding:7px;text-align:left}select{font:inherit;padding:6px}.bad{color:#a24722}h1{font-size:25px}p{max-width:1100px;line-height:1.6}</style>
<h1 id="heading"></h1><p id="scope"></p><section><h2>各组平均前向力</h2><p>横轴为实际执行组号；蓝点通过质量检查，橙点需复核。参考复测和辅助垂向组保留在时间轴上，辅助垂向组不参与Fx主排名。</p><svg id="all" viewBox="0 0 1000 290"></svg></section>
<section><h2>指令周期平均力</h2><select id="choose"></select><p id="note"></p><svg id="wave" viewBox="0 0 1000 290"></svg></section>
 <section><h2>垂向辅助筛选</h2><p>Fz为经轴向变换和reaction_sign校正后的机器人+Z轴支座反力。只有核实传感器轴向与倒置安装方向后，才可判定世界向下方向。该筛选仅作探索，不进入Fx排名。</p><table><thead><tr><th>组/条件</th><th>动作</th><th>Fz mN</th><th>相对参考中位 mN</th><th>质量</th></tr></thead><tbody id="vertical"></tbody></table></section>
<section><h2>全部结果</h2><p>Fx单位mN；按平均Fx降序显示。五拍为连续技术重复，不能作为五次独立试验。</p><table><thead><tr><th>组/条件</th><th>动作</th><th>Hz</th><th>Fx</th><th>Fy</th><th>Fz</th><th>电压</th><th>质量</th></tr></thead><tbody id="rows"></tbody></table></section>
<script>const D=PAYLOAD, rows=D.result.rows; const E=s=>document.getElementById(s), esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
E('heading').textContent=D.result.fin_id+' · 四档步态快筛 / '+rows.length+'组';
E('scope').textContent=(D.result.mode==='synthetic'?'【合成联调数据，不是实测】 ':'')+D.result.interpretation+(D.result.clock.verified?' 已用全程同步沿校正时差和漂移。':' 粗对齐：均值和条件标签仅为暂定；没有拍内冲量结果。');
function plot(id,pts,line){if(!pts.length){E(id).innerHTML='<text x="60" y="120">未具备精确同步，不生成拍内相位曲线</text>';return}let xs=pts.map(p=>p[0]),ys=pts.map(p=>p[1]),xl=Math.min(...xs),xh=Math.max(...xs),yl=Math.min(0,...ys),yh=Math.max(0,...ys);if(yh===yl)yh=yl+1;let X=x=>65+(x-xl)/(xh-xl||1)*900,Y=y=>245-(y-yl)/(yh-yl)*215;let str=`<path d="M65 25V245H965" fill="none" stroke="#82919f"/><path d="M65 ${Y(0)}H965" stroke="#ccd4df"/><text x="5" y="28">${yh.toFixed(2)}</text><text x="5" y="245">${yl.toFixed(2)}</text><text x="65" y="275">${xl}</text><text x="925" y="275">${xh}</text>`;if(line)str+=`<polyline fill="none" stroke="#2179a6" stroke-width="2" points="${pts.map(p=>`${X(p[0])},${Y(p[1])}`).join(' ')}"/>`;else str+=pts.map(p=>`<circle cx="${X(p[0])}" cy="${Y(p[1])}" r="4" fill="${p[2]?'#2179a6':'#c77b44'}"><title>${esc(p[3])}</title></circle>`).join('');E(id).innerHTML=str;}
plot('all',rows.map(r=>[r.group,r.Fx_mN,r.qualified,r.condition+' '+r.label]),false);
E('choose').innerHTML=rows.map(r=>`<option value="${r.group}">${esc(r.group+' '+r.condition+' '+r.label)}</option>`).join('');function wave(){let id=Number(E('choose').value),r=rows.find(r=>r.group===id);E('note').textContent=r.note+' 质量：'+(r.issues.join(', ')||'通过');plot('wave',D.phase.filter(x=>x[0]===id).map(x=>[x[2],x[3]]),true)}E('choose').onchange=wave;wave();
 E('vertical').innerHTML=rows.filter(r=>r.role==='垂向辅助筛选').map(r=>{let delta=D.result.vertical_auxiliary_summary.reference_Fz_median_mN===null?null:r.Fz_mN-D.result.vertical_auxiliary_summary.reference_Fz_median_mN;return `<tr><td>${r.group}/${esc(r.condition)}</td><td>${esc(r.label)}</td><td>${r.Fz_mN.toFixed(3)}</td><td>${delta===null?'':delta.toFixed(3)}</td><td class="${r.qualified?'':'bad'}">${esc(r.issues.join(', ')||'通过')}</td></tr>`}).join('')||'<tr><td colspan="5">无辅助垂向条件</td></tr>';
 E('rows').innerHTML=[...rows].sort((a,b)=>b.Fx_mN-a.Fx_mN).map(r=>`<tr><td>${r.group}/${esc(r.condition)}</td><td>${esc(r.label)}</td><td>${r.frequency_hz}</td><td>${r.Fx_mN.toFixed(3)}</td><td>${r.Fy_mN.toFixed(3)}</td><td>${r.Fz_mN.toFixed(3)}</td><td>${r.pack_mean_v.toFixed(3)} V</td><td class="${r.qualified?'':'bad'}">${esc(r.issues.join(', ')||'通过')}</td></tr>`).join('');</script></html>'''
    Path(path).write_text(page.replace('PAYLOAD',payload),encoding='utf-8')
