"""Import native records; all integration uses actual timestamps in seconds and mN."""
import bisect
import codecs
import csv
import math
import statistics as st
from campaign import inside, require


def signed_area(t, y):
    pos=neg=0.
    for a,b,x,z in zip(t,t[1:],y,y[1:]):
        dt=b-a
        if x*z<0:
            fraction=abs(x)/(abs(x)+abs(z))
            parts=(dt*fraction*x/2,dt*(1-fraction)*z/2)
        else:
            parts=(dt*(x+z)/2,)
        for v in parts:
            if v>=0: pos+=v
            else: neg+=v
    return pos,neg


def interp(t,y,x):
    require(t[0]<=x<=t[-1],"数据未覆盖所需时段")
    j=min(bisect.bisect_right(t,x),len(t)-1)
    return y[j-1]+(y[j]-y[j-1])*(x-t[j-1])/(t[j]-t[j-1])


def window(t,y,a,b):
    require(a<b,"窗口逆序")
    i=bisect.bisect_right(t,a);j=bisect.bisect_left(t,b)
    return [a,*t[i:j],b],[interp(t,y,a),*y[i:j],interp(t,y,b)]


def mean_time(t,y,a,b):
    tx,v=window(t,y,a,b)
    return sum((r-l)*(x+z)/2 for l,r,x,z in zip(tx,tx[1:],v,v[1:]))/(b-a)


def match_clock(board,source,q):
    require(len(board)==len(source)==3 and all(math.isfinite(x) for x in (*board,*source)),"必须有三个实际同步沿")
    require(board[0]<board[1]<board[2] and source[0]<source[1]<source[2],"同步沿乱序")
    bm,sm=st.mean(board),st.mean(source)
    slope=sum((x-sm)*(y-bm) for x,y in zip(source,board))/sum((x-sm)**2 for x in source)
    offset=bm-slope*sm
    residual=max(abs(a-(slope*b+offset)) for a,b in zip(board,source))
    require(abs(slope-1)*1e6<=q["clock_ppm"] and residual<=q["sync_error_s"],"双时钟漂移或同步残差超限")
    return slope,offset,residual


def axis_mapping(fmt):
    unit={"N":1000.,"mN":1.}[fmt["unit"]]
    scale={"s":1.,"ms":.001,"us":1e-6}[fmt["time_unit"]]
    axes=fmt["axes"];rot=fmt["body_from_sensor"];sign=fmt["reaction_sign"]
    require(len(axes)==len(set(axes))==3 and len(rot)==3 and all(len(r)==3 for r in rot) and sign in (-1,1),"三轴映射未定义")
    for i in range(3):
        for j in range(3):
            require(abs(sum(x*z for x,z in zip(rot[i],rot[j]))-(i==j))<1e-4,"旋转矩阵非正交")
    det=sum(rot[0][j]*(rot[1][(j+1)%3]*rot[2][(j+2)%3]-rot[1][(j+2)%3]*rot[2][(j+1)%3]) for j in range(3))
    require(det>.999,"使用右手旋转，支座反力符号用 reaction_sign 单列")
    lim=fmt["clip_abs_native"];require(len(lim)==3 and all(inside(x,1e-12,1e12) for x in lim),"未填原始量程")
    codecs.lookup(fmt["encoding"])
    require(isinstance(fmt["time"],str) and fmt["time"] and all(isinstance(k,str) and k for k in axes) and
            fmt["time"] not in axes and isinstance(fmt["delimiter"],str) and len(fmt["delimiter"])==1,"厂家表头或分隔符无效")
    if fmt.get("marker"):
        require(fmt["marker"] not in [fmt["time"],*axes] and inside(fmt["threshold"],-1e12,1e12),"同步通道或阈值无效")
    return unit,scale,axes,rot,sign,lim


def parse_force(path,fmt,sidecar):
    unit,scale,axes,rot,sign,lim=axis_mapping(fmt)
    t=[];body=[[],[],[]];edges=[];last=None
    with open(path,encoding=fmt["encoding"],newline="") as s:
        for _ in range(fmt.get("skip_lines",0)):next(s)
        r=csv.DictReader(s,delimiter=fmt["delimiter"])
        cols=[fmt["time"],*axes]+([fmt["marker"]] if fmt.get("marker") and not sidecar else [])
        require(r.fieldnames and len(set(r.fieldnames))==len(r.fieldnames) and len(set(cols))==len(cols) and set(cols)<=set(r.fieldnames),"厂家CSV列不符或重复")
        for row in r:
            x=float(row[fmt["time"]])*scale;v=[float(row[k]) for k in axes]
            require(math.isfinite(x) and (not t or x>t[-1]),"力时钟无效、重复或回拨")
            require(all(math.isfinite(a) and abs(a)<b for a,b in zip(v,lim)),"力值缺失或到量程边界")
            t.append(x)
            for target,rr in zip(body,rot):target.append(sign*unit*sum(a*b for a,b in zip(v,rr)))
            if not sidecar and fmt.get("marker"):
                level=float(row[fmt["marker"]]);require(math.isfinite(level),"同步通道缺样")
                high=level>=fmt["threshold"]
                if high and last is False:edges.append(x)
                last=high
    if sidecar:
        with open(sidecar,encoding="utf-8-sig",newline="") as f:
            anchor=list(csv.DictReader(f))
        require([r["edge"] for r in anchor]==["1","2","3"] and all(r["source"].strip() for r in anchor),
                "同步旁证须标明 1/2/3 实测沿及其来源")
        edges=[float(r["force_clock_s"]) for r in anchor]
    require(len(t)>=4,"缺少测力数据")
    return t,body,edges


def close_config(a,b):
    if isinstance(a,dict):
        return isinstance(b,dict) and a.keys()==b.keys() and all(close_config(v,b[k]) for k,v in a.items())
    if isinstance(a,list):
        return isinstance(b,list) and len(a)==len(b) and all(close_config(x,y) for x,y in zip(a,b))
    if type(a) in (int,float):
        return type(b) in (int,float) and math.isclose(a,b,abs_tol=1e-5,rel_tol=2e-6)
    return type(a)==type(b) and a==b


def analyze(board,packet,release,force,sidecar=None,phase=None,episode=None):
    q=release["quality"];fmt=release["csv"];vpol=release["voltage"]
    if release["mode"]=="real":
        require(bool(phase)==(release["phase_policy"]=="observed"),"不能在同一实物批次混用实测相位窗和指令周期窗")
    require(board["protocol"]=="fin_bench_offline_v1" and board["state"]=="complete" and board["durable"] is True and
            board["reason"]=="local_stop_confirmed","缺少持久化本地停止回执")
    for k in ("device_id","group_id","charge_id","recipe_sha256","dwell_s","delay_s"):
        require(board[k]==packet[k],k+" 回执不匹配")
    require(board["trial_boot"]==packet["boot_id"] and board["session"]>0 and close_config(board["config"],packet["config"]),"板端会话或实际参数不符")
    armed,start,ack,stop=[board[k]/1000 for k in ("armed_ms","start_ms","start_ack_ms","stop_ack_ms")]
    hz=episode['max_hz'] if episode else board["config"]["frequency_hz"]
    require(0<=armed<start<=ack<stop and abs(start-armed-packet["delay_s"])<.4 and
            abs(stop-ack-packet["dwell_s"])<.25,"启停窗不符")
    vpre,vmin,vmean,vend,vpost=[board[k] for k in ("pre_v","load_min_v","load_mean_v","load_end_v","post_v")]
    require(all(inside(x,0.001,12) for x in (vpre,vmin,vmean,vend,vpost)) and
            vpol["rest_lo_v"]<=vpre<=vpol["rest_hi_v"] and vmin<=vmean+.0001 and vmin<=vend+.0001 and
            vmin>=vpol["load_lo_v"] and vpre-vmin<=vpol["max_sag_v"] and board["load_samples"]>=packet["dwell_s"],"电压记录不足或起点/带载压降超窗")
    for key in ("pre_cell_v","load_min_cell_v","post_cell_v"):
        cells=board[key]
        require(len(cells)==2 and all(inside(x,3.600001,4.5) for x in cells),"单节电压缺失或失格")
        if key!="load_min_cell_v":
            require(abs(cells[0]-cells[1])<=vpol["max_imbalance_v"] and abs(sum(cells)-(vpre if key=="pre_cell_v" else vpost))<.05,"整包/单节电压不一致")
    trace=board["pack_trace"]
    require(len(trace)==packet["dwell_s"] and all(len(r)==4 and r[0]==i and r[1]>=1 and
            inside(r[2],vmin-.002,vpre+1) and inside(r[3],r[2]-.002,vpre+1) for i,r in enumerate(trace)),"带载电压时序缺失")
    bus=board["bus_mean_v"];busmin=board["bus_min_v"];used=board["config"]["channel"]
    require(len(bus)==len(busmin)==5 and len(set(used))==4 and all(inside(x,0,4) and type(x)==int for x in used) and
            all(inside(x,.01,20) and inside(y,.01,x+.001) for x,y in zip(bus,busmin)),"舵机母线记录不全")
    t,body,edges=parse_force(force,fmt,sidecar)
    marks=[m/1e6 for m in board["marker_us"]]
    require(len(marks)==3 and marks[0]<marks[1]<start and marks[2]>stop+5,"板端灯标不完整")
    tag=int(packet["charge_id"][-2:],16);due=armed+packet["delay_s"]
    schedule=(due-16+.2*(tag>>4),due-10+.2*(tag&15),stop+7)
    require(all(-.001<=m-s<=.405 for m,s in zip(marks,schedule)),"灯标与本次充电票型不符")
    sl,off,err=match_clock(marks,edges,q); t=[x*sl+off for x in t]
    # The wet zeros are inside the optical anchors, never extrapolated in time.
    pre=(start-3,start-1);post=(stop+3,stop+5)
    require(marks[0]<=pre[0] and post[1]<=marks[2],"时钟同步不包围零点")
    require(t[0]<=pre[0] and t[-1]>=post[1],"力记录不包围零点")
    # Test the actual bracketing samples, including intervals crossing an endpoint.
    lo=max(0,bisect.bisect_right(t,pre[0])-1);hi=min(len(t)-1,bisect.bisect_left(t,post[1]))
    dt=max(t[i+1]-t[i] for i in range(lo,hi))
    require(dt<=min(q["max_gap_s"],1/(q["points_per_cycle"]*hz)),"实际采样有缺口或每拍点数不足")
    a=start+(math.ceil((ack-start+1)*hz-1e-10)+5)/hz;b=a+20/hz
    count=20;period=1/hz
    if episode:
        require(phase is None and release['phase_policy']=='command_period','回放按封存轨迹时间窗分析，机械相位反馈须另外归档')
        # Replay time origin comes from the successful first PWM frame.
        a,b=[episode['origin_s']+x for x in episode['window_s']]
        count=episode['cycles'];period=episode['superperiod_s']
    phase_rows=[]
    if phase:
        with open(phase,encoding="utf-8-sig",newline="") as f:
            rr=list(csv.DictReader(f))
        require(rr and all(r["source"].strip() for r in rr),"需要实测动作来源")
        pts=[[float(r[k])*sl+off for k in ("stroke_start_s","recovery_start_s","next_stroke_s")] for r in rr]
        require(all(x<y<z for x,y,z in pts) and all(abs(l[2]-r[0])<.0001 for l,r in zip(pts,pts[1:])),"实测相位边界不连续")
        phase_rows=[row for row in pts if row[0]>=ack+1 and row[2]<=stop][5:25]
        require(len(phase_rows)==20,"实测完整周期不足20拍")
        a,b=phase_rows[0][0],phase_rows[-1][-1]
    require(a>=ack+1 and b<=stop,"稳定段不足20个整周期")
    means=[];all_drift=[];cycle=[];phase_j=None;zeros=[];block_means=[]
    for axis,force_series in enumerate(body):
        z0=mean_time(t,force_series,*pre);z1=mean_time(t,force_series,*post)
        drift=z1-z0;all_drift.append(drift)
        require(abs(drift)<=q["max_zero_drift_mN"],"前后湿态停鳍零漂超限")
        for win in (pre,post):
            vals=window(t,force_series,*win)[1]
            require(st.pstdev(vals)<=q["max_zero_sd_mN"],"停鳍段振荡或残流过大")
        zt0=sum(pre)/2;zt1=sum(post)/2
        zeros.append(dict(pre_mean_mN=z0,post_mean_mN=z1,pre_mid_s=zt0,post_mid_s=zt1))
        corrected=[v-z0-drift*(x-zt0)/(zt1-zt0) for x,v in zip(t,force_series)]
        tx,fy=window(t,corrected,a,b);pos,neg=signed_area(tx,fy);means.append((pos+neg)/(b-a))
        block_means.append([mean_time(t,corrected,a+(b-a)*i/4,a+(b-a)*(i+1)/4) for i in range(4)])
        if axis==0:
            jp,jn=(pos/count,neg/count) if count else (None,None)
            pairs=[(x,z) for x,y,z in phase_rows] if phase_rows else [(a+i*period,a+(i+1)*period) for i in range(count or 0)]
            cycle=[st.mean(interp(t,corrected,x+(z-x)*i/50) for x,z in pairs) for i in range(51)] if pairs else []
            if phase_rows:
                phase_j=[sum(sum(signed_area(*window(t,corrected,row[i],row[i+1]))) for row in phase_rows)/20 for i in (0,1)]
    return {"Fx_mN":means[0],"Fy_mN":means[1],"Fz_mN":means[2],"Jpos_mNs":jp,"Jneg_mNs":jn,
            "recoil_pct":-100*jn/jp if jp is not None and jp>1e-9 else None,"phase_source":"observed" if phase_rows else "command_period",
            "stroke_J_mNs":phase_j[0] if phase_j else None,"recovery_J_mNs":phase_j[1] if phase_j else None,
            "pre_v":vpre,"load_min_v":vmin,"load_mean_v":vmean,"load_sag_v":vpre-vmin,"post_v":vpost,
            "bus_min_v":min(busmin[ch] for ch in used),"bus_mean_v":st.mean(bus[ch] for ch in used),
            "voltage_comparable":vpol["compare_load_lo_v"]<=vmean<=vpol["compare_load_hi_v"] and
                all(vpol["compare_bus_lo_v"]<=bus[ch]<=vpol["compare_bus_hi_v"] for ch in used),
            "zero_drift_mN":all_drift,"sync_residual_s":err,"max_sample_gap_s":dt,"cycle":cycle,
            "clock":{"scale":sl,"offset_s":off},"zeros":zeros,"window_board_s":[a,b],
            "analysis_kind":episode['analysis'] if episode else 'periodic','superperiod_s':period,
            "block_means_mN":block_means}
