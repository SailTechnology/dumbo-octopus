import csv
import json
import math
import re
import shutil
import sqlite3
import urllib.request
from datetime import datetime,timezone
from pathlib import Path
from campaign import (digest,filehash,fixed_config,inside,next_trial,open_campaign,pwm_config,
                      read,require,save,stamp,utc,uuid)
from measure import analyze,axis_mapping


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self,*args):
        return None


class Shore:
    def __init__(self,url):
        from urllib.parse import urlsplit
        u=urlsplit(url)
        require(u.scheme in ("http","https") and u.hostname and not u.username and not u.password and
                not u.query and not u.fragment and u.path in ("","/"),"须给板卡根地址")
        self.url=url.rstrip("/")
        self.opener=urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect())

    def request(self,path,packet=None):
        data=None if packet is None else json.dumps(packet,allow_nan=False,separators=(",",":")).encode()
        req=urllib.request.Request(self.url+path,data=data,headers={"Content-Type":"application/json","Cache-Control":"no-cache"})
        with self.opener.open(req,timeout=4) as res:
            return json.loads(res.read(65536))


def needed_release(r,plan,trial,base,root=None):
    require(r.get("mode")==plan["mode"] and r["device_id"] and r["approved"] is True,"放行单缺失/未批准/演示与实物混用")
    require(r["design"]==plan["design"] and r["fixed_config_sha256"]==digest(fixed_config(base)),"板上安装参数与放行单不符")
    fin,gait=trial["fin"],trial["gait"]
    require(r["fins"][fin]["cad_sha256"]==plan["fins"][fin] and gait in r["fins"][fin]["allowed_gaits"],"当前鳍或精确步态未经湿态许可")
    cal=r["calibration"]
    replay=plan.get('execution')=='pwm_table_v1'
    if not replay:require(all(inside(cal[k],.01,2000) for k in ("a_full_us","b_full_us")),"缺少实测PWM映射")
    v=r["voltage"]
    require(7.2<=v["load_lo_v"]<=v["rest_lo_v"]<v["rest_hi_v"]<=9 and
            v["load_lo_v"]<=v["compare_load_lo_v"]<v["compare_load_hi_v"]<=v["rest_hi_v"] and
            0<v["compare_bus_lo_v"]<v["compare_bus_hi_v"]<=20 and
            inside(v["max_sag_v"],.001,2) and inside(v["max_imbalance_v"],.001,.5),"电压放行窗不完整")
    require(inside(r["rest_s"],0,86400) and inside(r["max_age_s"],r["rest_s"],172800),"充后静置/有效时长无效")
    q=r["quality"]
    for k in ("clock_ppm","sync_error_s","max_gap_s","points_per_cycle","max_zero_drift_mN","max_zero_sd_mN","resolution_mN"):
        require(inside(q[k],1e-9,1e5),"缺少质量阈值 "+k)
    require(q["points_per_cycle"]>=10 and q["sync_error_s"]<=.1,"不足以分辨动态波形的准入配置")
    if plan["mode"]=="real":
        require(all(r["setup"][k] for k in ("sensor_model","battery_model","wrist_state","fixture")) and
                inside(r["setup"]["immersion_mm"],1,10000) and r["phase_policy"] in ("observed","command_period"),"装配、浸深或相位协议不完整")
        axis_mapping(r["csv"])
        for key in ("wet_envelope","voltage_validation","fixture_force_cal","timing_and_sensor","local_stop_test"):
            item=r["evidence"][key];path=(root/item["path"]).resolve()
            require(path.is_file() and filehash(path)==item["sha256"],"缺少实物证据或哈希不符: "+key)
    if replay:
        from a55_replay import release_config
        return release_config(r,plan,trial,base,root)
    return pwm_config(base,plan["conditions"][gait],cal)


def prepare(root,board_url,rel_path,fin,pack,charged,operator,transport=None,installation=None):
    root=Path(root);p,c=open_campaign(root);r=read(rel_path)
    if p.get('execution')=='pwm_table_v1':
        c.close()
        from a55_replay import prepare as replay_prepare
        return replay_prepare(root,board_url,rel_path,fin,pack,charged,operator,transport,installation)
    require(transport is not None or p["mode"]=="real","演示批次禁止联板")
    api=transport or Shore(board_url)
    status=api.request("/api/fin-bench");m=api.request("/api/motion");ctrl=m["control"]
    require(status["protocol"]=="fin_bench_offline_v1" and status["state"] in ("empty","archived") and status["durable"] is True,"板端未清账或不支持离线试验")
    require(m["protocol"]=="dumbo_motion_v1" and ctrl["protocol"]=="dumbo_control_v1" and
            m["device_id"]==ctrl["device_id"]==status["device_id"]==r["device_id"] and
            m["boot_id"]==status["boot_id"]==ctrl["boot_id"] and m["ready"] and ctrl["ready"] and
            not any((m["active"],m["pwm_enabled"],ctrl["locked_out"],ctrl["pwm_enabled"],ctrl["pending"])),"板端身份或空闲状态不符")
    trial=next_trial(c,fin,r);require(trial is not None,"该鳍已完成或没有取得许可的剩余步态")
    cfg=needed_release(r,p,trial,m["config"],root)
    require(trial["gid"]==digest([p["campaign"],trial["fin"],trial["gait"],trial["rep"]])[:32] and
            trial["dwell"]==max(40,math.ceil(2+26/cfg["frequency_hz"])),"组号、工况或时长与冻结计划不符")
    require(pack in r["pack_ids"] and operator.strip(),"电池编号或充电确认人不匹配")
    charged_dt=stamp(charged);age=(datetime.now(timezone.utc)-charged_dt).total_seconds()
    require(r["rest_s"]<=age<=r["max_age_s"],"充电时间未来、未静置或记录已过期")
    charged=charged_dt.isoformat()
    last=c.execute("SELECT coalesce(closed,prepared) FROM attempts WHERE pack=? ORDER BY prepared DESC LIMIT 1",(pack,)).fetchone()
    require(not last or charged_dt>stamp(last[0]),"该电池没有较上一组更新的充电")
    approved_path=root/"frozen_release.json"
    if approved_path.exists():require(digest(read(approved_path))==digest(r),"比较协议已冻结；换标定或电压窗须新建批次")
    else:save(approved_path,r)
    charge=uuid.uuid4().hex
    pkt={"action":"arm","device_id":r["device_id"],"boot_id":m["boot_id"],"expected_revision":ctrl["revision"],
         "parameter_revision":m["parameter_revision"],"group_id":trial["gid"],"charge_id":charge,
         "delay_s":p["delay_s"],"dwell_s":trial["dwell"],"config":cfg}
    pkt.update({k:r["voltage"][k] for k in ("rest_lo_v","rest_hi_v","load_lo_v","max_sag_v","max_imbalance_v")})
    pkt["recipe_sha256"]=digest(pkt)
    folder=root/"raw"/charge
    with c:
        c.execute("INSERT INTO attempts(charge,gid,pack,charged,operator,prepared,state,release_sha) VALUES (?,?,?,?,?,?,?,?)",
                  (charge,trial["gid"],pack,charged,operator,utc(),"intent",digest(r)))
        folder.mkdir(parents=True)
        save(folder/"packet.json",pkt);save(folder/"control_before.json",m)
        save(folder/"charge.json",{"charge_id":charge,"pack_id":pack,"charged_utc":charged,"operator":operator,"mode":p["mode"]})
    # A committed intent precedes the only potentially energizing POST. Never retry it.
    ack=api.request("/api/fin-bench",pkt)
    require(ack["state"]=="delay" and ack["durable"] is True and all(ack[k]==pkt[k] for k in
            ("charge_id","group_id","device_id","boot_id","recipe_sha256")),"ARM 回执未知；不得重发，回收核对")
    save(folder/"arm_ack.json",ack)
    with c:c.execute("UPDATE attempts SET state='armed' WHERE charge=?",(charge,))
    c.close()
    return charge


def current(c):
    row=c.execute("SELECT * FROM attempts WHERE state IN ('intent','armed','collected')").fetchone()
    require(row is not None,"没有待回收组")
    return row


def collect(root,url,transport=None):
    p,c=open_campaign(root);require(transport is not None or p["mode"]=="real","演示批次禁止联板")
    row=current(c);d=root/"raw"/row["charge"];pkt=read(d/"packet.json")
    api=transport or Shore(url);b=api.request("/api/fin-bench")
    def same(b):
        return (b["protocol"]=="fin_bench_offline_v1" and b["durable"] is True and
                all(b[k]==pkt[k] for k in ("charge_id","group_id","recipe_sha256","device_id")) and b["trial_boot"]==pkt["boot_id"])
    require(same(b),"组号/设备/原启动身份不符，保留原账，不自动重发")
    term=d/"board.json"
    if not term.exists():
        require(b["state"] in ("complete","failed"),"板端尚无持久化终态；重新连接只能回读")
        save(term,b)
    else:
        old=read(term);require(same(old) and old["state"] in ("complete","failed"),"本地回执不符")
        if b["state"]!="archived":require(old["state"]==b["state"],"终态不一致")
    with c:c.execute("UPDATE attempts SET state='collected' WHERE charge=?",(row["charge"],))
    if p.get('execution')=='pwm_table_v1':
        from a55_replay import collect_trace
        collect_trace(api,d,pkt,b)
    if b["state"]!="archived":
        s=api.request("/api/control")
        require(s["device_id"]==b["device_id"] and s["boot_id"]==b["boot_id"] and not s["pwm_enabled"],"归档前实时身份不符或PWM未停")
        cmd={k:pkt[k] for k in ("device_id","group_id","charge_id","recipe_sha256")}
        cmd.update(action="archive",boot_id=s["boot_id"],expected_revision=s["revision"])
        b=api.request("/api/fin-bench",cmd)
    require(same(b) and b["state"]=="archived","未确认板上归档")
    if not (d/"archive_ack.json").exists():save(d/"archive_ack.json",b)
    if read(term)["state"]=="failed":
        with c:c.execute("UPDATE attempts SET state='rejected',closed=? WHERE charge=?",(utc(),row["charge"]))
    c.close();return row["charge"]


def resolve(root,charge,operator,note):
    """Human exception only; preserve all partial evidence, never sends anything."""
    p,c=open_campaign(root);row=current(c)
    require(charge==row["charge"] and operator.strip() and len(note.strip())>=8,"需确切 charge_id、确认人及停机核查记录")
    d=root/"raw"/charge
    save(d/"operator_disposition.json",{"operator":operator,"verified_power_safe_reason":note,"at":utc(),"state_was":row["state"]})
    with c:c.execute("UPDATE attempts SET state='rejected',closed=? WHERE charge=?",(utc(),charge))
    c.close()


def ingest(root,charge,force,anchors=None,phase=None):
    p,c=open_campaign(root)
    row=c.execute("SELECT * FROM attempts WHERE charge=?",(charge,)).fetchone()
    require(row and row["state"] in ("collected","rejected"),"仅能分析已回收组")
    d=root/"raw"/charge;r=read(root/"frozen_release.json")
    require((d/"archive_ack.json").is_file() and row["release_sha"]==digest(r),"回收或放行指纹不匹配")
    d2=d/"measurement";d2.mkdir(exist_ok=True)
    files={}
    for k,src in (("force.csv",force),("anchors.csv",anchors),("phase.csv",phase)):
        dest=d2/k
        if src is None:
            require(not dest.exists(),"已存原始文件不能忽略: "+k)
            continue
        src=Path(src)
        if dest.exists():require(filehash(src)==filehash(dest),"原始文件已有不同版本，禁止覆盖")
        else:
            with src.open("rb") as sf,dest.open("xb") as df:shutil.copyfileobj(sf,df)
        files[k]=filehash(dest)
    manifest=d2/"manifest.json"
    if not manifest.exists():save(manifest,files)
    require(files==read(manifest),"原始文件集合或哈希变化")
    b=read(d/"board.json");pkt=read(d/"packet.json")
    require(digest({k:v for k,v in pkt.items() if k!="recipe_sha256"})==pkt["recipe_sha256"],"下发包被改写")
    try:
        with c:
            c.execute("INSERT OR IGNORE INTO force_files VALUES (?,?)",(files["force.csv"],charge))
            owner=c.execute("SELECT charge FROM force_files WHERE sha=?",(files["force.csv"],)).fetchone()
        require(owner[0]==charge,"同一份原始力 CSV 已属于其他充电组")
        require(row["state"]!="rejected","板端未通过或人工拒收: "+str(b.get("reason","unknown")))
        if p.get('execution')=='pwm_table_v1':
            from a55_replay import analyze_replay
            result=analyze_replay(p,c,row,b,pkt,r,d,d2,anchors,phase)
        else:result=analyze(b,pkt,r,d2/"force.csv",d2/"anchors.csv" if anchors else None,d2/"phase.csv" if phase else None)
    except (ValueError,KeyError,IndexError,TypeError,StopIteration,ArithmeticError,csv.Error) as ex:
        result={"reason":str(ex)};state="rejected"
    else:state="valid" if result["voltage_comparable"] else "voltage_only"
    result.update(state=state,charge_id=charge,group_id=row["gid"],mode=p["mode"],raw_sha256=files)
    rp=d/"result.json"
    if rp.exists():require(digest(result)==digest(read(rp)),"已有分析结果不符")
    else:save(rp,result)
    with c:c.execute("UPDATE attempts SET state=?,closed=? WHERE charge=?",(state,utc(),charge))
    c.close();return result
