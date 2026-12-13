"""Campaign planning and immutable charge/attempt records. Standard library only."""
import csv
import hashlib
import itertools
import json
import math
import random
import sqlite3
import uuid
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
MASTER = HERE.parents[1] / "鳍片三形三尺寸_推力优先_20261204/含原版_55_61_66/九组静水台架计划_含原版_不可直接下发.json"
FINS = [f"{shape}{length}" for shape in "ARF" for length in (55, 61, 66)]
KEYS = ("hz", "a", "b", "ab_deg", "lr_deg", "stroke")
PROFILES = {
    "pilot": [[1], [.5], [.5], [-45, -30, -15], [0], ["sine"]],
    "screen": [[.75, 1], [.5, .75], [.5, .75], [-45, -30, -15], [0], ["sine", .4]],
    "dense": [[.75, 1, 1.25], [.5, .75, 1], [.5, .75, 1],
              [-180, -135, -90, -45, -30, -15, 0, 45, 90, 135], [-90, 0, 90, 180], ["sine", .35, .5, .65]],
}
PROFILES["cover"]=PROFILES["dense"]


def pairwise(candidates,seed):
    """Greedy cover of all pairs of factor levels, never called a full factorial."""
    pairs=list(itertools.combinations(KEYS,2))
    tags={k:{(i,j,r[i],r[j]) for i,j in pairs} for k,r in candidates.items()}
    uncovered=set.union(*tags.values());total=len(uncovered)
    order=list(tags);random.Random(seed).shuffle(order);chosen={}
    while uncovered:
        k=max(order,key=lambda key:len(tags[key]&uncovered))
        chosen[k]=candidates[k];uncovered.difference_update(tags[k]);order.remove(k)
    return chosen,total


def template(p):
    return {"mode":"real","approved":False,"design":p["design"],"device_id":None,"fixed_config_sha256":None,
            "pack_ids":[],"rest_s":None,"max_age_s":None,"phase_policy":"command_period",
            "setup":{"sensor_model":None,"battery_model":None,"wrist_state":None,"fixture":None,"immersion_mm":None},
            "fins":{f:{"cad_sha256":v,"allowed_gaits":[]} for f,v in p["fins"].items()},
            "calibration":{"a_full_us":None,"b_full_us":None},
            "voltage":dict.fromkeys(("rest_lo_v","rest_hi_v","load_lo_v","max_sag_v","max_imbalance_v",
                                     "compare_load_lo_v","compare_load_hi_v","compare_bus_lo_v","compare_bus_hi_v")),
            "csv":{"encoding":"utf-8-sig","skip_lines":0,"delimiter":",","time":None,"time_unit":None,"axes":[],
                   "unit":None,"reaction_sign":None,"body_from_sensor":[],"clip_abs_native":[],"marker":None,"threshold":None},
            "quality":dict.fromkeys(("clock_ppm","sync_error_s","max_gap_s","points_per_cycle","max_zero_drift_mN","max_zero_sd_mN","resolution_mN")),
            "evidence":{k:{"path":None,"sha256":None} for k in ("wet_envelope","voltage_validation","fixture_force_cal","timing_and_sensor","local_stop_test")}}


def require(ok, why):
    if not ok:
        raise ValueError(why)


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def save(path, obj):
    with Path(path).open("x", encoding="utf-8") as w:
        json.dump(obj, w, ensure_ascii=False, indent=2, allow_nan=False)


def digest(obj):
    return hashlib.sha256(json.dumps(obj, ensure_ascii=True, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def filehash(path):
    with Path(path).open("rb") as f:
        h = hashlib.sha256()
        for buf in iter(lambda: f.read(262144), b""):
            h.update(buf)
    return h.hexdigest()


def utc():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def stamp(s):
    dt = datetime.fromisoformat(s.replace("Z", "+00:00"))
    require(dt.tzinfo is not None, "充电时间须含时区")
    return dt.astimezone(timezone.utc)


def inside(x, lo, hi):
    return type(x) in (int, float) and math.isfinite(x) and lo <= x <= hi


def table(path, rows, fields):
    with Path(path).open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(dict(row) for row in rows)


def create(root, profile="pilot", mode="real", seed=1205, grid=None, charge_minutes=None):
    root = Path(root)
    spec = read(MASTER)
    fins = {r["specimen"]: r["cad_sha256"] for r in spec["runs"]}
    require(set(fins) == set(FINS) and all(len(x)==64 for x in fins.values()), "九对 CAD 清单不匹配")
    axes = dict(zip(KEYS, PROFILES[profile])) if grid is None else grid
    require(set(axes)==set(KEYS), "网格轴必须完整且无未知轴")
    checks = [lambda n: inside(n,.2,2), lambda n: inside(n,.01,1), lambda n: inside(n,.01,1),
              lambda n: inside(n,-180,180), lambda n: inside(n,-180,180), lambda n: n=="sine" or inside(n,.1,.9)]
    for key, check in zip(KEYS, checks):
        vals=axes[key]
        require(isinstance(vals,list) and vals and all(check(n) for n in vals) and len(vals)==len(set(vals)), "非法或重复网格值: "+key)
        if key.endswith("deg"):
            require(not (-180 in vals and 180 in vals), "±180° 是同一相位")
    require(math.prod(len(v) for v in axes.values()) <= 10000, "单对工况超过 10000，请拆分网格")
    conds = {}
    for values in itertools.product(*(axes[k] for k in KEYS)):
        row=dict(zip(KEYS,values));conds["g"+digest(row)[:12]]=row
    full=len(conds);covered=None
    if profile=="cover":conds,covered=pairwise(conds,seed)
    plan={"schema":1,"mode":mode,"campaign":uuid.uuid4().hex,"master_sha256":filehash(MASTER),
          "design":spec["design_id"],"fins":fins,"seed":seed,"profile":profile,"axes":axes,"conditions":conds,
          "repeats":3,"delay_s":30,"postzero_s":8,"discard_s":1,"discard_cycles":5,"cycles":20,
          "unrepresented":["CFD warp","回程顺桨样条","非对称左右幅值及各自独立波形","未标定机械偏置"]}
    if charge_minutes is not None:
        require(inside(charge_minutes,0,1440), "充电时长无效")
    root.mkdir(parents=True,exist_ok=False)
    save(root/"plan.json",plan)
    table(root/"步态参数.csv",({"gait":k,**r} for k,r in conds.items()),["gait",*KEYS])
    if mode=="real":save(root/"放行单_未放行.json",template(plan))
    c=sqlite3.connect(root/"ledger.sqlite")
    with c:
        c.executescript("""
          CREATE TABLE meta(sha TEXT NOT NULL);
          CREATE TABLE trials(seq INTEGER PRIMARY KEY,gid TEXT UNIQUE,fin TEXT,gait TEXT,rep INTEGER,dwell INTEGER);
          CREATE TABLE attempts(charge TEXT PRIMARY KEY,gid TEXT REFERENCES trials(gid),pack TEXT NOT NULL,
            charged TEXT NOT NULL,operator TEXT NOT NULL,prepared TEXT NOT NULL,state TEXT NOT NULL,
            release_sha TEXT NOT NULL, closed TEXT, UNIQUE(pack,charged));
          CREATE UNIQUE INDEX one_open ON attempts((1)) WHERE state IN ('intent','armed','collected');
          CREATE UNIQUE INDEX one_result ON attempts(gid) WHERE state IN ('valid','intent','armed','collected');
          CREATE TABLE force_files(sha TEXT PRIMARY KEY,charge TEXT NOT NULL);
        """)
        c.execute("INSERT INTO meta VALUES (?)",(digest(plan),))
        order=list(FINS);random.Random(seed).shuffle(order)
        seq=0; board_seconds=0
        for fin in order:
            for rep in range(1,4):
                ids=list(conds);random.Random(f"{seed}:{fin}:{rep}").shuffle(ids)
                for gait in ids:
                    seq+=1
                    dwell=max(40,math.ceil(2+26/conds[gait]["hz"]))
                    gid=digest([plan["campaign"],fin,gait,rep])[:32]
                    c.execute("INSERT INTO trials VALUES (?,?,?,?,?,?)",(seq,gid,fin,gait,rep,dwell))
                    board_seconds+=dwell+plan["delay_s"]+plan["postzero_s"]
    c.row_factory=sqlite3.Row
    table(root/"组序.csv",c.execute("SELECT * FROM trials ORDER BY seq"),["seq","gid","fin","gait","rep","dwell"])
    c.close()
    summary={"条件数_每对":len(conds),"重复数":3,"鳍片对数":9,"总组数_也是充电次数":seq,
             "完整网格_每对":full,"覆盖的二因素水平配对数":covered,
             "每组新充电":True,"板上用时_h_不含充电换片导出":round(board_seconds/3600,2),
             "含指定充电时长_h":None if charge_minutes is None else round(board_seconds/3600+seq*charge_minutes/60,2),
             "放行状态":"仅计划；实际准入按每对鳍和精确步态核验","未覆盖":plan["unrepresented"]}
    save(root/"计划摘要.json",summary)
    return summary


def open_campaign(root):
    root=Path(root);p=read(root/"plan.json")
    require((root/"ledger.sqlite").is_file(),"缺少实验账本")
    c=sqlite3.connect(root/"ledger.sqlite");c.row_factory=sqlite3.Row
    require(c.execute("SELECT sha FROM meta").fetchone()[0]==digest(p),"计划指纹改变，请新建批次")
    c.execute("PRAGMA foreign_keys=ON")
    return p,c


def next_trial(c,fin=None,release=None):
    rows=c.execute("""SELECT t.* FROM trials t WHERE (? IS NULL OR fin=?) AND NOT EXISTS
        (SELECT 1 FROM attempts a WHERE a.gid=t.gid AND a.state='valid') ORDER BY seq""",(fin,fin))
    if release is None:return rows.fetchone()
    allowed={f:set(item["allowed_gaits"]) for f,item in release["fins"].items()}
    for row in rows:
        permits=allowed.get(row['fin'],set())
        if row['gait'] not in permits:continue
        if 'block' in row.keys() and row['block']:
            needed={x[0] for x in c.execute('SELECT DISTINCT gait FROM trials WHERE block=?',(row['block'],))}
            if not needed<=permits:continue
        return row
    return None


def pwm_config(base, gait, calibration):
    out=dict(base)
    wrap=lambda a:(a+180)%360-180
    p,d = gait["ab_deg"],gait["lr_deg"]
    out.update(stabilize=False, autonomous=False, inertial_assist=False, frequency_hz=gait["hz"],
        twist_us=gait["a"]*calibration["a_full_us"],amplitude_us=gait["b"]*calibration["b_full_us"],
        phase_deg=[wrap(p),0,wrap(p+d),wrap(d)],waveform_id=int(gait["stroke"]!="sine"),
        stroke_fraction=.5 if gait["stroke"]=="sine" else gait["stroke"])
    return out


def fixed_config(cfg):
    varied=("frequency_hz","twist_us","amplitude_us","phase_deg","waveform_id","stroke_fraction","stabilize","autonomous","inertial_assist")
    return {k:v for k,v in cfg.items() if k not in varied}
