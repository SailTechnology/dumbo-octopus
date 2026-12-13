"""Read-only A55 live preview. Raw records are owned by the manufacturer's logger."""
import codecs
import csv
import hashlib
import json
import math
import os
import re
import stat
import threading
import time
import uuid
from collections import deque
from datetime import datetime
from pathlib import Path

DEFAULT_KIT = Path(__file__).resolve().parent.parent/"outputs/三维力台架_20261211"
LIMIT = 512 * 1024


def check(cond, msg):
    if not cond:
        raise ValueError(msg)


def load(path):
    with path.open(encoding="utf-8-sig") as f:
        return json.load(f)


def timestamp(value):
    parsed = datetime.fromisoformat(value.replace('Z', '+00:00'))
    check(parsed.tzinfo is not None, '时间记录缺少时区')
    return parsed.timestamp()


class ForceTail:
    def __init__(self, path, fmt):
        self.path = Path(path)
        check(self.path.is_absolute() and self.path.suffix.lower() in (".csv",".tsv",".txt"), "请选择绝对路径的 CSV、TSV 或 TXT")
        check(fmt.get("verified") is True, "会话的测力配置尚未核实，请先完成列名、单位及轴向核验")
        self.cols = [fmt["time"], *fmt["axes"]]
        check(len(self.cols) == len(set(self.cols)) == 4, "时间与三轴列必须不同")
        self.marker=fmt.get("marker") if fmt.get("sync",{}).get("mode")=="markers" else None
        if self.marker:
            check(self.marker not in self.cols and math.isfinite(fmt["threshold"]),"光标列或阈值无效")
            self.cols.append(self.marker)
        self.threshold=fmt.get("threshold")
        self.high=None
        self.edges=deque(maxlen=100)
        self.attached=time.time()
        self.unit = {"N":1000., "mN":1.}[fmt["unit"]]
        self.scale = {"s":1., "ms":.001, "us":.000001}[fmt["time_unit"]]
        self.rot, self.sign, self.lim = fmt["body_from_sensor"], fmt["reaction_sign"], fmt["clip_abs_native"]
        check(len(self.rot)==3 and all(len(row)==3 for row in self.rot) and self.sign in (1,-1) and
              len(self.lim)==3 and all(math.isfinite(v) and v>0 for v in self.lim), "三轴量程/旋转配置无效")
        for i in range(3):
            for j in range(3):
                check(abs(sum(x*y for x,y in zip(self.rot[i],self.rot[j]))-(i==j))<1e-4, "轴变换非正交")
        a,b,c=self.rot
        check(sum(a[i]*(b[(i+1)%3]*c[(i+2)%3]-b[(i+2)%3]*c[(i+1)%3]) for i in range(3))>.999, "须为右手旋转")
        self.enc, self.sep, self.skip = fmt["encoding"],fmt["delimiter"],fmt.get("skip_lines",0)
        check(len(self.sep)==1 and 0<=self.skip<=100, "分隔符/跳过行数无效")
        self.decoder=codecs.getincrementaldecoder(self.enc)()
        self.offset=0
        self.identity=None
        self.partial=""
        self.cols_ix=None
        self.header_len=0
        self.history_end=self.path.stat().st_size if self.path.exists() else 0
        self.ignore_fragment=False
        self.rows=deque(maxlen=20000)
        self.count=0
        self.last_new=None
        self.error=None
        self.gaps=0
        self.max_gap=fmt.get("quality",{}).get("max_gap_s",.05)

    def tick(self):
        if self.error:
            return
        try:
            self._tick()
        except (OSError, ValueError, UnicodeError, csv.Error, IndexError, KeyError) as exc:
            self.error=str(exc) or "厂家数据异常"

    def _tick(self):
        if not self.path.exists():
            check(self.identity is None, "文件消失，请检查采集后重新接入")
            return
        st=self.path.stat()
        ident=(st.st_dev, st.st_ino)
        check(stat.S_ISREG(st.st_mode), "只读取普通文件")
        check(self.identity in (None,ident) and st.st_size>=self.offset, "文件已替换或截断，请重新接入")
        self.identity=ident
        # Establish encoding/header once. Ignore rows that already existed at attachment.
        with self.path.open("rb") as f:
            if self.cols_ix is None:
                prefix=f.read(min(st.st_size,65536))
                parsed=codecs.getincrementaldecoder(self.enc)().decode(prefix, final=False).split("\n")
                if len(parsed)<=self.skip+1:
                    check(len(prefix)<65536, "未找到单行厂家表头")
                    return
                header=next(csv.reader([parsed[self.skip].rstrip("\r")], delimiter=self.sep))
                check(len(set(header))==len(header) and set(self.cols)<=set(header), "厂家列名不符："+", ".join(header))
                self.cols_ix=[header.index(k) for k in self.cols]
                self.header_len=len(header)
                # Decoding the header with a fresh incremental decoder preserves the UTF-16 byte order.
                decoded=self.decoder.decode(prefix, final=False)
                self.partial=decoded.split("\n",self.skip+1)[-1]
                self.offset=len(prefix)
                if self.history_end:
                    # Skip history, but not bytes appended since attach. For UTF-16, skip to a code-unit boundary.
                    header_decoder=codecs.getincrementaldecoder(self.enc)()
                    historical=header_decoder.decode(prefix[:self.history_end], final=False)
                    if "\n" in historical and len(historical.split("\n"))>self.skip+1:
                        segment=self.enc.lower().replace("_","-")
                        mult=2 if segment.startswith("utf-16") else 1
                        self.offset=self.history_end - self.history_end%mult
                        tail_len=min(self.offset,2*mult)
                        f.seek(self.offset-tail_len)
                        tail=f.read(tail_len)
                        little=prefix.startswith(codecs.BOM_UTF16_LE) or segment.endswith("le")
                        nl=(b"\n\0" if little else b"\0\n") if mult==2 else b"\n"
                        self.ignore_fragment=not tail.endswith(nl)
                        self.partial=""
                        state=self.decoder.getstate()
                        self.decoder.setstate((b"",state[1]))
                        # A historical fragment may end inside a multibyte character. Skip bytes through its LF.
                        self.pending_nl=nl
            check(st.st_size-self.offset<=LIMIT*4, "显示端积压超过2 MiB，请重新接入；厂家原件不受影响")
            f.seek(self.offset)
            raw=f.read(min(LIMIT,st.st_size-self.offset))
        if self.ignore_fragment:
            cut=raw.find(self.pending_nl)
            if cut<0:
                self.offset+=len(raw) if len(self.pending_nl)==1 else len(raw)//2*2
                return
            cut+=len(self.pending_nl)
            self.offset+=cut
            raw=raw[cut:]
            self.ignore_fragment=False
        self.offset+=len(raw)
        text=self.partial+self.decoder.decode(raw,final=False)
        lines=text.split("\n")
        self.partial=lines.pop()
        check(len(self.partial)<65536, "记录行过长或换行格式不受支持")
        for row in csv.reader(lines,delimiter=self.sep):
            if not row or not any(v.strip() for v in row):
                continue
            check(len(row)==self.header_len, "厂家记录列数不完整")
            values=[float(row[i]) for i in self.cols_ix]
            ts=values[0]*self.scale
            native=values[1:4]
            check(math.isfinite(ts) and (not self.rows or ts>self.rows[-1][0]), "力时钟重复或回拨")
            check(all(math.isfinite(v) and abs(v)<lim for v,lim in zip(native,self.lim)), "力通道缺样、非有限或已达量程")
            gap=bool(self.rows and ts-self.rows[-1][0]>self.max_gap)
            self.gaps+=int(gap)
            self.rows.append([ts,*[self.sign*self.unit*sum(x*y for x,y in zip(rr,native)) for rr in self.rot],gap])
            self.count+=1
            self.last_new=time.monotonic()
            if self.marker:
                check(math.isfinite(values[4]),"光标通道缺样")
                high=values[4]>=self.threshold
                if high and self.high is False:
                    self.edges.append((ts,time.time()))
                self.high=high


def envelope(rows, seconds):
    """Keep extrema of each channel, chronological ordering, and visible breaks."""
    if not rows:
        return []
    rows=[r for r in rows if r[0]>=rows[-1][0]-seconds]
    if len(rows)<=640:
        return rows
    keep={0,len(rows)-1}
    stride=math.ceil(len(rows)/90)
    for start in range(0,len(rows),stride):
        ids=range(start,min(start+stride,len(rows)))
        for j in (1,2,3):
            valid=[i for i in ids if rows[i][j] is not None]
            if valid:
                keep.add(min(valid,key=lambda i:rows[i][j]))
                keep.add(max(valid,key=lambda i:rows[i][j]))
            # Retain missing-value boundaries so invalid channels are never bridged.
            for i in ids:
                if i and (rows[i][j] is None)!=(rows[i-1][j] is None):
                    keep.update((i-1,i))
    # If any original interval was missing, never bridge it on the plotted line.
    result=[]
    last=-1
    for i in sorted(keep):
        result.append([*rows[i][:4],any(r[4] for r in rows[last+1:i+1])])
        last=i
    return result


def schedule(groups, delay, elapsed):
    if elapsed<delay:
        return {"group":None,"phase":"岸上倒计时","remaining":max(0,delay-elapsed),"elapsed_s":elapsed}
    age=elapsed-delay
    for i,g in enumerate(groups,1):
        t=g["timing"]
        active=g.get("duration",t["stop_ack_earliest_s"])
        if age<active+10:
            a,b=t["effective_start_s"],t["effective_end_s"]
            if age>=active: tag,stop="停 PWM 间隔",active+10
            elif age>=b: tag,stop="缓停回中",active
            elif age<a: tag,stop="渐入",a
            elif t.get("cycles"):
                beat=min(t["cycles"],int((age-a)/t["superperiod_s"])+1)
                tag,stop=f"有效窗 {beat}/{t['cycles']}",b
            else: tag,stop="中位基线",b
            return dict(group=i,condition=g["condition_id"],label=g["label"],phase=tag,
                        remaining=max(0,stop-age),elapsed_s=elapsed)
        age-=active+10
    return dict(group=None,phase="预计时段已结束，等待板端确认",remaining=None,elapsed_s=elapsed)


class Watch:
    def __init__(self, session, tail, demo, plan):
        self.session,self.tail,self.demo=session,tail,demo
        self.groups=plan if demo else []
        self.start=self.touched=time.monotonic()
        self.lock=threading.Lock()
        self.man_key=None
        self.man=None
        self.man_hash=None
        self.receipts={}
        self.live=None
        self.live_at=None
        self.terminal=None
        self.identity_fault=False

    def identity(self,data):
        return (self.man and data.get("protocol")=="fin_batch_v1" and data.get("run_id")==self.man["run_id"] and
                data.get("device_id")==self.man["device_id"] and data.get("wave_sha256")==self.man["wave_sha256"]
                and data.get("manifest_sha256")==self.man_hash)

    def receipt(self,path):
        if not path.is_file():
            return {}
        key=path.stat().st_mtime_ns
        if self.receipts.get(path,(None,))[0]!=key:
            self.receipts[path]=(key,load(path))
        return self.receipts[path][1]

    def batch_info(self):
        root=self.session/"批次"
        path=root/"manifest.json"
        if not path.is_file():
            return {"source":"none","state":"尚无已编译批次"}
        key=path.stat().st_mtime_ns
        if key!=self.man_key:
            raw=path.read_bytes()
            m=json.loads(raw)
            check(m["mode"]=="real" and 1<=len(m["groups"])<=96,"真实监控拒绝合成或未知批次")
            self.man,self.man_key,self.man_hash=m,key,hashlib.sha256(raw).hexdigest()
            self.groups=[dict(**g,duration=(g["count"]-1)*m["dt_ms"]/1000) for g in m["groups"]]
            self.live=self.terminal=None
            self.identity_fault=False
        ack=self.receipt(root/"arm_ack.json")
        boot=ack.get("boot_id")
        state=self.receipt(root/"collected/board.json")
        common={"run_id":self.man["run_id"],"total":len(self.groups)}
        if state and self.identity(state) and state.get("state") in ("failed","complete","archived"):
            return dict(common,source="collected",state=state["state"],done=state.get("completed_groups"),reason=state.get("reason"))
        if self.identity_fault:
            return dict(common,source="unknown",state="运行身份或启动会话变化，停止推算")
        if self.terminal:
            return dict(common,**self.terminal)
        age=time.monotonic()-self.live_at if self.live_at is not None else None
        if self.live and age is not None and age<3:
            state=self.live["state"]
            done=self.live["done"]
            group=done+1 if state in ("starting","running") else done if state=="gap" else None
            return dict(common,**self.live,group=group,age=age,
                        label=self.groups[group-1]["label"] if group and 1<=group<=len(self.groups) else None)
        intent=self.receipt(root/"arm_intent.json")
        if (ack.get("state")!="delay" or not ack.get("durable") or not self.identity(ack) or
                intent.get("run_id")!=self.man["run_id"] or intent.get("boot_id")!=boot):
            return dict(common,source="none",state="未取得匹配的 ARM 回执",last=self.live)
        elapsed=time.time()-timestamp(intent["at"])
        extra=schedule(self.groups,ack["delay_s"],max(0,elapsed))
        clock=self.receipt(root/"arm_clock.json")
        extra.update(clock_source=clock.get("schema"),clock_uncertainty_s=clock.get("uncertainty_s"),
                     arm_round_trip_ms=clock.get("round_trip_ms"))
        return dict(common,source="estimated",state="计划推算，非板端实况",last=self.live,age=age,**extra)

    def board_update(self, data):
        if not self.identity(data):
            if self.live or self.receipt(self.session/"批次/arm_ack.json"):
                self.identity_fault=True
            return
        ack=self.receipt(self.session/"批次/arm_ack.json")
        if ack and data.get("boot_id")!=ack.get("boot_id"):
            self.identity_fault=True
            return
        self.live=dict(source="board",state=data["state"],done=data.get("completed_groups",0),reason=data.get("reason"))
        self.live_at=time.monotonic()
        if data["state"] in ("complete","failed","archived"):
            self.terminal=dict(self.live)

    def optical_progress(self):
        f=self.tail
        if not (f and f.marker and self.man and self.groups and not self.identity_fault):
            return None
        root=self.session/"批次"
        ack=self.receipt(root/"arm_ack.json")
        intent=self.receipt(root/"arm_intent.json")
        checked=self.receipt(self.session/"预检通过.json").get("evidence_sha256",{})
        if (not self.identity(ack) or not ack.get("durable") or ack.get("state")!="delay" or
                ack.get("boot_id")!=intent.get("boot_id") or intent.get("run_id")!=self.man["run_id"] or
                not checked.get("common_clock_file")):
            return None
        arm_time=timestamp(intent["at"])
        if f.attached>arm_time or f.error or f.gaps:
            return {"note":"光标接入较晚或采集有缺口，不推断组号"}
        edges=[e for e in f.edges if e[1]>=arm_time]
        if len(edges)<2:
            return {"note":"等待本批起始双沿"}
        due=[2.,6.]
        end=ack["delay_s"]
        tag=int(self.man["run_id"][-2:],16)
        for i,g in enumerate(self.groups,2):
            end+=g["duration"]
            due.append(end+6+.1*((tag+7*i)%16))
            end+=10
        # Refuse missing/extra pulses. Absolute host time only guards early attachment;
        # the interval check itself uses the force logger's clock.
        if (len(edges)>len(due) or abs(edges[0][1]-arm_time-2)>1.5 or
                any(abs((edges[i][0]-edges[i-1][0])-(due[i]-due[i-1]))>.8 for i in range(1,len(edges)))):
            return {"note":"光标间隔不匹配，不推断组号"}
        return {"done":len(edges)-2,"note":f"同钟光标已对应 {len(edges)}/85 沿（现场旁证）"}

    def snapshot(self,seconds):
        self.touched=time.monotonic()
        if self.demo:
            age=self.touched-self.start+30
            rows=[[i/20,4+11*math.sin(i/20*6),3*math.cos(i/20*6+.6),-2+5*math.sin(i/20*6+2),False]
                  for i in range(max(0,int((age-seconds)*20)),int(age*20)+1)]
            return dict(mode="demo",signal="demo",points=envelope(rows,seconds),latest=rows[-1],age=None,
                        count=len(rows),gaps=0,file=None,progress=dict(source="demo",state="合成演示",total=83,
                        **schedule(self.groups,10,age)))
        try:
            progress=self.batch_info()
        except (OSError, ValueError, KeyError, TypeError) as exc:
            progress={"source":"unknown","state":"批次记录异常："+str(exc)}
        if not self.tail:
            return dict(mode="live",signal="none",file=None,points=[],latest=None,count=0,gaps=0,age=None,progress=progress)
        f=self.tail
        if hasattr(f,'snapshot'):
            return dict(f.snapshot(seconds,envelope),progress=progress)
        f.tick()
        age=time.monotonic()-f.last_new if f.last_new is not None else None
        signal="error" if f.error else "waiting" if age is None else "stale" if age>2 else "live"
        try:
            optical=self.optical_progress()
        except (OSError, ValueError, KeyError, TypeError) as exc:
            optical={"note":"光标关联异常："+str(exc)}
        return dict(mode="live",signal=signal,file=f.path.name,points=envelope(f.rows,seconds),
                    latest=f.rows[-1] if f.rows else None,age=age,count=f.count,gaps=f.gaps,error=f.error,
                    progress=progress,optical=optical)


class ForceMonitor:
    def __init__(self,kit=None):
        self.kit=Path(kit or os.environ.get("DUMBO_FORCE_KIT") or DEFAULT_KIT).resolve()
        self.watches={}
        self.lock=threading.Lock()
        self.usb=None

    def sessions(self):
        root=self.kit/"runs"
        return sorted(p.name for p in root.iterdir() if p.is_dir() and not p.is_symlink() and
                      (p/"测力配置.json").is_file()) if root.is_dir() else []

    def open(self,body):
        demo=body.get("mode")=="demo"
        tail=None
        session=None
        groups=[]
        if demo:
            plan=load(self.kit/"Windows原版/tools/a55_batch/plan_four_frequency.json")
            groups=plan["sequence"]
        else:
            name=body.get("session","")
            check(isinstance(name,str) and re.fullmatch(r"[\w-]{1,80}",name) and name in self.sessions(),"实验会话不存在")
            session=self.kit/"runs"/name
            if body.get('mode')=='usb':
                try:
                    import libusb_package
                    import usb.core
                    import usb.util
                except ImportError as exc:
                    raise ValueError('本机缺少 USB 采集依赖（pyusb、libusb-package）；可先用厂家软件记录并接入实时 CSV') from exc
                from daq6606 import DaqRecorder
                with self.lock:
                    if self.usb and self.usb.thread.is_alive():
                        check(self.usb.session==session,'USB 正在为另一实验会话记录，请先停止采集')
                    else:
                        if self.usb:
                            self.usb.stop()
                        self.usb=DaqRecorder(session,load(session/'USB测力标定.json'))
                    tail=self.usb
            elif body.get("path"):
                tail=ForceTail(body["path"],load(session/"测力配置.json"))
        with self.lock:
            self.watches={k:v for k,v in self.watches.items() if time.monotonic()-v.touched<180}
            check(len(self.watches)<12,"监视窗口过多")
            token=uuid.uuid4().hex
            self.watches[token]=Watch(session,tail,demo,groups)
        return {"watch":token}

    def get(self,token):
        with self.lock:
            w=self.watches.get(token)
        check(w is not None,"监视已过期，请重新接入")
        return w

    def close(self,token):
        with self.lock:
            self.watches.pop(token,None)
        return {"ok":True}

    def device(self):
        with self.lock:
            d=self.usb
            return dict(active=bool(d and d.thread.is_alive()),session=d.session.name if d else None,
                        file=str(d.path) if d else None,error=d.error if d else None)

    def stop_usb(self,token):
        w=self.get(token)
        with self.lock:
            check(self.usb is not None and w.tail is self.usb,'此窗口未接入 USB 采集')
            self.usb.stop()
            return dict(ok=True,file=str(self.usb.path),samples=self.usb.count)

    def shutdown(self):
        with self.lock:
            if self.usb:
                self.usb.stop()
