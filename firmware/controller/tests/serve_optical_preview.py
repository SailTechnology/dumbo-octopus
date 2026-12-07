"""Local UI fixture only. Synthetic samples; this server never contacts hardware."""
import argparse
import copy
import json
import math
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--port", type=int, default=8786)
parser.add_argument("--base-status", type=Path)
parser.add_argument("--command-log", type=Path)
args = parser.parse_args()
source = Path(__file__).resolve().parents[1]
base = json.loads(args.base_status.read_text(encoding="utf-8-sig")) if args.base_status else {}
started = time.monotonic()
commands = []
mode = "normal"
boot = 424242
eyes = []
for i in range(2):
    eyes.append(dict(address=0x44+i, online=True, fresh=True, age_ms=10, frames=100, frame_hz=38.5,
        channel_skew_ms=20.2, last_error="ESP_OK", io_errors=0, crc_errors=0, sequence_errors=0,
        timeouts=0, reconnects=1, registers=[177,212,96,0], frame={},
        voltage_abcd=[.8,.76,.82,.85], signal_abcd=[.2,.24,.18,.15], sum_v=.77,
        near_rail=False, light_valid=False, angle_valid=False, u=None, v=None, x_deg=None,y_deg=None,
        calibration=dict(version=1,mapping=0x01000302,dark_valid=False,flat_valid=False,angle_valid=False,saved=False,dirty=False,
            nvs_error="ESP_ERR_NVS_NOT_FOUND",dark_abcd=[0]*4,noise_abcd=[0]*4,gain_abcd=[1]*4,
            tan_x=[0,1,0],tan_y=[0,0,1],hull_uv=[],fit_rms_deg=0,fit_max_deg=0,
            point_count=0,capture_kind=0,capture_count=0,capture_seconds=0,command_id=0,message="ready")))
saved = [None, None]
capture_started = [0,0]

def update():
    for i,e in enumerate(eyes):
        c=e["calibration"]
        if c["capture_kind"]:
            duration=time.monotonic()-capture_started[i]
            c["capture_seconds"]=min(3,duration); c["capture_count"]=int(duration*38)
            if duration>=3:
                kind=c["capture_kind"];c["capture_kind"]=0
                if kind==1:
                    c.update(dark_valid=True,flat_valid=False,angle_valid=False,dark_abcd=[1]*4,noise_abcd=[.001]*4,dirty=True,point_count=0,message="dark_ok")
                elif kind==2:c.update(flat_valid=True,angle_valid=False,dirty=True,point_count=0,message="flat_ok")
                else:c["point_count"]+=1;c["message"]="point_ok"
        e.update(light_valid=c["dark_valid"],angle_valid=c["angle_valid"],u=.14 if c["dark_valid"] else None,v=.09 if c["dark_valid"] else None,
                 x_deg=4.2 if c["angle_valid"] else None,y_deg=2.1 if c["angle_valid"] else None)

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def respond(self,data,status=200,content_type="application/json"):
        body=(json.dumps(data,ensure_ascii=False).encode() if content_type=="application/json" else data)
        self.send_response(status);self.send_header("Content-Type",content_type);self.send_header("Content-Length",len(body));self.end_headers();self.wfile.write(body)
    def do_GET(self):
        global mode,boot
        url=urlparse(self.path);query=parse_qs(url.query);update()
        if url.path=="/":return self.respond((source/"main/web/index.html").read_bytes(),content_type="text/html; charset=utf-8")
        if url.path=="/api/status":return self.respond(base)
        if url.path=="/api/logs":return self.respond(b"UI FIXTURE: synthetic optical samples, no hardware connected.",content_type="text/plain")
        if url.path=="/api/imu":return self.respond({"fresh":False})
        if url.path=="/test/scenario":
            mode=query.get("name",["normal"])[0]
            if mode=="restart":boot+=1;mode="normal"
            return self.respond({"mode":mode})
        if url.path=="/api/eyes":
            output=copy.deepcopy(eyes)
            for e in output:
                if mode=="offline":e.update(online=False,fresh=False,last_error="ESP_ERR_NOT_FOUND")
                if mode=="rail":e.update(near_rail=True,light_valid=False,angle_valid=False)
            return self.respond(dict(schema=1,boot_id=boot,started=True,i2c_hz=100000,nominal_avdd_v=2.8,mode="steady_light_calibration",eyes=output))
        if url.path=="/api/eyes/frames":
            latest=int((time.monotonic()-started)*40);after=int(query.get("after",[0])[0]);limit=int(query.get("limit",[64])[0])
            oldest=max(1,latest-511);first=max(oldest,after+1);frames=[]
            if mode!="offline":
                for seq in range(first,min(latest+1,first+limit)):
                    frame_no=(seq-1)//2;eye=(seq-1)%2
                    frames.append(dict(seq=seq,eye=eye,raw_ch=[2500000]*4,read_us_ch=[100000+frame_no*50000+eye*1000+ch*5000 for ch in range(4)],counter_ch=[(frame_no*4+ch+1)%256 for ch in range(4)]))
            return self.respond(dict(schema=1,boot_id=boot,oldest_seq=oldest,latest_seq=latest,lost=max(0,oldest-1-after),cursor_ahead=after>latest,frames=frames))
        return self.respond({"error":"not found"},404)
    def do_POST(self):
        if self.path!="/api/eyes":return self.respond({"error":"no physical outputs in fixture"},404)
        cmd=json.loads(self.rfile.read(int(self.headers["Content-Length"])));commands.append(cmd)
        if args.command_log:args.command_log.write_text(json.dumps(commands,ensure_ascii=False,indent=2),encoding="utf-8")
        i=cmd["eye"];c=eyes[i]["calibration"];a=cmd["action"];c["command_id"]=len(commands)
        if a in ("dark","flat","point"):c["capture_kind"]={"dark":1,"flat":2,"point":3}[a];c["message"]="capturing";capture_started[i]=time.monotonic()
        elif a=="save":c.update(saved=True,dirty=False,nvs_error="ESP_OK",message="saved");saved[i]=copy.deepcopy(c)
        elif a=="reload" and saved[i]:c.update(copy.deepcopy(saved[i]));c["command_id"]=len(commands);c["message"]="loaded"
        elif a=="cancel":c.update(capture_kind=0,message="cancelled")
        elif a=="points_clear":c.update(point_count=0,message="points_cleared")
        elif a=="reset":c.update(dark_valid=False,flat_valid=False,angle_valid=False,dirty=True,point_count=0,message="working_reset")
        elif a=="fit":c.update(angle_valid=True,fit_rms_deg=.42,fit_max_deg=.8,dirty=True,message="fit_ok",hull_uv=[[-.5,0],[0,-.5],[.5,0],[0,.5]])
        return self.respond({"accepted":True,"command_id":len(commands)})

print(f"Synthetic optical UI fixture at http://127.0.0.1:{args.port}/",flush=True)
ThreadingHTTPServer(("127.0.0.1",args.port),Handler).serve_forever()
