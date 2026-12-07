import copy, json, struct, sys, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from pressure_api import ApiPressureAdapter, PressureProtocolError
from clock_bridge import ClockBridge, ClockBridgeError
ROOT=Path('H:/Projects/小飞象章鱼仿生/outputs/水池实测_Mac_20261202')
def payload(t=1000000, seq=1, p=110000, temp=2400):
    return dict(protocol='dumbo_depth_v1', device_id='synthetic', boot_id=1, valid=True, started=True, prom_valid=True, device_ack=True, recovering=False, pressure_pa=p, temperature_centi_c=temp, sample_time_us=t, sample_count=seq, age_ms=0, density_kg_m3=1000, surface_pa=None)
def adapter(): return ApiPressureAdapter('synthetic',1,1000,None)
class Tests(unittest.TestCase):
    def test_stale_gap_and_changed_duplicate(self):
        a=adapter(); self.assertIsNotNone(a.push(payload(),1000000))
        p=payload(1100000,2); self.assertIsNone(a.push(p,1300000)); self.assertEqual(a.stats['stale'],1)
        self.assertIsNotNone(a.push(payload(1400000,3),1400000)); self.assertEqual(a.stats['skipped_samples'],1)
        p=payload(1400000,3,p=111000)
        with self.assertRaises(PressureProtocolError): a.push(p,1700000)
        with self.assertRaises(PressureProtocolError): a.push(payload(1800000,4),1800000)
    def test_faults_lock(self):
        for key,value in [('device_id','x'),('boot_id',True),('density_kg_m3',999),('surface_pa',101000),('sample_time_us',2000000),('sample_count',0),('sample_count',1.5),('age_ms',10)]:
            a=adapter(); p=payload(); p[key]=value
            with self.assertRaises(PressureProtocolError, msg=key): a.push(p,1000000)
            with self.assertRaises(PressureProtocolError): a.push(payload(),1000000)
        for args in [('d',True,1000,None),('d',1,0,None),('d',1,1000,float('nan'))]:
            with self.assertRaises(ValueError): ApiPressureAdapter(*args)
        a=adapter(); a.push(payload(),1000000)
        with self.assertRaises(PressureProtocolError): a.push(payload(999999,2),1000001)
    def test_invalid_and_config(self):
        a=adapter(); a.push(payload(),1000000); p=payload(); p.update(valid=False,pressure_pa=None,temperature_centi_c=None)
        self.assertIsNone(a.push(p,1000001))
        p['pressure_pa']=123
        with self.assertRaises(PressureProtocolError): a.push(p,1000002)
        a=adapter(); p=payload(); p.update(valid=False,density_kg_m3=999)
        with self.assertRaises(PressureProtocolError): a.push(p,1000000)
        a=adapter(); p=payload(); p['age_ms']=161
        self.assertIsNone(a.push(p,1161000)); self.assertEqual(a.stats['stale'],1)
    def test_clock_and_rtt_regression(self):
        c=ClockBridge(); c.observe(1000000,10,10.2,1); n=c.now(10.2,max_observation_age_s=.1)
        self.assertEqual(n['lower_us'],1000000); self.assertEqual(n['upper_us'],1200000)
        with self.assertRaises(ClockBridgeError): c.now(10.31,max_observation_age_s=.1)
        old=c.now(10.4); c.observe(1100000,10.2,10.4,1); new=c.now(10.4)
        self.assertLess(new['upper_us'],old['upper_us']); self.assertLess(new['mid_us'],old['mid_us'])
        with self.assertRaises(ClockBridgeError): c.observe(1099999,11,11.1,1)
        with self.assertRaises(ClockBridgeError): c.now(11.2)
        with self.assertRaises(ClockBridgeError): c.observe(1300000,12,12.1,1)
    def test_history_full(self):
        import glob
        patterns=['开环境灯运动_20261202_133620*','关环境灯后自由运动_20261202_134340*','开灯运动2_20261202_140321*']
        audit={}
        for name,pattern in zip(('3','5','9'),patterns):
            files=list((ROOT/'原始记录').glob(pattern+'/地面站缓存/depth.bin')); self.assertEqual(len(files),1)
            a=adapter(); rows=[]
            with files[0].open('rb') as f:
                while data:=f.read(32):
                    self.assertEqual(len(data),32)
                    t,seq,p,temp,d1,d2,reserved=struct.unpack('<QIiiIII',data)
                    r=a.push(payload(t,seq,p,temp),t)
                    self.assertEqual((r['t_us'],r['seq'],r['p'],r['temp']),(t,seq,p,temp)); self.assertNotIn('d1',r)
                    rows.append((t,seq,p,temp))
            eligible=spikes=0
            for x,y,z in zip(rows,rows[1:],rows[2:]):
                if y[1]-x[1]==z[1]-y[1]==1 and 0<y[0]-x[0]<=85000 and 0<z[0]-y[0]<=85000:
                    eligible+=1
                    def spike(l,m,r,between,away): return abs(l-r)<=between and min(abs(m-l),abs(m-r))>=away and (m-l)*(m-r)>0
                    spikes+=int(spike(x[2],y[2],z[2],.05*1000*9.80665,.20*1000*9.80665) or spike(x[3],y[3],z[3],10,100))
            audit[name]=dict(rows=len(rows),skipped_samples=a.stats['skipped_samples'],stale=a.stats['stale'],eligible_triples=eligible,spikes=spikes,unconfirmed_boundary_rows=2,source=str(files[0]))
        path=ROOT/'多工况前向优化_20261204/实时接入改进_20261204/pressure_clock/history_audit.json'
        path.write_text(json.dumps({'note':'Historical raw samples reshaped as synthetic API, age and identity synthetic; no D1/D2 qualification and no HTTP transport','trials':audit},ensure_ascii=False,indent=2),encoding='utf-8')
if __name__=='__main__': unittest.main(verbosity=2)

