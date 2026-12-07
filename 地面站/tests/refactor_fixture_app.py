import sys, json, copy, os, threading
from pathlib import Path
from types import SimpleNamespace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
class MockBoard(BaseHTTPRequestHandler):
 def do_GET(self):
  data=b'mock serial log'; self.send_response(200); self.send_header('Content-Length',str(len(data))); self.end_headers(); self.wfile.write(data)
 def log_message(self,*args): pass
mock_board=ThreadingHTTPServer(('127.0.0.1',18871),MockBoard)
threading.Thread(target=mock_board.serve_forever,daemon=True).start()
root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root))
import app
from parameter_contract import defaults
scratch=Path(os.environ.get('DUMBO_TEST_SCRATCH',r'H:\Temp\Codex\小飞象章鱼仿生\refactor_20261130'))
S=app.create_server(18870,scratch/'api-fixture-data')
a=S.app;a.source='live';a.device_id='fixture';a.board={'device_id':'fixture','boot_id':17};a.require_live=lambda:'http://127.0.0.1:18871';S.monitor.url='fixture'
config=defaults();board={'device_id':'fixture','boot_id':17,'parameter_revision':1,'parameter_schema':1,'config':config,'parameters_saved':False,'active':False,'pwm_enabled':False}
a.parameters.board=lambda:copy.deepcopy(board)
original_snapshot=a.motion.snapshot
a.motion.snapshot=lambda:copy.deepcopy(board)
motion_calls=[]
motion_runtime={'active':False, 'session_id':42}
def motion_command(b):
 motion_calls.append(copy.deepcopy(b)); motion_runtime.update(active=b['action']!='stop'); return {'accepted':True}
a.motion.command=motion_command
a.motion.accept=lambda *args:None
D={'device_id':'fixture','boot_id':17,'pressure_pa':101325,'temperature_c':22.5,'depth_m':None,'valid':True,'zeroed':False,'age_ms':22,'density_kg_m3':1000}
D.update(started=True, rate_hz=10)  # Older board: no advertised 50 Hz mode.
def transport(url,path,body=None,timeout=3,**kwargs):
 if path=='/api/status':return {'device_id':'fixture','boot_id':17,'wifi_disconnects':3,'reset_reason_name':'poweron','internal_heap_bytes':123456}
 if path=='/api/ota':return {'device_id':'fixture','boot_confirmed':True,'rollback_enabled':True,'running_partition':'ota_0'}
 if path=='/api/servo' and body and body.get('action')=='stop':return {'accepted':True,'device_id':'fixture'}
 if path=='/api/depth':
  if body and body['action']=='zero':D.update(zeroed=True,depth_m=0)
  if body and body['action']=='config':D.update((k,body[k]) for k in ('rate_hz','density_kg_m3','timeout_ms') if k in body)
  return copy.deepcopy(D)
 if path=='/api/parameters':
  if body:
   if body['action']=='apply':board.update(config=copy.deepcopy(body['config']),parameter_revision=board['parameter_revision']+1,parameters_saved=False)
   if body['action']=='save':board['parameters_saved']=True
  return dict(**copy.deepcopy(board),accepted=True)
 if path=='/api/servos': return {'device_id':'fixture','accepted':True,'protection':{'current_limit_a':body.get('current_limit_a',[5]*5),'enabled':body.get('enabled',True)},'power_mode':body.get('mode'),'pwm_frequency_hz':body.get('frequency_hz'),'enabled':False}
 raise RuntimeError('mock unhandled '+path)
a.transport=transport
a.state=lambda:{'source':'live','link':{'connected':True,'device_id':'fixture','url':'http://127.0.0.1','age_ms':50,'rssi_dbm':-52},'transport':{'mean_rtt_ms':14},'servo_group':{'power_mode':'battery','battery_valid':True,'pack_v':7.84,'cell1_v':3.92,'cell2_v':3.92},'status_leds':{'onboard_rgb':[0,102,0],'external_rgb':[0,40,102]},'protection':{'latched':False},'motion':{'pwm_enabled':False,'active':motion_runtime['active'],'boot_id':17,'fresh':True,'parameter_revision':board['parameter_revision'],'session_id':42,'pulse_us':[1500,1490,1510,1505,0]},'channels':[{'id':i,'current_a':round(.1+i*.02,2),'valid':True} for i in range(5)],'telemetry':{'imu_valid':True,'imu_age_ms':20,'rpy':[1,2,3],'gyro':[0.01,0.02,0.03],'temperature_c':26},'power':{'pack_v':7.84,'total_current_a':.7}}
param={'min_angle':1000,'neutral':2048,'max_angle':3000,'min_pulse_us':1000,'max_pulse_us':2001}
a.read_ptk=lambda b:{'servo':b['servo'],'valid':True,'snapshot_id':'s'+str(b['servo']),'parameters':copy.deepcopy(param)}
a.change_ptk=lambda b,restore=False:{'snapshot':{'servo':b['servo'],'valid':True,'snapshot_id':'s'+str(b['servo']),'parameters':copy.deepcopy(param)}}
a.servo_live.handle=lambda b:{'id':'session','servo':b['servo'],'parameters':copy.deepcopy(param),'active':b['action']!='stop'}
a.motion.mount=lambda body=None:{'device_id':'fixture','boot_id':17,'angles_deg':(body or {}).get('angles_deg',[0,0,0])}
a.save_servo_identity=lambda b:{'ok':True}
lamps=[{'channel':i,'enabled':i in (1,2,3,5,6,7),'label':'H'+str(i),'frequency_hz':10+i,'duty':.2,'position_m':[0,0,0]} for i in range(1,11)]
a.beacon.snapshot=lambda:{'plan':copy.deepcopy(lamps),'target':{},'connected':True,'station':{'draft':{'decoder':{'window_s':.75,'update_interval_ms':100}}}}
a.beacon.connect=lambda *args,**kwargs:{'connected':True}
a.beacon.save=lambda *args,**kwargs:{}
a.beacon.command=lambda *args,**kwargs:{}
sample={'available':True,'state':'idle','device_id':'fixture','boot_id':17,'session_id':2,'beacon_receipt_version':1,'beacon':{'connected':True,'device_id':'r8','readback':{'mode':'off','timing_fault':False}},'job':{}}
a.pool_sample.snapshot=lambda:copy.deepcopy(sample)
sample.update(capture_schema=2,sample_led_policy_version=3,imu_count=0,eye0_count=0,eye1_count=0,depth_count=0)
def sample_command(b,epoch):
 action=b['action']
 if action=='start':sample['state']='recording'
 if action=='start_lights':sample['state']='countdown'
 if action=='clear_empty':sample['state']='idle'
 if action=='cancel':sample['state']='complete'
 if action=='export':sample['job']={'state':'done','raw_verified':True,'device_id':'fixture','boot_id':17,'session_id':2}
 return copy.deepcopy(sample)
a.pool_sample.command=sample_command
a.pool_test.snapshot=lambda:{'applied':True,'beacons':[x for x in lamps if x['enabled']],'eyes':[{'label':'左眼','address':'0x44','online':True,'fresh':False,'frame_hz':80,'sample_rate_low':True,'rows':[]},{'label':'右眼','address':'0x45','online':True,'fresh':True,'frame_hz':120,'sample_rate_low':False,'rows':[]}]}
a.pool_test.apply=lambda b:a.pool_test.snapshot()
a.flap_center.snapshot=lambda:{'active':False}
a.ptk_backups=lambda:[{'servo':0,'name':'fixture-backup','device_id':'fixture'}]
S.station.board_command=lambda b:{'accepted':True}

print('READY',flush=True)
try:S.serve_forever()
finally:a.stop.set();S.server_close()
