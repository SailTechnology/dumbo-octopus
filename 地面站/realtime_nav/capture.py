"""GET-only live acquisition. Optical data are shared with BoardSession."""
import copy
from collections import deque
import http.client
import json
import math
import queue
import sys
import threading
import time
from urllib.parse import urlsplit

from .paths import PROJECT
from .clock_bridge import ClockBridge
from .pressure_api import ApiPressureAdapter

_OPTICAL = PROJECT/'firmware/controller/tools/optical_eye_viewer'
if str(_OPTICAL) not in sys.path: sys.path.append(str(_OPTICAL))
from joint_capture import JointCaptureClient


class JsonReader:
    def __init__(self,url):
        parsed=urlsplit(url)
        if parsed.scheme!='http' or not parsed.hostname or parsed.username or parsed.password:
            raise ValueError('plain bound board HTTP URL required')
        self.host,self.port=parsed.hostname,parsed.port or 80
        self.connection=None
    def get(self,path):
        if path not in ('/api/depth',):raise ValueError('read endpoint not allowed')
        if self.connection is None:self.connection=http.client.HTTPConnection(self.host,self.port,timeout=.4)
        try:
            start=time.perf_counter()
            self.connection.request('GET',path,headers={'Cache-Control':'no-cache'})
            response=self.connection.getresponse();body=response.read(250_001)
            end=time.perf_counter()
            if response.status!=200 or len(body)>250_000:raise ValueError('depth response failed or oversized')
            payload=json.loads(body)
            if not isinstance(payload,dict):raise ValueError('depth response must be object')
            return payload,start,end
        except Exception:
            self.close();raise
    def close(self):
        if self.connection is not None:self.connection.close();self.connection=None


class TimedImu(JointCaptureClient):
    def __init__(self,url,device_id,clock):
        super().__init__(url,device_id,timeout=.4)
        self.clock=clock
    def _get(self,path):
        if not path.startswith('/api/nav/frames?'):raise ValueError('read endpoint not allowed')
        start=time.perf_counter();data=super()._get(path);end=time.perf_counter()
        self.clock.observe(data['board_now_us'],start,end,data['board_boot_id'])
        return data


class BoardCapture:
    def __init__(self,app,stop,emit,initialized,diagnostics):
        self.app,self.stop,self.emit,self.initialized,self.diagnostics=app,stop,emit,initialized,diagnostics
        self.monitor=app.server.monitor
        self.device=app.device_id
        self.url=app.require_live()
        self.boot=(app.board or {}).get('boot_id')
        if type(self.boot) is not int or self.boot<=0:raise ValueError('真实主板 boot_id 尚未确认')
        self.clock=ClockBridge()
        self.imu=TimedImu(self.url,self.device,self.clock)
        self.depth=JsonReader(self.url)
        self.pressures=queue.Queue(maxsize=16)
        self.depth_error=None
        self.last_seq=None
        self.pending=deque()
        self.last_upper=None
        self.epoch=None
        self.begin=None
        self.generation=None
        self.eye_boot=None
        self.last_eye_stamp=None

    def _pressure_loop(self):
        try:
            while not self.stop.is_set():
                start=time.perf_counter()
                item=self.depth.get('/api/depth')
                self.pressures.put_nowait(item)
                self.stop.wait(max(0,.05-(time.perf_counter()-start)))
        except Exception as exc:self.depth_error=f'{type(exc).__name__}: {exc}'
        finally:self.depth.close()

    def _eye_rows(self,initial=False):
        m=self.monitor
        with m.lock:
            if m is not self.app.server.monitor:raise ValueError('monitor changed; restart observation')
            meta=copy.deepcopy(m.eyes or {})
            generation=m.generation
            if initial:
                self.generation=generation
                self.eye_boot=meta.get('boot_id')
                self.last_seq=m.cursor
                return []
            if generation!=self.generation:raise ValueError('optical epoch changed')
            if self.eye_boot is None and meta.get('boot_id') is not None:self.eye_boot=meta['boot_id']
            if self.eye_boot is not None and meta.get('boot_id')!=self.eye_boot:raise ValueError('optical boot changed')
            if meta.get('board_boot_id') not in (None,self.boot):raise ValueError('optical board boot mismatch')
            avdd=meta.get('nominal_avdd_v')
            if avdd is not None and abs(float(avdd)-2.8)>1e-6:raise ValueError('ADC reference differs from frozen model')
            rows=[]
            for row in reversed(m.frames):
                if self.last_seq is not None and row['seq']<=self.last_seq:break
                rows.append(dict(row))
                if len(rows)>2000:raise ValueError('optical host backlog')
            rows.reverse()
        for row in rows:
            if row.get('board_boot_id')!=self.boot:raise ValueError('optical record boot mismatch')
            if self.last_seq is not None and row['seq']!=self.last_seq+1:raise ValueError('optical sequence gap; explicit restart required')
            if self.last_eye_stamp is not None and row['read_us_ch'][-1]<=self.last_eye_stamp:
                raise ValueError('optical completion timestamp reversed')
            self.last_seq=row['seq'];self.last_eye_stamp=row['read_us_ch'][-1]
        return rows

    def _wait_eye_head(self):
        # BoardSession first requests the live head, which can have an arbitrary
        # sequence number. Anchor after that request, never to the initial zero.
        deadline=time.perf_counter()+2.
        while not self.stop.is_set():
            session=self.app.board_session
            with self.monitor.lock:
                ready=(session is not None and session.monitor is self.monitor
                       and session.cursor_initialized and (self.monitor.eyes or {}).get('started'))
            if ready:
                self._eye_rows(initial=True)
                return
            if time.perf_counter()>deadline:raise ValueError('双眼原始流头尚未就绪')
            self.stop.wait(.02)
        raise ValueError('采集已取消')

    def run(self,experimental_startup=False,session_id=None):
        pressure_thread=None
        try:
            initial=self.depth.get('/api/depth')
            payload=initial[0]
            # A missing water-zero is not invented; absolute pressure conversion
            # is anchored to the frozen datum, with this provenance in the log.
            surface=payload.get('surface_pa')
            density=payload.get('density_kg_m3')
            self.adapter=ApiPressureAdapter(self.device,self.boot,density,surface)
            self._wait_eye_head()
            first=self.imu.poll(max_pages=4)
            initial_reset=first.get('reset_reason')=='initial_segment'
            if (first.get('reset') and not initial_reset) or first.get('status')!='ok' or first['boot_id']!=self.boot or not first['diagnostics'].get('fusion_ready'):
                raise ValueError('原始IMU尚未就绪: '+str(first.get('reset_reason') or first.get('error') or first.get('status')))
            self.epoch=first['epoch']
            self.begin=int(first['diagnostics']['board_now_us'])
            self.initialized(dict(type='init',boot_id=self.boot,begin_us=self.begin,
                device_id=self.device,session_id=session_id,surface_pa=surface if surface is not None else 101845.5,
                density_kg_m3=density,pressure_mode='depth_api_v1',experimental_startup=bool(experimental_startup),
                pressure_surface_source='device' if surface is not None else 'frozen_absolute_pressure_datum',
                initial_imu_epoch=self.epoch))
            self.pressures.put_nowait(initial)
            pressure_thread=threading.Thread(target=self._pressure_loop,daemon=True,name='nav-pressure-get')
            pressure_thread.start()
            batch=dict(first,reset=False)  # Only the initial head is an expected reset.
            while not self.stop.is_set():
                start=time.perf_counter()
                if self.app.source!='live' or self.app.device_id!=self.device or self.monitor is not self.app.server.monitor:
                    raise ValueError('ground station device/source changed')
                if self.depth_error:raise ValueError(self.depth_error)
                if batch.get('reset') or batch.get('status')!='ok' or batch['boot_id']!=self.boot or batch['epoch']!=self.epoch:
                    raise ValueError('raw IMU session invalid: '+str(batch.get('reset_reason') or batch.get('error') or batch.get('status')))
                if batch['diagnostics'].get('backlog',0)>0:raise ValueError('IMU ring backlog; reset required')
                packets=[]
                while True:
                    try:packets.append(self.pressures.get_nowait())
                    except queue.Empty:break
                self.pending.extend(self._eye_rows())
                sampled_host=time.perf_counter()
                clock=self.clock.now(sampled_host,max_observation_age_s=.5)
                upper=clock['upper_us']
                # A tighter later RTT interval can lower its upper endpoint.
                # Retaining the prior upper endpoint is conservative, not a new
                # measurement or a rescaling of any IMU sample timestamp.
                upper=max(upper,self.last_upper if self.last_upper is not None else upper)
                self.last_upper=upper
                lower=min(clock['lower_us'],upper)
                if upper-lower>500_000:raise ValueError('clock interval too wide')
                imu=[]
                for row in batch['samples']:
                    v=[]
                    for key in ('accel_mps2','gyro_rps','raw_accel_mps2','raw_gyro_rps','attitude_quaternion'):v.extend(row[key])
                    imu.append(dict(t_us=row['board_time_us'],v=v,flags=row['flags'],seq=row['seq'],
                        sensor_time_us=row['sensor_time_us'],fifo_read_us=row['fifo_read_us'],dt_us=row['dt_us'],
                        clock_epoch=row['clock_epoch'],calibration_revision=row['calibration_revision'],
                        timebase_scale=row['timebase_scale'],timebase_rms_us=row['timebase_rms_us']))
                pressure=[];pressure_sources=[]
                for packet,requested,received in packets:
                    sample=self.adapter.push(packet,now_board_us=upper)
                    pressure_sources.append(dict(request_monotonic_s=requested,response_monotonic_s=received,payload=packet))
                    if sample is not None:pressure.append(sample)
                if len(self.pending)>1000:raise ValueError('raw ADC waiting for IMU exceeded bounded buffer')
                newest=self.imu._last_time_us
                selected=[]
                while self.pending and newest is not None and self.pending[0]['read_us_ch'][-1]<=min(newest,upper):
                    selected.append(self.pending.popleft())
                event=dict(type='sensors',boot_id=self.boot,now_s=(upper-self.begin)*1e-6,
                    host_sampled_s=sampled_host,
                    arrival_lower_s=(lower-self.begin)*1e-6,imu=imu,pressure_api=pressure,
                    source_pressure_responses=pressure_sources,
                    capture=dict(imu_epoch=self.epoch,clock_interval_us=upper-lower,
                        clock=clock,imu_diagnostics=batch['diagnostics'],pressure_statistics=dict(self.adapter.stats)))
                if selected:
                    event.update(eyes=[{k:r[k] for k in ('seq','eye','raw','read_us_ch','counter_ch')} for r in selected],
                        watermark_us=selected[-1]['read_us_ch'][-1])
                self.emit(event)
                self.diagnostics(event['capture'])
                self.stop.wait(max(0,.05-(time.perf_counter()-start)))
                if not self.stop.is_set():batch=self.imu.poll(max_pages=4)
        finally:
            self.stop.set()
            self.imu.close()
            if pressure_thread is not None:pressure_thread.join(timeout=.6)
            else:self.depth.close()
