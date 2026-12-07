"""Single-owner incremental engine with separate arrival and estimate timestamps.

The retained filter is unchanged. HTTP pressure is a distinct quality source;
no fictitious D1/D2 records are constructed. Run only in the numerical worker.
"""
import hashlib
import io
import math
import os
import sys
import time

for _key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_key] = '1'
sys.dont_write_bytecode = True
from .paths import MODEL, MODEL_SHA
from .publication import age_output

from .algorithm.navigation import CausalNavigator, PressureBuffer, StreamFault, np, pd
from .algorithm.assets import read, verify_bundle
from . import fast_frontend


def warmup():
    verify_bundle()
    fast_frontend.warmup()


def clean(v):
    if isinstance(v, dict): return {str(k): clean(x) for k, x in v.items()}
    if isinstance(v, (tuple, list)): return [clean(x) for x in v]
    if isinstance(v, np.generic): v = v.item()
    if isinstance(v, float) and not math.isfinite(v): return None
    return v


class ApiPressureBuffer(PressureBuffer):
    """Same causal spike rule, applied to qualified API samples, not raw ADC."""
    def push_api(self, t, sample):
        quality = sample.get('quality', {})
        if sample.get('quality_source') != 'depth_api_v1' or not (
                all(quality.get(k) is True for k in ('valid', 'started', 'prom_valid', 'device_ack'))
                and quality.get('recovering') is False):
            raise StreamFault('unqualified_pressure_api_sample')
        row = dict(t=float(t), seq=int(sample['seq']), p=float(sample['p']), temp=float(sample['temp']))
        if not all(np.isfinite([row['t'], row['p'], row['temp']])):
            raise StreamFault('nonfinite_pressure_api_sample')
        if self.raw and (row['t'] <= self.raw[-1]['t'] or row['seq'] <= self.raw[-1]['seq']):
            if all(value == self.raw[-1][key] for key, value in row.items()):
                self.duplicate_count += 1
                return False
            raise StreamFault('pressure_api_regression_or_changed_duplicate')
        row['z'] = (row['p'] - self.surface) / (self.density * 9.80665)
        row['good'] = True
        if self.raw:
            previous = self.raw[-1]
            rejected = False
            if len(self.raw) >= 2:
                triple = [self.raw[-2], previous, row]
                dt = np.diff([v['t'] for v in triple])
                seqs = np.diff([v['seq'] for v in triple])
                if np.all(seqs == 1) and np.all((dt > 0) & (dt <= .085)):
                    def spike(values, between, away):
                        left, mid, right = values
                        return abs(left-right) <= between and min(abs(mid-left), abs(mid-right)) >= away and (mid-left)*(mid-right) > 0
                    rejected = spike([v['z'] for v in triple], .05, .20) or spike([v['temp']/100 for v in triple], .1, 1.)
            self.finalized.append(dict(t=previous['t'], confirm=row['t'], valid=not rejected,
                cm=100*(previous['z']+(self.surface-self.datum)/(self.density*9.80665))))
        self.raw.append(row)
        self.raw = self.raw[-2:]
        self.finalized = [r for r in self.finalized if r['t'] >= row['t']-2.]
        return True

    def push(self, *args, **kwargs):
        raise StreamFault('raw_pressure_disabled_in_api_session')


class RealtimeSession:
    def __init__(self, config, *, startup_worker=None):
        if hashlib.sha256(MODEL.read_bytes()).hexdigest() != MODEL_SHA:
            raise ValueError('frozen model SHA mismatch')
        self.config = dict(config)
        self.boot = str(config['boot_id'])
        self.begin_us = int(config['begin_us'])
        self.pressure_mode = config.get('pressure_mode', 'raw')
        if self.pressure_mode not in ('raw', 'depth_api_v1'):
            raise ValueError('unknown pressure quality source')
        verify_bundle()
        self.nav = CausalNavigator(read('model.json'), boot_id=self.boot,
            surface_pa=config['surface_pa'], density_kg_m3=config['density_kg_m3'])
        if self.pressure_mode == 'depth_api_v1':
            self.nav.pressure = ApiPressureBuffer(config['surface_pa'], config['density_kg_m3'],
                self.nav.model['optical']['pressure_datum_pa'])
        self.raw = fast_frontend.RawStream(self.boot, self.begin_us)
        self.startup = None
        self.startup_result = None
        if self.nav.axis is None and config.get('experimental_startup') is True:
            from .algorithm.startup_worker import StartupWorker
            self.startup = startup_worker if startup_worker is not None else StartupWorker()
        self.last_arrival = None
        self.last_lower = None
        self.fault = None
        self.updates = 0
        self.last_step = None
        self.last_features = None
        self.session_id = config.get('session_id')

    def close(self):
        if self.startup is not None:
            self.startup.close()
            self.startup = None

    def invalidate(self, reason):
        self.fault = str(reason)
        self.nav.fault = self.fault

    def position_at(self, target):
        """Read-only prediction at an explicitly labelled supported board time."""
        if self.nav.output_state is None or target < self.nav.output_s:
            return None
        state, _, _ = self.nav.kernel.propagate(self.nav.output_state, self.nav.output_cov,
            self.nav.output_s, target, self.nav.imu)
        xy = self.nav.kernel.row_top(state[:2], state[4], self.nav.imu.R(target), self.nav.model)
        cm, _ = self.nav.pressure.at(target)
        if not np.isfinite(cm): return None
        return [float(xy[0]), float(xy[1]), float(self.nav.model['pool_floor']['z_offset_cm']-cm)]

    def status(self, upper, lower=None):
        lower = upper if lower is None else lower
        imu_s = self.nav.imu.latest(upper)
        target = imu_s  # Never integrate an unobserved network tail as fresh IMU.
        cm, pressure_s = self.nav.pressure.at(upper)
        health = self.nav.health.step(upper, initialized=self.nav.state is not None,
            imu_s=imu_s, pressure_s=pressure_s)
        xyz = None
        if self.fault or self.nav.fault:
            health.update(status='INVALID', reasons=self.fault or self.nav.fault)
        elif target is not None and health['status'] != 'INVALID':
            try:
                xyz = self.position_at(target)
            except StreamFault as exc:
                self.invalidate(str(exc))
                health.update(status='INVALID', reasons=self.fault)
        valid = xyz is not None and all(np.isfinite(xyz))
        result = dict(type='estimate', session_id=self.session_id, boot_id=self.boot,
            model_sha256=MODEL_SHA, position_cm=xyz if valid else None,
            position_valid=bool(valid), position_time_s=target if valid else None,
            arrival_board_upper_s=upper, arrival_board_lower_s=lower,
            position_age_upper_s=max(0., upper-target) if valid else None,
            position_age_lower_s=max(0., lower-target) if valid else None,
            optical_observation_age_s=None if self.nav.center is None else upper-self.nav.center,
            optical_release_s=self.nav.last_release, updates=self.updates,
            height_cm=None if self.fault or self.nav.fault or not np.isfinite(cm) else self.nav.model['pool_floor']['z_offset_cm']-cm,
            pressure_sample_s=pressure_s, pressure_mode=self.pressure_mode,
            heading_source=self.nav.heading_source, health=health,
            usable_for_display=bool(valid and health['status']=='TRACKING'),
            display_mode='qualified_support' if valid and health['status']=='TRACKING' else ('experimental_candidate' if valid else 'no_position'),
            motion_test_ready=False, control_eligible=False,
            last_lamp_count=(self.nav.last_raw or {}).get('n_lamps'),
            rss_used=(self.last_step or {}).get('rss_used', 0))
        if self.startup_result is not None:
            result['startup'] = {k:self.startup_result['event'].get(k) for k in ('available_s','axis_deg','reason','solve_s')}
            result['startup']['received_s'] = self.startup_result['received_s']
        return clean(result)

    def process(self, event):
        started = time.perf_counter()
        upper = self.last_arrival if self.last_arrival is not None else 0.
        lower = upper
        try:
            if self.fault: return self.status(upper)
            if str(event['boot_id']) != self.boot: raise StreamFault('boot_changed_reset_required')
            upper = float(event['now_s'])
            lower = float(event.get('arrival_lower_s', upper))
            if not math.isfinite(upper) or not math.isfinite(lower) or lower>upper or (
                    self.last_arrival is not None and upper < self.last_arrival):
                raise StreamFault('arrival_clock_regression_or_invalid_bounds')
            self.last_arrival, self.last_lower = upper, lower
            kind = event['type']
            if kind not in ('sensors','tick'): raise StreamFault('unsupported_event')
            for row in event.get('imu', []):
                t = (int(row['t_us'])-self.begin_us)*1e-6
                if t>upper+1e-9: raise StreamFault('future_imu_packet')
                self.nav.push_imu(boot_id=self.boot, time_s=t, values=row['v'], flags=row['flags'])
            if self.pressure_mode == 'depth_api_v1' and event.get('pressure'):
                raise StreamFault('raw_pressure_disabled_in_api_session')
            if self.pressure_mode == 'raw' and event.get('pressure_api'):
                raise StreamFault('api_pressure_disabled_in_raw_session')
            for row in event.get('pressure', []):
                t = (int(row['t_us'])-self.begin_us)*1e-6
                if t>upper+1e-9: raise StreamFault('future_pressure_packet')
                self.nav.push_pressure(boot_id=self.boot, time_s=t,
                    **{k:row[k] for k in ('seq','p','temp','d1','d2','reserved')})
            for row in event.get('pressure_api', []):
                t = (int(row['t_us'])-self.begin_us)*1e-6
                if t>upper+1e-9: raise StreamFault('future_pressure_api_packet')
                self.nav.pressure.push_api(t, row)
            blocks=[]
            if 'eyes' in event or 'watermark_us' in event:
                mark=int(event['watermark_us'])
                release=(mark-self.begin_us)*1e-6
                if release>upper+1e-9: raise StreamFault('future_raw_watermark')
                if upper-(self.raw.frontend.next_center+.25)>.5+1e-9:
                    raise StreamFault('raw_backlog_reset_required')
                imu_latest=self.nav.imu.latest(upper)
                if imu_latest is None or release>imu_latest+1e-9:
                    raise StreamFault('watermark_not_covered_by_arrived_imu')
                blocks=self.raw.push(event.get('eyes',[]),boot_id=self.boot,watermark_us=mark)
            for frame in blocks:
                # Preserve both old CSV boundaries; do not silently change an
                # iterative optimizer's inputs while claiming faster equality.
                frame=pd.read_csv(io.StringIO(frame.to_csv(index=False,float_format='%.17g')))
                frame=pd.read_csv(io.StringIO(frame.to_csv(index=False,float_format='%.12g')))
                if 'B_shape_weight' in frame: frame['B_shape_weight']=frame['B_shape_weight'].astype(float)
                self.last_features=frame
                if self.startup is not None and self.nav.axis is None:
                    accepted=self.startup.poll(upper)
                    if accepted is not None:
                        self.startup_result=accepted
                        self.nav.axis=np.deg2rad(accepted['event']['axis_deg'])
                        self.nav.heading_source='experimental_sensor_only_startup_v3'
                    else: self.startup.submit(self.nav.prepare(frame),upper)
                step=self.nav.step_features(frame,boot_id=self.boot,now_s=upper)
                if step['navigation'] is None: raise StreamFault(step['health']['reasons'])
                self.last_step=step
                self.updates+=1
            result=self.status(upper,lower)
        except (ValueError,TypeError,KeyError,OverflowError,RuntimeError,np.linalg.LinAlgError) as exc:
            self.invalidate(f'{type(exc).__name__}: {exc}')
            result=self.status(self.last_arrival if self.last_arrival is not None else 0.)
        elapsed=time.perf_counter()-started
        result.update(processing_ms=1000*elapsed, blocks_processed=len(blocks) if 'blocks' in locals() else 0)
        age_output(result,elapsed)
        return clean(result)
