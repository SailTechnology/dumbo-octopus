"""Pure forward monitor; sensor support is not an accuracy guarantee."""
import math

def finite(x):
    try: return math.isfinite(float(x))
    except (TypeError, ValueError): return False

class HealthMonitor:
    def __init__(self, boot='unknown'):
        if boot not in ('known','unknown'): raise ValueError('boot must be known or unknown')
        self.boot=boot; self.now=None; self.last_state=None; self.last_state_event=None
        self.optical=None; self.imu=None; self.pressure=None; self.observability_supported=False
        self.initialized=False; self.clock_fault=False; self.bad_state=False; self.state_time_missing=False
    def step(self, now, *, state=None, state_s=None, initialized=False, optical_s=None,
             optical_horizontal_support=None, imu_s=None, pressure_s=None):
        if not finite(now): raise ValueError('nonfinite clock')
        now=float(now)
        if self.now is not None and now < self.now: self.clock_fault=True
        self.now=now
        for name, ts in (('optical',optical_s),('imu',imu_s),('pressure',pressure_s)):
            if ts is not None:
                if not finite(ts) or float(ts)>now+1e-9 or (getattr(self,name) is not None and float(ts)<getattr(self,name)):
                    self.clock_fault=True
                else:
                    setattr(self,name,float(ts))
                    if name=='optical': self.observability_supported=(optical_horizontal_support is True)
        if initialized: self.initialized=True
        if state is not None or state_s is not None:
            self.state_time_missing=not finite(state_s)
            if not self.state_time_missing:
                ts=float(state_s)
                if ts>now+1e-9 or (self.last_state_event is not None and ts<self.last_state_event):
                    self.clock_fault=True
                else:
                    self.last_state_event=ts
                    self.bad_state=not (state is not None and len(state)==5 and all(finite(v) for v in state))
                    if not self.bad_state: self.last_state=ts
        reasons=[]
        if self.clock_fault: reasons.append('time_regression_or_future_input')
        if self.state_time_missing: reasons.append('state_timestamp_missing')
        if self.bad_state: reasons.append('nonfinite_state')
        if self.initialized and (self.last_state is None or now-self.last_state>0.5+1e-9): reasons.append('state_stale_or_missing')
        for name in ('optical','imu','pressure'):
            v=getattr(self,name)
            if v is None or now-v>0.5+1e-9: reasons.append(name+'_stale_or_missing')
        if not self.initialized: reasons.append('initialization_pending')
        if self.initialized and self.boot=='unknown': reasons.append('unknown_boot_qualification_unverified')
        if self.initialized and not self.observability_supported: reasons.append('horizontal_support_insufficient')
        if self.clock_fault or self.bad_state or self.state_time_missing or 'state_stale_or_missing' in reasons: status='INVALID'
        elif not self.initialized: status='WAIT_INIT'
        elif reasons: status='DEGRADED'
        else: status='TRACKING'
        warnings=[]
        if self.boot=='unknown': warnings.append('unknown_boot_gap_bounds_competing_direction_unverified')
        return dict(time_s=now,status=status,reasons='|'.join(reasons),warnings='|'.join(warnings),boot=self.boot,
                    motion_test_ready=False,observability_supported=self.observability_supported and self.optical is not None and now-self.optical<=.5+1e-9,
                    optical_age_s=None if self.optical is None else now-self.optical,imu_age_s=None if self.imu is None else now-self.imu,
                    pressure_age_s=None if self.pressure is None else now-self.pressure,state_age_s=None if self.last_state is None else now-self.last_state)
