"""One vertical axis in the surveyed pool frame. No transport or actuator I/O."""
from __future__ import annotations

import math


HZ_MIN, HZ_MAX, MAX_DELTA = .65, .85, .10
SLEW_HZ_S, I_MAX_HZ, VELOCITY_TAU_S = .04, .03, .45


def number(value, label, low=-math.inf, high=math.inf):
    if type(value) not in (float, int) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(label + '无效或越界')
    return float(value)


def clip(v, lo, hi):
    return min(hi, max(lo, v))


class VerticalPID:
    def __init__(self, target_z_m, *, trim_hz=.75, kp=.60, ki=0., kd=.20):
        self.target_z = number(target_z_m, '目标离底高度', 0.)
        self.trim = number(trim_hz, '现场配平拍频', HZ_MIN, HZ_MAX)
        self.kp, self.ki, self.kd = (number(k, name, 0, upper) for k,name,upper in
            ((kp,'Kp',2.),(ki,'Ki',.25),(kd,'Kd',1.)))
        self.lo, self.hi = max(HZ_MIN,self.trim-MAX_DELTA), min(HZ_MAX,self.trim+MAX_DELTA)
        self.reset()

    def reset(self):
        self.last_t, self.vf, self.integral, self.hz = None, 0., 0., self.trim
        self.rail_time = 0.

    def step(self, time_s, z_m, vz_mps):
        t = number(time_s,'主板时刻',0)
        z, v = number(z_m,'高度'), number(vz_mps,'升速')
        dt = 0. if self.last_t is None else t-self.last_t
        if self.last_t is not None and not 0 < dt <= .65:
            raise ValueError('状态时间重复、倒退或中断')
        self.vf = v if self.last_t is None else self.vf + (-math.expm1(-dt/VELOCITY_TAU_S))*(v-self.vf)
        self.last_t = t
        error = self.target_z-z
        p, d = self.kp*error, -self.kd*self.vf
        low, high = max(self.lo,self.hz-SLEW_HZ_S*dt), min(self.hi,self.hz+SLEW_HZ_S*dt)
        # Stop winding up against either a frequency rail or the slew limiter;
        # always permit integration that unwinds an existing saturation.
        proposed = clip(self.integral+self.ki*error*dt, -I_MAX_HZ, I_MAX_HZ)
        trial = self.trim+p+proposed+d
        if not ((trial>high and error>0) or (trial<low and error<0)):
            self.integral = proposed
        raw = self.trim+p+self.integral+d
        bounded = clip(raw,self.lo,self.hi)
        self.hz = clip(bounded,low,high)
        at_rail = ((self.hz>=self.hi-1e-6 and error>.025) or
                   (self.hz<=self.lo+1e-6 and error<-.025))
        self.rail_time = self.rail_time+dt if at_rail else 0.
        return dict(z_m=z,target_z_m=self.target_z,error_m=error,
                    vz_mps=v,filtered_vz_mps=self.vf,p_hz=p,i_hz=self.integral,d_hz=d,
                    raw_hz=raw,hz=self.hz,amplitude_limited=raw!=bounded,
                    slew_limited=self.hz!=bounded,rail_time_s=self.rail_time)


def vertical_observation(snapshot):
    """Fail closed. Bounds below are commissioning gates, not accuracy claims."""
    stream = snapshot.get('stream') or {}
    diag, e = stream.get('diagnostics') or {}, snapshot.get('estimate') or {}
    if (snapshot.get('active') is not True or snapshot.get('initializing') or
        snapshot.get('mode')!='moving_eyes' or diag.get('fusion_ready') is not True or
        e.get('initialized') is not True or e.get('valid') is False or e.get('needs_reinitialize') or
        not stream.get('epoch') or stream['epoch']!=e.get('epoch')):
        raise ValueError('融合未就绪或时基已失效')
    local_age = number(snapshot.get('imu_age_s'),'IMU接收龄期',0,.35)
    sample_age = number(diag.get('sample_age_s'),'板端样本龄期',-.01,.35)
    if local_age+max(0.,sample_age)>.35:
        raise ValueError('IMU采样滞后')
    if e.get('prediction_only') is not False:
        raise ValueError('仅惯性预测，无可用光学约束')
    t = number(e.get('time_s'),'融合时刻',0)
    optical_age = number(e.get('optical_age_s'),'光学窗中心龄期',0,1.35)
    number(e.get('geometry_measurement_time_span_s'),'双眼方位观测时间差',0,.30)
    sensitivity = number(e.get('vertical_sensitivity_rad_m'),'高度方向几何灵敏度',.15)
    lamps=set()
    for eye in e.get('eye_quality',{}).values():
        if eye.get('valid') is True:
            age=t-number(eye.get('time_s'),'方向时刻',0)
            number(age,'独立方向龄期',0,1.35)
            lamps.update(eye.get('beacon_ids',[]))
    if len(lamps)<2 or not lamps <= {'beacon1','beacon2','beacon3','beacon5','beacon6','beacon7'}:
        raise ValueError('至少需要两盏不同且编号正确的近期有效信标')
    def component(key):
        vec=e.get(key)
        if not isinstance(vec,(tuple,list)) or len(vec)!=3:
            raise ValueError('缺少三轴量：'+key)
        return number(vec[2],key)
    sz=number(component('position_std_m'),'高度标准差',0,.06)
    sv=number(component('velocity_std_mps'),'升速标准差',0,.12)
    return dict(time_s=t,z_m=component('p_m'),vz_mps=component('v_mps'),sigma_z_m=sz,
                sigma_vz_mps=sv,optical_age_s=optical_age,imu_age_s=local_age,
                sample_age_s=sample_age,lamps=sorted(lamps),sensitivity_rad_m=sensitivity,
                optical_time_s=number(e.get('last_optical_time_s'),'有效光学时刻',0,t))
