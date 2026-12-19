"""DML1 sample pages. The public archive remains schema-1 JSONL."""
import math
import re
import struct
from zlib import crc32

PAGE_SIZE = 100
# Same field order as MOTION_FIELDS in movement_log.c. *1 is a scalar
# wrapped in a one-element array by the original JSON interface.
_LAYOUT = (
    ('Q', 'seq uptime_ms imu_sensor_time_us'),
    ('I', 'session revision imu_sample imu_saturation_events imu_timing_errors imu_invalid_frames'),
    ('I', 'yaw_trim_updates yaw_losses allocation_flags depth_rejections control_ticks missed_deadlines'),
    ('H', 'flags allocation_evaluations pwm_us*5'),
    ('B', 'controller_id identification_mode yaw_cycle_state yaw_recovery_state yaw_weak_cycles'),
    ('B', 'yaw_recheck_state yaw_recheck_step yaw_recheck_reason probe_state probe_step'),
    ('B', 'water_id water_updates water_wrist vertical_scale_identifiable'),
    ('?', 'imu_calibrated imu_intrinsics_active bench_force_frame heading_gate yaw_eq_prior_enabled yaw_dw_prior_enabled'),
    ('?', 'yaw_autotrim yaw_recovery_enabled yaw_lost yaw_capped cruise_refine_enabled cruise_refined yaw_recheck_enabled'),
    ('f', 'phase_rad frequency_hz forward_request_n forward_fraction'),
    ('f', 'yaw_response_dps yaw_bias_dps yaw_cycle_dps yaw_target_dps yaw_channel_command yaw_limit_n'),
    ('f', 'yaw_recheck_ratio yaw_recheck_drive_dps water_anchor_dps water_gain_dps'),
    ('f', 'rpy_deg*3 rate_dps*3 raw_gyro_dps*3 correction_us*3 current_a*5'),
    ('f', 'raw_accel_mps2*3 accel_mps2*3 attitude_quaternion_wxyz*4 linear_accel_world_mps2*3'),
    ('f', 'imu_temperature_c*1 gravity_mps2*1 voltage_v*1 imu_age_ms*1 imu_dt_us*1'),
    ('f', 'target_yaw_deg*1 yaw_error_deg*1 depth_m*1 depth_target_m*1 depth_error_m*1 depth_rate_mps*1'),
    ('f', 'depth_correction_us*1 depth_raw_m*1 depth_sample_age_ms*1 filtered_yaw_rate_dps*1 yaw_feedback*1'),
    ('f', 'roll_stop_deg*1 roll_arm_speed_mps*1 ramp*1 depth_integral_force_n*1 yaw_integral_moment_nm*1'),
    ('f', 'depth_target_rate_mps*1 depth_target_accel_mps2*1'),
    ('f', 'gait_parameters*12 target_wrench*5 predicted_wrench*6 allocation_residual*5'),
    ('f', 'adaptive_parameters*5 adaptive_stddev*5 adaptive_trim_deg*2'),
)
_FIELDS = [(code, *field.partition('*')[::2]) for code, line in _LAYOUT for field in line.split()]
_ROW = struct.Struct('<'+''.join(size+code for code, _, size in _FIELDS))
assert _ROW.size == 541

def _row(values):
    data = {}
    at = 0
    for code, name, size in _FIELDS:
        count = int(size or 1)
        if size:
            a = values[at:at+count]
            if code == 'f':
                data[name] = [v if math.isfinite(v) else None for v in a]
            else:
                data[name] = [v or None for v in a]  # pwm_us: stopped channels
        else:
            v = values[at]
            data[name] = None if code == 'f' and not math.isfinite(v) else v
        at += count
    data['vertical_scale_identifiable'] = bool(data['vertical_scale_identifiable'] & 1)
    data['physical_cg_identifiable'] = False
    for key in ('yaw_eq_prior_enabled','yaw_dw_prior_enabled'):
        data[key] = not data[key]  # the board stores disable flags
    if not data['yaw_response_dps']:
        for k in ('yaw_response_dps','yaw_autotrim','yaw_cycle_state','yaw_bias_dps','yaw_cycle_dps',
                  'yaw_target_dps','yaw_trim_updates','yaw_channel_command','yaw_recovery_enabled',
                  'yaw_recovery_state','yaw_lost','yaw_losses','yaw_capped','yaw_limit_n',
                  'cruise_refine_enabled','cruise_refined','yaw_weak_cycles','yaw_recheck_enabled'):
            del data[k]
    if not data.get('yaw_recheck_enabled'):
        for k in ('yaw_recheck_state','yaw_recheck_step','yaw_recheck_reason','yaw_recheck_ratio','yaw_recheck_drive_dps'):
            del data[k]
    if not data['water_id']:
        for k in ('water_id','water_wrist','water_anchor_dps','water_gain_dps','water_updates'):
            del data[k]
    if not data['probe_state']:
        del data['probe_state'],data['probe_step']
    return data


def decode_page(body, identity):
    fields = (identity or '').split(',')
    if (len(fields)!=10 or fields[0]!='DML1' or not re.fullmatch('[A-Za-z0-9_-]{1,12}',fields[1]) or
            not all(re.fullmatch('[0-9]{1,20}',v) for v in fields[2:9]) or
            not re.fullmatch('[0-9a-f]{8}',fields[9])):
        raise ValueError('运动日志二进制页头无效')
    boot, oldest, end, cursor, wrapped, gap, count = map(int,fields[2:9])
    if not (0<boot<=0xffffffff and 1<=oldest<=end+1 and oldest-1<=cursor<=end<2**64 and
            wrapped==int(oldest>1) and gap in (0,1) and 0<=count<=PAGE_SIZE and cursor-count>=oldest-1):
        raise ValueError('运动日志范围无效')
    if len(body)!=count*_ROW.size or crc32(body)!=int(fields[9],16):
        raise ValueError('运动日志二进制页面截断或 CRC 不符')
    if gap:
        raise RuntimeError('导出期间运动日志被覆盖')
    rows = [_row(row) for row in _ROW.iter_unpack(body)]
    if any(r['seq']!=cursor-count+i+1 for i,r in enumerate(rows)):
        raise ValueError('运动日志二进制序号不连续')
    return dict(device_id=fields[1],boot_id=boot,oldest_available=oldest,end=end,next=cursor,
                capacity_wrapped=bool(wrapped),gap=False,more=cursor<end,rows=rows,
                _wire=identity.encode('ascii')+b'\n'+body)
