"""Guided 60 s static/move capture for offline gyro matrix calibration.

--probe is read-only. --run assumes the operator follows the printed physical
protocol. --export-only retrieves an existing frozen recording after an outage.
No new firmware, six-face reset, servo command or NVS write is performed.
"""
from pathlib import Path
import argparse
import hashlib
import json
import math
import sys
import time
import urllib.request


def validate_capture_completion(nav):
    """A full 60 s recording need not contain exactly 48000 samples.

    Since 0.4.4, elapsed_seconds uses the measured ESP32-relative timebase.
    Accept at most one maximum allowed sample interval past the deadline.
    The downloaded row count and last timestamp are checked separately.
    """
    elapsed = nav['elapsed_seconds']
    if (nav['state'] != 'complete' or nav['recording'] or nav['record_count'] <= 0
            or not math.isfinite(elapsed) or not 60 <= elapsed <= 60.00158):
        raise RuntimeError('Incomplete capture; available RAM data has not been overwritten')


def capture_protocol(full_intrinsics=False):
    step = 3 if full_intrinsics else 4
    move_seconds = 1.0 if full_intrinsics else 1.5
    return {'purpose': 'offline full IMU intrinsics' if full_intrinsics else 'offline gyro matrix calibration',
        'required_initial_static_seconds': 30, 'record_seconds': 60,
        'move_cues_at_record_seconds': list(range(3, 55, step)),
        'move_instruction': f'Rotate 45-90 degrees to a distinct orientation over about {move_seconds:g} s, then hold fixed until the next cue',
        'cue_instruction_zh': f'用约 {move_seconds:g} 秒平稳转动 45–90 度，然后放稳，保持到下次提示。',
        'minimum_static_poses_for_fit': 18 if full_intrinsics else 12,
        'stationary_intervals_are_operator_protocol_not_machine_proven_truth': True,
        'runtime_navigation_zero_velocity_updates_added': False}


def load_advisory_sequence(path):
    """Validate advisory commands; planned poses never become fitting truth."""
    path=Path(path)
    raw=path.read_bytes()
    value=json.loads(raw.decode('utf-8-sig'))
    if (not isinstance(value,dict) or value.get('record_seconds')!=60 or value.get('static_pose_count')!=19
            or value.get('move_duration_s')!=1 or not isinstance(value.get('moves'),list)
            or len(value['moves'])!=18):
        raise ValueError('Expected the 60s / 19-pose / 18-move advisory sequence')

    def direction(v):
        result=[float(x) for x in v]
        if len(result)!=3 or not all(math.isfinite(x) for x in result) or abs(sum(x*x for x in result)-1)>1e-6:
            raise ValueError('Advisory gravity direction must be a finite unit vector')
        return result

    initial=direction(value['initial_gravity_direction']);current=initial
    sanitized=[]
    for i,move in enumerate(value['moves']):
        axis=move['body_axis'];angle=float(move['signed_angle_deg']);cue_time=float(move['move_cue_s'])
        if (axis not in ('X','Y','Z') or not math.isfinite(angle) or not 45<=abs(angle)<=90
                or not math.isfinite(cue_time) or abs(cue_time-(3+3*i))>1e-6
                or move['pose_number']!=i+2):
            raise ValueError('Invalid advisory axis, angle, pose number or cue time')
        expected=direction(move['expected_gravity_direction'])
        unit=[1. if j=='XYZ'.index(axis) else 0. for j in range(3)]
        cross=[unit[1]*current[2]-unit[2]*current[1],unit[2]*current[0]-unit[0]*current[2],
               unit[0]*current[1]-unit[1]*current[0]]
        c=math.cos(math.radians(angle));s=math.sin(math.radians(angle));dot=sum(a*b for a,b in zip(unit,current))
        predicted=[c*current[j]-s*cross[j]+(1-c)*dot*unit[j] for j in range(3)]
        if sum((a-b)**2 for a,b in zip(expected,predicted))>1e-10:
            raise ValueError('Advisory gravity directions do not match the relative body-axis commands')
        sanitized.append({'pose_number':i+2,'move_cue_s':cue_time,'body_axis':axis,
                          'signed_angle_deg':angle,'expected_gravity_direction':expected})
        current=expected
    return {'record_seconds':60,'static_pose_count':19,'move_duration_s':1,
            'initial_gravity_direction':initial,'moves':sanitized,
            'source_sha256':hashlib.sha256(raw).hexdigest(),
            'angles_and_directions_are_advisory_not_measurements':True,
            'planned_targets_supplied_to_fitter':False}


def advisory_instruction(move):
    vector=', '.join(f'{v:+.2f}' for v in move['expected_gravity_direction'])
    return (f"绕 IMU {move['body_axis']} 轴约 {move['signed_angle_deg']:+.0f}°，用约 1 秒平稳转动后放稳；"
            f"目标重力方向约 [{vector}]，保持到下次提示。")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--probe',action='store_true')
    mode.add_argument('--run',action='store_true')
    mode.add_argument('--export-only',action='store_true')
    mode.add_argument('--preview-sequence',type=Path,help='Print advisory sequence offline; no device connection')
    parser.add_argument('--url',default='http://172.20.10.11')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--joint-intrinsics',action='store_true',
        help='With --run: 18 move cues and raw accelerometer + gyro matrix fitting; no parameters are applied')
    parser.add_argument('--sequence-json',type=Path,
        help='Optional advisory body-axis sequence, only with --run --joint-intrinsics; angles are never fitted as truth')
    args=parser.parse_args();base=args.url.rstrip('/')
    if args.joint_intrinsics and not args.run:
        parser.error('--joint-intrinsics requires --run; saved CSV can be fitted using fit_imu_intrinsics.py')
    if args.sequence_json and not (args.run and args.joint_intrinsics):
        parser.error('--sequence-json requires --run --joint-intrinsics')
    sequence=None
    if args.preview_sequence or args.sequence_json:
        try:sequence=load_advisory_sequence(args.preview_sequence or args.sequence_json)
        except (ValueError,TypeError,KeyError,OSError) as error:parser.error(str(error))
    if args.preview_sequence:
        print('19 姿态动作建议；X/Y/Z 为 IMU 坐标，需要与机械轴核对。目标角度和方向不会作为标定测量。',flush=True)
        print(f"起始重力方向约 {sequence['initial_gravity_direction']}；仅预览，没有连接设备。",flush=True)
        for move in sequence['moves']:
            print(f"{move['move_cue_s']:5.1f}s，第 {move['pose_number']} 个姿态：{advisory_instruction(move)}",flush=True)
        return
    client=urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def status():
        with client.open(base+'/api/status',timeout=5) as response:return json.load(response)

    def action(name):
        request=urllib.request.Request(base+'/api/nav',json.dumps({'action':name}).encode(),
                 {'Content-Type':'application/json'},method='POST')
        with client.open(request,timeout=5) as response:return json.load(response)

    state=status();nav=state['navigation']
    if args.probe:
        print(json.dumps({'version':state['version'],'uptime_ms':state['uptime_ms'],
          'sensor_ready':nav['sensor_ready'],'fresh':nav['fresh'],'state':nav['state'],
          'record_count':nav['record_count'],'accel_calibrated_saved':nav['accelerometer_six_face_calibrated'],
          'odr_hz':nav['odr_hz'],'observed_rate_hz':nav.get('observed_rate_hz'),
          'timebase_ready':nav.get('timebase_ready'),'csv_time_basis':nav.get('csv_time_basis'),
          'leds_enabled':state['status_leds']['enabled']},indent=2))
        return
    if nav['recording'] or nav['calibrating'] or nav['accel_calibrating']:
        raise RuntimeError('A device operation is already active; the capture was not started')
    if not (nav['fresh'] and nav['sensor_ready'] and nav['numerical_selftest_passed']):
        raise RuntimeError('IMU not ready')
    if nav['odr_hz']!=800 or not nav['accelerometer_six_face_calibrated'] or state['servo_pwm_enabled']:
        raise RuntimeError('Need 800 Hz, existing accelerometer calibration and disabled servo PWM')
    root=Path(__file__).resolve().parents[3]
    folder=args.output or root/'outputs/controller_navigation_20261020'/time.strftime('gyro_matrix_capture_%Y%m%d_%H%M%S')
    folder.mkdir(parents=True,exist_ok=False)

    def save(name,value):
        (folder/name).write_text(json.dumps(value,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')

    def download(name):
        partial=folder/(name+'.part');received=0;next_report=2_000_000
        with client.open(base+'/api/nav.csv',timeout=8) as response,partial.open('wb') as stream:
            while True:
                chunk=response.read(65536)
                if not chunk:break
                stream.write(chunk);received+=len(chunk)
                if received>=next_report:
                    print(f'CSV 已接收 {received/1e6:.1f} MB',flush=True);next_report+=2_000_000
        partial.replace(folder/name)
        return received

    def cue(message):
        print(message,flush=True)
        if sys.platform=='win32':
            import winsound
            winsound.Beep(1000,100)

    save('before_capture.json',state)
    if args.export_only:
        if not nav['record_count']:raise RuntimeError('No recording is available to export')
        size=download('inertial_60s.csv');save('export_only.json',{'bytes':size,'guided_protocol_observed':False})
        print(str(folder.resolve()),flush=True);return
    if nav['record_count']:
        print('先导出设备上已有的记录。',flush=True)
        download('previous_recording.csv')
    protocol=capture_protocol(args.joint_intrinsics)
    if sequence:
        protocol['advisory_sequence']=sequence
        protocol['planned_targets_supplied_to_fitter']=False
    save('protocol.json',protocol)
    print('请放稳主板，先保持静止约 30 秒；启动提示后继续保持到第一声换姿态提示。',flush=True)
    action('calibrate');deadline=time.monotonic()+80;last_uptime=state['uptime_ms']
    while time.monotonic()<deadline:
        time.sleep(1);state=status();nav=state['navigation']
        if state['uptime_ms']<last_uptime:raise RuntimeError('Device restarted during calibration')
        last_uptime=state['uptime_ms']
        print(f"静置校准 {nav['calibration_seconds']:.0f}/30 秒",flush=True)
        if nav['calibrated'] and not nav['calibrating']:break
    else:raise RuntimeError('Fixed-board calibration did not become ready')
    save('calibration.json',state)
    if sequence:
        measured=nav['calibration_accel_mean_mps2'];norm=math.sqrt(sum(v*v for v in measured))
        if norm<=0 or not math.isfinite(norm):raise RuntimeError('Invalid initial gravity measurement; recording was not started')
        cosine=sum(a*b/norm for a,b in zip(measured,sequence['initial_gravity_direction']))
        if cosine<math.cos(math.radians(20)):
            raise RuntimeError('Initial IMU gravity direction differs from the advisory start by over 20 degrees; recording was not started')
    cue('静置校准完成，即将记录。保持当前姿态。')
    action('record');schedule=protocol['move_cues_at_record_seconds'];index=0;observations=[]
    deadline=time.monotonic()+85;consecutive_network_errors=0;seen_recording=False
    while time.monotonic()<deadline:
        time.sleep(.2)
        try:state=status();consecutive_network_errors=0
        except (OSError,TimeoutError) as error:
            consecutive_network_errors+=1
            save('network_observation_error.json',{'count':consecutive_network_errors,'error':str(error),
                  'record_not_restarted':True,'recovery':'Use --export-only after reconnecting'})
            if consecutive_network_errors>=3:raise
            continue
        nav=state['navigation']
        if state['uptime_ms']<last_uptime:raise RuntimeError('Device restarted during recording')
        last_uptime=state['uptime_ms'];elapsed=nav['elapsed_seconds']
        seen_recording|=nav['recording']
        if nav['recording'] and index<len(schedule) and elapsed>=schedule[index]:
            instruction=advisory_instruction(sequence['moves'][index]) if sequence else protocol['cue_instruction_zh']
            cue(f"第 {index+2} 个姿态：{instruction}")
            observations.append({'pose':index+2,'record_elapsed_s':elapsed,'host_monotonic_s':time.monotonic()})
            save('actual_cues.json',observations);index+=1
        if seen_recording and not nav['recording']:break
        if not seen_recording and not nav['recording'] and time.monotonic()>deadline-82:
            raise RuntimeError('The device did not enter recording; no second start command was sent')
    save('after_recording.json',state)
    validate_capture_completion(nav)
    cue('记录完成，保持主板供电，正在导出。')
    download('inertial_60s.csv')
    try:
        if args.joint_intrinsics:
            from fit_imu_intrinsics import read_raw_csv as read_csv,fit_inertial_arrays as fit_arrays
            candidate_name='imu_intrinsics_candidate.json'
        else:
            from fit_gyro_calibration import read_csv,fit_arrays
            candidate_name='gyro_matrix_candidate.json'
        t,a,w=read_csv(folder/'inertial_60s.csv')
        if len(t)!=nav['record_count']:raise RuntimeError('Exported row count does not match the frozen recording')
        if abs(t[-1]-nav['elapsed_seconds'])>1e-5:
            raise RuntimeError('Exported time basis does not match the frozen recording')
        # time_s in 0.4.4 CSV is already corrected. Do not multiply it again
        # by record_timebase_scale when fitting the matrix.
        fit=fit_arrays(t,a,w)
        if args.joint_intrinsics:
            from fit_imu_intrinsics import build_runtime_model,read_csv_clock_contract
            try:
                fit['csv_clock_contract']=read_csv_clock_contract(folder/'inertial_60s.csv')
                fit['runtime_model']=build_runtime_model(fit,state)
            except (ValueError,KeyError) as error:fit['runtime_model_unavailable_reason']=str(error)
        save(candidate_name,fit)
        print(f"离线拟合：{fit['status']}。尚未写入设备。",flush=True)
    except ImportError:
        save('analysis_pending.json',{'reason':'NumPy/SciPy environment required; CSV is already saved'})
    print(str(folder.resolve()),flush=True)


if __name__=='__main__':main()
