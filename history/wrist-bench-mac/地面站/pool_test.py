"""Long-wall pool survey draft, sharing the production optical runtime."""
import copy
import math

from fusion_observations import BearingAdapter


PROFILE_ID = 'pool_long_walls_ccw_123_567_20261121'
LAMP_IDS = (1, 2, 3, 5, 6, 7)
RIM_Z_M = 1.50  # R2 rack design: pool floor to rim, not a water-level reading.
Z_REFERENCE = 'pool_floor_z_up'
TEST_Z_RANGE_M = (.10, RIM_Z_M-.10)


def profile(wall_offset_m=0.):
    if type(wall_offset_m) not in (int,float) or not math.isfinite(wall_offset_m) or not 0 <= wall_offset_m < 1.15:
        raise ValueError('对称内移量须非负，且小于池宽的一半 1.15 m')
    # Viewed from +Z: travel along +X at Y=0, then along -X on the far wall.
    lamps=[]
    for ch,x,z,f in zip(LAMP_IDS,(.85,2.35,3.85,3.85,2.35,.85),(.60,.90,.60,.60,.90,.60),(8,13,18,22.5,28.5,33)):
        y=wall_offset_m if ch<=3 else 2.3-wall_offset_m
        lamps.append(dict(id=f'beacon{ch}',label=f'ID{ch} '+('高位' if z==.9 else '低位'),channel=ch,
                          enabled=True,frequency_hz=f,position_m=[x,y,z]))
    return dict(id=PROFILE_ID,length_m=4.7,width_m=2.3,rim_z_m=RIM_Z_M,z_reference=Z_REFERENCE,
        wall_offset_m=float(wall_offset_m),
        origin='安装灯的长边左端为X=0，沿长边向右为+X；安装侧内壁为Y=0，朝池内为+Y；池底Z=0',
        source='2026-11-21：俯视逆时针 123 / 567，两长边各三灯，池底以上高0.90、低0.60 m。'
               '沿用原池的三个X站位及中高两端低，Y为贴壁近似；起点、各发光中心及通道须逐灯实测。',
        beacons=lamps)


class PoolTest:
    def __init__(self,app):self.app=app

    def apply(self,payload):
        p=profile(payload.get('wall_offset_m',0.))
        app=self.app;station=app.server.station
        app.busy();station.busy()
        if app.beacon.continuous or app.beacon.status.get('active') or app.beacon.status.get('running'):
            raise RuntimeError('请先停止信标输出，再更新本次测试灯位和载频')
        layout=copy.deepcopy(app.workspace.layout)
        layout.update(origin=p['origin'],bounds=dict(x_min=0.,x_max=4.7,y_min=0.,y_max=2.3),snap_m=.05,
                      pool_dimensions_m=[p['length_m'],p['width_m'],p['rim_z_m']])
        layout=app.workspace.validate_layout(layout)
        draft=copy.deepcopy(station.draft)
        draft.update(name='两长边六灯水池测试 · 123 / 567',installation='moving_eyes',pool=copy.deepcopy(p))
        old={b['id']:b for b in draft['beacons']}
        draft['beacons']=[{**old.get(b['id'],{}),**copy.deepcopy(b)} for b in p['beacons']]
        for row in draft['beacons']:
            prior=old.get(row['id'],{})
            if prior.get('enabled') and prior.get('channel')==row['channel']:
                row['frequency_hz']=prior['frequency_hz']
        draft['beacons'] += [{**copy.deepcopy(b),'enabled':False} for b in old.values() if b['id'] not in {x['id'] for x in p['beacons']} and b['channel'] not in LAMP_IDS]
        draft['decoder'].update(source='configured_beacons',window_s=.75,update_interval_ms=100)
        # Layout does not select a new attitude estimator or invalidate an A/B choice.
        draft['geometry_confirmed']=False
        draft['geometry_source']=p['source']+'；眼—IMU外参与方向模型仍按实测标定工程核验'
        # Pool-frame coordinates changed: an old starting pose must be measured
        # again, and a confirmed direction model is never invented by a preset.
        draft['initial']['confirmed']=False
        station.save_draft(draft)
        app.workspace.store.save('layout',layout);app.workspace.layout=layout
        app.workspace.event('两长边六灯草案已载入',detail='短边不启用；坐标、初态待复测，载频未下发')
        return self.snapshot()

    def snapshot(self):
        app=self.app;station=app.server.station
        with station.lock:
            draft=copy.deepcopy(station.draft)
            config,missing,ready=station._build()
        selected=draft.get('pool') or profile()
        monitor=app.server.monitor
        raw=monitor.snapshot(0,monitor.generation)
        runtime=monitor.fusion.snapshot()
        adapter=BearingAdapter(config)
        enabled_frequencies=[b['frequency_hz'] for b in draft['beacons']
                             if b.get('enabled') and type(b.get('frequency_hz')) in (int,float)
                             and math.isfinite(b['frequency_hz']) and b['frequency_hz']>0]
        highest_hz=max(enabled_frequencies,default=None)
        metadata=(raw.get('eyes') or {}).get('eyes') or []
        board_eyes=(raw.get('board') or {}).get('eyes') or {}
        board_fresh=bool(raw.get('connected') and type(raw.get('age_ms')) in (int,float)
                         and 0<=raw['age_ms']<2500)
        eyes=[]
        for eye in draft['eyes']:
            index=eye['hardware_eye_index']
            def hardware_index(item,pos):
                if type(item.get('index')) is int:return item['index']
                if type(item.get('eye')) is int:return item['eye']
                if type(item.get('address')) is int:return item['address']-0x44
                return pos
            meta=next((item for pos,item in enumerate(metadata)
                       if isinstance(item,dict) and hardware_index(item,pos)==index),{})
            # compact telemetry uses two parallel arrays; legacy /api/eyes uses
            # per-eye freshness/age fields.  Unknown never means online or low rate.
            online=None;frame_hz=None
            online_values=board_eyes.get('online') if isinstance(board_eyes,dict) else None
            rate_values=board_eyes.get('frame_hz') if isinstance(board_eyes,dict) else None
            if board_fresh and isinstance(online_values,list) and index<len(online_values):
                if type(online_values[index]) is bool: online=online_values[index]
                if online and isinstance(rate_values,list) and index<len(rate_values): frame_hz=rate_values[index]
            elif board_fresh and meta.get('online') is False:
                online=False
            elif board_fresh and meta.get('fresh') is True and type(meta.get('age_ms')) in (int,float) and 0<=meta['age_ms']<250:
                online=meta.get('online') if type(meta.get('online')) is bool else None
                if online: frame_hz=meta.get('frame_hz')
            if type(frame_hz) not in (int,float) or not math.isfinite(frame_hz) or frame_hz<0: frame_hz=None
            rate_low=(frame_hz < 3*highest_hz) if frame_hz is not None and highest_hz is not None else None
            decoded=next((x for x in raw.get('codes',{}).get('eyes',[]) if x.get('eye')==index),{})
            fresh=bool(raw.get('connected') and decoded.get('valid'))
            observations={}
            if fresh:
                try:
                    batch=adapter.from_decoded(decoded,eye['id'],runtime.get('stream',{}).get('epoch') or 'optical_preview')
                    observations={o['beacon_id']:o for o in batch['observations']}
                except (ValueError,KeyError,TypeError):
                    observations={}  # Carrier detection does not require an angular calibration.
            rows=[]
            for i,beacon in enumerate(b for b in draft['beacons'] if b['enabled']):
                entry=next((x for x in decoded.get('ids',[]) if x.get('id')==i+1 and x.get('frequency_hz')==beacon['frequency_hz']),{}) if fresh else {}
                obs=observations.get(beacon['id'],{}) if entry else {}
                ray=obs.get('direction_eye') if obs.get('candidate_valid') else None
                rows.append(dict(id=beacon['id'],label=beacon['label'],frequency_hz=beacon['frequency_hz'],
                    carrier_checked=bool(entry),detected=bool(entry.get('present')),amplitude_abcd_mv=[x*1000 for x in entry['amplitude_abcd_v']] if entry.get('amplitude_abcd_v') else None,
                    total_amplitude_mv=entry.get('sum_amplitude_v',0)*1000 if entry else None,
                    snr=entry.get('amplitude_to_uncertainty'),direction_valid=bool(obs.get('valid')),
                    direction_reference_deg=[math.degrees(math.atan2(ray[0],ray[2])),math.degrees(math.atan2(ray[1],ray[2]))] if ray else None,
                    reason=obs.get('reason') if fresh else decoded.get('reason','not_connected')))
            eyes.append(dict(id=eye['id'],label=eye['label'],address=f'0x{0x44+index:02X}',
                             online=online,frame_hz=frame_hz,highest_frequency_hz=highest_hz,
                             sample_rate_low=rate_low,fresh=fresh,rows=rows))
        motion=app.motion.snapshot()
        applied=(selected.get('id')==PROFILE_ID and draft.get('pool') is not None and
                 tuple(b['channel'] for b in draft['beacons'] if b['enabled'])==LAMP_IDS)
        return dict(profile=selected,applied=applied,z_reference=Z_REFERENCE,test_z_range_m=TEST_Z_RANGE_M,
            hold=app.pool_hold.snapshot(),motion={k:motion.get(k) for k in
                ('boot_id','session_id','parameter_revision','pool_frequency_available','pool_frequency_expired','pool_frequency_active','pool_sample_ms','fresh','active')},
            beacons=[copy.deepcopy(b) for b in draft['beacons'] if b['enabled']],eyes=eyes,
            formal_ready=ready,missing=missing,recording=runtime['recording'],record_elapsed_s=runtime['record_elapsed_s'],
            imu_age_s=runtime['imu_age_s'],imu_ready=bool(runtime.get('stream',{}).get('diagnostics',{}).get('fusion_ready')),
            active=runtime['active'],estimate=runtime['estimate'],observation_update=runtime['observation_update'],
            fusion_options=draft['fusion_options'])
