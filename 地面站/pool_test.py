"""User-surveyed three-beacon pool test, sharing the real optical runtime."""
import copy
import math

from fusion_observations import BearingAdapter


PROFILE_ID = 'pool_4p7_2p3_1p1_20261030'


def profile(wall_offset_m=0.):
    if isinstance(wall_offset_m,bool) or not isinstance(wall_offset_m,(int,float)) or not math.isfinite(wall_offset_m) or not 0 <= wall_offset_m < 2.3:
        raise ValueError('灯距安装侧内壁应为0～2.3 m之间的有限数值')
    return dict(id=PROFILE_ID,length_m=4.7,width_m=2.3,depth_m=1.1,
        water_surface_z_m=1.1,wall_offset_m=float(wall_offset_m),
        origin='安装灯的长边左端为X=0，沿长边向右为+X；安装侧内壁为Y=0，朝池内为+Y；池底Z=0',
        source='用户2026-10-30提供池尺寸、灯位及从右向左ID1/2/3；用户确认几乎贴壁，Y=0近似；可按现场发光中心偏移修正',
        beacons=[dict(id='beacon1',label='ID1 右灯',channel=1,enabled=True,frequency_hz=8.,position_m=[3.85,float(wall_offset_m),.4]),
                 dict(id='beacon2',label='ID2 中灯',channel=2,enabled=True,frequency_hz=13.,position_m=[2.35,float(wall_offset_m),.9]),
                 dict(id='beacon3',label='ID3 左灯',channel=3,enabled=True,frequency_hz=18.,position_m=[.85,float(wall_offset_m),.4])])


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
                      pool_dimensions_m=[4.7,2.3,1.1],water_surface_z_m=1.1)
        layout=app.workspace.validate_layout(layout)
        draft=copy.deepcopy(station.draft)
        draft.update(name='4.7×2.3×1.1 m 三灯水池测试',installation='moving_eyes',pool=copy.deepcopy(p))
        old={b['id']:b for b in draft['beacons']}
        draft['beacons']=[{**old.get(b['id'],{}),**copy.deepcopy(b)} for b in p['beacons']]
        draft['beacons'] += [{**copy.deepcopy(b),'enabled':False} for b in old.values() if b['id'] not in {x['id'] for x in p['beacons']} and b['channel'] not in (1,2,3)]
        draft['decoder'].update(source='configured_beacons',window_s=.75,update_interval_ms=100)
        draft['fusion_options'].update(attitude_mode='imu_relative')
        draft['geometry_confirmed']=False
        draft['geometry_source']=p['source']+'；眼—IMU外参与方向模型仍按实测标定工程核验'
        # Pool-frame coordinates changed: an old starting pose must be measured
        # again, and a confirmed direction model is never invented by a preset.
        draft['initial']['confirmed']=False
        station.save_draft(draft)
        app.workspace.store.save('layout',layout);app.workspace.layout=layout
        app.workspace.event('本次三灯水池场地已更新',detail='ID1右／ID2中／ID3左；8/13/18Hz为本地计划，须下发并核对回读')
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
        eyes=[]
        for eye in draft['eyes']:
            index=eye['hardware_eye_index']
            decoded=next((x for x in raw.get('codes',{}).get('eyes',[]) if x.get('eye')==index),{})
            fresh=bool(raw.get('connected') and decoded.get('valid'))
            observations={}
            if fresh:
                try:
                    batch=adapter.from_decoded(decoded,eye['id'],runtime.get('stream',{}).get('epoch') or 'optical_preview')
                    observations={o['beacon_id']:o for o in batch['observations']}
                except (ValueError,KeyError,TypeError):
                    fresh=False
            rows=[]
            for i,beacon in enumerate(b for b in draft['beacons'] if b['enabled']):
                entry=next((x for x in decoded.get('ids',[]) if x.get('id')==i+1),{}) if fresh else {}
                obs=observations.get(beacon['id'],{})
                ray=obs.get('direction_eye') if obs.get('candidate_valid') else None
                rows.append(dict(id=beacon['id'],label=beacon['label'],frequency_hz=beacon['frequency_hz'],
                    detected=bool(entry.get('present')),amplitude_abcd_mv=[x*1000 for x in entry['amplitude_abcd_v']] if entry.get('amplitude_abcd_v') else None,
                    total_amplitude_mv=entry.get('sum_amplitude_v',0)*1000 if entry else None,
                    snr=entry.get('amplitude_to_uncertainty'),direction_valid=bool(obs.get('valid')),
                    direction_reference_deg=[math.degrees(math.atan2(ray[0],ray[2])),math.degrees(math.atan2(ray[1],ray[2]))] if ray else None,
                    reason=obs.get('reason') if fresh else decoded.get('reason','not_connected')))
            eyes.append(dict(id=eye['id'],label=eye['label'],address=f'0x{0x44+index:02X}',fresh=fresh,rows=rows))
        return dict(profile=selected,applied=selected.get('id')==PROFILE_ID and draft.get('pool') is not None,
            beacons=[copy.deepcopy(b) for b in draft['beacons'] if b['enabled']],eyes=eyes,
            formal_ready=ready,missing=missing,recording=runtime['recording'],record_elapsed_s=runtime['record_elapsed_s'],
            imu_age_s=runtime['imu_age_s'],imu_ready=bool(runtime.get('stream',{}).get('diagnostics',{}).get('fusion_ready')),
            active=runtime['active'],estimate=runtime['estimate'],observation_update=runtime['observation_update'],
            fusion_options=draft['fusion_options'])
