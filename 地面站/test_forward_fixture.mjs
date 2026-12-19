import {archive} from './web/fin-mapping.js';
import {readExport} from './web/yaw-registration.js';
import {trackSheet} from './web/forward-track.js';

export function forwardFixture(recovery=false){
  const rows=[{...archive,type:'header',kind:'dumbo_board_movement_log',schema:1,device_id:'mock',
    boot_id:7,sample_hz:50,sample_first:91,sample_end:3090,
    pwm_semantics:'commanded_pulse_us_not_measured_angle',yaw_controller_id:'heading-cycle-20261218'}];
  const event=(at,detail,action='state')=>rows.push({type:'event',action,result:0,uptime_ms:10000+at,detail});
  event(0,'pwm=1 motion=1 session=9 reason=pool_trial_running');
  event(8,'trial=3 state=2 stage=7 reason=running depth_control=1','pool_trial');
  event(60000,'pwm=1 motion=0 session=9 reason=motion_centering');
  event(62000,'pwm=0 motion=0 session=9 reason=motion_complete');
  event(80000,'pwm=0 motion=0 session=9 reason=pool_trial_wait_placement');
  for(let j=0;j<3000;j++){
    rows.push({type:'sample',session:9,seq:91+j,revision:32,uptime_ms:10000+20*j,flags:103,
      controller_id:3,identification_mode:0,bench_force_frame:true,forward_request_n:j<1500?.12:.27,
      depth_error_m:[.03],yaw_error_deg:[j%2?6:-6]});
  }
  if(recovery){
    rows[0].yaw_controller_id='heading-recovery-20261218';
    for(const r of rows)if(r.type==='sample'){
      const high=r.uptime_ms>=40000,lost=high&&r.uptime_ms<45000;
      Object.assign(r,{yaw_response_dps:-12,yaw_recovery_enabled:true,yaw_lost:lost,yaw_capped:high,
        forward_fraction:lost?0:high?.5:1,cruise_refine_enabled:false,cruise_refined:false});
    }
  }
  const log=rows.map(row=>JSON.stringify(row)).join('\n'),data=readExport(log),sheet=trackSheet(data,9);
  Object.assign(sheet,{video_id:'test',calibration_id:'mock',wrist:'拆腕',net_weight_n:.08,
    fixed_camera:true,position_error_m:.01,alignment_error_ms:20,target_xy:[0,2]});
  for(const [i,level] of sheet.levels.entries()){
    level.contact_free=true;
    for(let j=0;j<=20;j++)level.points.push([13000+30000*i+j*250,2-j*.005,1+j*(i?-.05:.025)]);
  }
  return {log,sheet,data};
}
