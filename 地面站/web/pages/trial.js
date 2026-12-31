import {routeNames,routeId,routeText,checkRoute} from '../water-route.js';
import {profiles,fieldPackage,fieldProfile} from '../water-profiles.js';
import {api,bind} from '../api.js';
import {store,subscribe,fresh} from '../store.js';
import {fields,fastRatios,wristFields,wristAssistId,wristAggressionId,wristVariableId,wristDelayId,checkWrist,
  graspFields,contactFields,wristGraspId,checkGrasp,schema,checkPackage,matchesTask} from '../water-package.js';
import {waterAmplitude,wrists,protocol,taskProof,coordMap,maneuverId,maneuverTrial,fastStrokeId,c4Id,c4Sha,c5Id,c5Sha,c5Proof} from '../water-review.js';
import {mountWaterReview} from '../components/water-review.js';
import {downloadBoardLog} from './logs.js';

const reviewModes={15:'定深锁航',10:'悬停抗扰',11:'前进',16:'协同控制',12:'组合辨识',13:'辨识后锁航',14:'零差动'};
const modes={...reviewModes,16:'锁航前进',11:'前进(不锁航)'};
function taskName(id,pct){
  if(id!==11&&id!==16)return modes[id]||'项目未确认';
  if(id===16&&pct===0)return '#16 锁航 · 零推进对照（0%）';
  if(!Number.isInteger(pct)||pct<1||pct>100)return reviewModes[id]+' · 推进比例未确认';
  return modes[id]+' · 推进 '+pct+'%';
}
function ratioText(n){
  if(!Number.isFinite(n))return '未确认';
  return (Number(n.toFixed(2))===n?n.toFixed(2):String(n))+'×';
}
const usesWrist=t=>t?.wrist_assist===true||t?.wrist_grasp===true;
// A running 1.9.4 station omits new capability keys from trial readback.
const releaseOnReach=b=>b?.water_grasp_release_on_reach===true||
  (b?.water_grasp_release_on_reach===undefined&&store.state.link?.connected===true&&
   store.state.link.version==='1.9.5-n8r8'&&b?.device_id===store.state.motion?.device_id&&
   b?.boot_id===store.state.motion?.boot_id);
const reachText='上浮达到或越过目标深度即慢展释放，紫灯同步亮起';
const releaseMode=(t,board)=>t.grasp_auto_release===true?
  releaseOnReach(board)?reachText:
  (board?.water_grasp_lift==='c4-grasp-v1'||t.grasp_c4_beta_pct!==undefined?
    '稳定 1 s 确认到位，保持 5 s，紫灯后慢展释放':'到位稳定 1 s 后慢展释放'):
  t.grasp_auto_release===false?'到位保持闭合':'释放设置未确认';
const boardTaskName=(w,board)=>w.task?.wrist_grasp===true?
  `#16 抓取演示${w.task.grasp_c4_beta_pct!==undefined?' · C4 五输入 β '+w.task.grasp_c4_beta_pct+'%':''} · 主动双鳍下推 · 最多下沉 ${w.task.grasp_travel_cm} cm · 合拢 ${w.task.grasp_close_ms} ms · 水面下 ${w.task.grasp_release_cm} cm · ${releaseMode(w.task,board)}${w.task.grasp_lead_cm?' · 上浮余量 '+w.task.grasp_lead_cm+' cm':''}`:
  w.task?.wrist_assist===true?
  `#16 池底起浮 · 水面下 0.20 m · ${w.task.wrist_variable===true?'无级收腕 · 最快单拍':'固定收腕 · 扑腕单拍'} ${number(w.task.wrist_hz)} Hz · 幅度上限 ${w.task.wrist_amp_pct}% · 介入激进度 ${w.task.wrist_aggression??50}${w.task.wrist_delay_s?' · 不应期 '+w.task.wrist_delay_s+' s':''}`+
  (w.task.wrist_reverse===true?' · 注意：与本机腕向相反，2500 µs 展开':''):
  (w.task?.route_kind?routeText(w.task,w.route_step):w.task?.w480_wrist_hz?'#16 起浮至 20 cm':taskName(w.id,w.task?.forward_pct))+
  (w.task?.w480_beta_pct!==undefined?' · W480 '+(w.task.w480_wrist_hz?'整拍 '+w.task.w480_wrist_hz+' Hz · 不应期 '+(w.task.w480_delay_s??1)+' s':'展腕')+
    ' · 爆发度 '+w.task.w480_beta_pct+'% · '+(w.task.stop_at_end?'到时停机':'手动结束'):'')+
  (w.task?.maneuver===true?' · 机动优先（试验）':'')+(w.task?.fast_stroke===true?
    ' · 快拍慢回（试验） · 相位最高 '+ratioText(w.task.stroke_ratio)+' · 上浮双程 '+ratioText(w.task.lift_ratio):'');
const stages={idle:'待机',waiting_placement:'放置倒计时',running:'运行中',centering:'回中保持',
  complete:'已完成',cancelled:'已取消',failed:'试验失败'};
const failures={water_network:'九参数网络输出无效',water_imu:'陀螺持续超量程或失效',water_pressure:'压力采样不足或档位变化',depth_invalid_after_placement:'起拍时深度无效',
  depth_invalid:'深度数据无效',imu_invalid:'IMU 无效',imu_recording:'IMU 采集中',yaw_probe_imu:'IMU 超时或陀螺超量程',
  current_not_ready:'电流采样未就绪或超限',servo_uart_busy:'舵机引脚被串口占用',yaw_probe_power:'电源保护停机，请核对故障记录',
  water_sensor:'姿态或深度失效',water_heave:'升沉速度异常',water_pitch:'俯仰超限',water_tilt:'旧版倾角超限',water_depth:'深度误差超限',
  water_yaw_lost:'纠偏无有效响应',water_course:'航向误差超限',water_clearance:'鳍腕行程越界',
  water_allocator:'协同分配或模型输出无效',water_session:'控制会话异常',water_timing:'控制周期超时',water_output_busy:'输出被占用或保护未就绪',
  water_config_changed:'安装参数发生变化',motion_start_rejected:'起拍被拒绝',motion_driver_error:'PWM 驱动写入失败'};
const number=(x,n=2)=>Number.isFinite(x)?x.toFixed(n):'--';
const inputs=Object.fromEntries(Object.entries({...fields,...wristFields,...graspFields}).map(([key,[name,min,max,step]])=>
  [key,`<label>${key==='wrist_hz'?`<span id="wrist-hz-label">${name}</span>`:key==='run_s'?`<span id="run-caption">${name}</span>`:name}<input id="${key}" type="number" required min="${min}" max="${max}" step="${step}"></label>`]));
const ratioInputs=Object.entries(fastRatios).map(([key,[name,min,max,step]])=>
  `<div><label for="${key}">${name}</label><output id="${key}-value" for="${key}"></output>
    <input id="${key}" type="range" min="${min}" max="${max}" step="${step}" aria-describedby="fast-notes"></div>`).join('');
const advanced=['min_hz','max_hz','a_deg','b_deg','depth_kp','depth_ki','depth_kd','yaw_kp','yaw_kd','yaw_pct'];
const segment=(key,values,labels)=>`<div class="trial-switch trial-${key}">${values.map((v,i)=>
  `<label><input type="radio" name="${key}" value="${v}" ${i?'':'checked'}><span>${labels[v]}</span></label>`).join('')}</div>`;
const metrics=[['depth','深度 / m'],['yaw','航向 / °'],['hz','拍频 / Hz'],['elapsed','运行 / s']];
const wristMetrics=[['phase','腕部阶段'],['strokes','已完成 / 拍'],['pwm','S2 指令 / µs'],['trim','配平 / mN']];
const strokeMetrics=[['close','收腕 / ms'],['cycle','整拍 / ms'],['hz','单拍 / Hz'],['stroke','幅度 / %']];
const hasStroke=p=>Number.isInteger(p?.wrist_close_ms)&&p.wrist_close_ms>=0&&
  Number.isInteger(p.wrist_cycle_ms)&&p.wrist_cycle_ms>=p.wrist_close_ms&&
  Number.isFinite(p.wrist_stroke_pct)&&p.wrist_stroke_pct>=0&&p.wrist_stroke_pct<=100;
const wristDefaults={run_s:60,a_deg:42,depth_kp:1,depth_ki:.05,depth_kd:3.8};
const w480Defaults={depth_kp:1.8,depth_ki:.04,depth_kd:4,yaw_kp:.08,yaw_kd:.035};
const phases={delay:'启动不应期',ready:'就绪',prepare:'准备',close:'收拢',hold:'停留',open:'复展',recover:'恢复',fin:'纯鳍精调'};
const graspPhases={seek:'展腕下沉',touch:'疑似接触',grasp:'缓慢合拢',secure:'闭合保持',lift:'抓持上浮',
  arrived:'到位保持',release:'慢展释放',done:'已发释放指令并定深',missed:'未接触或过浅，展腕返回或保持'};
const timingLabels={close:'收拢',hold:'停留',open:'复展'};
const activeStages=['waiting_placement','running','centering'];
const liveMotion=m=>fresh()&&m.fresh===true&&m.device_id&&
  [m.boot_id,m.parameter_revision,m.session_id].every(Number.isInteger);
const sameContext=(b,m)=>['device_id','boot_id','session_id','parameter_revision'].every(k=>b[k]===m[k]);
const maneuverCapable=(b,id,fast)=>b?.water_maneuver===maneuverId && b.water_task_version===3 &&
  b.water_task_sha256===taskProof && (id!==16||b.water_allocator===coordMap) &&
  (!fast||b.water_fast_stroke===fastStrokeId);
const wristBase={water_task_version:3,water_task_sha256:taskProof,water_allocator:coordMap};
const assistCapability={...wristBase,water_wrist_assist:wristAssistId};
const graspCapability={...wristBase,water_wrist_grasp:wristGraspId};
const legacyAssist={...wristBase,water_wrist_assist:'r66-wrist-v1'};
const wristCapability=(t,b)=>t.wrist_grasp?graspCapability:
  b?.water_wrist_assist===legacyAssist.water_wrist_assist?legacyAssist:assistCapability;
const aggressionCapable=b=>b?.water_wrist_aggression===wristAggressionId;
const variableCapable=b=>b?.water_wrist_variable===wristVariableId;
const delayCapable=b=>b?.water_wrist_assist===wristAssistId||b?.water_wrist_delay===wristDelayId;
const wristCapable=(b,t={})=>Object.entries(wristCapability(t,b)).every(([k,v])=>b?.[k]===v)&&
  (t.grasp_c4_beta_pct===undefined||(b?.water_grasp_lift==='c4-grasp-v1'&&b.water_c4===c4Id&&b.water_c4_sha256===c4Sha&&controllerCapable(b,null,true)))&&
  (t.grasp_lead_cm===undefined||b?.water_grasp_lead===true)&&
  (t.wrist_delay_s===undefined||delayCapable(b))&&
  (t.wrist_aggression===undefined||aggressionCapable(b))&&(!t.wrist_variable||variableCapable(b));
const wristReady=(b,m,t)=>wristCapable(b,t)&&sameContext(b,m)&&
  (t.wrist_delay_s===undefined||m.water_wrist_delay===undefined||delayCapable(m))&&
  (t.wrist_aggression===undefined||m.water_wrist_aggression===undefined||aggressionCapable(m))&&
  (!t.wrist_variable||m.water_wrist_variable===undefined||variableCapable(m))&&
  Object.entries(wristCapability(t,b)).every(([k,v])=>m[k]===undefined||m[k]===v);
const optionName=t=>routeNames[t.route_kind]|| (t.grasp_c4_beta_pct!==undefined?'C4 抓取上浮':t.w480_wrist_hz!==undefined?'W480 整拍扑腕':t.w480_beta_pct!==undefined?'W480 固定展腕':t.wrist_grasp?'抓取':t.wrist_variable?'无级收腕':t.wrist_assist?'扑腕':t.maneuver?'机动':'池试');
const idleReadback=b=>['idle','complete','cancelled','failed'].includes(b?.pool_trial_state);
const currentPlan=(p,b)=>p?.parameter_revision===b.parameter_revision && p.prior_session===b.session_id;
const controllerId='r66-pilot9-adaptive-v1';
const controllerName='自适应前级 · 九参数网络';
const controllerWarning='未确认主板控制器：'+controllerName+'，禁止上传和启动';
// Only a full board read grants the controller. water_allocator is a V3 #16 compatibility tag.
const controllerCapable=(b,m,c5=false)=>b?.water_controller===controllerId&&
  (m?.water_controller===undefined||m.water_controller===controllerId)&&
  (!c5||(b?.water_c5===c5Id&&b?.water_c5_proof===c5Proof&&b?.water_c5_sha256===c5Sha&&
    typeof b.protection_enabled==='boolean'&&b.overcurrent_stop_supported===true&&b.water_task_version===3&&b.water_task_sha256===taskProof&&
    (m?.water_c5===undefined||m.water_c5===c5Id)));
const trialReady=(b,m,id,c5=false)=>controllerCapable(b,m,c5)&&sameContext(b,m)&&idleReadback(b)&&
  (id!==16||b.water_allocator===coordMap);

export function mount(root,{legacy=false}={}){
  root.className=legacy?'trial':'trial field-trial';
  const files=`<div class="trial-actions"><button id="import-task">导入</button><button id="export-task">导出</button><button id="defaults">重置</button></div>`;
  root.innerHTML=`<div class="trial-title"><h1>池试控制</h1><span id="device-info"></span><small id="trial-power"></small><button id="trial-zero">水面归零</button></div>
    <div class="trial-columns">
    <section><div class="trial-heading"><h2>${legacy?'旧版兼容':'下轮任务'}</h2>${legacy?files:`<details id="trial-files"><summary>任务文件</summary>${files}</details>`}</div>
    <label id="profile-row" ${legacy?'hidden':''}>任务<select id="trial-profile" autocomplete="off">
      ${Object.entries(profiles).map(([k,p])=>`<option value="${k}">${p.label}</option>`).join('')}
    </select></label>
    <div id="trial-controller" role="status"></div>
    <input type="file" id="package-file" hidden accept=".json,application/json">
    <div id="trial-fields">
      <div class="trial-actions legacy-choice">
        <label class="trial-log"><input type="checkbox" id="route-cycle" autocomplete="off">两潜两浮</label>
        <label class="trial-log"><input type="checkbox" id="route-cruise" autocomplete="off">近底前进</label>
      </div>
      <div id="route-panel" hidden>
        <small id="route-note"></small>
        ${['下潜 1','上浮 1','下潜 2','上浮 2'].map((name,i)=>`<div class="trial-inputs" id="route-row-${i}">
          <label>${name} / cm<input type="number" id="route-cm-${i}" min="10" max="200" step="1" required></label>
          <label>相对 yaw / °<input type="number" id="route-yaw-${i}" min="-180" max="180" step="1" required></label>
        </div>`).join('')}
        <small id="route-error" class="bad" role="alert"></small>
      </div>
      <small id="shared-depth-note" hidden>深度 PID 在抓取、W480 整拍和两项组合运动间共用。导入任务采用包内 PID 并同步。</small>
      <label class="trial-log wrist-preset">
        <input type="checkbox" id="full-wrist" autocomplete="off" aria-controls="full-wrist-settings">
        <strong>W480 整拍扑腕</strong><span>定深 20 cm · 15 cm 内纯鳍 · 1.9.2 压深 22 cm 可再起腕</span>
      </label>
      <div id="full-wrist-settings" class="trial-inputs" hidden>
        <label>腕拍频率上限 / Hz<input id="w480_wrist_hz" type="number" min="0.2" max="1" step="0.01" value="1" required></label>
        <label>腕部启动不应期 / s<input id="w480_delay_s" type="number" min="1" max="15" step="1" value="5" required></label>
        <small id="w480-delay-note"></small>
        <small>全展 500 µs · 全收 2500 µs</small>
      </div>
      <label class="trial-log wrist-preset">
        <input type="checkbox" id="wrist-assist" autocomplete="off" aria-controls="wrist-gait">
        <strong>旧版 Pilot9</strong><span>水面下 0.20 m</span>
      </label>
      <label class="trial-log wrist-preset">
        <input type="checkbox" id="wrist-grasp" autocomplete="off" aria-controls="grasp-settings">
        <strong>V1 抓取演示</strong><span>展腕下沉 · 抓持上浮</span>
      </label>
      <div id="grasp-settings" hidden>
        <div class="trial-actions">
          <small id="grasp-status" role="status"></small>
          <span id="grasp-direction">S2 固定：全展 500 µs · 全收 2500 µs</span>
        </div>
        <div>在目标正上方入水，展腕后主动双鳍下推。释放位置仅按深度控制，无水平导航。</div>
        <div class="trial-inputs">${Object.keys(graspFields).filter(k=>!Object.hasOwn(contactFields,k)).map(k=>inputs[k]).join('')}</div>
        <details class="grasp-contact-settings">
          <summary>接触判定 · 调节下沉与停滞门槛</summary>
          <p class="small">先达到下沉条件，再观察停滞。深度偏移相对开始停滞时计算，速度上限看绝对值。任一条件超限会重新搜索。</p>
          <div class="trial-inputs">${Object.keys(contactFields).map(k=>inputs[k]).join('')}</div>
          <button type="button" id="contact-reset">恢复接触判定默认值</button>
          <small id="contact-readback"></small>
          <p class="small">停住却未收腕时，先查看深度波动和速度。收腕过早时，可增加最少下沉距离或延长确认时间。</p>
        </details>
        <label class="trial-log legacy-choice"><input type="checkbox" id="grasp-c4" autocomplete="off">
          C4 五输入抓取 · 勾选时同时开启自动释放</label>
        <div class="trial-inputs" id="grasp-lift-settings" hidden>
          <label>爆发度 β / %<input id="grasp_c4_beta_pct" type="number" min="0" max="100" step="1" value="50"></label>
          <small>仅全展取 0，其余取 1。收腕 D120 为代理，过渡净空与带载表现未经实测。</small>
          ${legacy?'':'<label id="lead-row">上浮余量 / cm<input type="number" id="grasp_lead_cm" min="0" max="10" step="1" value="5"></label>'}
        </div>
        ${legacy?'<label id="lead-row">抓持上浮余量 / cm（0 关闭）<input type="number" id="grasp_lead_cm" min="0" max="10" step="1" value="5"></label>':''}
        <label class="trial-log"><input type="checkbox" id="grasp_auto_release" autocomplete="off">
          自动释放 <span id="grasp-release-note"></span></label>
        <div id="grasp-preview">
          <strong id="grasp-destination"></strong>
          <div id="grasp-contact" class="legacy-choice"></div>
          <div>触碰过浅、达到下沉上限或搜索 60 s 未接触时，不抓取，展腕返回释放深度。</div>
        </div>
        <div id="grasp-error" class="bad" role="alert"></div>
      </div>
      <div id="trial-modes">
        <div id="trial-selectors">
          ${segment('kind',[15,16,10,11],modes)}
          ${segment('wrist',[2,1],wrists)}
        </div>
        <label class="trial-log wrist-preset" id="c5-row">
          <input type="checkbox" id="c5-open" autocomplete="off" aria-controls="c5-settings">
          <strong>W480 固定展腕</strong><span>Roll / Flap ≤ 54.9°</span>
        </label>
        <div id="c5-settings" hidden>
          <label for="w480_beta_pct">爆发度 <output id="c5-beta-value">50%</output></label>
          <input id="w480_beta_pct" type="range" min="0" max="100" step="1" value="50" aria-describedby="c5-note">
          <div class="c5-scale"><span>偏高频</span><span>偏大 Roll</span></div>
          <small id="c5-note">S2 全展 500 µs · 运动日志必开 · 推力未水验</small>
        </div>
      </div>
      <div id="wrist-gait" hidden>
        <div class="trial-inputs" id="wrist-delay-row">
          <label>腕部启动不应期 / s<input id="wrist_delay_s" type="number" min="1" max="15" step="1" value="1" required></label>
        </div>
        <small id="wrist-delay-note" class="wrist-note"></small>
        <div class="trial-actions">
          <label class="trial-log wrist-mode"><input type="checkbox" id="wrist_variable" autocomplete="off" aria-describedby="wrist-status">
            <strong>无级收腕</strong></label>
          <a href="#servos" title="S2 端点须预先写入舵机 EEPROM，池试只输出 PWM">舵机与保护 › S2 腕部端点</a></div>
        <small id="wrist-status" role="status"></small>
        <div class="wrist-level">
          <label for="wrist_aggression">腕部介入激进度 <output id="wrist-level" for="wrist_aggression"></output></label>
          <button type="button" id="wrist-standard">恢复标准 50</button>
          <input id="wrist_aggression" type="range" min="0" max="100" step="1" value="50" aria-describedby="wrist-gate wrist-depth-line">
          <small>保守</small><small id="wrist-gate"></small><small>积极</small>
          <small id="wrist-depth-line" title="初始配平、零垂向速度下的偏深参考。实际起拍还取决于速度、在线配平和持续时间。"></small>
        </div>
        <small id="wrist-fixed-note" class="wrist-note">固定收腕：频率只定义单拍时长，拍间有恢复间隔。收展为半余弦，额定幅度是上限。</small>
        <small id="wrist-variable-note" class="wrist-note" hidden>收、停、展占比按最快单拍计算。起拍前连续调节收腕时长和幅度，拍内锁定。停留和复展时长不变。</small>
        <div class="trial-inputs">${Object.keys(wristFields).map(k=>inputs[k]).join('')}</div>
        <div class="trial-actions">
          <label class="trial-log"><input type="checkbox" id="wrist_reverse" autocomplete="off" aria-describedby="wrist-direction wrist-direction-warning">S2 反向</label>
          <span id="wrist-direction"></span>
        </div>
        <div id="wrist-direction-warning" class="bad" role="alert" hidden>注意：当前方向与本机标定相反。整机请取消 S2 反向，500 µs 全展、2500 µs 全收。</div>
        <div id="wrist-preview">
          <small id="wrist-cycle" hidden></small>
          <table class="wrist-timing" aria-label="幅度上限时的单拍 PWM 指令">
            <thead><tr><th>半余弦</th>${Object.entries(timingLabels).map(([k,label])=>
              `<th scope="col">${label} <output id="wrist-${k}-pct"></output></th>`).join('')}</tr></thead>
            <tbody>${[['ms','时长 / ms'],['slope','峰值斜率 / µs/ms']].map(([id,label])=>
              `<tr><th scope="row">${label}</th>${Object.keys(timingLabels).map(k=>
                `<td><output id="wrist-${k}-${id}"></output></td>`).join('')}</tr>`).join('')}</tbody>
          </table>
          <small id="wrist-limit"></small>
        </div>
        <div id="wrist-error" class="bad" role="alert"></div>
      </div>
      <div id="forward-row" class="trial-inputs" hidden>
        ${inputs.forward_pct}
        <label class="forward-range"><span id="forward-zero" hidden>零推进对照</span>
          <input id="forward-slider" type="range" min="0" max="100" step="1" aria-label="推进比例滑杆">
        </label>
        <label class="trial-log" id="forward-guard" hidden>
          <input id="confirm-forward" type="checkbox" autocomplete="off">确认使用缓存的 100% 推进
        </label>
      </div>
      <div class="trial-actions" id="trial-guards">
        <label class="trial-log"><input type="checkbox" id="trial-current" autocomplete="off" disabled>软件过流保护</label>
        <label class="trial-log" id="timed-row"><input type="checkbox" id="stop-at-end" autocomplete="off">到时停机</label>
      </div>
      <div class="trial-inputs">${inputs.wait_s}${inputs.run_s}
        <label class="trial-log"><input type="checkbox" id="log_enabled" checked>运动日志</label>
      </div>
      <details id="tune"><summary>控制参数与配重</summary><div class="trial-inputs">
        <label>实物配重 / g<input id="ballast_g" type="number" min="0" max="5000" step="1" placeholder="未记录"></label>
        ${inputs.weight_mn}${inputs.start_hz}${advanced.map(k=>inputs[k]).join('')}</div></details>
      <div class="trial-actions" id="maneuver-row">
        <div class="trial-actions trial-log"><input type="checkbox" id="maneuver" autocomplete="off" aria-describedby="maneuver-status">
          <label for="maneuver"><strong>机动优先（试验）</strong></label></div>
        <small id="maneuver-status" role="status"></small>
      </div>
      <div class="trial-actions" id="fast-stroke-row">
        <div class="trial-actions trial-log"><input type="checkbox" id="fast-stroke" autocomplete="off" aria-describedby="fast-stroke-status">
          <label for="fast-stroke"><strong>快拍慢回（试验）</strong></label></div>
        <small id="fast-stroke-status" role="status"></small>
      </div>
      <div id="fast-ratios" hidden>
        ${ratioInputs}
        <small id="fast-notes">
          <span>满转或满推时，B 快程峰值目标最高 2 倍（非实测）。</span>
          <span>上浮 1.00 关闭。仅偏深且无明显前进或转向时，双程对称加速以抵消水平分量。</span>
          <span>限速 0.066s/60°（909.09°/s） · 200Hz 量化指令上限 900°/s</span>
        </small>
      </div>
    </div>
    <div class="trial-foot" id="plan"></div>
    <div class="trial-commands"><button id="trial-upload" disabled>上传主板</button>
      <button id="trial-start" class="primary" disabled>开始试验</button></div>
    <div id="command-status" role="status"></div></section>
    <section><div class="trial-heading"><h2>主板实况</h2><strong id="stage"></strong></div>
      <div id="running-task"></div><div id="fault" class="bad" role="alert"></div>
      <div class="trial-metrics">${metrics.map(([k,label])=>`<div>${label}<output id="live-${k}">--</output></div>`).join('')}</div>
      <div id="w480-live" hidden>
        <table><thead><tr><th>载荷</th><th>请求</th><th>展腕回算</th></tr></thead>
          <tbody>${['前推 / mN','上推 / mN','偏航 / mN·m'].map((label,i)=>
            `<tr><th>${label}</th><td id="force-goal-${i}"></td><td id="force-model-${i}"></td></tr>`).join('')}</tbody></table>
        <div id="force-status"></div>
      </div>
      <div id="grasp-live" hidden>抓取阶段及 S2 脉宽为主板指令，非实测抓牢或释放。</div>
      <div id="wrist-live" class="trial-metrics" hidden>${wristMetrics.map(([k,label])=>
        `<div><span id="label-wrist-${k}">${label}</span><output id="live-wrist-${k}">--</output></div>`).join('')}</div>
      <div id="wrist-variable-live" hidden>
        <strong>腕部本拍指令</strong>（非实测，不含拍间恢复）
        <div class="trial-metrics">${strokeMetrics.map(([k,label])=>
          `<div>${label}<output id="live-wrist-${k}">--</output></div>`).join('')}</div>
      </div>
      <div class="trial-heading"><h2>舵机输出</h2><strong id="pwm-state"></strong></div>
      <table><thead><tr><th>通道</th><th>PWM 指令 / µs</th><th>电流 / A</th><th>母线 / V</th></tr></thead>
      <tbody>${['B1','A1','腕部','B2','A2'].map((label,i)=>`<tr><td>S${i} · ${label}</td><td id="pulse-${i}"></td><td id="amp-${i}"></td><td id="volt-${i}"></td></tr>`).join('')}</tbody></table>
      </section>
    </div>
    <section id="results"><div class="trial-actions"><h2>试验数据</h2>
      <button id="board-export">下载板载日志</button><button id="crash-export">导出故障诊断</button></div>
      <div id="transfer" hidden><progress id="transfer-bar" aria-label="日志下载进度"></progress> <span role="status" id="transfer-status"></span></div>
      <div id="reset-info" role="status"></div></section>`;
  const el=id=>root.querySelector('#'+id);
  const profile=el('trial-profile'),drafts=new Map();
  let selected='hold';
  const start=el('trial-start'),upload=el('trial-upload'),maneuver=el('maneuver');
  const fast=el('fast-stroke'),logging=el('log_enabled');
  const c5=el('c5-open'),c5Beta=el('w480_beta_pct');
  const full=el('full-wrist'),wristHz=el('w480_wrist_hz'),fullDelay=el('w480_delay_s'),timed=el('stop-at-end'),current=el('trial-current');
  const cycleMode=el('route-cycle'),cruise=el('route-cruise'),lead=el('grasp_lead_cm');
  const route=()=>cycleMode.checked?1:cruise.checked?2:0;
  const routeValues=()=>{
    const series=field=>Array.from({length:cycleMode.checked?4:1},(_,i)=>el('route-'+field+'-'+i).valueAsNumber);
    return {route_kind:route(),route_cm:series('cm'),route_yaw:series('yaw')};
  };
  const sharedPID={depth_kp:2.2,depth_ki:.08,depth_kd:2.8},pidKey='r66.depth.pid.196';
  let pid={...sharedPID};
  const savePID=()=>{
    const next=values(sharedPID);
    if(!Object.keys(next).every(k=>Number.isFinite(next[k])&&el(k).validity.valid))return;
    pid=next;
    try{localStorage.setItem(pidKey,JSON.stringify(pid));}catch{}
  };
  try{
    const previous=JSON.parse(localStorage.getItem(pidKey));
    if(Object.keys(pid).every(k=>Number.isFinite(previous?.[k])&&previous[k]>=fields[k][1]&&previous[k]<=fields[k][2]))
      for(const k of Object.keys(pid))pid[k]=previous[k];
  }catch{}
  const c5Selected=()=>c5.checked===true;
  const assist=el('wrist-assist'),reverse=el('wrist_reverse');
  const grasp=el('wrist-grasp'),autoRelease=el('grasp_auto_release');
  const lift=el('grasp-c4'),liftBeta=el('grasp_c4_beta_pct');
  const liftSelected=()=>grasp.checked&&lift.checked;
  const linked=()=>grasp.checked||full.checked||!!route();
  const wristMode=()=>assist.checked||grasp.checked;
  const aggression=el('wrist_aggression'),variable=el('wrist_variable');
  const ratios={};
  const forward=el('forward_pct'),slider=el('forward-slider'),confirmForward=el('confirm-forward');
  let cachedFull=false,autoVariable=false;
  let staged=null,pendingOption=null;
  let kind=15,wrist=2,busy=false,epoch=0,boardKey='',readKey='',last=null,readIndex=0;
  let acceptedFrom=null,reportedStage='',nextRead=0,nextWristRead=0;
  const inform=(text,error=false)=>{
    el('command-status').textContent=text;
    el('command-status').classList.toggle('bad',error);
  };
  const key=()=>`r66.task.v3.${kind}.${wrist}${route()?'.route'+route():full.checked?'.w480-full':grasp.checked?'.grasp3':assist.checked?'.wrist':c5Selected()?'.w480':''}`;
  const values=(defs=fields)=>Object.fromEntries(Object.keys(defs).map(k=>[k,el(k).valueAsNumber]));
  const graspValues=()=>({wrist_grasp:true,wrist_reverse:false,grasp_auto_release:autoRelease.checked,
    ...(autoRelease.checked&&lead.valueAsNumber!==0?{grasp_lead_cm:lead.valueAsNumber}:{}),
    ...(liftSelected()?{grasp_c4_beta_pct:liftBeta.valueAsNumber}:{}),...values(graspFields)});
  const delay=el('wrist_delay_s');
  let delayExplicit=false;
  const useDelay=()=>delayExplicit||!last||delayCapable(last);
  const wristValues=()=>({wrist_assist:true,wrist_reverse:reverse.checked,
    ...(useDelay()?{wrist_delay_s:delay.valueAsNumber}:{}),
    ...(variable.checked?{wrist_variable:true}:{}),
    ...(aggression.valueAsNumber===50?{}:{wrist_aggression:aggression.valueAsNumber}),
    ...values(wristFields)});
  function setRatio(k,value){
    // A range input snaps to its step. Preserve an imported value until that slider moves.
    ratios[k]=value;
    el(k).value=value;
    el(k).ariaValueText=el(k+'-value').value=ratioText(value);
  }
  function loadRatios(task){
    for(const [k,def] of Object.entries(fastRatios))setRatio(k,task?.[k]??def[4]);
  }
  function draft(){
    const {weight_mn,...water_task}=values();
    water_task.log_enabled=logging.checked;
    water_task.ballast_g=el('ballast_g').value===''?null:el('ballast_g').valueAsNumber;
    if(maneuver.checked)water_task.maneuver=true;
    if(fast.checked)Object.assign(water_task,{fast_stroke:true},ratios);
    if(route())Object.assign(water_task,routeValues());
    if(c5Selected())water_task.w480_beta_pct=c5Beta.valueAsNumber;
    if(full.checked){
      water_task.w480_wrist_hz=wristHz.valueAsNumber;
      water_task.w480_delay_s=fullDelay.valueAsNumber;
    }
    if(c5Selected()&&timed.checked)water_task.stop_at_end=true;
    if(assist.checked)Object.assign(water_task,wristValues());
    if(grasp.checked)Object.assign(water_task,graspValues());
    const pkg=checkPackage({schema,trial_id:kind,wrist,weight_mn,water_task});
    if(!legacy && fieldProfile(pkg)!==selected)throw Error('任务与分配网络不一致，请重置');
    return pkg;
  }
  function previewGrasp(){
    const t=graspValues();
    try{checkGrasp(t);}
    catch(e){
      el('grasp-error').textContent=e.message;
      el('grasp-preview').hidden=true;
      return;
    }
    el('grasp-error').textContent='';
    el('grasp-preview').hidden=false;
    if(!legacy){
      el('grasp-destination').textContent=t.grasp_auto_release?
        `抓持目标 ${t.grasp_release_cm-(t.grasp_lead_cm??0)} cm · ${t.grasp_release_cm} cm 释放`:'到位保持闭合';
      return;
    }
    el('grasp-destination').textContent=`释放位置：水面下 ${t.grasp_release_cm} cm · ${releaseMode(t,last)}${t.grasp_lead_cm?' · 抓持目标 '+(t.grasp_release_cm-t.grasp_lead_cm)+' cm':''}`;
    el('grasp-contact').textContent=`从放置处最多下沉 ${t.grasp_travel_cm} cm。压力计检测到先下沉后停滞至少 ${t.grasp_dwell_ms} ms，且深度至少 ${t.grasp_release_cm+t.grasp_margin_cm} cm，才用 ${t.grasp_close_ms} ms 合拢。前段快速包覆，末段减速，约 ${Math.round(t.grasp_close_ms*.375)} ms 时指令过半。疑似接触不代表抓牢。`;
    if(t.grasp_dwell_ms<300)el('grasp-contact').textContent+=
      ` 短确认按新压力帧计时，结束时下沉速度须 ≤ ${t.grasp_stop_mm_s/2} mm/s。回看期内未达到 ${2*t.grasp_stop_mm_s} mm/s 时，进入停滞也须满足此限速。`;
  }
  function previewWrist(v){
    const t=wristValues(),open=t.wrist_reverse?2500:500,close=3000-open;
    const level=t.wrist_aggression??50;
    const varying=t.wrist_variable===true;
    el('wrist-hz-label').textContent=varying?'最快单拍 / Hz':wristFields.wrist_hz[0];
    el('wrist-fixed-note').hidden=varying;
    el('wrist-variable-note').hidden=el('wrist-cycle').hidden=!varying;
    aggression.ariaValueText=el('wrist-level').value=String(level);
    const gatePermille=varying?800-7*level:1000-4*level;
    el('wrist-gate').textContent='鳍余量门槛 '+gatePermille/10+'%';
    // V1 water_effort at rest, before the adaptive trim changes the prior.
    const spare=Math.max(0,70*v.max_hz**2-v.weight_mn);
    const cm=Math.max(2,gatePermille*spare/(10000*v.depth_kp));
    const valid=['weight_mn','depth_kp','max_hz'].every(k=>el(k).validity.valid);
    el('wrist-depth-line').textContent='初始静止偏深参考线 '+(valid&&Number.isFinite(cm)?cm.toFixed(2)+' cm':'--');
    el('wrist-direction').textContent=`展开 ${open} · 收拢 ${close} µs`;
    el('wrist-direction-warning').hidden=!t.wrist_reverse;
    try{checkWrist(t);}
    catch(e){
      el('wrist-error').textContent=e.message;
      el('wrist-preview').hidden=true;
      return;
    }
    el('wrist-error').textContent='';
    el('wrist-preview').hidden=false;
    const span=(close-open)*t.wrist_amp_pct/100;
    const pct={close:t.wrist_close_pct,hold:t.wrist_hold_pct,open:100-t.wrist_close_pct-t.wrist_hold_pct};
    // All percentages refer to the fastest cycle. Only the close can stretch.
    const msFor=p=>10*p/t.wrist_hz;
    const closeMax=varying?Math.max(pct.close,Math.min(2*pct.close,.75*pct.open)):pct.close;
    const cycleMax=msFor(100+closeMax-pct.close);
    const msText=ms=>String(+ms.toFixed(1));
    const range=(a,b)=>a===b?a:a+' 至 '+b;
    el('wrist-cycle').textContent='单拍 '+range(msText(msFor(100)),msText(cycleMax))+' ms · '+
      range(number(1000/cycleMax),number(t.wrist_hz))+' Hz（不含拍间恢复）'+
      (varying&&closeMax===pct.close?' · 当前占比下收腕时长固定，仅调幅':'');
    for(const [k,p] of Object.entries(pct)){
      const ms=msFor(p);
      // Peak derivative of the half-cosine PWM command, at the amplitude ceiling.
      const slope=k==='hold'?0:(k==='close'?span:-span)*Math.PI/(2*ms);
      el('wrist-'+k+'-pct').value=p+'%';
      el('wrist-'+k+'-ms').value=k==='close'?range(msText(ms),msText(msFor(closeMax))):msText(ms);
      el('wrist-'+k+'-slope').value=(slope>0?'+':'')+slope.toFixed(3);
    }
    el('wrist-limit').textContent=`幅度上限时 ${open} → ${open+span} → ${open} µs · `+
      (varying?'峰值斜率按最快单拍、幅度上限计算，为半余弦 PWM 指令，非实测。':'实际扑腕由主板自适应调节');
  }
  function plan(){
    const v=values();
    if(Number.isFinite(v.forward_pct))slider.value=v.forward_pct;
    el('forward-guard').hidden=!(cachedFull&&v.forward_pct===100);
    el('forward-zero').hidden=kind!==16||v.forward_pct!==0;
    el('grasp-lift-settings').hidden=!liftSelected();
    for(const k of ['a_deg','b_deg','min_hz','max_hz'])el(k).parentElement.hidden=liftSelected()||full.checked;
    el('lead-row').hidden=!grasp.checked||!autoRelease.checked;
    el('shared-depth-note').hidden=!legacy||!linked();
    const wide=c5Selected();
    el('trial-guards').hidden=!wide&&!liftSelected();
    el('timed-row').hidden=!wide;
    el('run-caption').textContent=wide&&timed.checked?'运行 / s':'提醒 / s';
    el('c5-settings').hidden=!wide;
    el('c5-beta-value').value=c5Beta.value+'%';
    if(wide){
      maneuver.checked=false;fast.checked=false;
      el('maneuver-row').hidden=true;el('fast-stroke-row').hidden=true;
      const target=route()?routeText({...routeValues(),...v}):full.checked?'目标 20 cm · 15 cm 内纯鳍 · 压深 22 cm 可再起腕':
        `W480 · 全展 ≤ ${number(v.a_deg)}° / ${number(v.b_deg)}°`;
      el('plan').textContent=target+(timed.checked?' · 到时回中停机':' · 到时仅提醒');
      return;
    }
    if(kind===16){
      el('b_deg').readOnly=v.forward_pct===0;
      if(v.forward_pct===0)el('b_deg').value=v.b_deg=40;
      if(wristMode()){
        if(grasp.checked)previewGrasp();else previewWrist(v);
        const mode=liftSelected()?'C4 抓取上浮':grasp.checked?'抓取演示':variable.checked?'无级收腕':'固定收腕';
        el('plan').textContent=liftSelected()?'C4 五输入 · 鳍幅由网络分配 · 到时仅提醒，手动结束':`#16 展腕 · 零前推 · ${mode} · |A| ≤ ${Math.min(v.a_deg,42)}°（含偏置 ≤ 42°） / B ≤ 40° · 到时仅提醒，按急停结束`;
        return;
      }
      el('plan').textContent=`${wrists[wrist]} · ${taskName(kind,v.forward_pct)} · |A| ≤ ${v.a_deg}° / B ≤ ${v.b_deg}° · 模型外推`;
      return;
    }
    el('plan').textContent=wrists[wrist]+' · '+(kind===11?taskName(kind,v.forward_pct)+' · ':'')+
      `拍幅 A ≤ ${number(v.a_deg)}° / B ≤ ${number(v.b_deg)}° · 在线配平`+
      (wrist===2&&kind!==11?' · W4 净空目标 10 mm':'')+(kind===11&&v.b_deg!==40?' · 模型外推':'');
  }
  function load(reset=false,pkg=null){
    if(pkg){
      cycleMode.checked=pkg.water_task.route_kind===1;
      cruise.checked=pkg.water_task.route_kind===2;
      assist.checked=pkg.water_task.wrist_assist===true;
      grasp.checked=pkg.water_task.wrist_grasp===true;
      c5.checked=Number.isInteger(pkg.water_task.w480_beta_pct);
      full.checked=Number.isFinite(pkg.water_task.w480_wrist_hz);
    }
    lift.checked=grasp.checked&&Number.isInteger(pkg?.water_task.grasp_c4_beta_pct);
    liftBeta.value=pkg?.water_task.grasp_c4_beta_pct??50;
    const aided=wristMode();
    kind=aided?16:Number(root.querySelector('[name=kind]:checked').value);
    wrist=aided?2:Number(root.querySelector('[name=wrist]:checked').value);
    if(aided||wrist!==2)c5.checked=false;
    el('full-wrist-settings').hidden=!full.checked;
    el('route-panel').hidden=!route();
    el('route-note').textContent=(cycleMode.checked?'放手后深浅交替，距目标 2 cm 内换段。上浮按需整拍，最后定深、停前推。':'进入目标深度 ±5 cm 后前推，离开时暂停。固定展腕，无离底测距。')+' 深度从水面算，yaw 相对起拍航向。';
    for(let i=1;i<4;i++)el('route-row-'+i).hidden=!cycleMode.checked;
    el('c5-row').hidden=!legacy||full.checked||!!route();
    el('trial-selectors').hidden=!legacy||full.checked||!!route();
    el('trial-modes').hidden=aided;
    el('wrist-gait').hidden=!assist.checked;
    el('grasp-settings').hidden=!grasp.checked;
    el('maneuver-row').hidden=c5Selected()||aided||!maneuverTrial(kind);
    el('fast-stroke-row').hidden=c5Selected()||aided||!maneuverTrial(kind)||wrist!==2;
    maneuver.checked=pkg?.water_task.maneuver===true;
    fast.checked=pkg?.water_task.fast_stroke===true;
    loadRatios(pkg?.water_task);
    if(pkg||reset){
      logging.checked=pkg?.water_task.log_enabled??true;
      el('ballast_g').value=pkg?.water_task.ballast_g??'';
    }
    const max=liftSelected()?42:c5Selected()?54.9:waterAmplitude(wrist,kind,true);
    el('a_deg').max=max;el('a_deg').min=c5Selected()?30:kind===11?25:30;
    el('b_deg').max=c5Selected()?54.9:40;el('b_deg').min=c5Selected()?30:kind===16?30:20;
    el('b_deg').readOnly=!c5Selected()&&kind!==11&&kind!==16;
    if(c5Selected()||liftSelected())logging.checked=true;
    forward.min=slider.min=kind===16?0:1;
    el('forward-row').hidden=(full.checked&&!route())||aided||(kind!==11&&kind!==16);
    for(const k of ['yaw_kp','yaw_kd','yaw_pct'])el(k).parentElement.hidden=kind!==15&&kind!==16;
    const base=aided?wristDefaults:{a_deg:max,b_deg:c5Selected()?54.9:40,run_s:{15:60,10:16,11:8,16:8}[kind],forward_pct:kind===16?50:100};
    if(c5Selected())Object.assign(base,w480Defaults);
    if(full.checked)base.run_s=60;
    if(route())Object.assign(base,{forward_pct:cycleMode.checked?15:25,run_s:cycleMode.checked?120:60});
    let saved;
    if(pkg)saved={...pkg.water_task,weight_mn:pkg.weight_mn};
    else try{if(reset)localStorage.removeItem(key());else saved=JSON.parse(localStorage.getItem(key()));}catch{}
    c5Beta.value=saved?.w480_beta_pct??50;
    wristHz.value=saved?.w480_wrist_hz??1;
    fullDelay.value=saved?.w480_delay_s??(pkg||cycleMode.checked?1:5);
    for(let i=0;i<4;i++){
      el('route-cm-'+i).value=saved?.route_cm?.[i]??(cycleMode.checked?[70,10,80,10][i]:80);
      el('route-yaw-'+i).value=saved?.route_yaw?.[i]??[0,15,-15,0][i];
    }
    lead.value=saved?.grasp_lead_cm??(pkg||(last&&!last.water_grasp_lead)?0:5);
    timed.checked=c5Selected()&&saved?.stop_at_end===true;
    // Copy the previous local setup once. Explicit imports retain their own timings.
    if(grasp.checked&&!pkg&&!reset&&!saved){
      try{
        const prior=JSON.parse(localStorage.getItem(key().replace(/grasp3$/,'grasp')));
        if(prior){
          saved={...prior,grasp_close_ms:graspFields.grasp_close_ms[4],
            grasp_dwell_ms:contactFields.grasp_dwell_ms[4]};
          localStorage.setItem(key(),JSON.stringify(saved));
        }
      }catch{}
    }
    // Older drafts may contain full thrust even when the operator never edited this field.
    cachedFull=!aided&&!pkg&&kind===16&&saved?.forward_pct===100;
    confirmForward.checked=false;
    for(const [k,def] of Object.entries(fields))el(k).value=Number.isFinite(saved?.[k])?saved[k]:base[k]??def[4];
    if(legacy&&linked()){
      if(!pkg)for(const k of Object.keys(pid))el(k).value=(reset?sharedPID:pid)[k];
      if(pkg||reset)savePID();
    }
    if(aided||(full.checked&&!route()))forward.value=0;
    variable.checked=assist.checked&&saved?.wrist_variable===true;
    reverse.checked=assist.checked&&pkg?.water_task.wrist_reverse===true;
    // Reopening a local draft never arms a release. Only an explicit package can preselect it.
    autoRelease.checked=grasp.checked&&pkg?.water_task.grasp_auto_release===true;
    if(grasp.checked){
      for(const [k,def] of Object.entries(graspFields))el(k).value=saved?.[k]??def[4];
    }
    if(assist.checked){
      for(const [k,def] of Object.entries(wristFields))el(k).value=saved?.[k]??def[4];
      delayExplicit=saved?.wrist_delay_s!==undefined;
      delay.value=saved?.wrist_delay_s??1;
      aggression.value=saved?.wrist_aggression??50;
      // A legacy cache carries tuning, not a mode choice. Imported packages are explicit.
      autoVariable=!pkg&&!variable.checked&&!saved?.fixedWrist;
    }
    if(!c5Selected()&&kind!==11&&kind!==16)el('b_deg').value=40;
    plan();
  }
  // Field profiles are complete validated packets. Never hydrate one mode
  // from the PID, automatic release or forward command of another mode.
  function selectProfile(pkg){
    const name=fieldProfile(pkg);
    root.querySelector('[name=kind][value="'+pkg.trial_id+'"]').checked=true;
    root.querySelector('[name=wrist][value="2"]').checked=true;
    selected=profile.value=name;
    load(false,pkg);
    el('trial-files').open=false;
  }
  if(legacy)load();else selectProfile(fieldPackage(selected));
  profile.onchange=()=>{
    if(legacy||profile.disabled)return;
    const next=profile.value;
    try{
      const pkg=draft();
      drafts.set(selected,pkg);
    }catch{drafts.delete(selected);}
    selectProfile(drafts.get(next)??fieldPackage(next));
    changed();
    inform('已选择'+profiles[next].label+' · 未上传');
  };
  function changed(){
    ++epoch;
    if(staged || busy)inform('草稿已变更，需重新上传');
    staged=null;
    status();
  }
  el('defaults').onclick=()=>{
    if(legacy)load(true);else selectProfile(fieldPackage(selected));
    changed();inform('已恢复本项目默认值');
  };
  el('contact-reset').onclick=()=>{
    if(el('contact-reset').disabled)return;
    for(const [k,def] of Object.entries(contactFields))el(k).value=def[4];
    el('trial-fields').oninput({target:el('grasp_dwell_ms')});
  };
  el('wrist-standard').onclick=()=>{
    if(aggression.disabled||aggression.valueAsNumber===50)return;
    aggression.value=50;
    el('trial-fields').oninput({target:aggression});
  };
  el('trial-fields').oninput=e=>{
    if(e.target===current)return;
    if(legacy&&linked()&&Object.hasOwn(sharedPID,e.target.id))savePID();
    if(e.target===cycleMode||e.target===cruise){
      if(e.target!==cycleMode)cycleMode.checked=false;
      if(e.target!==cruise)cruise.checked=false;
      full.checked=cycleMode.checked;
      c5.checked=!!route();
      assist.checked=grasp.checked=false;
      root.querySelector('[name=kind][value="16"]').checked=true;
      root.querySelector('[name=wrist][value="2"]').checked=true;
      load();changed();return;
    }
    if(e.target===lift){
      el('a_deg').max=liftSelected()?42:waterAmplitude(wrist,kind,true);
      if(liftSelected()){
        logging.checked=true;
        autoRelease.checked=true;
        el('a_deg').value=42;el('min_hz').value=.2;el('max_hz').value=1.5;
      }
    }
    if(e.target.type==='radio'||e.target===assist||e.target===grasp||e.target===c5||e.target===full){
      cycleMode.checked=cruise.checked=false;
      if(e.target!==full)full.checked=false;
      if(full.checked){
        root.querySelector('[name=kind][value="16"]').checked=true;
        root.querySelector('[name=wrist][value="2"]').checked=true;
        c5.checked=true;
      }
      if(e.target===c5&&c5.checked&&(wrist!==2||wristMode())){
        c5.checked=false;return inform('W480 仅限固定展腕任务',true);
      }
      if(e.target!==assist)assist.checked=false;
      if(e.target!==grasp)grasp.checked=false;
      if(e.target===c5&&c5.checked){maneuver.checked=false;fast.checked=false;}
      load();changed();return;
    }
    if(Object.hasOwn(fastRatios,e.target.id)){
      setRatio(e.target.id,e.target.valueAsNumber);
      changed();return;
    }
    if(!maneuver.checked||!logging.checked)fast.checked=false;
    if(e.target===delay)delayExplicit=true;
    if(e.target===variable)autoVariable=false;
    if(e.target===fast)loadRatios();
    if(e.target===slider)forward.value=slider.value;
    if(e.target===slider||e.target===forward)confirmForward.checked=false;
    plan();
    changed();
    if(!legacy||e.target===maneuver||e.target===fast||e.target===confirmForward)return;
    if((!full.checked||(wristHz.validity.valid&&fullDelay.validity.valid))&&Object.keys(fields).every(k=>el(k).validity.valid)&&(!assist.checked||!el('wrist-preview').hidden)&&
       (!grasp.checked||!el('grasp-preview').hidden)){
      const saved=assist.checked?{...values(),...wristValues()}:values();
      if(c5Selected())saved.w480_beta_pct=c5Beta.valueAsNumber;
      if(c5Selected()&&timed.checked)saved.stop_at_end=true;
      if(full.checked){
        saved.w480_wrist_hz=wristHz.valueAsNumber;
        saved.w480_delay_s=fullDelay.valueAsNumber;
      }
      if(route())Object.assign(saved,routeValues());
      if(grasp.checked)Object.assign(saved,values(graspFields),{grasp_lead_cm:lead.valueAsNumber});
      if(!delayExplicit)delete saved.wrist_delay_s;
      if(assist.checked&&!variable.checked&&!autoVariable)saved.fixedWrist=true;
      try{localStorage.setItem(key(),JSON.stringify(saved));}catch{}
    }
  };
  el('import-task').onclick=()=>el('package-file').click();
  el('package-file').onchange=async e=>{
    const file=e.target.files[0];e.target.value='';
    if(!file)return;
    try{
      if(file.size>16384)throw Error('任务文件超过 16 KB');
      const pkg=checkPackage(JSON.parse(await file.text()));
      if(!legacy){
        if(profile.disabled)throw Error('任务状态已变，未导入');
        selectProfile(pkg);changed();inform('已导入草稿 · 未上传');return;
      }
      root.querySelector('[name=kind][value="'+pkg.trial_id+'"]').checked=true;
      root.querySelector('[name=wrist][value="'+pkg.wrist+'"]').checked=true;
      load(false,pkg);changed();inform('已导入草稿 · 未上传');
    }catch(error){inform(error.message,true);}
  };
  el('export-task').onclick=()=>{
    try{
      const a=document.createElement('a');
      a.href=URL.createObjectURL(new Blob([JSON.stringify(draft(),null,2)],{type:'application/json'}));
      const suffix=route()?(cycleMode.checked?'-cycle':'-cruise'):liftSelected()?'-grasp-c4':full.checked?'-w480-full':grasp.checked?'-grasp':assist.checked?(variable.checked?'-wrist-variable':'-wrist'):c5Selected()?'-w480-open':'';
      a.download='R66-'+kind+'-W'+wrist+'-'+el('run_s').value+'s'+suffix+(maneuver.checked?'-maneuver':'')+(fast.checked?'-fast':'')+'.json';
      a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1500);
    }catch(e){inform(e.message,true);}
  };
  function available(m){
    const s=store.state;
    return liveMotion(m)&&acceptedFrom===null&&!activeStages.includes(m.pool_trial_state)&&
      m.pwm_enabled!==true&&!m.active&&!s.protection?.latched&&s.mode!=='locked';
  }
  function maneuverReady(b,m,withFast=false){
    // Compact telemetry may omit capabilities. Only the full trial readback can grant them.
    return maneuverTrial(kind)&&maneuverCapable(b,kind,withFast)&&sameContext(b,m)&&
      (m.water_maneuver===undefined||m.water_maneuver===maneuverId)&&
      (!withFast||m.water_fast_stroke===undefined||m.water_fast_stroke===fastStrokeId);
  }
  function status(){
    const s=store.state,m=s.motion||{},stage=m.pool_trial_state||'idle';
    const live=liveMotion(m);
    const on=live&&m.pwm_enabled===true;
    const state=live?stage:'offline';
    const progress=m.water_progress||m.water;
    const wristRunning=state==='running'&&m.pool_trial_id===16&&last?.water?.id===16&&
      (usesWrist(last.water.task)||last.water.task?.w480_wrist_hz!==undefined)&&sameContext(last,m);
    const c4Running=last?.water?.model_source===c4Id&&last.water.model_sha256===c4Sha;
    const wideRunning=state==='running'&&(c4Running||(last?.water?.model_source===c5Id&&last.water.model_sha256===c5Sha))&&
      last.water.id===m.pool_trial_id&&sameContext(last,m);
    const graspRunning=wristRunning&&last.water.task.wrist_grasp===true;
    const variableRunning=wristRunning&&(last.water.task.wrist_variable===true||last.water.task.w480_wrist_hz!==undefined);
    const compactWrist=[m.water_progress,m.water].find(p=>p?.wrist_phase!==undefined);
    // Use one snapshot per stroke, never combine a new duration with a previous amplitude.
    const compactStroke=variableRunning&&[m.water_progress,m.water].find(hasStroke);
    const due=state==='running' && [m.pool_trial_reason,m.reason].includes('duration_reached_manual_stop');
    const lock=live&&(s.protection?.latched||s.mode==='locked');
    const reasons=[m.servo_reason,m.pool_trial_reason,m.reason];
    const problem=reasons.find(r=>failures[r])||reasons.find(Boolean);
    const lockReason=s.protection?.reason||problem;
    const stopFailed=live && m.pwm_enabled!==false &&
      reasons.some(reason=>['pwm_stop_failed','water_stop_failed','yaw_probe_stop_failed'].includes(reason));
    el('device-info').textContent=live?`${s.link.version||''} · 启动 ${m.boot_id} · 会话 ${m.session_id}`:'未收到实时遥测';
    el('stage').textContent=!live?'离线':stopFailed?'停机未确认':lock?'保护锁定':state==='waiting_placement'?
      '放置倒计时 '+number(m.pool_trial_wait_remaining_ms/1000,1)+' s':due?'已达设定时长，等待人工急停':stages[state]||state;
    el('stage').className=stopFailed||lock||state==='failed'?'bad':live?'good':'';
    el('fault').textContent=stopFailed?'主板报告 PWM 关断失败':
      lock?'保护锁定：'+(lockReason==='yaw_probe_power'?failures[lockReason]:lockReason):
      state==='failed'?(failures[problem]||'试验中止')+' · '+problem:
      state==='running'&&!on?'任务运行中，未确认 PWM 输出':
      live&&m.depth_sensor_zeroed===false?'压力计未归零':live&&on&&!activeStages.includes(stage)?'其他动作正在占用 PWM':'';
    el('pwm-state').textContent=stopFailed?'PWM 关断未确认':!live||typeof m.pwm_enabled!=='boolean'?'输出未知':on?'PWM 已启用':'PWM 已停';
    el('pwm-state').className=stopFailed?'bad':on?'good':'';
    el('live-depth').value=number(live&&m.depth_sensor_valid?m.depth_sensor_m:null,3);
    el('live-yaw').value=number(live&&m.pose_valid?m.body_rpy_deg?.[2]:null,1);
    el('live-hz').value=number(on&&m.active?m.current_frequency_hz:null);
    el('live-elapsed').value=number(live&&m.active?m.elapsed_ms/1000:null,1);
    for(let i=0;i<5;i++){
      const c=s.channels?.[i];
      el('pulse-'+i).textContent=on&&m.pulse_us?.[i]>0?number(m.pulse_us[i],0):'--';
      el('amp-'+i).textContent=number(live&&c?.valid?c.current_a:null,3);
      el('volt-'+i).textContent=number(live&&c?.valid?c.bus_v:null);
    }
    if(live){
      const id=m.device_id+':'+m.boot_id;
      if(boardKey&&boardKey!==id){
        ++epoch;++readIndex;last=null;staged=null;acceptedFrom=null;reportedStage='';
        confirmForward.checked=false;
        inform('主板重启或已更换，原任务未重发',true);
      }
      boardKey=id;
      if(acceptedFrom!==m.parameter_revision||activeStages.includes(stage))acceptedFrom=null;
      if(activeStages.includes(reportedStage)&&!activeStages.includes(stage)&&!busy){
        if(stopFailed)inform('急停未确认，请核实主板输出',true);
        else if(stage==='complete')inform('本轮已完成');
        else if(stage==='cancelled')inform('本轮已取消');
        else if(stage==='failed')inform('本轮异常停止',true);
      }
      reportedStage=stage;
      const stamp=id+':'+m.session_id+':'+m.parameter_revision+':'+stage;
      // The POST owns its readback until it finishes. A simultaneous SSE
      // stage change must not invalidate that request or resend the task.
      // Some compact streams carry only the fixed wrist ID. Refresh the full
      // snapshot for active wrist tasks and W480 loads, one read at a time.
      const pollGrasp=graspRunning&&last.water_grasp_lift==='c4-grasp-v1'&&
        (last.water.task.grasp_c4_beta_pct!==undefined||last.water.task.grasp_auto_release);
      const refreshWrist=(wideRunning||pollGrasp||(wristRunning&&(!compactWrist||(variableRunning&&!compactStroke))))&&Date.now()>=nextWristRead;
      if(!busy&&(stamp!==readKey||refreshWrist)&&Date.now()>=nextRead){
        readKey=stamp;nextWristRead=Infinity;void readTask();
      }
    }else{
      readKey='';last=null;
      if(pendingOption?.n===epoch){
        ++epoch;++readIndex;inform('连接中断，'+pendingOption.name+'任务未确认，未重发',true);
      }
      if(staged){staged=null;inform('连接中断，启动确认已失效',true);}
    }
    if(staged && (activeStages.includes(stage) || on || lock))staged=null;
    const blocked=busy||!available(m);
    const controllerOK=(!route()||last?.water_route===routeId)&&live&&controllerCapable(last,m,c5Selected()||liftSelected())&&
      (!full.checked||(last?.water_c4===c4Id&&last.water_c4_sha256===c4Sha));
    el('trial-controller').textContent=!live?'控制器：'+(liftSelected()?c4Id:full.checked?'W480 / C4':c5Selected()?c5Id:controllerName)+'（离线草稿）':
      controllerOK?'控制器：'+(liftSelected()?c4Id:full.checked?'W480 / C4':c5Selected()?c5Id:controllerName):
      route()&&last?.water_route!==routeId?'组合运动需要 1.9.6 固件':c5Selected()?'请核对 W480 固件、展腕模型及过流保护':controllerWarning;
    el('trial-controller').classList.toggle('bad',live&&!controllerOK);
    const ready=live&&maneuverReady(last,m);
    maneuver.disabled=wristMode()||!maneuverTrial(kind)||(live&&!ready&&!maneuver.checked);
    el('maneuver-status').textContent=!live?'离线草稿':!ready?'未确认主板机动能力':
      maneuver.checked?'机动优先已选':'主板支持';
    el('maneuver-status').classList.toggle('bad',!!(live&&maneuver.checked&&!ready));
    const eligible=!wristMode()&&maneuverTrial(kind)&&wrist===2&&maneuver.checked&&logging.checked;
    const fastReady=eligible&&live&&maneuverReady(last,m,true);
    fast.disabled=!eligible||(live&&!fastReady&&!fast.checked);
    el('fast-ratios').hidden=!fast.checked;
    const tuningLocked=busy||acceptedFrom!==null||activeStages.includes(stage)||
      activeStages.includes(last?.pool_trial_state)||m.active||m.pwm_enabled;
    profile.disabled=!!tuningLocked;
    if(!legacy){
      el('import-task').disabled=el('defaults').disabled=!!tuningLocked;
      for(const k of [...Object.keys(fields),'ballast_g','forward-slider','confirm-forward'])el(k).disabled=!!tuningLocked;
    }
    c5.disabled=wristMode()||wrist!==2||!!tuningLocked;
    cycleMode.disabled=cruise.disabled=lead.disabled=!!tuningLocked;
    for(let i=0;i<4;i++)for(const field of ['cm','yaw'])el('route-'+field+'-'+i).disabled=!!tuningLocked;
    let routeError='';
    if(route())try{checkRoute({...routeValues(),forward_pct:forward.valueAsNumber});}catch(e){routeError=e.message;}
    el('route-error').textContent=routeError;
    full.disabled=timed.disabled=wristHz.disabled=!!tuningLocked;
    fullDelay.disabled=!full.checked||!!tuningLocked;
    const delayOK=Number.isInteger(fullDelay.valueAsNumber)&&fullDelay.valueAsNumber>=1&&fullDelay.valueAsNumber<=15;
    const delaySupported=!live||last?.water_w480_delay===true;
    el('w480-delay-note').textContent=!delayOK?'请输入 1–15 的整数秒':
      !delaySupported?'旧版仅支持 1 秒。调节时长需要 1.9.4 固件及配套地面站。':
      cycleMode.checked?'每次转入上浮后先用双鳍推进 '+fullDelay.valueAsNumber+' 秒，再按需启腕。':
      '从双鳍起拍计时，前 '+fullDelay.valueAsNumber+' 秒保持全展，仅用双鳍起浮。每次任务只等待一次。';
    el('w480-delay-note').classList.toggle('bad',!delayOK||(!delaySupported&&fullDelay.valueAsNumber!==1));
    const onW480=live&&last?.water_c5===c5Id;
    full.parentElement.hidden=!!route()||live&&!!last&&!onW480&&!full.checked;
    assist.parentElement.hidden=onW480&&!assist.checked;
    current.disabled=blocked||!controllerOK||!(c5Selected()||liftSelected())||!!tuningLocked;
    current.indeterminate=!live||typeof last?.protection_enabled!=='boolean';
    current.checked=live&&last?.protection_enabled===true;
    c5Beta.disabled=!c5Selected()||!!tuningLocked;
    logging.disabled=c5Selected()||liftSelected()||!!tuningLocked;
    lift.disabled=!grasp.checked||!!tuningLocked;
    liftBeta.disabled=!liftSelected()||!!tuningLocked;
    el('grasp-release-note').textContent=!legacy&&(!live||releaseOnReach(last))?'':live&&releaseOnReach(last)?reachText:live&&last&&!last.water_grasp_lift?
      '旧固件到位后直接慢展':'到位保持 5 s，外灯变紫后慢展';
    for(const k of Object.keys(fastRatios))el(k).disabled=!fast.checked||!!tuningLocked;
    for(const k of [...Object.keys(wristFields),'wrist_reverse','wrist_aggression','wrist-standard'])el(k).disabled=!assist.checked||!!tuningLocked;
    for(const k of [...Object.keys(graspFields),'grasp_auto_release','contact-reset'])el(k).disabled=!grasp.checked||!!tuningLocked;
    delay.disabled=!assist.checked||!!tuningLocked||!useDelay();
    el('wrist-delay-row').hidden=!useDelay();
    el('wrist-delay-note').textContent=useDelay()?
      '1–15 秒，从鱼鳍起拍计时。期间保持展腕，鱼鳍正常定深，到期后按需收腕。':'当前主板不支持启动不应期，沿用原时序。';
    el('trial-power').textContent=live&&last?.overcurrent_stop_supported===false?
      (last.protection_enabled?'电源保护开 · 电流仅记录':'电源保护关 · 电流、低压、供电异常仅记录'):
      live&&(last?.protection_enabled??s.protection?.enabled)===false?'电流保护关闭 · 低压保护仍生效':'';
    const variableReady=live&&wristReady(last,m,{wrist_variable:true});
    // The first full read can arrive after the operator selected V1. Never auto-disable a draft.
    if(assist.checked&&autoVariable&&!variable.checked&&variableReady&&!tuningLocked&&!staged){
      variable.checked=true;
      plan();
    }
    variable.disabled=!assist.checked||!!tuningLocked||(live&&!variableReady&&!variable.checked);
    el('fast-stroke-status').textContent=!maneuver.checked?'需机动优先':!logging.checked?'需运动日志':
      live&&!fastReady?'未确认主板快拍能力':fast.checked?'同频 · 最高倍率，非整拍倍速':live?'主板支持 · 默认关闭':'离线草稿';
    el('fast-stroke-status').classList.toggle('bad',!!(live&&fast.checked&&!fastReady));
    const assistedReady=live&&wristReady(last,m,wristValues());
    el('wrist-status').textContent=!live?'离线草稿 · 需主板确认腕部能力':
      delayExplicit&&!delayCapable(last)?'未确认主板支持腕部启动不应期 · 不可上传':
      variable.checked&&!variableReady?'未确认主板无级收腕能力 · 不可上传':
      !wristCapable(last)?'未确认 V1 扑腕能力':
      aggressionCapable(last)&&!assistedReady?'未确认 V1 扑腕任务上下文':
      (variableReady?'主板支持无级收腕':'主板仅确认固定收腕')+(aggressionCapable(last)?' · 激进度可调':' · 仅支持标准档 50');
    el('wrist-status').classList.toggle('bad',live&&!assistedReady);
    const observed=live&&last&&sameContext(last,m)?(graspRunning?last.water:last.water_plan)?.task:null;
    el('contact-readback').textContent=observed?.wrist_grasp?
      '板端'+(graspRunning?'执行中':'已上传')+' · '+Object.keys(contactFields).map(k=>
        contactFields[k][0].replace(' / ',' '+(observed[k]??'—')+' ')).join(' · '):'';
    const graspReady=controllerOK&&wristReady(last,m,graspValues());
    el('grasp-status').textContent=!live?'离线草稿 · 需抓取 v3 固件':
      !controllerOK?'未确认网络控制器 · 不可上传':
      liftSelected()&&!graspReady?'未确认 C4 抓取能力，请核对 1.9.2 固件':
      graspReady?(legacy?(liftSelected()?'主板支持 C4 抓取上浮':'主板支持抓取 v3'):''):'未确认主板抓取能力或任务上下文 · 不可上传';
    el('grasp-status').classList.toggle('bad',live&&!graspReady);
    const selectedReady=live&&trialReady(last,m,kind,c5Selected())&&
      (c5Selected()?controllerOK:(grasp.checked?graspReady:assist.checked?assistedReady:fast.checked?fastReady:!maneuver.checked||ready));
    if(staged && (!selectedReady || last.water_plan?.plan_id!==staged.plan_id ||
        !currentPlan(last.water_plan,last)||!matchesTask(last.water_plan,staged.pkg))){
      inform(controllerOK?optionName(staged.pkg.water_task)+'任务确认已失效，请重新上传':controllerWarning,true);
      staged=null;
    }
    const unconfirmed=cachedFull&&forward.valueAsNumber===100&&!confirmForward.checked;
    upload.disabled=blocked || !!routeError || !selectedReady || unconfirmed || (onW480&&assist.checked) ||
      (last?.water_route===routeId && !c5Selected() && !liftSelected()) ||
      (full.checked&&(!wristHz.validity.valid||!delayOK||(!delaySupported&&fullDelay.valueAsNumber!==1))) || (assist.checked&&el('wrist-preview').hidden) ||
      (grasp.checked&&el('grasp-preview').hidden);
    start.disabled=upload.disabled || !staged;
    el('trial-zero').disabled=blocked;
    const w=last?.water;
    el('w480-live').hidden=!wideRunning;
    if(wideRunning){
      const atRest=p=>['delay','ready','fin'].includes(p.wrist_phase)&&p.wrist_pwm_us===500;
      const showProxy=!w.task?.wrist_grasp&&(!w.task?.w480_wrist_hz||(atRest(w)&&(!compactWrist||atRest(compactWrist))));
      for(let i=0;i<3;i++){
        el('force-goal-'+i).textContent=number(w.request_fx_fz_mz?.[i],i===2?2:1);
        el('force-model-'+i).textContent=showProxy?number(w.proxy_fx_fz_mz?.[i],i===2?2:1):'--';
      }
      const flags=[[1024,'竖推限幅'],[8,'深度残差'],[16,'航向受限'],[32,'前推残差'],[128,'PWM 限速'],[2048,'起拍']];
      el('force-status').textContent=[c4Running?'C4 · 腕态 '+w.network_wrist:'W480 · 全展','配平 '+number(w.trim_mn,1)+' mN',
        ...flags.filter(([mask])=>w.control_flags&mask).map(([,name])=>name)].join(' · ');
    }
    el('wrist-live').hidden=!wristRunning;
    el('grasp-live').hidden=!graspRunning;
    if(graspRunning)el('grasp-live').textContent=(c4Running?'C4 · 腕态 '+w.network_wrist:wideRunning?'W480 上浮 / 保持':'Pilot9')+
      (w.grasp_cue?' · 紫灯释放提示':'')+' · S2 为指令，未测量抓取结果';
    el('label-wrist-strokes').textContent=graspRunning?'已合拢 / 次':'已完成 / 拍';
    const feedback=wristRunning?(compactWrist||w):null;
    el('live-wrist-phase').value=(graspRunning?graspPhases:phases)[feedback?.wrist_phase]||'--';
    el('live-wrist-strokes').value=number(feedback?.wrist_strokes,0);
    el('live-wrist-pwm').value=number(feedback?.wrist_pwm_us,0);
    el('live-wrist-trim').value=number(feedback?.wrist_trim_mn);
    el('wrist-variable-live').hidden=!variableRunning;
    const stroke=variableRunning?(compactStroke||(hasStroke(w)?w:null)):null;
    const cycle=stroke?.wrist_cycle_ms;
    el('live-wrist-close').value=number(stroke?.wrist_close_ms,0);
    el('live-wrist-cycle').value=number(cycle,0);
    el('live-wrist-hz').value=number(cycle?1000/cycle:cycle);
    el('live-wrist-stroke').value=number(stroke?.wrist_stroke_pct,1);
    const actual=w&&w.id===m.pool_trial_id&&(w.wrist===progress?.wrist||wristRunning)?
      `${wrists[w.wrist]} · ${boardTaskName(w,last)} · ${w.weight_mn} mN`+(w.task?
        ` · ${usesWrist(w.task)?'按急停结束 · 提醒 ':''}${w.task.run_s} s · ${w.task.log_enabled?'日志开':'日志关'} · 配重 ${w.task.ballast_g??'未记录'}${w.task.ballast_g==null?'':' g'}`:''):'';
    const warning=kind===16&&last?.water_allocator!==coordMap?'未确认协同分配器兼容标记（V3 #16）':'';
    el('running-task').textContent=live?[actual,warning].filter(Boolean).join(' · '):'';
  }
  async function readTask(){
    const token=++readIndex;
    try{
      const b=await api('/gcs/api/trial');
      if(token!==readIndex||!root.isConnected)return;
      if(b.boot_id!==store.state.motion.boot_id||b.device_id!==store.state.motion.device_id){
        last=null;readKey='';nextRead=Date.now()+500;return;
      }
      if(!activeStages.includes(b.pool_trial_state))acceptedFrom=null;
      last=b;nextWristRead=Date.now()+(b.water?.task?.wrist_grasp?400:b.water?.model_source===c5Id?1000:400);status();return b;
    }catch{
      if(token===readIndex){last=null;nextRead=Date.now()+2000;readKey='';}
      return null;
    }
  }
  function stop(){
    ++epoch;staged=null;acceptedFrom=null;status();inform('已请求急停，等待主板状态');
  }
  window.addEventListener('trial-stop',stop);
  async function submit(launch){
    status();
    if((launch?start:upload).disabled)return;
    let pkg;
    try{pkg=draft();}catch(e){return inform(e.message,true);}
    // Old W480 receivers require the original task shape and wait exactly one second.
    if(pkg.water_task.w480_delay_s===1&&last?.water_w480_delay!==true)delete pkg.water_task.w480_delay_s;
    if(launch&&!matchesTask(last.water_plan,pkg)){
      staged=null;status();return inform('草稿已变更，需重新上传',true);
    }
    // Preflight must match the identity at click time, even if telemetry is updated in place.
    const m={...store.state.motion};
    const body={action:launch?'water_launch':'water_upload',trial_id:kind,wrist,weight_mn:pkg.weight_mn,water_task:pkg.water_task,
      device_id:m.device_id,boot_id:m.boot_id,prior_session:m.session_id,parameter_revision:m.parameter_revision,
      confirm_water:protocol,clearance_sha256:c5Selected()?c5Proof:taskProof};
    if(launch)body.plan_id=staged.plan_id;
    const n=++epoch,task=pkg.water_task,name=optionName(task);
    const ready=(b,m)=>trialReady(b,m,kind,c5Selected())&&
      (b.water_route!==routeId||c5Selected()||liftSelected())&&
      (!full.checked||(b.water_c4===c4Id&&b.water_c4_sha256===c4Sha))&&
      (!task.route_kind||b.water_route===routeId)&&
      (task.w480_delay_s===undefined||b.water_w480_delay===true)&&
      (c5Selected()?controllerCapable(b,m,true):
       usesWrist(task)?wristReady(b,m,task):!task.maneuver||maneuverReady(b,m,task.fast_stroke));
    pendingOption={n,name};
    ++readIndex;busy=true;staged=null;status();inform(launch?'正在启动':'正在上传任务');
    try{
      const before=await readTask();
      if(n!==epoch)return;
      const current=store.state.motion||{};
      if(!controllerCapable(before,current,c5Selected()))throw Error(controllerWarning);
      if(!available(current)||!ready(before,current)||!sameContext(before,m))
        throw Error('未确认当前主板'+name+'能力或状态，未发送命令');
      const previous=before.water_plan;
      if(launch&&(previous?.plan_id!==body.plan_id||!currentPlan(previous,before)||!matchesTask(previous,pkg)))
        throw Error(name+'任务回读已变化，请重新上传');
      const result=await api('/gcs/api/motion',body);
      if(n!==epoch)return;
      if(!result.accepted)throw Error('命令未确认，请检查主板状态');
      if(launch)acceptedFrom=body.parameter_revision;
      const b=await readTask();
      if(n!==epoch)return;
      if(!b)throw Error('未取得主板任务回读');
      if(!controllerCapable(b,store.state.motion,c5Selected()))
        throw Error(launch?'启动已受理，控制器回读不一致，请核实主板状态，未重发':controllerWarning);
      if(!launch){
        const p=b.water_plan;
        if(!p||!Number.isInteger(p.plan_id)||p.plan_id<=0||p.plan_id>0xffffffff)
          throw Error('板端没有返回任务编号，未启用启动');
        if(!ready(b,store.state.motion)||!sameContext(b,m)||!currentPlan(p,b)||p.plan_id===previous?.plan_id)
          throw Error('主板'+name+'能力或任务上下文不一致，请重新上传');
        if(!matchesTask(p,pkg))throw Error('板端任务与草稿不一致，请重新上传');
        staged={plan_id:p.plan_id,pkg};
        inform('任务 #'+p.plan_id+' 已回读 · '+(legacy?boardTaskName(p,b)+(usesWrist(task)?' · 提醒 ':' ')+p.task.run_s+' s':
          profiles[selected].label+' · β '+(task.grasp_c4_beta_pct??task.w480_beta_pct)+'%')+' · 未启动');
      }else if(b.pool_trial_state==='failed')inform('起拍失败：'+(failures[b.pool_trial_reason]||b.pool_trial_reason),true);
      else if((usesWrist(task)&&!wristCapable(b,task))||(task.maneuver&&!maneuverCapable(b,kind,task.fast_stroke))||
        !matchesTask(b.water,pkg))
        inform('启动已受理，'+name+'任务回读不一致，请核实主板状态，未重发',true);
      else if(b.water?.plan_id===body.plan_id&&activeStages.includes(b.pool_trial_state))
        inform('任务 #'+body.plan_id+' 已启动 · '+boardTaskName(b.water,b));
      else inform('启动已受理，运行状态未确认，未重发',true);
    }catch(e){if(n===epoch)inform(e.message,true);}
    finally{pendingOption=null;busy=false;status();}
  }
  current.onchange=async()=>{
    const enabled=current.checked;
    current.checked=!enabled;
    if(current.disabled||(!enabled&&!confirm('关闭后过流不会停止 PWM。确认关闭本机软件过流保护？')))return;
    const before=last;
    busy=true;changed();
    try{
      const result=await api('/gcs/api/servos/group',{action:'current_protection',enabled});
      const b=await readTask();
      if(!b||b.device_id!==before.device_id||b.boot_id!==before.boot_id||b.protection_enabled!==enabled||
         (result.device_id&&result.device_id!==b.device_id))throw Error('保护状态未确认，请核对主板');
      inform(enabled?'已回读：过流保护开':'已回读：过流保护关',!enabled);
    }catch(error){last=null;readKey='';inform(error.message,true);}
    finally{busy=false;status();}
  };
  upload.onclick=()=>submit(false);
  start.onclick=()=>submit(true);
  bind(root,'trial-zero',async()=>{
    const {device_id,boot_id}=store.state.motion;
    busy=true;status();
    try{
      const result=await api('/gcs/api/depth',{action:'zero',device_id,boot_id});
      if(!result.zeroed)throw Error('归零未确认');
      inform('水面归零已确认');
    }finally{busy=false;status();}
  });
  bind(root,'board-export',()=>downloadBoardLog(root));
  bind(root,'crash-export',async()=>{
    const d=await api('/gcs/api/board/diagnostics?crash=1');
    const c=d.crash;
    el('reset-info').textContent='复位：'+(d.reset_reason_name??d.reset_reason??'未知')+' · '+
      (c?.available?'异常 PC 0x'+Number(c.pc).toString(16):c?.reason||'无保留异常记录');
    const a=document.createElement('a');
    a.href=URL.createObjectURL(new Blob([JSON.stringify(d,null,2)],{type:'application/json'}));
    a.download='diagnosis-'+d.device_id+'-'+d.boot_id+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1500);
  });
  mountWaterReview(el('results'),reviewModes);
  const unsub=subscribe(status),timer=setInterval(status,500);
  root._dispose=()=>{++epoch;++readIndex;unsub();clearInterval(timer);window.removeEventListener('trial-stop',stop);};
  status();
}
