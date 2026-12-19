import {api, notify} from './api.js';
import {boardMap, joints, names} from './fin-mapping.js';

const identity=s=>s?.device_id && s?.revision ? [s.device_id,s.boot_id,s.revision].join('/') : '';
const wait=ms=>new Promise(done=>setTimeout(done,ms));
const post=body=>api('/gcs/api/installation',body);

export function mountAirCheck(root,snapshot,otherBusy,applyDraft){
  const box=document.createElement('details');
  box.className='air-check';
  box.innerHTML=`<summary>空中校向 · 五路舵机</summary>
    <div class="air-layout">
      <div class="air-view">
        <canvas id="air-model" aria-label="R66 正角度对照"></canvas>
        <span>右鳍</span><span>左鳍</span><canvas id="air-compass" width="160" height="160"></canvas>
        <strong id="air-reference"></strong>
      </div>
      <div class="air-panel">
        <div class="actions" id="air-steps"></div>
        <h3 id="air-axis"></h3>
        <p id="air-pulse"></p>
        <label><input type="checkbox" id="air-unloaded"> 已确认空载、中位与机械间隙</label>
        <div class="actions"><button class="primary" id="air-run">单次校向</button>
          <button id="air-stop">停止全部输出</button></div>
        <p id="air-message" role="status"></p>
        <div class="actions"><button id="air-plus"></button><button id="air-minus"></button>
          <button id="air-unclear">方向不清</button></div>
        <div class="actions"><button id="air-apply">方向转入草稿</button>
          <button id="air-record">导出校向记录</button></div>
      </div>
    </div>`;
  root.querySelector('#status').after(box);
  const get=id=>box.querySelector('#air-'+id);
  let binding='',steps=[],answers=[],index=0,busy=false,finished=null,scene=null,loading=false,closed=false;
  let frame=0,epoch=0;
  function animate(t){
    if(closed||!box.open||!scene)return;
    const angles=[0,0,0,0];
    if(index<4)angles[index]=10*(1-Math.cos(t*Math.PI/1100));
    scene.update(angles,[],'reference');
    frame=requestAnimationFrame(animate);
  }
  async function load(){
    cancelAnimationFrame(frame);
    if(!box.open||loading||closed)return;
    if(!scene){
      loading=true;
      try{
        const {mountScene}=await import('./fin-scene.js');
        scene=await mountScene(get('model'),box.querySelectorAll('.air-view span'),get('compass'));
        if(closed){scene?.dispose();return;}
      }catch(e){get('message').textContent='三维参照不可用：'+e.message;}
      finally{loading=false;}
    }
    paint();
    if(scene&&box.open)frame=requestAnimationFrame(animate);
  }
  function paint(){
    const step=steps[index], auxiliary=index===4, ready=!!step && !!binding && binding===identity(snapshot());
    get('steps').replaceChildren(...steps.map(({channel},i)=>{
      const b=document.createElement('button');
      b.textContent='S'+channel+(answers[i]?' ✓':'');
      b.disabled=busy;b.setAttribute('aria-pressed',String(i===index));
      b.onclick=()=>{index=i;finished=null;get('message').textContent='';paint();};
      return b;
    }));
    get('axis').textContent=ready?`${index+1} / 5 · S${step.channel} · ${auxiliary?'辅助轴':joints[index]+' '+names[index]}`:'请读取已连接的主板';
    get('pulse').textContent=!ready?'仅显示正向参照':!step.enabled?'未启用或无可用的空载中位，跳过此路':
      `${step.center} → ${step.center+20} → ${step.center} µs · 1.8 s`;
    get('reference').textContent=auxiliary?'辅助轴 · 正视输出轴':joints[index]+' 正角度 · 放大示意';
    get('plus').textContent=auxiliary?'顺时针':'与正角同向';
    get('minus').textContent=auxiliary?'逆时针':'与正角反向';
    get('run').disabled=!ready||!step.enabled||busy||!get('unloaded').checked||(!scene&&!auxiliary);
    get('unloaded').disabled=busy;
    for(const k of ['plus','minus','unclear'])get(k).disabled=busy||!finished||!ready;
    get('apply').disabled=busy||!ready||![0,1,2,3].every(i=>answers[i]);
    get('record').disabled=busy||!ready||!answers.some(Boolean);
  }
  function refresh(){
    const s=snapshot(),map=boardMap(s?.motion);
    if(binding!==identity(s)){
      binding=identity(s);index=0;answers=[];finished=null;get('unloaded').checked=false;
      get('message').textContent='';
    }
    steps=[];
    if(map && binding){
      const spare=[0,1,2,3,4].find(ch=>!map.some(row=>row.channel===ch));
      steps=[...map,{channel:spare,center:s.motion.center_us[spare]+s.motion.trim_us[spare]}]
        .map(r=>({...r,center:Math.round(r.center),enabled:r.center>=1400 && r.center<=1580 &&
          r.center>=s.motion.min_us[r.channel] && r.center+20<=s.motion.max_us[r.channel]}));
    }
    paint();
  }
  box.ontoggle=()=>{refresh();void load();};
  get('unloaded').onchange=paint;
  get('stop').onclick=async()=>{
    ++epoch;finished=null;paint();
    try{await api('/gcs/api/stop',{});get('message').textContent='停止请求已返回，请核实 PWM 状态';}
    catch(e){get('message').textContent='未确认停机：'+e.message;}
  };
  get('run').onclick=async()=>{
    if(busy||otherBusy()||get('run').disabled||identity(snapshot())!==binding)return;
    const {device_id,boot_id,revision}=snapshot();
    const keys={device_id,boot_id,revision,servo:steps[index].channel};
    const token=++epoch;
    busy=true;finished=null;answers[index]=null;paint();
    get('message').textContent='等待板端回中并关闭 PWM';
    try{
      let result=await post({...keys,action:'air_start',unloaded:true});
      const limit=performance.now()+5000;
      while(result.active===true && performance.now()<limit && token===epoch){
        await wait(250);
        if(token!==epoch)return;
        result=await post({...keys,action:'air_status',before:result.before,session_id:result.session_id});
      }
      if(token!==epoch)return;
      if(result.active!==false || result.servo!==keys.servo || !Number.isInteger(result.session_id) ||
         identity(snapshot())!==binding)throw Error('动作结束未确认');
      finished=result.session_id;
      get('message').textContent='回中指令及 PWM 关闭已确认 · 记录首次偏转';
    }catch(e){
      get('message').textContent=e.message+'，请核实输出再继续';
      get('unloaded').checked=false;
    }finally{busy=false;paint();}
  };
  for(const [id,sign] of [['plus',1],['minus',-1],['unclear',0]])get(id).onclick=()=>{
    if(!finished||busy||identity(snapshot())!==binding)return;
    if(sign)answers[index]={channel:steps[index].channel,session_id:finished,
      axis:joints[index]||'aux',observation:index<4?sign:sign>0?'CW':'CCW'};
    finished=null;
    get('message').textContent=sign?'已记录 · 未写主板':'未记录，检查接线和机械间隙';
    if(sign&&index<4)++index;
    paint();
  };
  get('apply').onclick=()=>{
    try{
      if(!binding||binding!==identity(snapshot())||get('apply').disabled)throw Error('安装基准需要刷新');
      const signs=answers.slice(0,4).map(a=>a.observation);
      applyDraft(signs);
      get('message').textContent='四轴草稿 '+signs.join(' / ')+' · 辅助轴仅记录，未保存主板';
    }catch(e){notify(e.message,true);}
  };
  get('record').onclick=()=>{
    const {device_id,boot_id,revision,motion}=snapshot();
    if(binding!==identity(snapshot()))return;
    const record={kind:'r66_air_direction',device_id,boot_id,revision,motion,
      excursion_us:20,aux_view:'facing_output_shaft',observations:answers};
    const a=document.createElement('a');
    a.href=URL.createObjectURL(new Blob([JSON.stringify(record,null,2)],{type:'application/json'}));
    a.download='r66-air-'+device_id+'.json';a.click();URL.revokeObjectURL(a.href);
  };
  refresh();
  return {refresh,busy:()=>busy,dispose(){closed=true;++epoch;cancelAnimationFrame(frame);scene?.dispose();}};
}
