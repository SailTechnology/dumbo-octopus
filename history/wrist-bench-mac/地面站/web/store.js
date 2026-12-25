export const store={state:{}, workspace:{}, page:'motion', updated:0, listeners:new Set()};
export function setState(s){if(!s || typeof s!=='object')return;
store.state=s.state || s;
store.updated=Date.now();
for(const f of store.listeners)f(store.state);
}
export function subscribe(fn){store.listeners.add(fn);
return ()=>store.listeners.delete(fn);
}
export function fresh(){const age=store.state?.link?.age_ms;
return store.state?.link?.connected===true&&Number.isFinite(age)&&age+Math.max(0,Date.now()-store.updated)<2500;
}
export function channelSnapshot(workspace, n) {return workspace.readbacks?.[String(n)] || null;
}
export function symmetricPwm(min,max){if(!Number.isInteger(min)||!Number.isInteger(max)||min>=max)throw Error('实际 PWM 读回无效');
const center=Math.round((min+max)/2);
return {center,span:Math.min(center-min,max-center)};
}
export function makeLatestSender(send,onError=()=>{}) {let active=false,pending=null,drainers=[];
async function pump(){if(active||pending===null)return;
active=true;
while(pending!==null){let item=pending;
pending=null;
try{await send(item);
}catch(e){onError(e);
}}active=false;
drainers.splice(0).forEach(resolve=>resolve());
}const push=value=>{pending=value;
void pump();
};
push.cancelAndDrain=()=>{pending=null;
return active?new Promise(resolve=>drainers.push(resolve)):Promise.resolve();
};
return push;
}
export function sampleReasons(state, p, pool) {const reasons=[];
if(!p?.available)reasons.push('主板离线或采样状态未知');
else if(p.state!=='idle')reasons.push('主板采样未空闲');
if(state?.motion?.pwm_enabled!==false)reasons.push('PWM 未确认全部停止');
if(!p?.beacon?.connected)reasons.push('R8 信标未连接');
else if(p.beacon.readback?.mode!=='off')reasons.push('R8 信标未确认关灯');
if(p?.beacon?.readback?.timing_fault!==false)reasons.push('R8 定时状态未知或故障');
if(!pool?.applied)reasons.push('尚未载入六灯草案');
const lamps=pool?.beacons;
if(Array.isArray(lamps)){let six=[1,2,3,5,6,7].map(n=>lamps.find(x=>x.channel===n));
if(six.some(x=>!x || x.enabled===false || !Number.isFinite(x.frequency_hz)) || new Set(six.map(x=>x?.frequency_hz)).size!==6)reasons.push('六灯未全部启用或载频不互异');
}else reasons.push('六灯配置未知');
if(p?.beacon_receipt_version!==1)reasons.push('主板未确认支持六灯联动');
return reasons;
}
export function sampleArchived(p){const j=p?.job||{};
return ['complete','cancelled','failed'].includes(p?.state)&&j.state==='done'&&j.raw_verified===true&&typeof p.device_id==='string'&&p.device_id.length>0&&Number.isInteger(p.boot_id)&&p.boot_id>0&&Number.isInteger(p.session_id)&&p.session_id>0&&['device_id','boot_id','session_id'].every(k=>j[k]===p[k]);
}
