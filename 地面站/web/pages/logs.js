import {api,bind,esc,notify,pretty} from '../api.js';
import {store,subscribe} from '../store.js';
export async function mount(root){root.innerHTML=`<h1>日志与维护</h1><div class="grid"><section class="card"><h2>本机遥测记录</h2><div class="actions"><button id="record">开始记录 JSONL</button><button id="record-stop">停止记录</button><button id="record-refresh">刷新列表</button></div><div id="records">尚未读取</div></section><section class="card"><h2>板载事件与运动环日志</h2><p class="small">只有实际运动输出期间才记录样本，采样率 50 Hz，K4 固件 8000 条样本约覆盖最近 160 秒运动时间；停机后不会过期，只有新运动写满才覆盖。操作事件继续保留 30 分钟。出水后保持主板供电并导出，断电或重启会丢失缓存。</p><div class="actions"><button id="board-events">读取最新事件</button><button id="board-export">导出完整板载日志 JSONL</button><button id="serial">读取串口调试文本</button></div><div id="transfer" hidden><progress id="transfer-bar" aria-label="日志下载进度"></progress> <span role="status" id="transfer-status"></span></div><pre id="board-log">按需读取</pre></section><section class="card"><h2>无线连接质量</h2><pre id="quality">等待遥测</pre><button id="diagnostics">读取主板维护信息</button><p class="small">按需读取复位、断连与内存快照；未知字段保留为空。</p><pre id="diagnostics-data">尚未读取</pre></section><section class="card"><h2>OTA 双槽状态（只读）</h2><div class="actions"><button id="ota">读取 OTA 状态</button><button id="copy">复制升级命令</button></div><p class="small">本页面仅核查状态与复制命令，不执行升级。</p><pre id="ota-status">尚未读取</pre></section></div>`;
 async function records(){const w=await api('/gcs/api/workspace');
root.querySelector('#records').innerHTML=(w.records||[]).map(r=>`<p>${esc(r.name)} · <a href="/gcs/api/record?name=${encodeURIComponent(r.name)}">JSONL</a> · <a href="/gcs/api/record.csv?name=${encodeURIComponent(r.name)}">CSV</a></p>`).join('')||'暂无记录';
}
 bind(root,'diagnostics',async()=>{root.querySelector('#diagnostics-data').textContent=pretty(await api('/gcs/api/board/diagnostics'));});
 bind(root,'record',async()=>{await api('/gcs/api/record/start',{});
notify('本机记录已开始');
});
bind(root,'record-stop',async()=>{await api('/gcs/api/record/stop',{});
await records();
notify('本机记录已停止');
});
bind(root,'record-refresh',records);
bind(root,'board-export',()=>downloadBoardLog(root));
bind(root,'board-events',async()=>{root.querySelector('#board-log').textContent=pretty(await api('/gcs/api/board-log?kind=events'));
});
bind(root,'serial',async()=>{root.querySelector('#board-log').textContent=(await api('/gcs/api/board/logs')).text;
});
bind(root,'ota',async()=>{root.querySelector('#ota-status').textContent=pretty(await api('/gcs/api/board/ota'));
});
bind(root,'copy',async()=>{const url=store.state.link?.url;
if(!url)throw Error('尚未确认主板真实地址');
const cmd=`powershell -NoProfile -ExecutionPolicy Bypass -File .\\firmware\\controller\\tools\\dev.ps1 -Action ota -Url ${url}`;
await navigator.clipboard.writeText(cmd);
notify('升级命令已复制，未执行');
});
const update=s=>{if(root.isConnected)root.querySelector('#quality').textContent=pretty({link:s.link,power:s.power,transport:s.transport,system:s.system,diagnostics:s.diagnostics});
};
const unsub=subscribe(update);
root._dispose=unsub;
update(store.state);
try{await records();
}catch(e){if(root.isConnected)root.querySelector('#records').textContent=e.message;
}}

export async function downloadBoardLog(root){
  const panel=root.querySelector('#transfer'),bar=root.querySelector('#transfer-bar');
  const status=root.querySelector('#transfer-status'),start=performance.now();
  panel.hidden=bar.hidden=false;
  bar.removeAttribute('value');
  status.textContent='读取板载事件…';
  let running=true,timer;
  const update=async()=>{
    try{
      const r=await api('/gcs/api/board-log/status');
      if(running&&r.active&&r.total){
        bar.max=r.total;bar.value=r.done;
        status.textContent=(r.fast?'二进制快传':'JSON')+' · 已校验 '+r.done+' / '+r.total+' 帧 · 复用 '+r.reused+' 帧';
      }
    }catch{/* The export response remains authoritative. */}
    if(running&&root.isConnected)timer=setTimeout(update,400);
  };
  timer=setTimeout(update,250);
  try{
    const response=await fetch('/gcs/api/board-log/export',{cache:'no-store'});
    if(!response.ok)throw Error((await response.json()).error||'导出失败');
    const file=await response.blob(),link=document.createElement('a');
    link.href=URL.createObjectURL(file);
    link.download='dumbo-board-'+new Date().toISOString().replace(/[:.]/g,'-')+'.jsonl';
    link.click();
    setTimeout(()=>URL.revokeObjectURL(link.href),1000);
    const get=k=>response.headers.get('X-Motion-'+k);
    status.textContent=(get('Transfer')==='DML1'?'二进制快传':'JSON')+' · 已导出 '+get('Samples')+
      ' 帧 · 复用 '+get('Reused')+' 帧 · '+((performance.now()-start)/1000).toFixed(1)+' s';
  }catch(e){
    status.textContent=e.message;
    throw e;
  }finally{
    running=false;clearTimeout(timer);bar.hidden=true;
  }
}
