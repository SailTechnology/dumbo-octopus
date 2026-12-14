'use strict';
let boardLog=null;
function mountBoardLogs(){
 const section=document.createElement('section');section.className='panel';section.style.marginBottom='20px';
 section.innerHTML=`<div class="panel-body"><h2>主板自动日志 · 运动触发</h2><p class="muted">只在运动输出期间记录 50 Hz 状态样本，6000 条约覆盖最近 120 秒运动时间；停机后不会过期，只有新运动写满才覆盖。操作事件保留 30 分钟。断电清空，需要留存请导出。</p><div class="page-actions">${button('board-log-read','读取操作日志')}${button('board-log-clock','同步北京时间')}${button('board-log-export','导出完整日志')}${button('board-log-more','读取后续操作')}</div><p id="board-log-status" role="status">连接主板后读取；未校时的记录显示开机经过时间。</p><div class="table-wrap" style="max-height:360px;overflow:auto"><table class="data-table"><thead><tr><th>北京时间</th><th>开机经过</th><th>操作</th><th>内容</th><th>结果</th></tr></thead><tbody id="board-log-events"></tbody></table></div></div>`;
 $('main').querySelector('.page-heading').after(section);boardLog=null;
 $('board-log-read').onclick=()=>task($('board-log-read'),async()=>{boardLog=await api('/gcs/api/board-log?kind=events');drawBoardLogs(false);});
 $('board-log-more').onclick=()=>task($('board-log-more'),async()=>{if(!boardLog)throw Error('请先读取');const old=boardLog,more=await api(`/gcs/api/board-log?kind=events&after=${old.next}&end=${old.end}`);if(old.boot_id!==more.boot_id)throw Error('主板已重启，请重新读取');boardLog=more;drawBoardLogs(true);});
 $('board-log-clock').onclick=()=>task($('board-log-clock'),async()=>{await api('/gcs/api/board-log/clock',{});boardLog=await api('/gcs/api/board-log?kind=events');drawBoardLogs(false);});
 $('board-log-export').onclick=()=>task($('board-log-export'),async()=>{setText('board-log-status','正在读取主板运动日志…');const r=await fetch('/gcs/api/board-log/export',{cache:'no-store'});if(!r.ok){const e=await r.json();throw Error(e.error||'导出失败');}const blob=await r.blob(),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='dumbo-board-'+new Date().toISOString().replace(/[:.]/g,'-')+'.jsonl';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);setText('board-log-status','完整日志已导出，包含 50 Hz 运动样本、参数摘要和操作时间戳。');});
 $('board-log-more').disabled=true;
}
function drawBoardLogs(append){
 if(!$('board-log-events'))return;const data=boardLog;
 const names={boot:'上电',state:'输出状态',parameter_revision:'参数修订',clock_sync:'校时',servo_result:'舵机操作结果',ptk_write_result:'舵机写入结果'};
 const rows=data.rows.map(r=>{const t=r.uptime_ms,uptime=`${Math.floor(t/3600000)}:${String(Math.floor(t/60000)%60).padStart(2,'0')}:${String(Math.floor(t/1000)%60).padStart(2,'0')}.${String(t%1000).padStart(3,'0')}`;
 return `<tr><td>${r.utc_ms?esc(new Date(r.utc_ms).toLocaleString('zh-CN',{timeZone:'Asia/Shanghai',hour12:false})+'.'+String(r.utc_ms%1000).padStart(3,'0')):'未校时'}</td><td>${uptime}</td><td>${esc(names[r.action]||r.action)}</td><td style="overflow-wrap:anywhere">${esc(r.detail)}</td><td>${r.result===0?(r.action.includes('request')?'请求通过校验':'成功 / 记录'):'错误 '+esc(r.result)}</td></tr>`;}).join('');
 if(append)$('board-log-events').insertAdjacentHTML('beforeend',rows);else $('board-log-events').innerHTML=rows||'<tr><td colspan="5">当前没有操作记录</td></tr>';
 setText('board-log-status',`本次开机 ${data.boot_id} · ${data.clock_synced?'已校时（地面站估计）':'未校时'} · 最近 30 分钟 · ${data.gap||data.capacity_wrapped?'操作条数超过容量时旧记录会覆盖 · ':''}${data.more?'还有后续记录':'已读到本次快照末尾'}`);
 $('board-log-more').disabled=!data.more;
}
