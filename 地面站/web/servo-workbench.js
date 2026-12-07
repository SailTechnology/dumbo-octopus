'use strict';
(() => {
  let catalog;
  const phases={submitting:'正在提交',queued:'已排队',executing:'执行中',completed:'已完成',rejected:'未执行',cancelled:'已取消',unknown:'结果待确认',expired:'重启前结果未知'};
  const wrap=(node,title)=>{const box=document.createElement('details');box.className='panel servo-fold';box.innerHTML=`<summary>${title}</summary>`;node.before(box);box.append(node);return box;};
  window.mountServoWorkbench=()=>{
    const main=$('main'),live=main.querySelector('.servo-live-panel'),advanced=main.querySelector('.servo-details');
    if(!live||!advanced)return;
    main.classList.add('servo-workbench');
    main.querySelector('.page-heading h1').textContent='舵机调试';
    main.querySelector('.page-heading p').textContent='选择通道 → 读取行程 → 位置或往复测试';
    $('servo-select').hidden=true;
    const header=document.createElement('section');header.className='servo-workbench-status';
    header.innerHTML=`<div class="servo-channel-picker" aria-label="选择调试通道">${servoDraft.channels.map(c=>`<button type="button" data-servo-channel="${c.id}" aria-pressed="${c.id===selectedServo}"><b>S${c.id}</b><span>${esc(c.label)}</span><small id="servo-channel-current-${c.id}">电流 —</small></button>`).join('')}</div><div class="servo-link-grid"><div>Wi-Fi 信号<strong id="servo-link-rssi">—</strong></div><div>请求成功率<small>最近 64 次</small><strong id="servo-link-success">—</strong></div><div>平均往返耗时<strong id="servo-link-rtt">—</strong></div><div>遥测年龄<strong id="servo-link-age">—</strong></div></div><div class="servo-command-line" role="status"><strong id="servo-output-state">等待设备</strong><span id="servo-command-status">尚无控制命令</span></div>`;
    live.before(header);
    for(const b of header.querySelectorAll('[data-servo-channel]'))b.onclick=()=>{if($('servo-select').disabled)return;$('servo-select').value=b.dataset.servoChannel;$('servo-select').dispatchEvent(new Event('change'));};
    const toolbar=$('servo-form').querySelector('.form-actions');toolbar.className='param-toolbar servo-workbench-toolbar';
    header.after(toolbar);
    $('servo-read').textContent='读取舵机';$('servo-apply').textContent='写入修改';$('servo-copy').textContent='读回值填入草稿';
    $('servo-save').textContent='保存草稿';
    const grid=document.createElement('div');grid.className='servo-workbench-grid';live.before(grid);grid.append(live);
    const test=document.createElement('section');test.className='panel servo-test-panel';
    test.innerHTML='<div class="panel-header"><div><h2 class="panel-title">运动测试</h2><p class="panel-subtitle">主板持续执行，停止输出后再切换测试。</p></div></div><div class="panel-body"></div>';
    grid.append(test);const body=test.querySelector('.panel-body');
    const sweep=live.querySelector('.servo-sweep-box');body.append(sweep);
    sweep.querySelector('h3').textContent='位置保持 / 限位往复';
    sweep.querySelector('p').textContent='以舵机读回的行程为准，从中位起步。';
    const actions=sweep.querySelector('.page-actions');actions.prepend($('servo-live-start'));actions.append($('servo-live-stop'));
    $('servo-live-stop').innerHTML=icon('stop')+'停止输出';$('servo-sweep-stop').hidden=true;
    $('servo-sweep-start').innerHTML=icon('play')+'限位间往复';
    const direction=live.querySelector('.direction-test')?.parentElement;if(direction)body.append(direction);
    body.append($('servo-live-feedback'));
    const tip=document.createElement('p');tip.className='tiny muted';tip.textContent='停止 PWM 不会切断舵机电源。关闭页面不会停止板载往复。';body.append(tip);
    live.querySelector('.panel-title').textContent='位置与行程';
    live.querySelector('.panel-subtitle').textContent='停机时修改草稿；保持测试中拖动预览，松开保存。';
    const offset=live.querySelector('.live-range-offset');wrap(offset,'整体偏移与对称调整');
    wrap(advanced,'高级参数 · 读回与修改对照');
    const group=$('group-state')?.closest('section');if(group)wrap(group,'五路联动 · 电流保护与供电');
    const backups=main.querySelector('.ptk-backups');if(backups)main.append(backups);
    const form=$('servo-form'),fields=form.querySelector('.field-grid.editor-section');
    const table=document.createElement('div');table.className='servo-parameter-table';
    table.innerHTML='<input class="param-search" id="servo-parameter-search" placeholder="搜索参数名称或编号" aria-label="搜索舵机参数"><div class="table-wrap"><table class="data-table"><thead><tr><th>参数 / 单位</th><th>读回值</th><th>编辑值</th><th>状态</th></tr></thead><tbody id="servo-parameter-rows"></tbody></table></div><p class="tiny muted">写入位置：舵机内部存储。写入时暂停 PWM，自动备份，写后独立读回。出厂默认值未知。</p>';
    fields.before(table);
    for(const input of [...fields.querySelectorAll('input[name]')]){
      const key=input.name,tr=document.createElement('tr');tr.dataset.key=key;
      tr.innerHTML=`<td><b>${esc(workspace.fields[key][0])}</b><small>${esc(key)} · ${esc(workspace.fields[key][1]||'参数值')}</small></td><td data-readback>—</td><td></td><td data-diff>未读取</td>`;
      tr.children[2].append(input);$('servo-parameter-rows').append(tr);
    }fields.remove();
    $('servo-parameter-search').oninput=e=>{const term=e.target.value.trim().toLowerCase();for(const row of $('servo-parameter-rows').children)row.hidden=!row.textContent.toLowerCase().includes(term);};
    if(!catalog)catalog=api('/gcs/api/control-catalog').catch(()=>null);
    catalog.then(data=>{
      if(page!=='servos'||!table.isConnected)return;
      for(const p of data?.families?.servo?.parameters||[]){const input=form.elements[p.key];if(input){input.min=p.min;input.max=p.max;input.step=p.step;input.title=`${p.label} · ${p.min}～${p.max} ${p.unit||''}`;}}
    });
    updateServoWorkbench();
  };
  window.updateServoWorkbench=()=>{
    if(!$('servo-output-state'))return;
    const online=state?.source==='live'&&state?.link?.connected,t=state?.transport||{},group=state?.servo_group||{},s=state?.servo_live||{};
    for(const b of document.querySelectorAll('[data-servo-channel]')){b.disabled=$('servo-select').disabled;b.setAttribute('aria-pressed',String(Number(b.dataset.servoChannel)===selectedServo));const c=state?.channels?.[Number(b.dataset.servoChannel)];setText('servo-channel-current-'+b.dataset.servoChannel,'电流 '+(online?fmt(c?.current_a,2):'—')+' A');}
    setText('servo-link-rssi',online?fmt(state.link.rssi_dbm,0)+' dBm':'—');
    setText('servo-link-success',t.sample_count?fmt(t.success_percent,1)+' %':'—');
    setText('servo-link-rtt',t.sample_count?fmt(t.mean_rtt_ms,0)+' ms':'—');
    setText('servo-link-age',Number.isFinite(state?.link?.age_ms)?fmt(state.link.age_ms/1000,1)+' s':'—');
    setText('servo-output-state',!online?'设备离线 · 输出待确认':group.protection?.latched?'保护已锁定':s.active?(s.oscillating?`S${s.servo} 往复运行`:`S${s.servo} 保持测试`):group.enabled?'PWM 已启用':'PWM 已停止');
    const commands=t.control?.commands||[],last=commands.at(-1),pending=commands.filter(c=>['submitting','queued','executing','unknown'].includes(c.phase));
    setText('servo-command-status',last?`${last.label||last.operation} · ${phases[last.phase]||last.phase}${last.error?' · '+last.error:''}${pending.length>1?' · '+pending.length+' 条待确认':''}`:t.control?.protocol==='legacy'?'旧版控制接口':online?'等待操作':'连接设备后显示命令结果');
    const record=workspace?.readbacks?.[String(selectedServo)],current=record?.device_id===state?.link?.device_id&&record?.snapshot_id===state?.ptk_snapshot_id&&online;
    for(const row of $('servo-parameter-rows')?.children||[]){const k=row.dataset.key,v=record?.parameters?.[k],draft=servoDraft.channels[selectedServo].parameters[k];row.querySelector('[data-readback]').textContent=v==null?'—':v;const status=v==null?'未读取':draft!==v?'待写入':current?'一致':'历史读回';row.querySelector('[data-diff]').textContent=status;row.classList.toggle('parameter-dirty',v!=null&&draft!==v);}
  };
})();
