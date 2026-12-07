/* Integration-only bridge. Original optical monitor sources remain intact. */
(() => {
  'use strict';
  const embedded=window.parent!==window,send=data=>{if(embedded)window.parent.postMessage(data,location.origin);};
  const routes={'/':'monitor','/test':'monitor','/diagnostics':'diagnostics','/station':'calibrate','/station.html':'calibrate','/fusion':'fusion','/fusion.html':'fusion'};
  document.addEventListener('click',e=>{const a=e.target.closest('a[href]');if(!a||!embedded||a.download)return;const u=new URL(a.href,location.href);if(u.origin===location.origin&&routes[u.pathname]){e.preventDefault();e.stopImmediatePropagation();send({type:'gcs:navigate',page:routes[u.pathname]});}},true);
  document.addEventListener('submit',e=>{if(!['connect-form','gs-connect-form'].includes(e.target.id)||!embedded)return;e.preventDefault();e.stopImmediatePropagation();send({type:'gcs:connect',url:document.getElementById(e.target.id==='gs-connect-form'?'gs-board-url':'board-url')?.value});},true);
  if(embedded){document.querySelector('main>header,.shell>.page-header')?.classList.add('gcs-embedded-header');}
  const originalFetch=window.fetch.bind(window);
  window.fetch=async(input,options)=>{const u=new URL(typeof input==='string'?input:input.url,location.href);
    const response=await originalFetch(input,options);
    if(response.ok&&options?.method?.toUpperCase()==='POST'&&u.pathname.startsWith('/api/station/')&&!u.pathname.includes('capture'))send({type:'gcs:draft-changed'});
    return response;
  };
  const table=document.getElementById('gs-beacon-table');if(!table)return;
  const manualInputs=()=>{
    for(const input of table.querySelectorAll('input[data-field="frequency_hz"]')){input.type='number';input.min='1';input.max='100';input.step='.001';}
    for(const id of ['gs-window','gs-update']){const input=document.getElementById(id);if(input)input.readOnly=false;}
  };
  manualInputs();new MutationObserver(manualInputs).observe(table,{childList:true,subtree:true});
  const add=document.getElementById('gs-add-beacon');if(add){add.textContent='打开信标布置';add.onclick=e=>{e.preventDefault();send({type:'gcs:navigate',page:'layout'});};}
})();
