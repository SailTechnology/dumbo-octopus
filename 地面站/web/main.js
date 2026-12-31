import {api,notify} from './api.js';
import {store,setState} from './store.js';
import {mountTopbar} from './components/topbar.js';
const pages={motion:'trial',engineering:'motion',servos:'servos',optical:'optical',navigation:'navigation',
  installation:'installation',logs:'logs',force:'force',mapping:'mapping',wrist:'wrist'};
const main=document.querySelector('#main');
let generation=0;
const top=mountTopbar(document.querySelector('#top'),navigate);
async function renew(){try{await api('/gcs/api/view',{page:store.page==='engineering'?'motion':store.page});
}catch(e){notify('页面订阅未确认：'+e.message,true);
}}
async function navigate(page){if(!Object.hasOwn(pages,page))page='motion';
main.firstElementChild?._dispose?.();
store.page=page;
const id=++generation;
top();
location.hash=page;
const container=document.createElement('div');
main.replaceChildren(container);
void renew();
try{const module=await import('./pages/'+pages[page]+'.js');
if(id===generation)await module.mount(container,page==='motion'?{legacy:new URLSearchParams(location.search).get('legacy')==='1'}:undefined);
}catch(e){if(id===generation){container.textContent='页面加载失败：'+e.message;
notify(e.message,true);
}}}
window.addEventListener('hashchange',()=>{const page=location.hash.slice(1);
if(page&&page!==store.page)void navigate(page);
});
const source=new EventSource('/gcs/api/stream');
source.onmessage=e=>{try{setState(JSON.parse(e.data));
}catch(err){notify('遥测格式无效：'+err.message,true);
}};
source.onerror=()=>{void api('/gcs/api/state').then(setState).catch(()=>notify('本地服务或实时流已断开',true));
};
void api('/gcs/api/state').then(setState).catch(e=>notify('初始状态读取失败：'+e.message,true));
setInterval(renew,2000);
void navigate(location.hash.slice(1)||'motion');
