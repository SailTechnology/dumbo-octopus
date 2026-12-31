export const routeId='w480-route-v1';
export const routeNames=['','两潜两浮','近底前进'];
export function checkRoute(t){
  const cycle=t.route_kind===1,n=cycle?4:1;
  if(!cycle&&t.route_kind!==2)throw Error('未知组合运动');
  for(const [a,min,max] of [[t.route_cm,10,200],[t.route_yaw,-180,180]]){
    if(!Array.isArray(a)||a.length!==n||!a.every(x=>Number.isInteger(x)&&x>=min&&x<=max))
      throw Error('每段请设置整数深度 10–200 cm 和相对航向 −180° 至 180°');
  }
  const [a,b,c,d]=t.route_cm;
  if(cycle&&Math.min(a-b,c-b,c-d)<=15)throw Error('两潜两浮须深浅交替，每段落差超过 15 cm');
  if(!cycle&&!(t.forward_pct>=1))throw Error('近底前进需要正前推');
}
export function routeText(t,step){
  const phase=t.route_kind===1?['第一次下潜','第一次上浮','第二次下潜','第二次上浮','浅水定深'][step]:
    step===1?'定深前进':step===0?'控深，暂停前推':'';
  return [routeNames[t.route_kind],phase,t.route_cm.join(' → ')+' cm',
    '相对航向 '+t.route_yaw.join(' / ')+'°','前推 '+t.forward_pct+'%'].filter(Boolean).join(' · ');
}
