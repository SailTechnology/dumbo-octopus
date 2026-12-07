/* Render a backend eye pose; visibility decisions are made by the shared Python geometry. */
(function(root,factory){const api=factory();if(typeof module==='object'&&module.exports)module.exports=api;else root.FovGeometry=api;})(globalThis,function(){
  function hull(points){const rows=points.map(p=>p.slice(0,2)).sort((a,b)=>a[0]-b[0]||a[1]-b[1]);const unique=rows.filter((p,i)=>!i||p[0]!==rows[i-1][0]||p[1]!==rows[i-1][1]);if(unique.length<3)return unique;const cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);const half=rows=>{const out=[];for(const p of rows){while(out.length>1&&cross(out.at(-2),out.at(-1),p)<=0)out.pop();out.push(p);}return out;};return half(unique).slice(0,-1).concat(half([...unique].reverse()).slice(0,-1));}
  function mesh(eye,angleDeg,range){
    const origin=eye.origin_world_m,R=eye.R_world_eye,half=angleDeg*Math.PI/360,n=48;
    const transform=v=>origin.map((x,i)=>x+R[i].reduce((sum,a,j)=>sum+a*v[j],0));
    // Each cap vertex is range metres from the eye, matching the numerical
    // Euclidean range test. A planar cone end would incorrectly shorten it.
    const rings=Array.from({length:5},(_,k)=>Array.from({length:n},(_,i)=>{const a=half*k/4,b=2*Math.PI*i/n;return transform([range*Math.sin(a)*Math.cos(b),range*Math.sin(a)*Math.sin(b),range*Math.cos(a)]);}));
    const triangles=[];for(let i=0;i<n;i++){const j=(i+1)%n;triangles.push(origin,rings[4][i],rings[4][j]);for(let k=1;k<5;k++)triangles.push(rings[k-1][i],rings[k][i],rings[k][j],rings[k-1][i],rings[k][j],rings[k-1][j]);}
    return {origin,rings,triangles,axis:[origin,transform([0,0,range])],outlineXY:hull([origin,...rings.flat()])};
  }
  return {mesh,hull};
});
