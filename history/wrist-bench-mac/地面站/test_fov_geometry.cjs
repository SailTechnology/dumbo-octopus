const assert=require('node:assert/strict');
const {mesh}=require('./web/fov-geometry.js');
const eye={origin_world_m:[1,2,.3],R_world_eye:[[0,0,1],[1,0,0],[0,1,0]]};
const fov=mesh(eye,60,4),axis=[1,0,0];
for(const ring of fov.rings)for(const p of ring){const v=p.map((x,i)=>x-eye.origin_world_m[i]);assert.ok(Math.abs(Math.hypot(...v)-4)<1e-12);assert.ok(v.reduce((s,x,i)=>s+x*axis[i],0)/4>=Math.cos(Math.PI/6)-1e-12);}
assert.deepEqual(fov.axis[1],[5,2,.3]);
assert.ok(fov.outlineXY.length>3);
assert.ok(fov.triangles.every(p=>p.length===3&&p.every(Number.isFinite)));
console.log('FOV rendering: exact eye origin, full rotation, spherical range and XY projection passed');
