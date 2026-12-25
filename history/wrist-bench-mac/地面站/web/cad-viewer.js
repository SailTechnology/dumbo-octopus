/* Local WebGL viewer of the original V1 assembly tessellation. No CDN. */
(() => {
  const V={sub:(a,b)=>a.map((v,i)=>v-b[i]),dot:(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),cross:(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],unit:a=>{const n=Math.hypot(...a)||1;return a.map(v=>v/n);}};
  function multiply(a,b){const c=new Float32Array(16);for(let r=0;r<4;r++)for(let col=0;col<4;col++)for(let k=0;k<4;k++)c[col*4+r]+=a[k*4+r]*b[col*4+k];return c;}
  function perspective(fov,aspect,near,far){const f=1/Math.tan(fov/2),m=new Float32Array(16);m[0]=f/aspect;m[5]=f;m[10]=(far+near)/(near-far);m[11]=-1;m[14]=2*far*near/(near-far);return m;}
  function lookAt(eye,target){const z=V.unit(V.sub(eye,target)),x=V.unit(V.cross([0,1,0],z)),y=V.cross(z,x);return new Float32Array([x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-V.dot(x,eye),-V.dot(y,eye),-V.dot(z,eye),1]);}
  const identity=new Float32Array([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]);
  let modelPromise;
  function model(){if(!modelPromise)modelPromise=Promise.all([fetch('/assets/model.json').then(r=>{if(!r.ok)throw Error('原生模型正在准备');return r.json();}),fetch('/assets/kinematics.json').then(r=>r.json()),fetch('/assets/model.bin').then(r=>{if(!r.ok)throw Error('原生模型尚未生成');return r.arrayBuffer();})]).catch(e=>{modelPromise=null;throw e;});return modelPromise;}
  class CadViewer {
    constructor(canvas,options={}){
      this.canvas=canvas;this.options=options;this.yaw=.55;this.pitch=.48;this.zoom=1;this.shell=options.transparentShell===true;this.disposed=false;this.scene=null;this.radius=.19;
      this.canvas.dataset.shell=this.shell?'transparent':'opaque';
      this.gl=canvas.getContext('webgl',{antialias:true,alpha:false,preserveDrawingBuffer:true});
      if(!this.gl){this.message('当前浏览器不支持 WebGL');return;}
      this.init();let drag;
      canvas.onpointerdown=e=>{drag={x:e.clientX,y:e.clientY,yaw:this.yaw,pitch:this.pitch};canvas.setPointerCapture(e.pointerId);};
      canvas.onpointermove=e=>{if(!drag)return;this.yaw=drag.yaw+(e.clientX-drag.x)*.008;this.pitch=Math.max(-1.3,Math.min(1.3,drag.pitch+(e.clientY-drag.y)*.008));this.draw();};
      canvas.onpointerup=canvas.onpointercancel=()=>drag=null;
      canvas.addEventListener('wheel',e=>{e.preventDefault();this.zoom=Math.max(.35,Math.min(4,this.zoom*Math.exp(e.deltaY*.001)));this.draw();},{passive:false});
      this.observer=new ResizeObserver(()=>this.draw());this.observer.observe(canvas);
      model().then(([metadata,kinematics,binary])=>{if(this.disposed)return;this.metadata=metadata;this.kinematics=kinematics;this.buffer=this.gl.createBuffer();this.gl.bindBuffer(this.gl.ARRAY_BUFFER,this.buffer);this.gl.bufferData(this.gl.ARRAY_BUFFER,new Float32Array(binary),this.gl.STATIC_DRAW);this.radius=metadata.radius_m;this.canvas.dataset.model=metadata.source_label;this.canvas.dataset.triangles=metadata.triangles;this.message('');this.draw();}).catch(e=>this.message(e.message));
    }
    message(text){const element=this.canvas.parentElement.querySelector('.cad-message');if(element){element.textContent=text;element.hidden=!text;}}
    init(){const gl=this.gl;const shader=(type,code)=>{const s=gl.createShader(type);gl.shaderSource(s,code);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s;};this.program=gl.createProgram();gl.attachShader(this.program,shader(gl.VERTEX_SHADER,`attribute vec3 position;attribute vec3 normal;uniform mat4 projectionView;uniform mat4 rotation;uniform vec3 offset;varying vec3 vN;varying vec3 vP;void main(){vP=(rotation*vec4(position,1.0)).xyz+offset;vN=mat3(rotation)*normal;gl_Position=projectionView*vec4(vP,1.0);}`));gl.attachShader(this.program,shader(gl.FRAGMENT_SHADER,`precision mediump float;uniform vec4 color;uniform vec3 eye;uniform float unlit;varying vec3 vN;varying vec3 vP;void main(){vec3 n=normalize(vN);if(!gl_FrontFacing)n=-n;vec3 l=normalize(vec3(-.3,.9,1.0));vec3 v=normalize(eye-vP);float light=.42+.48*max(0.,dot(n,l))+.18*max(0.,dot(n,normalize(vec3(.7,.3,-1.))));float spec=pow(max(0.,dot(n,normalize(l+v))),34.)*.23;vec3 rgb=mix(color.rgb*light+vec3(spec),color.rgb,unlit);gl_FragColor=vec4(rgb,color.a);}`));gl.linkProgram(this.program);if(!gl.getProgramParameter(this.program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(this.program));this.locations={};for(const name of ['projectionView','rotation','offset','color','eye','unlit'])this.locations[name]=gl.getUniformLocation(this.program,name);this.position=gl.getAttribLocation(this.program,'position');this.normal=gl.getAttribLocation(this.program,'normal');gl.enable(gl.DEPTH_TEST);gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);}
    jointMatrices(){
      const joints=this.kinematics?.joints||{},angles=this.scene?.joint_angles_deg||{},transforms={base:identity};
      for(const name of ['A1','B1','A2','B2','W']){
        const j=joints[name];if(!j)continue;
        const [x,y,z]=j.axis_cad,p=j.origin_cad_m,a=(angles[name]||0)*Math.PI/180,c=Math.cos(a),s=Math.sin(a),t=1-c;
        const m=new Float32Array([t*x*x+c,t*x*y+s*z,t*x*z-s*y,0,t*x*y-s*z,t*y*y+c,t*y*z+s*x,0,t*x*z+s*y,t*y*z-s*x,t*z*z+c,0,0,0,0,1]);
        for(let r=0;r<3;r++)m[12+r]=p[r]-(m[r]*p[0]+m[4+r]*p[1]+m[8+r]*p[2]);
        transforms[name]=multiply(transforms[j.parent]||identity,m);
      }
      return transforms;
    }
    reset(){this.focusRobot=false;this.yaw=.55;this.pitch=.48;this.zoom=1;this.draw();}
    setScene(scene){this.scene=scene;this.draw();}
    bind(buffer){const gl=this.gl;gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.enableVertexAttribArray(this.position);gl.enableVertexAttribArray(this.normal);gl.vertexAttribPointer(this.position,3,gl.FLOAT,false,24,0);gl.vertexAttribPointer(this.normal,3,gl.FLOAT,false,24,12);}
    tempGeometry(values){const gl=this.gl,buffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(values),gl.STREAM_DRAW);return buffer;}
    draw(){
      if(this.disposed||!this.gl||!this.metadata)return;const gl=this.gl,canvas=this.canvas,rect=canvas.getBoundingClientRect();if(!rect.width||!rect.height)return;const dpr=Math.min(devicePixelRatio||1,2);canvas.width=Math.round(rect.width*dpr);canvas.height=Math.round(rect.height*dpr);gl.viewport(0,0,canvas.width,canvas.height);gl.clearColor(.065,.16,.19,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.useProgram(this.program);const loc=this.locations;
      let radius=this.radius,target=[0,0,0];const points=[];if(this.scene){const reference=this.scene.reference;for(const b of this.scene.beacons){if(b.position_m.every(Number.isFinite)){const p=b.position_m;points.push({channel:b.channel,enabled:b.enabled,p:[p[1]-reference[1],p[2]-reference[2],p[0]-reference[0]]});}}for(const b of points)radius=Math.max(radius,Math.hypot(...b.p));for(const p of this.scene.fit_points||[])radius=Math.max(radius,Math.hypot(p[0]-reference[0],p[1]-reference[1],p[2]-reference[2]));radius=Math.max(radius,.6);if(this.scene.eye_frames&&this.scene.fov)for(const eye of Object.values(this.scene.eye_frames))radius=Math.max(radius,Math.hypot(...eye.origin_world_m.map((v,i)=>v-reference[i]))+this.scene.fov.range_m);}
      if(this.scene&&this.focusRobot){const p=this.scene.robot_position_m||this.scene.reference,ref=this.scene.reference;target=[p[1]-ref[1],p[2]-ref[2],p[0]-ref[0]];radius=this.scene.closeup?this.radius:.3;}
      const aspect=rect.width/rect.height,distance=radius/Math.tan(.31)*1.22*this.zoom/Math.min(1,aspect);const eye=[target[0]+Math.sin(this.yaw)*Math.cos(this.pitch)*distance,target[1]+Math.sin(this.pitch)*distance,target[2]+Math.cos(this.yaw)*Math.cos(this.pitch)*distance];const pv=multiply(perspective(.62,aspect,.001,Math.max(20,distance*8)),lookAt(eye,target));gl.uniformMatrix4fv(loc.projectionView,false,pv);gl.uniformMatrix4fv(loc.rotation,false,identity);gl.uniform3fv(loc.offset,[0,0,0]);gl.uniform3fv(loc.eye,eye);gl.uniform1f(loc.unlit,0);
      const size=this.scene?Math.ceil(radius):.24,step=this.scene?Math.max(.25,size/8):.02,floor=this.scene?(this.scene.floor_z_m??0)-(this.scene.reference[2]||0):this.metadata.bounds_min_m[1]-.014;const lines=[];for(let v=-size;v<=size+.00001;v+=step){lines.push(v,floor,-size,0,1,0,v,floor,size,0,1,0,-size,floor,v,0,1,0,size,floor,v,0,1,0);}let temp=this.tempGeometry(lines);this.bind(temp);gl.uniform4fv(loc.color,[.16,.31,.34,1]);gl.uniform1f(loc.unlit,1);gl.drawArrays(gl.LINES,0,lines.length/6);gl.deleteBuffer(temp);
      const reference=this.scene?.reference||[0,0,0],world=p=>[p[1]-reference[1],p[2]-reference[2],p[0]-reference[0]],robot=this.scene?.robot_position_m?world(this.scene.robot_position_m):[0,0,0];gl.uniform3fv(loc.offset,robot);this.bind(this.buffer);gl.uniform1f(loc.unlit,0);
      const yaw=(this.scene?.yaw_deg||0)*Math.PI/180,c=Math.cos(yaw),s=Math.sin(yaw),body=this.scene?.body_rotation||[[c,-s,0],[s,c,0],[0,0,1]],perm=[1,2,0],rotation=new Float32Array([body[perm[0]][perm[0]],body[perm[1]][perm[0]],body[perm[2]][perm[0]],0,body[perm[0]][perm[1]],body[perm[1]][perm[1]],body[perm[2]][perm[1]],0,body[perm[0]][perm[2]],body[perm[1]][perm[2]],body[perm[2]][perm[2]],0,0,0,0,1]);gl.uniformMatrix4fv(loc.rotation,false,rotation);
      const joints=this.jointMatrices();
      for(const transparent of [false,true]){gl.depthMask(!transparent);for(const group of this.metadata.groups){const alpha=this.shell?group.color[3]:1;if((alpha<1)!==transparent)continue;const joint=this.kinematics?.groups[group.name];gl.uniformMatrix4fv(loc.rotation,false,joint?multiply(rotation,joints[joint]||identity):rotation);gl.uniform4fv(loc.color,[...group.color.slice(0,3),alpha]);gl.drawArrays(gl.TRIANGLES,group.start,group.count);}}gl.depthMask(true);gl.uniformMatrix4fv(loc.rotation,false,identity);
      if(this.scene){const lightSize=Math.max(.025,radius*.013);for(const b of points){const p=b.p,verts=[];const top=[0,lightSize*1.7,0],bottom=[0,-lightSize*1.7,0],ring=[[lightSize,0,0],[0,0,lightSize],[-lightSize,0,0],[0,0,-lightSize]];for(let i=0;i<4;i++){for(const tri of [[top,ring[i],ring[(i+1)%4]],[bottom,ring[(i+1)%4],ring[i]]]){const n=V.unit(V.cross(V.sub(tri[1],tri[0]),V.sub(tri[2],tri[0])));for(const v of tri)verts.push(...v,...n);}}temp=this.tempGeometry(verts);this.bind(temp);gl.uniform3fv(loc.offset,p);const visible=this.scene.visible_channels?.includes(b.channel);gl.uniform4fv(loc.color,this.scene.visible_channels?(visible?[.5,.94,.84,1]:[.32,.44,.56,.8]):b.enabled?[.97,.64,.3,1]:[.4,.55,.58,.7]);gl.uniform1f(loc.unlit,.4);gl.drawArrays(gl.TRIANGLES,0,verts.length/6);gl.deleteBuffer(temp);
        if(!this.scene.eye_frames){const ray=[...robot,0,1,0,...p,0,1,0];temp=this.tempGeometry(ray);this.bind(temp);gl.uniform3fv(loc.offset,[0,0,0]);gl.uniform4fv(loc.color,b.enabled?[.45,.66,.55,.5]:[.2,.35,.37,.3]);gl.uniform1f(loc.unlit,1);gl.drawArrays(gl.LINES,0,2);gl.deleteBuffer(temp);}
      }}
      if(this.scene){
        gl.uniformMatrix4fv(loc.rotation,false,identity);gl.uniform3fv(loc.offset,[0,0,0]);gl.uniform1f(loc.unlit,1);
        const draw=(pts,color,mode)=>{const data=pts.flatMap(p=>[...p,0,1,0]);const buffer=this.tempGeometry(data);this.bind(buffer);gl.uniform4fv(loc.color,color);gl.drawArrays(mode,0,pts.length);gl.deleteBuffer(buffer);};
        for(const path of this.scene.paths||[])if(path.points.length>1)draw(path.points.map(world),path.color,gl.LINE_STRIP);
        if(this.scene.eye_frames&&this.scene.fov){
          let index=0;for(const eye of Object.values(this.scene.eye_frames)){
            const color=index++===0?[.64,.59,.98]:[.37,.71,.98],mesh=FovGeometry.mesh(eye,this.scene.fov.angle_deg,this.scene.fov.range_m);
            gl.depthMask(false);draw(mesh.triangles.map(world),[...color,.045],gl.TRIANGLES);
            draw([...mesh.rings[4],mesh.rings[4][0]].map(world),[...color,.7],gl.LINE_STRIP);
            const edges=[];for(let i=0;i<48;i+=12)edges.push(world(mesh.origin),world(mesh.rings[4][i]));
            draw(edges,[...color,.65],gl.LINES);draw(mesh.axis.map(world),[...color,.6],gl.LINES);
            for(const channel of eye.visible_channels||[]){const beacon=this.scene.beacons.find(b=>b.channel===channel);if(beacon)draw([world(eye.origin_world_m),world(beacon.position_m)],[...color,.6],gl.LINES);}
            gl.depthMask(true);
          }
        }
      }
      const overlay=canvas.parentElement.querySelector('.cad-labels');if(overlay){overlay.innerHTML=points.map(b=>{const p=b.p,w=pv[3]*p[0]+pv[7]*p[1]+pv[11]*p[2]+pv[15],x=(pv[0]*p[0]+pv[4]*p[1]+pv[8]*p[2]+pv[12])/w,y=(pv[1]*p[0]+pv[5]*p[1]+pv[9]*p[2]+pv[13])/w;return w>0&&Math.abs(x)<1&&Math.abs(y)<1?`<span style="left:${(x+1)*50}%;top:${(1-y)*50}%">H${b.channel}</span>`:'';}).join('');}
    }
    dispose(){this.disposed=true;this.observer?.disconnect();if(this.buffer)this.gl.deleteBuffer(this.buffer);this.gl?.deleteProgram(this.program);this.canvas.onpointerdown=this.canvas.onpointermove=this.canvas.onpointerup=null;}
  }
  window.CadViewer=CadViewer;window.cadViewers=[];
  window.mountCad=(id,options)=>{const canvas=document.getElementById(id);if(!canvas)return null;const viewer=new CadViewer(canvas,options);window.cadViewers.push(viewer);return viewer;};
  window.disposeCad=()=>{window.cadViewers.forEach(v=>v.dispose());window.cadViewers=[];};
})();
