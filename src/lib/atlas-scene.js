import * as THREE from 'three';
import { ACTIONS } from '../data/anatomy.js';
import { getCycleFrame, seekTime } from './atlas-store.js';
import { createMuscleSurface } from './muscle-surface.js';
import { createAnatomyModel, actionPose, POSE_KEYS as KEYS, REST_POSE as REST } from './anatomy-model.js';

/** Owns Three.js resources only; all application UI is rendered by React. */
export function createAtlasScene(stage, store, { onHover = () => {}, onReady = () => {}, onFps = () => {} } = {}) {
const rad=d=>d*Math.PI/180;
const AID=Object.fromEntries(ACTIONS.map(a=>[a.id,a]));

/* ---------- 场景 ---------- */
const renderer=new THREE.WebGLRenderer({antialias:true,alpha:true});
renderer.setPixelRatio(Math.min(devicePixelRatio,2));
renderer.outputColorSpace=THREE.SRGBColorSpace;
stage.insertBefore(renderer.domElement,stage.firstChild);
const canvas=renderer.domElement;
const scene=new THREE.Scene();
const camera=new THREE.PerspectiveCamera(32,1,.1,50);
scene.add(new THREE.HemisphereLight(0xfff4ea,0x30343c,.85));
const key=new THREE.DirectionalLight(0xffffff,.95);scene.add(key);scene.add(key.target);key.target.position.set(0,.9,0);
renderer.shadowMap.enabled=true;renderer.shadowMap.type=THREE.PCFShadowMap;
key.castShadow=true;key.shadow.mapSize.set(2048,2048);key.shadow.bias=-.0008;key.shadow.normalBias=.012;
Object.assign(key.shadow.camera,{left:-1.5,right:1.5,top:1.6,bottom:-1.4,near:.5,far:14});
const shadowFloor=new THREE.Mesh(new THREE.PlaneGeometry(6,6),new THREE.ShadowMaterial({opacity:.35}));
shadowFloor.rotation.x=-Math.PI/2;shadowFloor.receiveShadow=true;scene.add(shadowFloor);
const rim=new THREE.DirectionalLight(0x9db8ff,.45);scene.add(rim);

const floor=new THREE.Mesh(new THREE.CircleGeometry(.75,64),
  new THREE.MeshBasicMaterial({color:0x000000,transparent:true,opacity:.28}));
floor.rotation.x=-Math.PI/2;floor.position.y=-.002;scene.add(floor);
const ring=new THREE.Mesh(new THREE.RingGeometry(.75,.757,96),
  new THREE.MeshBasicMaterial({color:0x4a5562,transparent:true,opacity:.6}));
ring.rotation.x=-Math.PI/2;scene.add(ring);

/* ---------- 肌束 / 细纤维 / 微表面共用贴图，沿起止点方向随模型变形 ---------- */
const muscleSurface=createMuscleSurface(renderer.capabilities.getMaxAnisotropy());

/* ---------- 模型（骨架、肌肉、蒙皮、姿态）与渲染无关，见 anatomy-model.js ---------- */
const {body,seg,pickables,MUSCLES,C_TEND,applyPose,skinAll,setCol,setDepthMode,sphereGeo,baseMat,boneMat}=createAnatomyModel({muscleSurface});
scene.add(body);
const cur={...REST};



/* ---------- Interaction state ---------- */
let st = store.getSnapshot();
let hover = null;
let skinDirty = true;
let time = 0, progress = 0, direction = 0;
let animationId = 0, disposed = false, lastReport = 0;
const events = new AbortController();
let fpsStart = null, fpsFrames = 0;
document.addEventListener('visibilitychange', () => {
  fpsStart = null;fpsFrames = 0;onFps(null);
}, { signal: events.signal });
const C_DIM=0x6a5553,C_DIMT=0x9a938a;
canvas.setAttribute('aria-label', '可交互的 3D 肌肉解剖模型');
canvas.setAttribute('role', 'img');

function paint(){
  const A=st.action&&AID[st.action];
  // Keep the side view of the acetabulum unobstructed in the pelvic cutaway.
  for(const side of ['L','R'])seg['girdle'+side].visible=!(st.skeleton&&st.view.focus==='pelvis');
  for(const m of MUSCLES){
    let c=m.base,t=C_TEND,em=0x000000;
    if(A){
      if(A.ago.includes(m.id)){c=0xff4b33;em=0x3a0c04;}
      else if(A.syn.includes(m.id)){c=0xffa733;em=0x2e1a00;}
      else if(A.ant.includes(m.id)){c=0x4a93ff;em=0x061a3a;}
      else{c=C_DIM;t=C_DIMT;}
    }else if(st.muscle){
      if(st.muscle===m.id){c=0xff5a3c;em=0x471206;}else{c=C_DIM;t=C_DIMT;}
    }
    if(hover===m.id)em=em?(new THREE.Color(em)).addScalar(.12).getHex():0x3a1610;
    if(m.cur!==c){m.cur=c;setCol(m,c,t);}
    m.mat.emissive.setHex(em);
    const visible=!st.skeleton&&(st.muscle===m.id||(st.deep?!m.cover:!m.deep));
    for(const mesh of m.meshes){if(mesh.visible!==visible)skinDirty=true;mesh.visible=visible;}
  }
  setDepthMode(st.deep,st.skeleton);
}

const cam={theta:rad(25),phi:rad(84),dist:4.5,tx:0,ty:.92,goal:null};
const shoulderTarget=new THREE.Vector3();
function updCam(){
  const sp=Math.sin(cam.phi),following=st.view.focus==='pelvis';
  const shoulderFocus=st.view.focus==='shoulder';
  if(shoulderFocus)shoulderTarget.set(0,.21,0).applyMatrix4(seg.thorax.matrixWorld);
  const targetY=cam.ty+(following?seg.root.position.y-.98:shoulderFocus?shoulderTarget.y-1.43:0),targetZ=following?seg.root.position.z:shoulderFocus?shoulderTarget.z:0;
  camera.position.set(cam.tx+cam.dist*sp*Math.sin(cam.theta),targetY+cam.dist*Math.cos(cam.phi),targetZ+cam.dist*sp*Math.cos(cam.theta));
  camera.lookAt(cam.tx,targetY,targetZ);
  key.position.copy(camera.position).add(new THREE.Vector3(1.5,3,0).applyAxisAngle(new THREE.Vector3(0,1,0),cam.theta));
  rim.position.set(-camera.position.x,2.5,-camera.position.z);
}
function resize(){
  const w=Math.max(1,stage.clientWidth),h=Math.max(1,stage.clientHeight);
  renderer.setSize(w,h,false);camera.aspect=w/h;
  camera.fov=w/h<.75?44:32;camera.updateProjectionMatrix();
}
const observer=new ResizeObserver(resize);observer.observe(stage);resize();
const on=(name,handler,options={})=>canvas.addEventListener(name,handler,{...options,signal:events.signal});
const ptrs=new Map();let pointerDistance=0,pinch=0,gesture=false;
on('contextmenu',e=>e.preventDefault());
on('pointerdown',e=>{
  canvas.setPointerCapture(e.pointerId);ptrs.set(e.pointerId,{x:e.clientX,y:e.clientY,b:e.button});
  pointerDistance=0;gesture=ptrs.size>1;canvas.classList.add('drag');
  setHover(null);
  if(ptrs.size===2){const[p,q]=[...ptrs.values()];pinch=Math.hypot(p.x-q.x,p.y-q.y);}
});
on('pointermove',e=>{
  const p=ptrs.get(e.pointerId);
  if(!p){hoverAt(e);return;}
  const dx=e.clientX-p.x,dy=e.clientY-p.y;p.x=e.clientX;p.y=e.clientY;pointerDistance+=Math.abs(dx)+Math.abs(dy);
  if(ptrs.size===2){
    const[a,b]=[...ptrs.values()];const d=Math.hypot(a.x-b.x,a.y-b.y);
    if(pinch&&d>0)cam.dist=Math.min(9,Math.max(.65,cam.dist*pinch/d));pinch=d;return;
  }
  if(p.b===2||e.shiftKey){
    const k=cam.dist*.0011;cam.ty=Math.min(1.8,Math.max(0,cam.ty+dy*k));cam.tx=Math.min(.8,Math.max(-.8,cam.tx-dx*k*Math.cos(cam.theta)));
  }else{
    cam.goal=null;cam.theta-=dx*.008;cam.phi=Math.min(Math.PI-.15,Math.max(.15,cam.phi-dy*.006));
    if(pointerDistance>6&&st.spin)store.setSpin(false);
  }
});
function up(e){
  const p=ptrs.get(e.pointerId);ptrs.delete(e.pointerId);pinch=0;
  if(!ptrs.size)canvas.classList.remove('drag');
  if(e.type==='pointerup'&&!gesture&&p&&pointerDistance<6&&p.b===0){const id=pick(e);if(id)store.selectMuscle(id);}
}
on('pointerup',up);on('pointercancel',up);
on('pointerleave',()=>setHover(null));
on('wheel',e=>{e.preventDefault();cam.dist=Math.min(9,Math.max(.65,cam.dist*Math.exp(e.deltaY*.001)));},{passive:false});
const ray=new THREE.Raycaster(),nd=new THREE.Vector2();
function pick(e){
  const r=canvas.getBoundingClientRect();
  nd.set((e.clientX-r.left)/r.width*2-1,-(e.clientY-r.top)/r.height*2+1);
  ray.setFromCamera(nd,camera);
  const hit=ray.intersectObjects(pickables.filter(o=>o.visible),false)[0];
  return hit?hit.object.userData.mid||null:null;
}
function setHover(id){
  if(hover!==id){hover=id;paint();}
  if(!id)onHover(null);
}
function hoverAt(e){
  if(e.pointerType==='touch')return;
  const id=pick(e);setHover(id);
  if(id){const r=stage.getBoundingClientRect();onHover({id,x:e.clientX-r.left,y:e.clientY-r.top});}
  canvas.style.cursor=id?'pointer':'';
}
const unsubscribe=store.subscribe(()=>{
  const next=store.getSnapshot();
  if(next.view.focus!==st.view.focus){cam.ty=next.view.focus==='pelvis'?.97:next.view.focus==='shoulder'?1.43:.92;cam.dist=next.view.focus==='pelvis'?.85:next.view.focus==='shoulder'?1.25:4.5;cam.tx=0;}
  if(next.view.version!==st.view.version)cam.goal=rad(next.view.angle);
  if(next.spin&&!st.spin)cam.goal=null;
  if(next.action!==st.action){time=0;progress=0;direction=0;}
  if(next.seek.version!==st.seek.version){
    direction=Math.sign(next.seek.progress-progress)||direction;
    progress=next.seek.progress;time=seekTime(progress);
  }
  if(next.deep!==st.deep||next.skeleton!==st.skeleton)skinDirty=true;
  st=next;paint();
});
if(st.action){progress=st.seek.progress;time=seekTime(progress);}
cam.goal=rad(st.view.angle);
if(st.view.focus==='pelvis'){cam.ty=.97;cam.dist=.85;}
if(st.view.focus==='shoulder'){cam.ty=1.43;cam.dist=1.25;}
let last=performance.now(),first=true,previousSide,lastSkinnedSide;
function frame(now){
  if(disposed)return;
  const dt=Math.min(.05,(now-last)/1000);last=now;
  const A=st.action&&AID[st.action];
  let target=REST,side;
  if(A){
    if(st.playing){time+=dt;const sample=getCycleFrame(time);progress=sample.progress;direction=sample.direction;}
    target=actionPose(A,progress);
    side=A.side;
    // Keep React readouts at 20 Hz while WebGL animation follows display refresh.
    if(now-lastReport>=50){store.updatePlayback({progress,direction});lastReport=now;}
  }
  const k=st.playing?1-Math.pow(.0005,dt):1;let moved=first?1:0;first=false;
  for(const key of KEYS){const d=(target[key]-cur[key])*k;cur[key]+=d;moved+=Math.abs(d);}
  const poseSide=side||previousSide;
  applyPose(cur,poseSide);
  if(moved>1e-4||skinDirty||poseSide!==lastSkinnedSide){skinAll({visibleOnly:true});skinDirty=false;lastSkinnedSide=poseSide;}
  if(A)previousSide=A.side;else if(Math.abs(cur.hipFlex)+Math.abs(cur.hipAbd)+Math.abs(cur.knee)<.5)previousSide=undefined;
  if(st.spin)cam.theta+=dt*.5;
  if(cam.goal!==null){
    let d=cam.goal-cam.theta;d=Math.atan2(Math.sin(d),Math.cos(d));
    cam.theta+=d*Math.min(1,dt*6);cam.phi+=(rad(84)-cam.phi)*Math.min(1,dt*6);
    if(Math.abs(d)<.002)cam.goal=null;
  }
  updCam();renderer.render(scene,camera);
  if(!document.hidden){
    const renderedAt=performance.now();
    if(fpsStart===null)fpsStart=renderedAt;
    else{
      fpsFrames++;
      const elapsed=renderedAt-fpsStart;
      if(elapsed>=500){
        onFps(Math.round(fpsFrames*1000/elapsed));
        fpsStart=renderedAt;fpsFrames=0;
      }
    }
  }
  animationId=requestAnimationFrame(frame);
}
paint();animationId=requestAnimationFrame(frame);onReady();
return ()=>{
  disposed=true;cancelAnimationFrame(animationId);unsubscribe();observer.disconnect();events.abort();
  const geometries=new Set([sphereGeo]);
  const materials=new Set([baseMat,boneMat]);
  const textures=new Set(Object.values(muscleSurface));
  scene.traverse(object=>{
    if(object.geometry)geometries.add(object.geometry);
    if(object.material){
      for(const material of Array.isArray(object.material)?object.material:[object.material]){
        materials.add(material);
        for(const value of Object.values(material))if(value?.isTexture)textures.add(value);
      }
    }
    if(object.shadow)object.shadow.dispose();
  });
  geometries.forEach(geometry=>geometry.dispose());
  materials.forEach(material=>material.dispose());
  textures.forEach(texture=>texture.dispose());
  renderer.dispose();renderer.forceContextLoss();canvas.remove();
};
}
