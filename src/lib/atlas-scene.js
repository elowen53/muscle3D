import * as THREE from 'three';
import { MUSCLES as muscleData, ACTIONS } from '../data/anatomy.js';
import { getCycleFrame, seekTime } from './atlas-store.js';
import { createMuscleSurface, smoothMuscleSeam } from './muscle-surface.js';

/** Owns Three.js resources only; all application UI is rendered by React. */
export function createAtlasScene(stage, store, { onHover = () => {}, onReady = () => {} } = {}) {
const MUSCLES = muscleData.map(m => ({ ...m }));
const rad=d=>d*Math.PI/180;
const MID=Object.fromEntries(MUSCLES.map(m=>[m.id,m]));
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

/* ---------- 骨架（骨段层级） ---------- */
const body=new THREE.Group();scene.add(body);
const seg={},piv={},depth={};
function mk(name,parent,x,y,z){
  const g=new THREE.Group();piv[name]=new THREE.Vector3(x,y,z);
  if(parent){g.position.copy(piv[name]).sub(piv[parent]);seg[parent].add(g);}
  else{g.position.copy(piv[name]);body.add(g);}
  depth[name]=parent?depth[parent]+1:0;
  seg[name]=g;return g;
}
mk('root',null,0,.98,0);
mk('lumbar','root',0,1.02,0);
mk('thorax','lumbar',0,1.22,0);
for(const [S_,s] of [['L',1],['R',-1]]){
  mk('girdle'+S_,'thorax',s*.13,1.43,0);
  mk('shoulder'+S_,'girdle'+S_,s*.2,1.43,0).rotation.order='YZX';
  mk('uarm'+S_,'shoulder'+S_,s*.2,1.43,0);
  mk('elbow'+S_,'uarm'+S_,s*.2,1.13,0);
  mk('wrist'+S_,'elbow'+S_,s*.2,.87,0);
  mk('hip'+S_,'root',s*.095,.93,0);
  mk('knee'+S_,'hip'+S_,s*.095,.5,0);
  mk('ankle'+S_,'knee'+S_,s*.095,.08,0);
}

/* ---------- 数学小工具 ---------- */
const clamp=(x,a=0,b=1)=>Math.min(b,Math.max(a,x));
const sm=t=>{t=clamp(t);return t*t*(3-2*t);};
const cr=(a,b,c,d,u)=>.5*(2*b+(-a+c)*u+(2*a-5*b+4*c-d)*u*u+(-a+3*b-3*c+d)*u*u*u);
function crv(pts,t){               // 过控制点的 Catmull-Rom 曲线
  const n=pts.length;if(n===1)return pts[0].slice();
  const f=clamp(t)*(n-1),i=Math.min(n-2,Math.floor(f)),u=f-i;
  const p0=pts[Math.max(0,i-1)],p1=pts[i],p2=pts[i+1],p3=pts[Math.min(n-1,i+2)];
  return [cr(p0[0],p1[0],p2[0],p3[0],u),cr(p0[1],p1[1],p2[1],p3[1],u),cr(p0[2],p1[2],p2[2],p3[2],u)];
}
const nrm=v=>{const l=Math.hypot(v[0],v[1],v[2])||1;return [v[0]/l,v[1]/l,v[2]/l];};
const crs=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];

/* ---------- 躯干解析曲面：各高度的 半宽 / 前厚 / 后厚 ---------- */
const TP=[[.825,.02,.015,.02],[.845,.085,.05,.06],[.88,.135,.075,.085],[.93,.165,.09,.1],[.99,.16,.092,.092],
 [1.06,.14,.09,.08],[1.12,.135,.092,.078],[1.2,.148,.098,.09],[1.3,.165,.108,.105],[1.38,.172,.105,.108],
 [1.44,.165,.09,.1],[1.475,.13,.065,.085],[1.5,.08,.052,.068],[1.53,.058,.05,.058],[1.6,.052,.05,.055]];
const TN=2.4;
function tprof(y){
  const n=TP.length;y=clamp(y,TP[0][0],TP[n-1][0]);let i=0;while(i<n-2&&y>TP[i+1][0])i++;
  const u=(y-TP[i][0])/(TP[i+1][0]-TP[i][0]),p0=TP[Math.max(0,i-1)],p1=TP[i],p2=TP[i+1],p3=TP[Math.min(n-1,i+2)];
  return [1,2,3].map(k=>Math.max(.005,cr(p0[k],p1[k],p2[k],p3[k],u)));
}
/* 躯干表面上的点：th 为绕身体的角度（0=正前，90=左侧，180=正后），h 为离开表面的高度 */
function S(th,y,h=0){
  const [a,bf,bb]=tprof(y),r=rad(th),s=Math.sin(r),c=Math.cos(r),e=2/TN;
  let x=a*Math.sign(s)*Math.pow(Math.abs(s),e),z=(c>=0?bf:bb)*Math.sign(c)*Math.pow(Math.abs(c),e);
  if(h){const l=Math.hypot(x,z)||1;x*=1+h/l;z*=1+h/l;}
  return [x,y,z];
}
function wrapPt(p,h){               // 把落入躯干内部的点推到表面之外
  if(p[1]<.84||p[1]>1.6)return;
  const [a,bf,bb]=tprof(p[1]),b=p[2]>=0?bf:bb,r=Math.hypot(p[0],p[2]);if(r<1e-5)return;
  const f=Math.pow(Math.pow(Math.abs(p[0]/a),TN)+Math.pow(Math.abs(p[2]/b),TN),1/TN),need=r/f+h;
  if(r<need){p[0]*=need/r;p[2]*=need/r;}
}

/* ---------- 刚性底层部件（骨骼 / 筋膜色） ---------- */
const sphereGeo=new THREE.SphereGeometry(1,28,18);
const baseMat=new THREE.MeshStandardMaterial({color:0xd6c6b2,roughness:.7,metalness:0,side:THREE.DoubleSide});
const boneMat=new THREE.MeshStandardMaterial({color:0xece4d6,roughness:.55,side:THREE.DoubleSide});
const pickables=[];
function place(mesh,segName,s,x,y,z,rx,ry,rz){
  mesh.position.set(s*x,y,z).sub(piv[segName]);
  mesh.rotation.set(rad(rx||0),s*rad(ry||0),s*rad(rz||0));
  mesh.castShadow=true;seg[segName].add(mesh);pickables.push(mesh);
}
function ell(spec,mat){
  const [sn,x,y,z,sx,sy,sz,rx,ry,rz]=spec,sided=!!seg[sn+'L'];
  for(const s of (!sided&&x===0)?[1]:[1,-1]){
    const m=new THREE.Mesh(sphereGeo,mat||baseMat);m.scale.set(sx,sy,sz);
    place(m,sided?sn+(s>0?'L':'R'):sn,s,x,y,z,rx,ry,rz);
  }
}
function cyl(sn,x,z,y0,y1,rBot,rTop,mat){
  for(const [S_,s] of [['L',1],['R',-1]]){
    const m=new THREE.Mesh(new THREE.CylinderGeometry(rTop,rBot,y1-y0,18),mat||baseMat);
    place(m,sn+S_,s,x,(y0+y1)/2,z);
  }
}
ell(['thorax',0,1.705,-.005,.078,.098,.095]);ell(['thorax',0,1.655,.028,.062,.085,.068]);ell(['thorax',0,1.665,.098,.011,.02,.012]);
ell(['uarm',.2,1.43,0,.042,.042,.042]);cyl('uarm',.2,0,1.13,1.43,.027,.03);
ell(['elbow',.2,1.13,-.004,.034,.03,.03]);ell(['elbow',.2,1.0,0,.028,.14,.02]);ell(['elbow',.2,.875,0,.027,.02,.016]);
ell(['wrist',.2,.81,.004,.038,.05,.013]);
[.0,.018,.036,.053].forEach((dx,i)=>ell(['wrist',.174+dx,.728-[.008,0,.003,.014][i],.004,.0082,[.04,.046,.044,.036][i],.0085]));
ell(['wrist',.243,.8,.014,.0105,.038,.011,0,0,-24]);
ell(['hip',.095,.93,0,.058,.058,.058]);cyl('hip',.095,0,.5,.93,.04,.052);
ell(['knee',.095,.5,0,.046,.044,.046]);cyl('knee',.095,0,.08,.5,.026,.04,boneMat);
ell(['ankle',.095,.08,0,.034,.034,.036]);ell(['ankle',.095,.04,-.03,.03,.04,.045]);
ell(['ankle',.095,.04,.055,.04,.036,.09]);ell(['ankle',.095,.022,.14,.044,.022,.04]);

/* ============================================================
   蒙皮部件：肌肉在解剖学站立位建模，每个顶点记录它跟随哪两个骨段、
   各占多少权重。关节转动时，跨关节的肌肉随起止点被拉长或缩短，
   并按“体积近似不变”改变肌腹厚度。
   ============================================================ */
const parts=[];
const TSEG=y=>y>1.22?'thorax':y>1.02?'lumbar':'root';
function torsoW(y){
  if(y<.98)return['root','root',0]; if(y<1.06)return['root','lumbar',sm((y-.98)/.08)];
  if(y<1.16)return['lumbar','lumbar',0]; if(y<1.28)return['lumbar','thorax',sm((y-1.16)/.12)];
  return['thorax','thorax',0];
}
function wAt(st,v,y){
  let i=0;while(i<st.length-2&&v>=st[i+1][0])i++;
  let A=st[i][1],B=st.length>1?st[i+1][1]:A,w=0;
  if(st.length>1){w=sm((v-st[i][0])/(st[i+1][0]-st[i][0]));if(v>=st[st.length-1][0]){A=B;w=0;}}
  if(A===B)return A==='T'?torsoW(y):[A,A,0];
  if(A==='T')A=TSEG(y);if(B==='T')B=TSEG(y);return[A,B,w];
}

/* 片状 / 扇形肌：起点边 O → 止点边 I（可选中间边 M 让纤维呈弧形），沿表面铺开并带厚度 */
function buildSheet(d){
  const nu=Math.ceil((d.nu||10)*1.5),nv=Math.ceil((d.nv||12)*1.5),ax=d.ax||[0,0],t0=d.t0??.08,t1=d.t1??.08,G=[],R={b:[],o:[],tend:[],v:[],uv:[],idx:[]};
  // A range splits one continuous surface into separately selectable muscle heads.
  // Geometry, thickness and edge normals still sample the same parent curves.
  const surfaceU=u=>d.range?d.range[0]+u*(d.range[1]-d.range[0]):u;
  const pointAt=(u,v)=>{
    const O=crv(d.O,clamp(u)),I=crv(d.I,clamp(u)),M=d.M&&crv(d.M,clamp(u)),p=[0,0,0];
    for(let k=0;k<3;k++)p[k]=M?2*(v-.5)*(v-1)*O[k]-4*v*(v-1)*M[k]+2*v*(v-.5)*I[k]:O[k]+(I[k]-O[k])*v;
    if(d.wrap!==false)wrapPt(p,.003);return p;
  };
  for(let i=0;i<=nu;i++){
    const u=surfaceU(i/nu),O=crv(d.O,u),I=crv(d.I,u),M=d.M&&crv(d.M,u);
    for(let j=0;j<=nv;j++){
      const v=j/nv,p=[0,0,0];
      for(let k=0;k<3;k++)p[k]=M?2*(v-.5)*(v-1)*O[k]-4*v*(v-1)*M[k]+2*v*(v-.5)*I[k]:O[k]+(I[k]-O[k])*v;
      if(d.wrap!==false)wrapPt(p,.003);G.push(p);
    }
  }
  const id=(i,j)=>i*(nv+1)+j,N=(nu+1)*(nv+1),top=[],bot=[];
  for(let i=0;i<=nu;i++)for(let j=0;j<=nv;j++){
    const u=i/nu,v=j/nv,p=G[id(i,j)];
    const sharedEdge=d.range&&(i===0||i===nu);
    const a=sharedEdge?pointAt(surfaceU(u)+.002,v):G[id(Math.min(nu,i+1),j)],b=sharedEdge?pointAt(surfaceU(u)-.002,v):G[id(Math.max(0,i-1),j)],c=G[id(i,Math.min(nv,j+1))],e=G[id(i,Math.max(0,j-1))];
    const ref=nrm([p[0]-ax[0],0,p[2]-ax[1]]);
    let n=crs([a[0]-b[0],a[1]-b[1],a[2]-b[2]],[c[0]-e[0],c[1]-e[1],c[2]-e[2]]);
    if(Math.hypot(n[0],n[1],n[2])<1e-7)n=ref;else{n=nrm(n);if(dot(n,ref)<0)n=[-n[0],-n[1],-n[2]];}
    let tend=sm(Math.max(1-v/t0,1-(1-v)/t1)),hm=1;
    if(d.mod){const q=d.mod(u,v);hm=q.h;tend=Math.max(tend,q.t);}
    /* eu：两侧边缘保留的厚度比例（与相邻肌束相接的一侧不收薄到 0，避免出现缝隙） */
    const ea=d.eu?Math.asin(d.eu[0]*d.eu[0])/Math.PI:0,eb=d.eu?Math.asin(d.eu[1]*d.eu[1])/Math.PI:0;
    const crossU=d.range?surfaceU(u):ea+u*(1-ea-eb);
    const h=d.T*Math.pow(Math.sin(Math.PI*crossU),.5)*Math.pow(Math.min(1,v/.1,(1-v)/.1),.6)*(1-.5*tend)*hm;
    top.push({p,o:[n[0]*h,n[1]*h,n[2]*h],tend,v,u});bot.push({p,o:[-n[0]*h*.3,-n[1]*h*.3,-n[2]*h*.3],tend,v,u});
  }
  for(const q of top.concat(bot)){R.b.push(...q.p);R.o.push(...q.o);R.tend.push(q.tend);R.v.push(q.v);R.uv.push(q.u*(d.rep||.5),q.v);}
  for(let i=0;i<nu;i++)for(let j=0;j<nv;j++){const a=id(i,j),b=id(i+1,j),c=id(i+1,j+1),e=id(i,j+1);
    R.idx.push(a,b,c,a,c,e,N+a,N+c,N+b,N+a,N+e,N+c);}
  R.e0=crv(d.O,.5);R.e1=crv(d.I,.5);return R;
}
/* 梭形肌：沿路径 P 的管状肌腹，两端收细为肌腱 */
function buildTube(d){
  const nv=d.bone?(d.nv||16):Math.ceil((d.nv||16)*1.5),na=d.bone?10:24,ax=d.ax||[0,0],t0=d.t0??.1,t1=d.t1??.1,tau=d.tau??.24,g=d.g||1,R={b:[],o:[],tend:[],v:[],uv:[],idx:[],seam:na};
  for(let j=0;j<=nv;j++){
    const v=j/nv,c=crv(d.P,v),c1=crv(d.P,Math.min(1,v+.01)),c0=crv(d.P,Math.max(0,v-.01));
    const T=nrm([c1[0]-c0[0],c1[1]-c0[1],c1[2]-c0[2]]);
    let Rr=[c[0]-ax[0],0,c[2]-ax[1]];if(Math.hypot(Rr[0],Rr[2])<1e-5)Rr=[0,0,1];Rr=nrm(Rr);
    const k=dot(Rr,T),Nn=nrm([Rr[0]-k*T[0],Rr[1]-k*T[1],Rr[2]-k*T[2]]),B=crs(T,Nn);
    const vv=clamp((v-t0)/(1-t0-t1)),bell=Math.pow(Math.sin(Math.PI*Math.pow(vv,g)),.8)||0;
    const s=(tau+(1-tau)*bell)*Math.min(1,.35+v/.04,.35+(1-v)/.04),tend=d.bone?0:1-sm(bell*2.4);
    for(let a=0;a<=na;a++){const al=2*Math.PI*a/na,ca=Math.cos(al),sa=Math.sin(al),dd=(sa>=0?d.d:d.d*.55)*s*sa,ww=d.w*s*ca;
      R.b.push(...c);R.o.push(B[0]*ww+Nn[0]*dd,B[1]*ww+Nn[1]*dd,B[2]*ww+Nn[2]*dd);R.tend.push(tend);R.v.push(v);R.uv.push(d.bone?a/na*.25:a/na,v);}
  }
  for(let j=0;j<nv;j++)for(let a=0;a<na;a++){const p=j*(na+1)+a,q=p+na+1;R.idx.push(p,q,p+1,p+1,q,q+1);}
  R.e0=d.P[0];R.e1=d.P[d.P.length-1];return R;
}
/* 躯干与颈部的底层曲面 */
function buildTorso(){
  const ny=60,na=44,R={b:[],o:[],tend:[],v:[],uv:[],idx:[]};
  for(let j=0;j<=ny;j++){const y=.825+(1.6-.825)*j/ny;
    for(let a=0;a<=na;a++){R.b.push(...S(360*a/na,y));R.o.push(0,0,0);R.tend.push(0);R.v.push(0);R.uv.push(a/na,j/ny);}}
  for(let j=0;j<ny;j++)for(let a=0;a<na;a++){const p=j*(na+1)+a,q=p+na+1;R.idx.push(p,p+1,q,p+1,q+1,q);}
  R.e0=[0,0,0];R.e1=[0,0,0];return R;
}
function inst(R,d,s,mat,m){
  const n=R.tend.length,st=d.dyn?(d.dyn.st||[[0,d.dyn.ref]]):(d.stops||[[0,d.seg]]),keys={};
  const P={n,b:new Float32Array(R.b),o:new Float32Array(R.o),tend:R.tend,pr:new Uint8Array(n),w:new Float32Array(n),pairs:[],pos:new Float32Array(3*n)};
  const rs=x=>(x==='root'||x==='lumbar'||x==='thorax')?x:x+(s>0?'L':'R');
  const pairOf=(A,B)=>{A=rs(A);B=rs(B);const k=A+'|'+B;
    if(keys[k]===undefined){keys[k]=P.pairs.length;P.pairs.push({A,B,c:piv[depth[B]>=depth[A]?B:A],q:new Float64Array(8),t:new Float64Array(6)});}
    return keys[k];};
  for(let i=0;i<n;i++){P.b[3*i]*=s;P.o[3*i]*=s;const [A,B,w]=wAt(st,R.v[i],R.b[3*i+1]);P.pr[i]=pairOf(A,B);P.w[i]=w;}
  P.ends=[[R.e0,0],[R.e1,1]].map(([p,v])=>{const [A,B,w]=wAt(st,v,p[1]);return{p:[p[0]*s,p[1],p[2]],pr:pairOf(A,B),w};});
  P.L0=Math.hypot(R.e0[0]-R.e1[0],R.e0[1]-R.e1[1],R.e0[2]-R.e1[2]);
  P.d=d;P.s=s;P.st=st;P.pairOf=pairOf;if(d.dyn){P.Lr=P.L0;P.L0=0;}
  const geo=new THREE.BufferGeometry();
  geo.setAttribute('position',new THREE.BufferAttribute(P.pos,3));
  geo.setAttribute('uv',new THREE.BufferAttribute(new Float32Array(R.uv),2));
  if(m){
    P.col=new Float32Array(3*n);P.shade=new Float32Array(n);P.seam=R.seam;
    for(let i=0;i<n;i++){
      const u=R.uv[2*i],v=R.v[i];
      const belly=Math.sin(Math.PI*v);
      P.shade[i]=.91+.09*belly+.025*Math.sin(u*Math.PI*6)*Math.sin(v*Math.PI*4);
    }
    geo.setAttribute('color',new THREE.BufferAttribute(P.col,3));
  }
  const idx=R.idx.slice();if(s<0)for(let i=0;i<idx.length;i+=3){const t=idx[i+1];idx[i+1]=idx[i+2];idx[i+2]=t;}
  geo.setIndex(idx);geo.boundingSphere=new THREE.Sphere(new THREE.Vector3(0,1,0),4);
  const mesh=new THREE.Mesh(geo,mat);mesh.frustumCulled=false;mesh.castShadow=true;mesh.receiveShadow=true;
  if(m){mesh.userData.mid=m.id;m.meshes.push(mesh);m.parts.push(P);}
  P.geo=geo;body.add(mesh);pickables.push(mesh);parts.push(P);
}
function makePart(d,mat,m){
  const R=d.t==='s'?buildSheet(d):d.t==='torso'?buildTorso():buildTube(d);
  for(const s of d.mid?[1]:[1,-1])inst(R,d,s,mat,m);
}

/* 每帧：把所有蒙皮部件变换到当前姿态 */
const SQ={},SM={},_v=new THREE.Vector3(),_e=new Float64Array(6);
function xf(pr,w,x,y,z,out,i){
  const q=pr.q,t=pr.t;
  let qx=q[0]+(q[4]-q[0])*w,qy=q[1]+(q[5]-q[1])*w,qz=q[2]+(q[6]-q[2])*w,qw=q[3]+(q[7]-q[3])*w;
  const l=1/Math.sqrt(qx*qx+qy*qy+qz*qz+qw*qw);qx*=l;qy*=l;qz*=l;qw*=l;
  const tx=2*(qy*z-qz*y),ty=2*(qz*x-qx*z),tz=2*(qx*y-qy*x);
  out[i]=x+qw*tx+(qy*tz-qz*ty)+t[0]+(t[3]-t[0])*w;
  out[i+1]=y+qw*ty+(qz*tx-qx*tz)+t[1]+(t[4]-t[1])*w;
  out[i+2]=z+qw*tz+(qx*ty-qy*tx)+t[2]+(t[5]-t[2])*w;
}
/* 跨肩、跨髋的大肌肉：不做旋转蒙皮，而是每帧把止点（随肱骨 / 股骨移动）换算回躯干坐标，
   按“起点 → 止点”重新铺出纤维并贴合体表，这样手臂张开时肌肉是被拉直、拉长，而不是被掀起来 */
const _m=new THREE.Matrix4(),_q=new THREE.Quaternion(),_q2=new THREE.Quaternion(),_p=new THREE.Vector3();
function rebuild(P){
  const d=P.d,dy=d.dyn,s=P.s,sd=x=>(x==='root'||x==='lumbar'||x==='thorax')?x:x+(s>0?'L':'R');
  const ref=sd(dy.ref),ins=sd(dy.ins),c=piv[ins];
  _m.copy(SM[ref]).invert();
  const toRef=p=>{_p.set(p[0]*s,p[1],p[2]).sub(c).applyMatrix4(SM[ins]).applyMatrix4(_m).add(piv[ref]);return[_p.x*s,_p.y,_p.z];};
  _q.copy(SQ[ref]).invert().multiply(SQ[ins]);_q2.set(0,0,0,1).slerp(_q,dy.m||0);
  const part=p=>{_p.set(p[0]*s-c.x,p[1]-c.y,p[2]-c.z).applyQuaternion(_q2);return[(_p.x+c.x)*s,_p.y+c.y,_p.z+c.z];};
  let d2,a,b;
  if(d.t==='s'){
    const I2=d.I.map(toRef);let M2=d.M;
    if(d.M&&dy.md){   /* 肌腹控制点 = 新的“起点-止点”连线中点 + 静止时的隆起量（随关节转动一半） */
      M2=d.M.map((m,i)=>{const o=d.O[i],r=d.I[i],n=I2[i];
        _p.set((m[0]-(o[0]+r[0])/2)*s,m[1]-(o[1]+r[1])/2,m[2]-(o[2]+r[2])/2).applyQuaternion(_q2);
        return[(o[0]+n[0])/2+_p.x*s,(o[1]+n[1])/2+_p.y,(o[2]+n[2])/2+_p.z];});
    }else if(d.M&&dy.m)M2=d.M.map(part);
    d2={...d,I:I2,M:M2};a=crv(d.O,.5);b=crv(d2.I,.5);}
  else{const n=d.P.length,k=dy.n||1;d2={...d,P:d.P.map((p,i)=>i>=n-k?toRef(p):(dy.m&&i>0?part(p):p))};a=d2.P[0];b=d2.P[n-1];}
  const kk=clamp(Math.sqrt(P.Lr/(Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2])||P.Lr)),.78,dy.kmax||1.4);
  if(d.t==='s')d2.T=d.T*kk;else{d2.w=d.w*kk;d2.d=d.d*kk;}
  const R=d.t==='s'?buildSheet(d2):buildTube(d2);
  for(let i=0,j=0;i<P.n;i++,j+=3){
    P.b[j]=R.b[j]*s;P.b[j+1]=R.b[j+1];P.b[j+2]=R.b[j+2];P.o[j]=R.o[j]*s;P.o[j+1]=R.o[j+1];P.o[j+2]=R.o[j+2];
    const [A,B,w]=wAt(P.st,R.v[i],R.b[j+1]);P.pr[i]=P.pairOf(A,B);P.w[i]=w;
  }
}
function skinAll(){
  body.updateMatrixWorld(true);
  for(const k in seg){SQ[k]=SQ[k]||new THREE.Quaternion();seg[k].getWorldQuaternion(SQ[k]);SM[k]=seg[k].matrixWorld;}
  for(const P of parts){
    if(P.d.dyn)rebuild(P);
    for(const pr of P.pairs){
      const a=SQ[pr.A],b=SQ[pr.B],sg=(a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w)<0?-1:1,q=pr.q,t=pr.t;
      q[0]=a.x;q[1]=a.y;q[2]=a.z;q[3]=a.w;q[4]=b.x*sg;q[5]=b.y*sg;q[6]=b.z*sg;q[7]=b.w*sg;
      _v.copy(pr.c).sub(piv[pr.A]).applyMatrix4(SM[pr.A]);t[0]=_v.x;t[1]=_v.y;t[2]=_v.z;
      _v.copy(pr.c).sub(piv[pr.B]).applyMatrix4(SM[pr.B]);t[3]=_v.x;t[4]=_v.y;t[5]=_v.z;
    }
    let k=1;
    if(P.L0>.02){
      for(let e=0;e<2;e++){const E=P.ends[e],pr=P.pairs[E.pr],c=pr.c;xf(pr,E.w,E.p[0]-c.x,E.p[1]-c.y,E.p[2]-c.z,_e,3*e);}
      k=clamp(Math.sqrt(P.L0/(Math.hypot(_e[0]-_e[3],_e[1]-_e[4],_e[2]-_e[5])||P.L0)),.8,P.d.kmax||1.38);
    }
    const b=P.b,o=P.o,pos=P.pos,prs=P.pairs,pi=P.pr,w=P.w;
    for(let i=0,j=0;i<P.n;i++,j+=3){const pr=prs[pi[i]],c=pr.c;xf(pr,w[i],b[j]-c.x+k*o[j],b[j+1]-c.y+k*o[j+1],b[j+2]-c.z+k*o[j+2],pos,j);}
    P.geo.attributes.position.needsUpdate=true;P.geo.computeVertexNormals();
    if(P.seam)smoothMuscleSeam(P.geo,P.seam);
  }
}

/* ---------- 蒙皮的底层：躯干、锁骨、髌骨与髌韧带 ---------- */
makePart({t:'torso',mid:true,stops:[[0,'T'],[1,'T']]},baseMat);
makePart({t:'t',bone:true,P:[[.015,1.468,.058],[.07,1.476,.062],[.13,1.483,.035],[.186,1.489,0]],w:.011,d:.011,tau:1,stops:[[0,'thorax'],[1,'girdle']]},boneMat);
makePart({t:'t',bone:true,P:[[.095,.54,.054],[.095,.505,.06],[.095,.47,.052],[.095,.43,.044]],w:.027,d:.012,tau:.55,t0:0,t1:.3,ax:[.095,0],
  stops:[[0,'hip'],[.2,'hip'],[.7,'knee'],[1,'knee']]},boneMat);

/* ---------- 各肌肉的形状（左侧，自动镜像到右侧） ---------- */
const sh=(O,I,T,o)=>({t:'s',O,I,T,...o}), tu=(P,w,d,o)=>({t:'t',P,w,d,...o});
const TH_ARM=[[0,'thorax'],[.7,'thorax'],[1,'uarm']],DELT=[[0,'girdle'],[.2,'girdle'],[.75,'uarm'],[1,'uarm']],TT=[[0,'T'],[1,'T']];
const ARMD={ref:'thorax',ins:'uarm'},ARM={ax:[.2,0]},LEG={ax:[.095,0]};
const SHAPES={
 pec_stern:[sh([S(3,1.425),S(3,1.35),S(5,1.275),S(24,1.235)],[[.208,1.37,.03],[.207,1.35,.034],[.206,1.33,.036],[.205,1.315,.037]],.03,{dyn:ARMD,nu:12,nv:14,t0:.05,t1:.14})],
 pec_clav:[sh([[.025,1.462,.066],[.06,1.468,.066],[.105,1.473,.052]],[[.208,1.33,.04],[.207,1.31,.04],[.206,1.295,.04]],.024,{dyn:ARMD,t1:.12})],
 pec_minor:[sh([S(34,1.375,.002),S(38,1.335,.002),S(43,1.295,.002)],[[.163,1.458,.034],[.166,1.455,.036],[.169,1.452,.036]],.013,{stops:[[0,'thorax'],[.6,'thorax'],[1,'girdle']],t1:.15})],
 serratus:[0,1,2,3].map(i=>{const y=1.335-i*.04;return sh([S(52+i*4,y+.014,.002),S(52+i*4,y-.014,.002)],[S(92,y+.046,.002),S(92,y+.02,.002)],.014,{seg:'thorax',nu:4,nv:8,t0:.03,t1:.03});}),
 /* 三角肌：三束共用一张较薄的肩部包覆曲面，按连续区间分开选取。
    肩峰附近保持圆弧，肌腹贴近上臂并逐渐收拢，避免曲线隆起与额外厚度叠成块状护肩。 */
 ...(()=>{
   const O=[[.126,1.478,.044],[.155,1.483,.037],[.184,1.488,.021],[.201,1.49,0],[.188,1.488,-.022],S(127,1.462,.005),S(150,1.447,.005)];
   const M=[[.154,1.412,.05],[.189,1.417,.055],[.224,1.414,.036],[.239,1.409,0],[.222,1.407,-.035],[.192,1.398,-.055],S(128,1.398,.01)];
   const I=[[.219,1.295,.013],[.223,1.289,.009],[.226,1.284,.004],[.228,1.28,0],[.226,1.284,-.004],[.223,1.289,-.009],[.219,1.295,-.013]];
   const head=(a,b)=>[sh(O,I,.016,{M,range:[a,b],wrap:false,dyn:{ref:'girdle',ins:'uarm',m:.5,md:true,kmax:1.08},ax:[.185,0],nu:10,nv:14,t0:.04,t1:.14})];
   return {delt_ant:head(0,.35),delt_mid:head(.35,.65),delt_post:head(.65,1)};
 })(),
 trap:[sh([[.012,1.6,-.05],[.012,1.555,-.056],[.012,1.515,-.066]],[[.125,1.483,.022],[.165,1.491,0],[.188,1.491,-.02]],.022,{M:[[.05,1.565,-.02],[.075,1.53,-.04],[.095,1.505,-.06]],stops:[[0,'thorax'],[.45,'thorax'],[1,'girdle']]}),
   sh([S(178,1.505),S(178,1.46),S(178,1.415)],[[.188,1.489,-.024],S(127,1.466,.004),S(150,1.448,.004)],.018,{t0:.1,stops:[[0,'thorax'],[.6,'thorax'],[1,'girdle']]}),
   sh([S(178,1.41),S(178,1.31),S(178,1.225)],[S(150,1.446,.004),S(153,1.44,.004),S(156,1.432,.004)],.014,{seg:'thorax',t0:.12})],
 rhomboid:[sh([S(177,1.5,.016),S(177,1.41,.016)],[S(157,1.435,.012),S(151,1.335,.012)],.014,{seg:'thorax',t0:.1})],
 supra:[tu([S(156,1.47,.002),[.13,1.494,-.04],[.196,1.48,-.004]],.022,.014,{dyn:ARMD,ax:[.1,.3],t1:.25})],
 lat:[sh([S(177,1.3),S(177,1.17),S(174,1.04),S(152,.995),S(122,1)],[[.176,1.365,.012],[.177,1.355,.014],[.178,1.345,.016],[.179,1.335,.018],[.18,1.325,.02]],.024,
   {M:[S(128,1.335,.006),S(122,1.275,.01),S(116,1.21,.01),S(116,1.15,.008),S(114,1.09,.006)],dyn:{ref:'thorax',ins:'uarm',st:TT},nu:14,nv:18,t0:.22,t1:.1})],
 teres:[tu([S(143,1.322,.014),[.168,1.36,-.042],[.184,1.37,.008]],.027,.021,{dyn:ARMD,t0:.05,t1:.2,ax:[.1,0]})],
 infra:[sh([S(156,1.425,.002),S(153,1.39,.002),S(149,1.362,.002)],[[.198,1.452,-.027],[.202,1.444,-.029],[.205,1.436,-.03]],.009,{dyn:ARMD,t1:.2})],
 teres_minor:[tu([S(140,1.355,.01),[.172,1.4,-.052],[.208,1.428,-.036]],.016,.013,{dyn:ARMD,ax:[.1,0],t1:.2})],
 erector:[tu([S(172,.985,.004),S(169,1.08,.008),S(169,1.2,.008),S(169,1.34,.002),S(172,1.47,0)],.036,.015,{stops:TT,t0:.1,t1:.1,tau:.4,g:.7,nv:28})],
 biceps:[tu([[.185,1.455,.03],[.2,1.36,.04],[.2,1.25,.046],[.2,1.15,.03],[.208,1.09,.012]],.035,.031,{...ARM,t0:.18,t1:.16,stops:[[0,'girdle'],[.12,'uarm'],[.82,'uarm'],[1,'elbow']]})],
 coraco:[tu([[.17,1.455,.03],[.18,1.38,.018],[.186,1.3,.01]],.017,.014,{...ARM,stops:[[0,'girdle'],[.3,'uarm'],[1,'uarm']]})],
 brachialis:[tu([[.222,1.27,.012],[.226,1.2,.022],[.206,1.12,.024],[.195,1.085,.012]],.03,.02,{...ARM,stops:[[0,'uarm'],[.7,'uarm'],[1,'elbow']]})],
 triceps:[tu([[.172,1.4,-.03],[.18,1.32,-.045],[.19,1.24,-.045],[.2,1.16,-.034],[.2,1.12,-.03]],.033,.029,{...ARM,t1:.28,stops:[[0,'girdle'],[.15,'uarm'],[.9,'uarm'],[1,'elbow']]}),
   tu([[.222,1.38,-.022],[.233,1.3,-.03],[.223,1.22,-.036],[.203,1.14,-.034],[.2,1.12,-.03]],.027,.025,{...ARM,t1:.3,stops:[[0,'uarm'],[.9,'uarm'],[1,'elbow']]}),
   tu([[.185,1.24,-.02],[.18,1.18,-.03],[.195,1.125,-.03]],.02,.016,{...ARM,stops:[[0,'uarm'],[.85,'uarm'],[1,'elbow']]})],
 brachiorad:[tu([[.226,1.2,0],[.233,1.13,.018],[.229,1.05,.024],[.223,.95,.018],[.22,.885,.012]],.021,.019,{...ARM,t1:.4,stops:[[0,'uarm'],[.2,'uarm'],[.45,'elbow'],[1,'elbow']]})],
 fflex:[tu([[.172,1.14,0],[.174,1.07,.02],[.185,.98,.022],[.195,.885,.016]],.036,.024,{...ARM,t1:.4,stops:[[0,'uarm'],[.12,'elbow'],[1,'elbow']]}),
   tu([[.172,1.14,-.004],[.167,1.06,-.006],[.176,.97,-.004],[.184,.885,0]],.02,.018,{...ARM,t1:.4,stops:[[0,'uarm'],[.12,'elbow'],[1,'elbow']]})],
 fext:[tu([[.228,1.14,-.006],[.233,1.07,-.016],[.223,.98,-.02],[.208,.885,-.016]],.03,.02,{...ARM,t1:.4,stops:[[0,'uarm'],[.12,'elbow'],[1,'elbow']]}),
   tu([[.226,1.135,-.012],[.212,1.06,-.03],[.2,.97,-.026],[.19,.885,-.018]],.02,.016,{...ARM,t1:.4,stops:[[0,'uarm'],[.12,'elbow'],[1,'elbow']]})],
 rectus:[sh([S(2,.9),S(11,.9)],[S(2,1.278),S(17,1.29)],.019,{M:[S(2,1.1),S(21,1.1)],stops:TT,nu:8,nv:48,t0:.04,t1:.03,
   mod:(u,v)=>{let t=0;for(const l of [.524,.683,.84])t=Math.max(t,1-Math.abs(v-l)/.022);t=clamp(t);return{h:1-.8*t,t};}})],
 oblique:[sh([S(40,1.3),S(62,1.265),S(85,1.215),S(106,1.17)],[S(24,1.14),S(27,1.03),S(52,.99),S(98,1)],.016,{stops:TT,nu:12,t1:.16,t0:.04})],
 int_oblique:[sh([S(100,1,.001),S(70,.99,.001),S(45,.985,.001)],[S(95,1.16,.001),S(60,1.19,.001),S(24,1.12,.001)],.011,{stops:TT,t1:.2})],
 scm:[tu([[.018,1.468,.062],[.04,1.53,.03],[.066,1.615,-.02]],.014,.011,{seg:'thorax',tau:.4})],
 iliopsoas:[tu([S(32,.985,0),[.088,.93,.092],[.082,.875,.06],[.072,.85,.025]],.028,.016,{...LEG,t1:.2,stops:[[0,'root'],[.4,'root'],[1,'hip']]})],
 glute_max:[sh([S(152,1,0),S(173,.965,0),S(178,.875,0)],[[.168,.9,-.012],[.162,.83,-.028],[.145,.765,-.044]],.036,{M:[[.155,.965,-.07],[.13,.905,-.098],[.085,.84,-.1]],dyn:{ref:'root',ins:'hip',m:.4},nu:12,nv:14,ax:[.05,0],t1:.12})],
 glute_med:[sh([S(122,1.012),S(96,1.02),S(72,1)],[[.168,.93,-.012],[.172,.925,0],[.17,.925,.012]],.026,{dyn:{ref:'root',ins:'hip'},t1:.15})],
 tfl:[tu([S(64,.995,.004),[.155,.93,.05],[.196,.85,.03],[.214,.72,.014],[.206,.6,.018],[.172,.5,.014],[.15,.465,.012]],.026,.012,{...LEG,t0:.01,t1:.7,tau:.5,nv:24,stops:[[0,'root'],[.1,'root'],[.25,'hip'],[.93,'hip'],[1,'knee']]})],
 rf:[tu([[.11,.94,.06],[.1,.82,.078],[.097,.68,.08],[.095,.57,.066],[.095,.525,.056]],.042,.03,{...LEG,t1:.2,stops:[[0,'root'],[.1,'hip'],[1,'hip']]})],
 vl:[tu([[.15,.9,0],[.16,.8,.03],[.158,.68,.042],[.138,.58,.05],[.112,.53,.052]],.05,.036,{...LEG,t1:.12,stops:[[0,'hip'],[.9,'hip'],[1,'knee']]})],
 vm:[tu([[.07,.78,.03],[.058,.68,.05],[.055,.6,.058],[.07,.545,.056],[.085,.52,.054]],.04,.032,{...LEG,g:1.5,t1:.06,stops:[[0,'hip'],[.9,'hip'],[1,'knee']]})],
 vi:[tu([[.1,.86,.04],[.1,.72,.058],[.098,.58,.054],[.095,.53,.052]],.036,.02,{...LEG,stops:[[0,'hip']]})],
 sartorius:[tu([S(56,.99,.004),[.1,.88,.096],[.052,.75,.092],[.022,.62,.05],[.036,.52,.002],[.06,.46,.02]],.017,.011,{...LEG,tau:.55,nv:24,stops:[[0,'root'],[.12,'hip'],[.85,'hip'],[1,'knee']]})],
 add:[tu([[.02,.9,.05],[.045,.82,.06],[.07,.72,.035],[.08,.66,.01]],.038,.026,{...LEG,stops:[[0,'root'],[.12,'hip'],[1,'hip']]}),
   tu([[.03,.875,-.03],[.04,.78,-.02],[.05,.65,-.01],[.062,.54,0]],.05,.042,{...LEG,t1:.2,stops:[[0,'root'],[.12,'hip'],[1,'hip']]}),
   tu([[.012,.885,.02],[.022,.75,.01],[.035,.6,-.005],[.05,.5,-.015],[.062,.46,.012]],.018,.014,{...LEG,tau:.4,stops:[[0,'root'],[.1,'hip'],[.85,'hip'],[1,'knee']]})],
 bf:[tu([[.07,.88,-.055],[.105,.78,-.068],[.125,.66,-.064],[.14,.56,-.048],[.148,.47,-.02]],.042,.032,{...LEG,t1:.2,stops:[[0,'root'],[.08,'hip'],[.88,'hip'],[1,'knee']]})],
 semi:[tu([[.062,.88,-.058],[.07,.78,-.072],[.068,.66,-.07],[.055,.56,-.052],[.055,.47,-.01]],.036,.03,{...LEG,t1:.3,stops:[[0,'root'],[.08,'hip'],[.88,'hip'],[1,'knee']]}),
   tu([[.058,.87,-.05],[.045,.76,-.056],[.04,.64,-.056],[.045,.54,-.042],[.05,.49,-.03]],.036,.026,{...LEG,stops:[[0,'root'],[.08,'hip'],[.9,'hip'],[1,'knee']]})],
 gastro:[tu([[.075,.535,-.04],[.066,.44,-.056],[.069,.36,-.057],[.085,.28,-.046],[.095,.18,-.04],[.095,.05,-.045]],.04,.03,{...LEG,t1:.5,nv:22,stops:[[0,'hip'],[.1,'knee'],[.92,'knee'],[1,'ankle']]}),
   tu([[.118,.535,-.04],[.128,.45,-.053],[.125,.38,-.054],[.108,.3,-.046],[.097,.2,-.04]],.036,.028,{...LEG,t1:.3,stops:[[0,'hip'],[.14,'knee'],[1,'knee']]})],
 soleus:[tu([[.105,.45,-.02],[.098,.36,-.028],[.095,.27,-.036],[.095,.17,-.036]],.052,.022,{...LEG,t1:.2,stops:[[0,'knee']]})],
 tib:[tu([[.118,.46,.022],[.122,.38,.034],[.115,.28,.034],[.1,.17,.03],[.078,.07,.04]],.022,.02,{...LEG,t1:.45,stops:[[0,'knee'],[.85,'knee'],[1,'ankle']]})],
 peroneus:[tu([[.142,.46,-.005],[.148,.38,-.008],[.142,.26,-.012],[.128,.14,-.018],[.122,.07,-.02]],.018,.016,{...LEG,t1:.45,stops:[[0,'knee'],[.9,'knee'],[1,'ankle']]})],
};
const C_NORMAL=[0xb94b43,0xae423c,0xc15349],C_TEND=0xe9dfcf;
MUSCLES.forEach((m,idx)=>{
  m.mat=new THREE.MeshPhysicalMaterial({
    vertexColors:true,...muscleSurface,normalScale:new THREE.Vector2(.48,.32),
    roughness:.62,metalness:0,ior:1.38,
    anisotropy:.3,anisotropyRotation:Math.PI/2,
    clearcoat:.12,clearcoatRoughness:.48,side:THREE.DoubleSide,
  });
  m.base=C_NORMAL[idx%3];m.meshes=[];m.parts=[];
  (SHAPES[m.id]||[]).forEach(d=>makePart(d,m.mat,m));
  if(!m.parts.length)console.warn('no shape',m.id);
});
const _c1=new THREE.Color(),_c2=new THREE.Color();
function setCol(m,hex,tendHex){
  _c1.setHex(hex);_c2.setHex(tendHex);
  for(const P of m.parts){const c=P.col,t=P.tend;
    for(let i=0,j=0;i<P.n;i++,j+=3){
      const k=sm(t[i])*.96,shade=P.shade[i]*(1-k)+k;
      c[j]=(_c1.r+(_c2.r-_c1.r)*k)*shade;
      c[j+1]=(_c1.g+(_c2.g-_c1.g)*k)*shade;
      c[j+2]=(_c1.b+(_c2.b-_c1.b)*k)*shade;
    }
    P.geo.attributes.color.needsUpdate=true;}
}

/* ---------- 姿态 ---------- */
const KEYS=['shFlex','shAbd','shHoriz','shRot','elbow','shrug','trunk','hipFlex','hipAbd','knee','ankle','tiptoe','thighA','shinB','tilt'];
const REST={};KEYS.forEach(k=>REST[k]=0);REST.shAbd=11;
const cur={...REST};
const Lt=.43,Ls=.42,QI=new THREE.Quaternion();
const _eu=new THREE.Euler(0,0,0,'YZX'),_qh=new THREE.Quaternion(),_qg=new THREE.Quaternion(),_Z=new THREE.Vector3(0,0,1);
function applyPose(p,side){
  const a=rad(p.thighA),b=rad(p.shinB),T=rad(p.tilt);
  let ry=0,rz=0;
  if(p.tiptoe>0.001){const k=rad(Math.max(0,p.ankle));
    ry=(.08*Math.cos(k)+.12*Math.sin(k))-.08; rz=.12-(-.08*Math.sin(k)+.12*Math.cos(k));}
  seg.root.rotation.x=T;
  seg.root.position.set(0,.08+Ls*Math.cos(b)+Lt*Math.cos(a)+.05*Math.cos(T)+ry, Ls*Math.sin(b)-Lt*Math.sin(a)+.05*Math.sin(T)+rz);
  seg.lumbar.rotation.x=seg.thorax.rotation.x=rad(p.trunk)*.5;
  for(const [S,s] of [['L',1],['R',-1]]){
    const sh=seg['shoulder'+S];
    /* 肩肱节律：手臂抬高时肩胛骨（连同锁骨外端、肩峰）上回旋，约占总幅度的 1/3；其余由盂肱关节完成 */
    const elev=Math.acos(Math.min(1,Math.max(-1,Math.cos(rad(p.shFlex))*Math.cos(rad(p.shAbd)))))*180/Math.PI,ths=s*rad(58)*sm((elev-25)/150);
    seg['girdle'+S].rotation.z=ths;_qg.setFromAxisAngle(_Z,ths).invert();
    _eu.set(-rad(p.shFlex),-s*rad(p.shHoriz),s*rad(p.shAbd));_qh.setFromEuler(_eu);sh.quaternion.copy(_qg).multiply(_qh);
    seg['uarm'+S].rotation.y=s*rad(p.shRot);
    seg['elbow'+S].rotation.x=-rad(p.elbow);
    seg['girdle'+S].position.y=.21+p.shrug*.045;
    const on=(side!=='L'||s===1)?1:0;
    const hip=seg['hip'+S];
    hip.rotation.set(-(a+T)-on*rad(p.hipFlex),0,on*s*rad(p.hipAbd));
    seg['knee'+S].rotation.x=(a+b)+on*rad(p.knee);
    seg['ankle'+S].rotation.x=-b+on*rad(p.ankle);
  }
}


/* ---------- Interaction state ---------- */
let st = store.getSnapshot();
let hover = null;
let time = 0, progress = 0, direction = 0;
let animationId = 0, disposed = false, lastReport = 0;
const events = new AbortController();
const C_DIM=0x6a5553,C_DIMT=0x9a938a;
canvas.setAttribute('aria-label', '可交互的 3D 肌肉解剖模型');
canvas.setAttribute('role', 'img');

function paint(){
  const A=st.action&&AID[st.action];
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
    const visible=st.muscle===m.id||(st.deep?!m.cover:!m.deep);
    for(const mesh of m.meshes)mesh.visible=visible;
  }
}

const cam={theta:rad(25),phi:rad(84),dist:4.5,tx:0,ty:.92,goal:null};
function updCam(){
  const sp=Math.sin(cam.phi);
  camera.position.set(cam.tx+cam.dist*sp*Math.sin(cam.theta),cam.ty+cam.dist*Math.cos(cam.phi),cam.dist*sp*Math.cos(cam.theta));
  camera.lookAt(cam.tx,cam.ty,0);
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
    if(pinch&&d>0)cam.dist=Math.min(9,Math.max(1.5,cam.dist*pinch/d));pinch=d;return;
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
on('wheel',e=>{e.preventDefault();cam.dist=Math.min(9,Math.max(1.5,cam.dist*Math.exp(e.deltaY*.001)));},{passive:false});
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
  if(next.view.version!==st.view.version)cam.goal=rad(next.view.angle);
  if(next.spin&&!st.spin)cam.goal=null;
  if(next.action!==st.action){time=0;progress=0;direction=0;}
  if(next.seek.version!==st.seek.version){
    direction=Math.sign(next.seek.progress-progress)||direction;
    progress=next.seek.progress;time=seekTime(progress);
  }
  st=next;paint();
});
if(st.action){progress=st.seek.progress;time=seekTime(progress);}
cam.goal=rad(st.view.angle);
let last=performance.now(),first=true,previousSide;
function frame(now){
  if(disposed)return;
  const dt=Math.min(.05,(now-last)/1000);last=now;
  const A=st.action&&AID[st.action];
  let target=REST,side;
  if(A){
    if(st.playing){time+=dt;const sample=getCycleFrame(time);progress=sample.progress;direction=sample.direction;}
    const F={...REST,...(A.from||{})},T={...REST,...A.to};
    target={};for(const key of KEYS)target[key]=F[key]+(T[key]-F[key])*progress;
    side=A.side;
    // Keep React readouts at 20 Hz while WebGL animation follows display refresh.
    if(now-lastReport>=50){store.updatePlayback({progress,direction});lastReport=now;}
  }
  const k=st.playing?1-Math.pow(.0005,dt):1;let moved=first?1:0;first=false;
  for(const key of KEYS){const d=(target[key]-cur[key])*k;cur[key]+=d;moved+=Math.abs(d);}
  applyPose(cur,side||previousSide);
  if(moved>1e-4)skinAll();
  if(A)previousSide=A.side;else if(Math.abs(cur.hipFlex)+Math.abs(cur.hipAbd)+Math.abs(cur.knee)<.5)previousSide=undefined;
  if(st.spin)cam.theta+=dt*.5;
  if(cam.goal!==null){
    let d=cam.goal-cam.theta;d=Math.atan2(Math.sin(d),Math.cos(d));
    cam.theta+=d*Math.min(1,dt*6);cam.phi+=(rad(84)-cam.phi)*Math.min(1,dt*6);
    if(Math.abs(d)<.002)cam.goal=null;
  }
  updCam();renderer.render(scene,camera);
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
