import * as THREE from 'three';
import { MUSCLES as muscleData } from '../data/anatomy.js';
import { smoothMuscleSeam, updateDeformedNormals } from './muscle-surface.js';
import { buildClavicle, buildManubrium, claviclePoint, CLAVICLE_SC } from './clavicle.js';
import { buildArmBones, CARPALS, ARM_INSERTIONS } from './arm-bones.js';
import { createAxialSkeleton } from './axial-skeleton.js';
import { buildHead, MASTOID_TIP } from './head-neck.js';
import { buildPelvisBones, PELVIS, PELVIC_LANDMARKS, FEMUR_LANDMARKS, iliacPoint, hipRotation } from './pelvis.js';
import { shoulderKinematics, armSwing } from './shoulder-kinematics.js';
import { createShoulderLoftEngine, createWrapFrame, shoulderLoftIds } from './shoulder-loft.js';
import { buildScapula, buildGlenoidLabrum, scapularPoint } from './scapula.js';
import { cuffSheet, guideSupraspinatus } from './rotator-cuff.js';
import { tensorFasciaeLatae } from './tensor-fasciae-latae.js';
import { buildHandsAndFeet, TOE_JOINTS, FOREFOOT_SUPPORT } from './hands-feet.js';
import { buildKneeBones, positionPatella, tibialGlide, KNEE, PATELLA, PATELLAR_APEX, TUBEROSITY, FIBULAR_HEAD } from './knee.js';

export const POSE_KEYS=['shFlex','shAbd','shHoriz','shRot','elbow','shrug','trunk','hipFlex','hipAbd','knee','ankle','tiptoe','thighA','shinB','tilt'];
export const REST_POSE=Object.freeze({...Object.fromEntries(POSE_KEYS.map(k=>[k,0])),shAbd:11});
/** Pose of an action at progress 0..1; the renderer and the geometry tests sample the same poses. */
export function actionPose(action,progress){
  const from={...REST_POSE,...(action.from||{})},to={...REST_POSE,...action.to},pose={};
  for(const key of POSE_KEYS)pose[key]=from[key]+(to[key]-from[key])*progress;
  return pose;
}

/** Procedural skeleton, muscles, skinning and posing. Needs no renderer, so tests run the same code as the browser. */
export function createAnatomyModel({ muscleSurface = {} } = {}) {
const MUSCLES = muscleData.map(m => ({ ...m }));
const rad=d=>d*Math.PI/180;

/* ---------- 骨架（骨段层级） ---------- */
const body=new THREE.Group();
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
  mk('hip'+S_,'root',s*PELVIS.hip[0],PELVIS.hip[1],PELVIS.hip[2]);
  mk('knee'+S_,'hip'+S_,s*KNEE[0],KNEE[1],KNEE[2]);
  mk('patella'+S_,'hip'+S_,s*PATELLA[0],PATELLA[1],PATELLA[2]);
  mk('ankle'+S_,'knee'+S_,s*.095,.08,0);
  TOE_JOINTS.forEach(([x,y,z],i)=>mk('toe'+(i+1)+S_,'ankle'+S_,s*x,y,z));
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
 [1.44,.165,.09,.1],[1.475,.13,.065,.085],[1.5,.08,.052,.068],[1.53,.056,.049,.058],
 [1.557,.051,.048,.058],[1.59,.048,.045,.061],[1.62,.049,.042,.065],[1.65,.043,.038,.059],[1.662,.038,.034,.054]];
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
  if(y>1.50&&c>0){
    const larynx=(y-1.556)/.013;
    z+=.004*Math.exp(-larynx*larynx)*c**12;
  }
  if(h){const l=Math.hypot(x,z)||1;x*=1+h/l;z*=1+h/l;}
  return [x,y,z];
}
const TP_TOP=TP[TP.length-1][0];
function wrapPt(p,h){               // 把落入躯干内部的点推到表面之外
  if(p[1]<.84||p[1]>TP_TOP)return;
  // Same arithmetic as tprof(), inlined: this runs for every sampled fibre point.
  const n=TP.length,y=clamp(p[1],TP[0][0],TP_TOP);let i=0;while(i<n-2&&y>TP[i+1][0])i++;
  const u=(y-TP[i][0])/(TP[i+1][0]-TP[i][0]),p0=TP[Math.max(0,i-1)],p1=TP[i],p2=TP[i+1],p3=TP[Math.min(n-1,i+2)],k=p[2]>=0?2:3;
  const a=Math.max(.005,cr(p0[1],p1[1],p2[1],p3[1],u)),b=Math.max(.005,cr(p0[k],p1[k],p2[k],p3[k],u)),r=Math.hypot(p[0],p[2]);if(r<1e-5)return;
  const f=Math.pow(Math.pow(Math.abs(p[0]/a),TN)+Math.pow(Math.abs(p[2]/b),TN),1/TN),need=r/f+h;
  if(r<need){p[0]*=need/r;p[2]*=need/r;}
}
// All scapular landmarks share one rigid frame, including muscle attachments.
let shoulderState=shoulderKinematics({});

// The clavicle is a rigid strut pivoting at SC, not a stretchable muscle tube.
const clavicleRotation=new THREE.Quaternion(),clavicleVector=new THREE.Vector3(),clavicleOrigin=new THREE.Vector3(...CLAVICLE_SC);
function clavicleAt(p){
  return clavicleVector.fromArray(p).sub(clavicleOrigin)
    .applyQuaternion(clavicleRotation).add(clavicleOrigin).toArray();
}
const clavicleAttachment=(t,y=0,z=0)=>{const p=claviclePoint(t);return[p[0],p[1]+y,p[2]+z];};

const _loftVec=new THREE.Vector3();
function staticLoftPose(pose){
  const state=shoulderKinematics(pose);
  const armRot=new THREE.Quaternion().setFromEuler(
    new THREE.Euler(-rad(pose.shFlex||0),-rad(pose.shHoriz||0),rad(pose.shAbd||0),'YZX'),
  ).multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0,1,0),rad(pose.shRot||0)));
  const headNow=new THREE.Vector3(...state.point([.2,1.43,0]));
  return{
    armRotation:armRot,
    clavicle:p=>_loftVec.copy(p).sub(clavicleOrigin).applyQuaternion(state.clavicleRotation).add(clavicleOrigin),
    scapula:p=>_loftVec.copy(p).applyQuaternion(state.rotation).add(state.translation),
    clavicleNormal:n=>_loftVec.copy(n).applyQuaternion(state.clavicleRotation),
    scapulaNormal:n=>_loftVec.copy(n).applyQuaternion(state.rotation),
    armPoint:p=>_loftVec.copy(p).sub(piv.uarmL).applyQuaternion(armRot).add(headNow),
  };
}
const loftEngine=createShoulderLoftEngine(staticLoftPose(REST_POSE));
const shoulderLoftSet=new Set(shoulderLoftIds);

/* 关节球（肱骨头 / 股骨头）包绕：跨关节的肌肉必须从球面外侧绕过去，而不是抄近路穿过关节。
   ball={c:球心,r:需保持的半径}。球面外 BALL_SOFT 以内平滑过渡，避免贴球处出现折痕。 */
const BALL_SOFT=.003;
function wrapBall(p,ball,e){
  const c=ball.c,R=ball.r;let x=p[0]-c[0],y=p[1]-c[1],z=p[2]-c[2],r=Math.hypot(x,y,z);
  if(r>=R+BALL_SOFT)return;
  /* 落在球内越深，越按该肌束所在的一侧 e 推出，而不是单纯沿径向：
     否则穿过球心附近的曲面会被推向四面八方而撕裂 */
  if(r<R){const b=2*(R-r);x+=e[0]*b;y+=e[1]*b;z+=e[2]*b;}
  const l=Math.hypot(x,y,z);if(l<1e-9)return;
  const g=r-R+BALL_SOFT,k=(R+(g>0?g*g/(4*BALL_SOFT):0))/l;
  p[0]=c[0]+x*k;p[1]=c[1]+y*k;p[2]=c[2]+z*k;
}
/* 把控制点沿指定方向 e 推到球外：e 是该肌束在解剖上所处的一侧，保证曲面从正确的一侧绕过关节球 */
function liftOut(p,ball,e,R){
  const c=ball.c,x=p[0]-c[0],y=p[1]-c[1],z=p[2]-c[2],b=x*e[0]+y*e[1]+z*e[2],q=x*x+y*y+z*z-R*R;
  if(q>=0)return p;
  const t=-b+Math.sqrt(b*b-q);return[p[0]+e[0]*t,p[1]+e[1]*t,p[2]+e[2]*t];
}

/* ---------- 刚性底层部件（骨骼 / 筋膜色） ---------- */
const sphereGeo=new THREE.SphereGeometry(1,28,18);
const baseMat=new THREE.MeshStandardMaterial({color:0xd6c6b2,roughness:.7,metalness:0,side:THREE.DoubleSide});
const boneMat=new THREE.MeshStandardMaterial({color:0xece4d6,roughness:.55,side:THREE.DoubleSide});
const pickables=[];
const axial=createAxialSkeleton(boneMat);body.add(axial.group);
function place(mesh,segName,s,x,y,z,rx,ry,rz){
  mesh.position.set(s*x,y,z).sub(piv[segName]);
  mesh.rotation.set(rad(rx||0),s*rad(ry||0),s*rad(rz||0));
  mesh.castShadow=true;seg[segName].add(mesh);pickables.push(mesh);
}
const headParts=buildHead().map(({name,cover,geometry})=>{
  const mesh=new THREE.Mesh(geometry,cover?baseMat:boneMat);
  mesh.name=name;mesh.visible=!!cover;
  if(!cover)mesh.userData.bone=name;
  place(mesh,'thorax',1,0,0,0);
  return mesh;
});
for(const {name,segment,geometry} of buildArmBones()){
  for(const [side,s] of [['L',1],['R',-1]]){
    const geo=s===1?geometry:geometry.clone();
    if(s<0){
      geo.scale(-1,1,1);
      const indices=geo.index.array;
      for(let i=0;i<indices.length;i+=3){const a=indices[i];indices[i]=indices[i+1];indices[i+1]=a;}
    }
    const mesh=new THREE.Mesh(geo,boneMat);mesh.name=name+side;mesh.userData.bone=name;
    place(mesh,segment+side,s,0,0,0);
  }
}
for(const [name,x,y,z,sx,sy,sz] of CARPALS)for(const [side,s] of [['L',1],['R',-1]]){
  const mesh=new THREE.Mesh(sphereGeo,boneMat);mesh.scale.set(sx,sy,sz);
  mesh.name=name+side;mesh.userData.bone=name;place(mesh,'wrist'+side,s,x,y,z);
}
const extremityCovers=[],extremityBones=[],footSurfaces={};
for(const {name,segment,cover,geometry} of buildHandsAndFeet()){
  for(const [side,s] of [['L',1],['R',-1]]){
    const mesh=new THREE.Mesh(geometry,cover?baseMat:boneMat);
    mesh.name=name+side;mesh.scale.x=s;
    place(mesh,segment+side,s,0,0,0);
    if(cover){
      extremityCovers.push(mesh);
      if(name==='foot-surface')footSurfaces[side]=mesh;
    }else{
      mesh.userData.bone=name;mesh.visible=false;extremityBones.push(mesh);
    }
  }
}
const cartilageMat=new THREE.MeshStandardMaterial({color:0x94b7bd,roughness:.8});
for(const {name,segment,geometry,cartilage,mid} of [...buildPelvisBones(),...buildKneeBones()]){
  for(const s of mid?[1]:[1,-1]){
    const geo=s===1?geometry:geometry.clone();
    if(s<0){geo.scale(-1,1,1);const indices=geo.index.array;for(let i=0;i<indices.length;i+=3){const a=indices[i];indices[i]=indices[i+1];indices[i+1]=a;}}
    const mesh=new THREE.Mesh(geo,cartilage?cartilageMat:boneMat);mesh.name=name+(mid?'':s>0?'L':'R');mesh.userData.bone=name;
    place(mesh,segment==='root'?'root':segment+(s>0?'L':'R'),s,0,0,0);
  }
}

/* ============================================================
   蒙皮部件：肌肉在解剖学站立位建模，每个顶点记录它跟随哪两个骨段、
   各占多少权重。关节转动时，跨关节的肌肉随起止点被拉长或缩短，
   并按“体积近似不变”改变肌腹厚度。
   ============================================================ */
const parts=[],shapeTwins=new WeakMap();
const TSEG=y=>y>1.22?'thorax':y>1.02?'lumbar':'root';
function torsoW(y){
  if(y<.98)return['root','root',0]; if(y<1.06)return['root','lumbar',sm((y-.98)/.08)];
  if(y<1.16)return['lumbar','lumbar',0]; if(y<1.28)return['lumbar','thorax',sm((y-1.16)/.12)];
  return['thorax','thorax',0];
}
function wAt(st,v,y){
  let i=0;while(i<st.length-2&&v>=st[i+1][0])i++;
  let A=st[i][1],B=st.length>1?st[i+1][1]:A,w=0;
  if(st.length>1){
    const t=clamp((v-st[i][0])/(st[i+1][0]-st[i][0]));
    w=sm(t);
    // A stop may mix linear and eased weighting across this interval.
    if(st[i][2]!==undefined)w=t+(w-t)*st[i][2];
    if(v>=st[st.length-1][0]){A=B;w=0;}
  }
  if(A===B)return A==='T'?torsoW(y):[A,A,0];
  if(A==='T')A=TSEG(y);if(B==='T')B=TSEG(y);return[A,B,w];
}

/* 片状 / 扇形肌：起点边 O → 止点边 I（可选中间边 M 让纤维呈弧形），沿表面铺开并带厚度 */
const sheetColumns=new WeakMap();
function sheetPoint(d,u,v){
    u=clamp(u);
    const p=d.path?d.path(u,v):[0,0,0];
    if(d.wrappedPath)return p;
    let columns=sheetColumns.get(d);if(!columns){columns=new Map();sheetColumns.set(d,columns);}
    if(!columns.has(u))columns.set(u,{
      O:!d.path&&crv(d.O,u),I:!d.path&&crv(d.I,u),M:!d.path&&d.M&&crv(d.M,u),
      D:d.ball?.D&&crv(d.ball.D,u),V:d.ball?.D&&crv(d.ball.V,u)[0],E:d.ball&&nrm(crv(d.ball.E,u)),
    });
    const column=columns.get(u);
    if(!d.path){
      const {O,I,M}=column;
      for(let k=0;k<3;k++)p[k]=M?2*(v-.5)*(v-1)*O[k]-4*v*(v-1)*M[k]+2*v*(v-.5)*I[k]:O[k]+(I[k]-O[k])*v;
    }
    if(!d.wrappedPath&&d.ball&&d.ball.D){   // 绕关节球：整条肌束先朝同一侧平滑弯出（两端附着点不动）
      const D=column.D,t=(v-column.V)/.22,g=Math.exp(-t*t)*sm(v/.06)*sm((1-v)/.06);
      p[0]+=D[0]*g;p[1]+=D[1]*g;p[2]+=D[2]*g;}
    if(d.wrap!==false)wrapPt(p,.003);if(d.ball)wrapBall(p,d.ball,column.E);return p;
}
function surfaceBuffer(n,topology=false){
  return {b:new Float64Array(3*n),o:new Float64Array(3*n),tend:new Float64Array(n),v:new Float64Array(n),uv:topology?new Float64Array(2*n):null,idx:topology?[]:null};
}
function buildSheet(d,buffer){
  const nu=Math.ceil((d.nu||10)*1.5),nv=Math.ceil((d.nv||12)*1.5),ax=d.ax||[0,0],t0=d.t0??.08,t1=d.t1??.08,G=[],R=buffer||surfaceBuffer(2*(nu+1)*(nv+1),true);
  // Put a vertex row exactly on each sliding junction. Otherwise a triangle
  // straddles tendon and belly and its chord makes the measured tendon stretch.
  const materialV=j=>{
    if(!d.dyn?.fixedTendons)return j/nv;
    const a=Math.round(t0*nv),b=Math.round((1-t1)*nv),natural=d.naturalParam||0;
    return (j<=a?t0*j/(a||1):j>=b?1-t1+t1*(j-b)/(nv-b||1):t0+(1-t0-t1)*(j-a)/(b-a))*(1-natural)+j/nv*natural;
  };
  // A range splits one continuous surface into separately selectable muscle heads.
  // Geometry, thickness and edge normals still sample the same parent curves.
  const surfaceU=u=>d.range?d.range[0]+u*(d.range[1]-d.range[0]):u;
  const pointAt=(u,v)=>sheetPoint(d,u,v);
  for(let i=0;i<=nu;i++){
    const u=surfaceU(i/nu);
    for(let j=0;j<=nv;j++)G.push(pointAt(u,materialV(j)));
  }
  const id=(i,j)=>i*(nv+1)+j,N=(nu+1)*(nv+1);
  let orientation=0;
  for(let i=0;i<=nu;i++)for(let j=0;j<=nv;j++){
    const u=i/nu,v=materialV(j),p=G[id(i,j)];
    const sharedEdge=d.range&&(i===0||i===nu);
    const a=sharedEdge?pointAt(surfaceU(u)+.002,v):G[id(Math.min(nu,i+1),j)],b=sharedEdge?pointAt(surfaceU(u)-.002,v):G[id(Math.max(0,i-1),j)],c=G[id(i,Math.min(nv,j+1))],e=G[id(i,Math.max(0,j-1))];
    const ref=nrm([p[0]-ax[0],0,p[2]-ax[1]]);
    const raw=crs([a[0]-b[0],a[1]-b[1],a[2]-b[2]],[c[0]-e[0],c[1]-e[1],c[2]-e[2]]);
    let n=raw;
    if(Math.hypot(n[0],n[1],n[2])<1e-7)n=ref;else{n=nrm(n);if(!d.oriented&&dot(n,ref)<0)n=[-n[0],-n[1],-n[2]];}
    if(d.frontDepth){
      // The clavicular belly keeps its depth toward the anterior chest. Blend
      // gradually into surface-normal thickness across the sternocostal fan.
      const w=1-sm((surfaceU(u)-1/3)/.6);
      n=nrm([n[0]*(1-w),n[1]*(1-w),n[2]*(1-w)+w]);
    }
    if(d.depthDirection)n=nrm(d.depthDirection);
    orientation+=dot(raw,n);
    let tend=sm(Math.max(1-v/t0,1-(1-v)/t1)),hm=1,backHm,backTend=tend;
    if(d.mod){const q=d.mod(u,v);hm=q.h;tend=Math.max(tend,q.t);backHm=q.posteriorH;}
    /* eu：两侧边缘保留的厚度比例（与相邻肌束相接的一侧不收薄到 0，避免出现缝隙） */
    const ea=d.eu?Math.asin(d.eu[0]*d.eu[0])/Math.PI:0,eb=d.eu?Math.asin(d.eu[1]*d.eu[1])/Math.PI:0;
    const crossU=d.range?surfaceU(u):ea+u*(1-ea-eb);
    if(d.fibreScale)hm*=tend+(1-tend)*d.fibreScale(surfaceU(u));
    if(d.thicknessU)hm*=d.thicknessU(surfaceU(u));
    const h=d.T*Math.pow(Math.sin(Math.PI*crossU),.5)*Math.pow(Math.min(1,v/.1,(1-v)/(d.insertionFade??.1)),.6)*(1-.5*tend)*hm;
    const backH=backHm===undefined?h:d.T*Math.pow(Math.sin(Math.PI*crossU),.5)*Math.pow(Math.min(1,v/.1,(1-v)/(d.insertionFade??.1)),.6)*(1-.5*backTend)*backHm;
    if(backHm===undefined)backTend=tend;
    const top=id(i,j),bot=N+top;
    for(let k=0;k<3;k++){
      R.b[3*top+k]=R.b[3*bot+k]=p[k];
      R.o[3*top+k]=n[k]*h;R.o[3*bot+k]=-n[k]*backH*.3;
    }
    R.tend[top]=tend;R.tend[bot]=backTend;R.v[top]=R.v[bot]=v;
    if(R.uv){R.uv[2*top]=R.uv[2*bot]=u*(d.rep||.5);R.uv[2*top+1]=R.uv[2*bot+1]=v;}
  }
  if(d.ball){   // 厚度方向在腋下可能朝向关节球：加厚后的内外两层同样不得进入球内
    const c=d.ball.c,Rb=d.ball.r-.004;
    for(let j=0;j<R.b.length;j+=3){
      const x=R.b[j]+R.o[j]-c[0],y=R.b[j+1]+R.o[j+1]-c[1],z=R.b[j+2]+R.o[j+2]-c[2],r=Math.hypot(x,y,z);
      if(r<Rb&&r>1e-6){const k=Rb/r;R.o[j]=c[0]+x*k-R.b[j];R.o[j+1]=c[1]+y*k-R.b[j+1];R.o[j+2]=c[2]+z*k-R.b[j+2];}
    }
  }
  if(R.idx)for(let i=0;i<nu;i++)for(let j=0;j<nv;j++){const a=id(i,j),b=id(i+1,j),c=id(i+1,j+1),e=id(i,j+1);
    if(orientation>=0)R.idx.push(a,b,c,a,c,e,N+a,N+c,N+b,N+a,N+e,N+c);
    else R.idx.push(a,c,b,a,e,c,N+a,N+b,N+c,N+a,N+c,N+e);}
  R.e0=crv(d.O,.5);R.e1=crv(d.I,.5);return R;
}
/* 梭形肌：沿路径 P 的管状肌腹，两端收细为肌腱 */
function buildTube(d,buffer){
  const nv=d.bone?(d.nv||16):Math.ceil((d.nv||16)*1.5),na=d.bone?10:24,ax=d.ax||[0,0],t0=d.t0??.1,t1=d.t1??.1,tau=d.tau??.24,g=d.g||1,R=buffer||surfaceBuffer((nv+1)*(na+1),true);
  R.seam=na;
  const pointAt=v=>d.path?d.path(v):crv(d.P,v);
  let previousT,previousN;
  for(let j=0;j<=nv;j++){
    const v=j/nv,c=pointAt(v);if(d.ball)wrapBall(c,d.ball,d.ball.E[0]);const c1=pointAt(Math.min(1,v+.01)),c0=pointAt(Math.max(0,v-.01));
    const T=nrm([c1[0]-c0[0],c1[1]-c0[1],c1[2]-c0[2]]);
    let Rr=d.frameNormal||[c[0]-ax[0],0,c[2]-ax[1]];if(Math.hypot(...Rr)<1e-5)Rr=[0,0,1];Rr=nrm(Rr);
    const k=dot(Rr,T);let Nn=nrm([Rr[0]-k*T[0],Rr[1]-k*T[1],Rr[2]-k*T[2]]);
    if(d.transportFrame&&previousT){
      const turn=new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(...previousT),new THREE.Vector3(...T));
      Nn=new THREE.Vector3(...previousN).applyQuaternion(turn).toArray();
    }
    previousT=T;previousN=Nn;const B=crs(T,Nn);
    const vv=clamp((v-t0)/(1-t0-t1)),bell=Math.pow(Math.sin(Math.PI*Math.pow(vv,g)),.8)||0;
    const s=(tau+(1-tau)*bell)*Math.min(1,.35+v/.04,.35+(1-v)/.04),tend=d.bone?0:d.tendon?1:1-sm(bell*2.4);
    for(let a=0;a<=na;a++){const al=2*Math.PI*a/na,ca=Math.cos(al),sa=Math.sin(al),dd=(sa>=0?d.d:d.d*.55)*s*sa,ww=d.w*s*ca;
      const i=j*(na+1)+a,k=3*i;
      R.b[k]=c[0];R.b[k+1]=c[1];R.b[k+2]=c[2];
      R.o[k]=B[0]*ww+Nn[0]*dd;R.o[k+1]=B[1]*ww+Nn[1]*dd;R.o[k+2]=B[2]*ww+Nn[2]*dd;
      R.tend[i]=tend;R.v[i]=v;if(R.uv){R.uv[2*i]=d.bone?a/na*.25:a/na;R.uv[2*i+1]=v;}}
  }
  if(R.idx)for(let j=0;j<nv;j++)for(let a=0;a<na;a++){const p=j*(na+1)+a,q=p+na+1;R.idx.push(p,q,p+1,p+1,q,q+1);}
  R.e0=d.P[0];R.e1=d.P[d.P.length-1];return R;
}
/* 躯干与颈部的底层曲面 */
function buildTorso(d){
  const ny=60,na=44,R={b:[],o:[],tend:[],v:[],uv:[],idx:[]};
  for(let j=0;j<=ny;j++){const y=d.y0+(d.y1-d.y0)*j/ny;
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
  P.seam=R.seam;P.seamCount=R.seamCount;
  geo.setAttribute('position',new THREE.BufferAttribute(P.pos,3).setUsage(THREE.DynamicDrawUsage));
  geo.setAttribute('normal',new THREE.BufferAttribute(new Float32Array(3*n),3).setUsage(THREE.DynamicDrawUsage));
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
  if(d.name)mesh.name=d.name+(d.mid?'':s>0?'L':'R');
  if(m){mesh.userData.mid=m.id;m.meshes.push(mesh);m.parts.push(P);}
  P.geo=geo;P.m=m;P.mesh=mesh;P.lastSkin=-1;
  // Dynamic surfaces change in their reference segment's coordinate system.
  // Track only the bones used by that surface, independently of world movement.
  if(d.dyn){
    P.twin=shapeTwins.get(d);if(P.twin)P.twin.twin=P;shapeTwins.set(d,P);
    const dy=d.dyn,names=new Set();
    const add=name=>{if(name==='T'){names.add('root');names.add('lumbar');names.add('thorax');}else if(name)names.add(rs(name));};
    P.shapeRef=rs(dy.ref);
    if(d.pathStops){
      for(const [,name] of d.pathStops)add(name);
      if(d.pathExtensorWrap){add(d.pathExtensorWrap.joint);add(d.pathExtensorWrap.parent);add(d.pathExtensorWrap.ball?.origin);}
      if(d.pathFlexorBow)add(d.pathProximalFlexor?'elbow':'uarm');
      if(d.pathShoulderWrap){add('uarm');add('girdle');}
    }else{
      if(dy.ins!=='scap')add(dy.ins);
      if(dy.scap||dy.clavicle||dy.loft||dy.ins==='scap'||dy.org==='scap'||dy.clavOrigins||dy.clavInsertions)add('girdle');
      if(dy.clavOrigins||dy.clavInsertions)add('thorax');
    }
    P.shapeSources=[...names].map(name=>({name,matrix:new THREE.Matrix4()}));
    P.shapeReady=false;
    P.rigid=!!(dy.scap||dy.clavicle)&&st.length===1&&P.pairs.length===1;
  }
  body.add(mesh);pickables.push(mesh);parts.push(P);
}
function makePart(d,mat,m){
  const R=d.geometry||(d.t==='loft'?loftEngine.buildTopology(d.dyn.loft):d.t==='s'?buildSheet(d):d.t==='torso'?buildTorso(d):buildTube(d));
  for(const s of d.mid?[1]:[1,-1])inst(R,d,s,mat,m);
}

/* 每帧：把所有蒙皮部件变换到当前姿态 */
const SQ={},SM={},previousMatrices={},inverseMatrices={},changedAt={};
let skinVersion=0;
const _v=new THREE.Vector3(),_e=new Float64Array(6),relativeMatrix=new THREE.Matrix4();
const matrixChanged=(a,b)=>a.elements.some((value,i)=>Math.abs(value-b.elements[i])>1e-12);
function shapeChanged(P){
  let changed=!P.shapeReady;
  for(const source of P.shapeSources){
    relativeMatrix.multiplyMatrices(inverseMatrices[P.shapeRef],SM[source.name]);
    if(matrixChanged(relativeMatrix,source.matrix)){source.matrix.copy(relativeMatrix);changed=true;}
  }
  P.shapeReady=true;
  return changed;
}
function canMirrorShape(P){
  const twin=P.twin;
  if(!twin?.shapeReady)return false;
  // Reflection is valid only when every input bone has the same relative pose.
  // A one-sided leg action must keep its own independently generated surface.
  return P.shapeSources.every((source,j)=>source.matrix.elements.every((value,i)=>{
    const reflection=(i%4===0)!==(Math.floor(i/4)===0)?-1:1;
    return Math.abs(value-reflection*twin.shapeSources[j].matrix.elements[i])<1e-12;
  }));
}
function mirrorShape(P){
  const twin=P.twin;
  for(let j=0;j<P.b.length;j+=3){
    P.b[j]=-twin.b[j];P.b[j+1]=twin.b[j+1];P.b[j+2]=twin.b[j+2];
    P.o[j]=-twin.o[j];P.o[j+1]=twin.o[j+1];P.o[j+2]=twin.o[j+2];
  }
  if(P.st.length!==1||P.st[0][1]==='T'){
    const pairs=twin.pairs.map(pr=>P.pairOf(pr.A.replace(/[LR]$/,''),pr.B.replace(/[LR]$/,'')));
    for(let i=0;i<P.n;i++){P.pr[i]=pairs[twin.pr[i]];P.w[i]=twin.w[i];}
  }
  if(P.d.pathExtensorWrap){P.tend=Float64Array.from(twin.tend);if(P.m?.colors)paint(P,...P.m.colors);}
}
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
function arcSamples(Q){
  const cum=[0];for(let k=1;k<Q.length;k++)cum.push(cum[k-1]+Math.hypot(Q[k][0]-Q[k-1][0],Q[k][1]-Q[k-1][1],Q[k][2]-Q[k-1][2]));
  const length=cum[cum.length-1];
  return{length,samples:Q,at:v=>{
    const t=clamp(v)*length;let j=1,end=Q.length-1;
    while(j<end){const middle=(j+end)>>1;if(cum[middle]<t)j=middle+1;else end=middle;}
    const f=(t-cum[j-1])/((cum[j]-cum[j-1])||1),a=Q[j-1],b=Q[j];
    return[a[0]+(b[0]-a[0])*f,a[1]+(b[1]-a[1])*f,a[2]+(b[2]-a[2])*f];
  }};
}
/* 扇形肌逐纤维保留两端腱长。v 追踪静止材料位置，肌腱交界随肌腹伸缩滑动。
   肌片横向宽度也随姿态变化，故按表面积补偿厚度，而不是套用管状肌的半径平方律。 */
function fixedTendonSheet(rest,current){
  const a0=rest.t0??.08,a1=rest.t1??.08,belly0=1-a0-a1,nu=Math.ceil((rest.nu||10)*1.5),curves=new Map(),scales=new Map();
  const reference=rest.restFibres??=new Map(),areas=rest.restFibreAreas??=new Map();
  const fibre=(u,neutral=false)=>{
    u=clamp(u);const cache=neutral?reference:curves;
    if(!cache.has(u)){
      const shape=neutral?rest:current,curve=arcSamples(Array.from({length:65},(_,j)=>sheetPoint(shape,u,j/64)));
      if(neutral)cache.set(u,curve);
      else{
        const L0=fibre(u,true).length,L=curve.length,belly=Math.max(.02,L-(a0+a1)*L0);
        // natural>0 hands the material coordinate back to the path's own
        // parameter (see dy.drape): the lofted fan is not an arc-length surface.
        const natural=current.naturalParam||0,samples=curve.samples;
        cache.set(u,{length:L,at:v=>{
          const distance=v<a0?v*L0:v>1-a1?L-(1-v)*L0:a0*L0+(v-a0)/belly0*belly,p=curve.at(distance/L);
          if(!natural)return p;
          const t=clamp(v)*(samples.length-1),j=Math.min(samples.length-2,Math.floor(t)),q=samples[j].map((x,k)=>x+(samples[j+1][k]-x)*(t-j));
          return p.map((x,k)=>x+(q[k]-x)*natural);
        }});
      }
    }
    return cache.get(u);
  };
  const area=(u,neutral)=>{
    // Reuse the adjacent mesh fibres for transverse area instead of building
    // two extra curves per column on every frame.
    // Heads split from one parent surface (range) sample a fixed parent-space
    // neighbourhood, so both sides of their shared edge get the same thickness.
    const i=Math.round(u*nu),lo=rest.range?Math.max(0,u-.02):Math.max(0,i-1)/nu,hi=rest.range?Math.min(1,u+.02):Math.min(nu,i+1)/nu,A=fibre(lo,neutral),B=fibre(hi,neutral),C=fibre(u,neutral);
    let tendon=0,belly=0;
    for(let j=0;j<24;j++){
      const v=(j+.5)/24,p=A.at(v),q=B.at(v),c=C.at(j/24),e=C.at((j+1)/24);
      const ax=(q[0]-p[0])/(hi-lo),ay=(q[1]-p[1])/(hi-lo),az=(q[2]-p[2])/(hi-lo),bx=e[0]-c[0],by=e[1]-c[1],bz=e[2]-c[2];
      const jac=Math.hypot(ay*bz-az*by,az*bx-ax*bz,ax*by-ay*bx);
      const t=sm(Math.max(1-v/a0,1-(1-v)/a1));
      const weight=jac*Math.pow(Math.min(1,v/.1,(1-v)/.1),.6)*(1-.5*t);
      tendon+=weight*t;belly+=weight*(1-t);
    }
    return{tendon,belly};
  };
  return{...current,wrappedPath:true,path:(u,v)=>fibre(u).at(v),fibreScale:u=>{
    u=clamp(u);
    if(!scales.has(u)){
      if(!areas.has(u))areas.set(u,area(u,true));
      const before=areas.get(u),now=area(u,false);
      scales.set(u,clamp((before.tendon+before.belly-now.tendon)/(now.belly||1e-9),.45,1.8));
    }
    return scales.get(u);
  }};
}
/* 伸肌腱绕铰链关节：近端控制点走样条；最后一段（末个近端点 → 止点）不得穿入半径 r 的关节圆柱，
   屈曲较大时沿圆柱伸侧走“切线–圆弧–切线”。结果按弧长参数化，并给出肌-腱总长，
   供 rebuild 把长度变化全部分配给肌腹（肌腱长度保持不变）。 */
function hingeWrap(pts,C,n,I0,r,lift){
  const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],A=pts[pts.length-2],I=pts[pts.length-1],a=sub(A,C),i=sub(I,C);
  // Orient the axis so angles grow from the last proximal point towards the insertion.
  if(dot(crs(a,sub(I0,C)),n)<0)n=n.map(x=>-x);
  const perp=v=>{const k=dot(v,n);return[v[0]-k*n[0],v[1]-k*n[1],v[2]-k*n[2]];};
  const ap=perp(a),ip=perp(i),dA=Math.hypot(...ap),dI=Math.hypot(...ip),e1=nrm(ap),e2=crs(n,e1);
  let angI=Math.atan2(dot(ip,e2),dot(ip,e1));if(angI<-Math.PI/2)angI+=2*Math.PI;
  r=Math.min(r,dA*.98,dI*.98);
  const tA=Math.acos(r/dA),tI=angI-Math.acos(r/dI),tail=[A];
  if(tI>tA){
    const steps=Math.max(1,Math.ceil((tI-tA)/.12)),hA=dot(a,n),hI=dot(i,n);
    const lA=Math.sqrt(dA*dA-r*r),total=lA+r*(tI-tA)+Math.sqrt(dI*dI-r*r);
    for(let k=0;k<=steps;k++){
      const th=tA+(tI-tA)*k/steps,h=hA+(hI-hA)*(lA+r*(th-tA))/total,c=r*Math.cos(th),q=r*Math.sin(th);
      tail.push([0,1,2].map(m=>C[m]+n[m]*h+e1[m]*c+e2[m]*q));
    }
  }
  tail.push(I);
  // A ghost control point makes the spline leave the last proximal point along the tendon.
  const prox=pts.slice(0,-1),m=prox.length,Q=[];
  if(m>1){
    const u=nrm(sub(tail[1],A)),prev=prox[m-2],L=Math.hypot(...sub(A,prev)),ctl=[...prox,prev.map((x,k)=>x+2*L*u[k])],N=12*(m-1);
    for(let k=0;k<N;k++)Q.push(crv(ctl,k/N*(m-1)/m));
  }
  Q.push(...tail);
  if(lift){
    // Lift the proximal samples off the ball, then relax them so the thick belly
    // is not bent more sharply than its own radius.
    const end=Q.length-tail.length;
    for(let k=1;k<end;k++)Q[k]=lift(Q[k]);
    for(let pass=0;pass<2;pass++)for(let k=1;k<end;k++)Q[k]=Q[k].map((x,m)=>.5*x+.25*(Q[k-1][m]+Q[k+1][m]));
  }
  return arcSamples(Q);
}
const _m=new THREE.Matrix4(),_q=new THREE.Quaternion(),_q2=new THREE.Quaternion(),_q3=new THREE.Quaternion(),_p=new THREE.Vector3();
function rebuild(P){
  const d=P.d,dy=d.dyn,s=P.s,sd=x=>(x==='root'||x==='lumbar'||x==='thorax')?x:x+(s>0?'L':'R');
  const build=shape=>shape.t==='s'?buildSheet(shape,P.scratch??=surfaceBuffer(P.n)):buildTube(shape,P.scratch??=surfaceBuffer(P.n));
  const fill=R=>{
    if(d.pathExtensorWrap){P.tend=R.tend;if(P.m?.colors)paint(P,...P.m.colors);}
    for(let i=0,j=0;i<P.n;i++,j+=3){
    P.b[j]=R.b[j]*s;P.b[j+1]=R.b[j+1];P.b[j+2]=R.b[j+2];P.o[j]=R.o[j]*s;P.o[j+1]=R.o[j+1];P.o[j+2]=R.o[j+2];
    // A single fixed reference bone has the same weights for every pose.
    if(P.st.length!==1||P.st[0][1]==='T'){
      const [A,B,w]=wAt(P.st,R.v[i],R.b[j+1]);P.pr[i]=P.pairOf(A,B);P.w[i]=w;
    }}};
  if(d.pathStops){
    // Deform the centreline, then rebuild cross sections with a transported
    // frame. Vertex-wise skinning pinches long biarticular tendons at the knee.
    const inverse=SM.root.clone().invert();
    const path=d.P.map((p,i)=>{
      const [A,B,w]=wAt(d.pathStops,i/(d.P.length-1),p[1]),a=sd(A),b=sd(B);
      const rest=new THREE.Vector3(p[0]*s,p[1],p[2]);
      const start=rest.clone().sub(piv[a]).applyMatrix4(SM[a]);
      const end=rest.clone().sub(piv[b]).applyMatrix4(SM[b]);
      const point=start.lerp(end,w).applyMatrix4(inverse).add(piv.root);
      return[point.x*s,point.y,point.z];
    });
    if(d.pathExtensorWrap){
      const W=d.pathExtensorWrap,joint=sd(W.joint),parent=sd(W.parent),last=d.P[d.P.length-1];
      const canon=v=>{v.applyMatrix4(inverse).add(piv.root);return[v.x*s,v.y,v.z];};
      const dir=(x,y,z,frame=parent)=>{const v=new THREE.Vector3(x,y,z).transformDirection(SM[frame]).transformDirection(inverse);return[v.x*s,v.y,v.z];};
      // A head that also crosses the proximal ball joint passes on its scapular
      // (inferior) and extensor side instead of cutting through the bone.
      const side=(down,back)=>nrm(down.map((x,k)=>x+back[k]));
      // The target radius eases in over 2*soft, so the centreline has no crease where it leaves the ball.
      const lifter=(centre,e)=>p=>{
        const {R,soft}=W.ball,x=p.map((v,k)=>v-centre[k]),rho=Math.hypot(...x),h=R+soft-rho;
        if(h<=0)return p;
        const target=h<2*soft?rho+h*h/(4*soft):R,b=dot(x,e),t=-b+Math.sqrt(b*b+target*target-rho*rho);
        return p.map((v,k)=>v+e[k]*t);
      };
      const centre=W.femoralWrap?piv[joint].clone().sub(piv[parent]).applyMatrix4(SM[parent]):new THREE.Vector3().setFromMatrixPosition(SM[joint]);
      const curve=hingeWrap(path,canon(centre),dir(1,0,0),
        canon(new THREE.Vector3(last[0]*s,last[1],last[2]).sub(piv[parent]).applyMatrix4(SM[parent])),W.r,
        W.ball&&lifter(canon(new THREE.Vector3().setFromMatrixPosition(SM[parent])),side(dir(0,-1,0,sd(W.ball.origin)),dir(0,0,-1))));
      d.restCurve??=hingeWrap(d.P,piv[W.joint+'L'].toArray(),[1,0,0],last,W.r,W.ball&&lifter(piv[W.parent+'L'].toArray(),side([0,-1,0],[0,0,-1])));
      // Tendons keep their rest length; the belly takes the whole excursion and
      // conserves its volume. tau is divided back so tendon radius stays constant.
      const L0=d.restCurve.length,a0=d.t0??.1,a1=d.t1??.1,belly=Math.max(.02,curve.length-(a0+a1)*L0);
      const fibre=clamp(Math.sqrt((1-a0-a1)*L0/belly),.7,1.5);
      fill(build({...d,P:path,path:curve.at,frameNormal:dir(0,0,-1),t0:a0*L0/curve.length,t1:a1*L0/curve.length,
        w:d.w*fibre,d:d.d*fibre,tau:(d.tau??.24)/fibre,transportFrame:true}));return;
    }
    let frameNormal=d.frameNormal;
    if(d.pathFlexorBow){
      // Move the guide on the crossing side of the muscle. Brachioradialis
      // crosses at its proximal end; biceps/brachialis cross distally.
      // A guide fixed below the hinge reverses into a hairpin during flexion.
      const proximal=d.pathProximalFlexor,guide=proximal?1:path.length-2;
      const from=path[guide-1],to=path[guide+1];
      const outward=proximal?new THREE.Vector3(s,0,0):new THREE.Vector3(0,0,1);
      outward.transformDirection(SM[sd(proximal?'elbow':'uarm')]).transformDirection(inverse);
      outward.x*=s;
      frameNormal=outward.toArray();
      path[guide]=from.map((x,k)=>x+(to[k]-x)*(proximal?.45:.65)+outward.getComponent(k)*d.pathFlexorBow);
    }
    const length=path.slice(1).reduce((sum,p,i)=>sum+Math.hypot(...p.map((v,k)=>v-path[i][k])),0);
    const restLength=d.P.slice(1).reduce((sum,p,i)=>sum+Math.hypot(...p.map((v,k)=>v-d.P[i][k])),0);
    const scale=clamp(Math.sqrt(restLength/length),.8,1.25);
    let wrappedPath;
    if(d.pathGastrocnemius){
      // The short proximal tendon curves behind the posterior condyle before
      // widening into the calf. Keep its femoral origin fixed as the leg moves.
      const posterior=new THREE.Vector3(0,0,-1).transformDirection(SM[sd('hip')]).transformDirection(inverse);
      posterior.x*=s;
      wrappedPath=v=>{
        const point=crv(path,v),t=v/.032;
        const offset=.006*t*Math.exp(1-t)*(1-sm(v/.22));
        return [point[0]+offset*posterior.x,point[1]+offset*posterior.y,point[2]+offset*posterior.z];
      };
    }
    if(d.pathFlexorBow){
      // A Bezier centreline has no Catmull-Rom overshoot when flexion brings
      // guide points close together. Preserve both anatomical endpoints.
      wrappedPath=v=>{
        const points=path.map(p=>p.slice());
        for(let n=points.length-1;n>0;n--)for(let i=0;i<n;i++)for(let k=0;k<3;k++)points[i][k]+=(points[i+1][k]-points[i][k])*v;
        return points[0];
      };
    }
    if(d.pathHipWrap){
      const centre=[piv.hipL.x,piv.hipL.y,piv.hipL.z];
      wrappedPath=v=>{
        const point=crv(path,v),weight=sm(v/.07)*(1-sm((v-.28)/.12));
        const outside=liftOut(point,{c:centre},[-1,0,0],.082);
        return point.map((x,k)=>x+(outside[k]-x)*weight);
      };
    }
    if(d.pathShoulderWrap){
      // Extension pulls the proximal flexor through the humeral head. Bow the
      // centreline as a whole toward the girdle's anterior side; projecting
      // individual shell vertices makes a crease and changes the neutral shape.
      const centre=new THREE.Vector3().setFromMatrixPosition(SM[sd('uarm')]).applyMatrix4(inverse).add(piv.root);
      const front=new THREE.Vector3(0,0,1).transformDirection(SM[sd('girdle')]).transformDirection(inverse);
      const C=[centre.x*s,centre.y,centre.z],E=[front.x*s,front.y,front.z];
      const arm=new THREE.Vector3(0,-1,0).transformDirection(SM[sd('uarm')]).transformDirection(inverse);
      const behind=-arm.dot(front),weight=sm(behind/.3),curve=wrappedPath;
      wrappedPath=v=>{
        const p=curve(v),delta=p.map((x,k)=>x-C[k]),rho=Math.hypot(...delta),soft=.008,R=.045+.01*sm(v/.12),h=R+soft-rho;
        if(h<=0)return p;
        const target=h<2*soft?rho+h*h/(4*soft):R,b=dot(delta,E),lift=-b+Math.sqrt(b*b+target*target-rho*rho);
        return p.map((x,k)=>x+E[k]*lift*weight*sm(v/.025));
      };
    }
    fill(build({...d,P:path,path:wrappedPath,frameNormal,w:d.w*scale,d:d.d*scale,transportFrame:true}));return;
  }
  const scapNow=shoulderState.point;
  if(dy.loft){
    const arm=sd('uarm');
    _m.multiplyMatrices(inverseMatrices.thorax,SM[arm]);
    _q.copy(SQ.thorax).invert().multiply(SQ[arm]);
    const armRotation=_q2.set(_q.x,s*_q.y,s*_q.z,_q.w).normalize();
    const pose={
      armRotation,
      clavicle:p=>_loftVec.copy(p).sub(clavicleOrigin).applyQuaternion(clavicleRotation).add(clavicleOrigin),
      scapula:p=>_loftVec.copy(p).applyQuaternion(shoulderState.rotation).add(shoulderState.translation),
      clavicleNormal:n=>_loftVec.copy(n).applyQuaternion(clavicleRotation),
      scapulaNormal:n=>_loftVec.copy(n).applyQuaternion(shoulderState.rotation),
      armPoint:p=>{
        _p.set(p.x*s,p.y,p.z).sub(piv[arm]).applyMatrix4(_m).add(piv.thorax);
        return _loftVec.set(_p.x*s,_p.y,_p.z);
      },
    };
    const scratch=P.loftScratch??=new Float64Array(3*P.n);
    loftEngine.updateInto(dy.loft,pose,createWrapFrame(pose),scratch);
    for(let j=0;j<scratch.length;j+=3){
      P.b[j]=s*scratch[j];P.b[j+1]=scratch[j+1];P.b[j+2]=scratch[j+2];
    }
    return;
  }
  if(dy.clavicle){
    const R=d.geometry;
    for(let i=0;i<P.n;i++){
      const j=3*i,b=clavicleAt(R.b.slice(j,j+3)),o=clavicleVector.fromArray(R.o,j).applyQuaternion(clavicleRotation);
      P.b[j]=s*b[0];P.b[j+1]=b[1];P.b[j+2]=b[2];P.o[j]=s*o.x;P.o[j+1]=o.y;P.o[j+2]=o.z;
    }
    return;
  }
  if(dy.scap){
    const R=d.geometry;
    for(let i=0;i<P.n;i++){
      const j=3*i,b=scapNow(R.b.slice(j,j+3)),o=clavicleVector.fromArray(R.o,j).applyQuaternion(shoulderState.rotation);
      P.b[j]=s*b[0];P.b[j+1]=b[1];P.b[j+2]=b[2];P.o[j]=s*o.x;P.o[j+1]=o.y;P.o[j+2]=o.z;
    }
    return;
  }
  const ref=sd(dy.ref),onScap=dy.ins==='scap',ins=onScap?ref:sd(dy.ins),c=piv[ins];
  _m.copy(SM[ref]).invert();
  const fromClavicle=p=>{const a=clavicleAt(p);_p.set(a[0]*s,a[1],a[2]).sub(piv.thorax).applyMatrix4(SM.thorax).applyMatrix4(_m).add(piv[ref]);return[_p.x*s,_p.y,_p.z];};
  /* 止点：随肱骨 / 股骨运动的换算回参考骨段；止于肩胛骨的（菱形肌、肩胛提肌）随肩胛骨滑动 */
  const toRef=onScap?scapNow:p=>{_p.set(p[0]*s,p[1],p[2]).sub(c).applyMatrix4(SM[ins]).applyMatrix4(_m).add(piv[ref]);return[_p.x*s,_p.y,_p.z];};
  _q.copy(SQ[ref]).invert().multiply(SQ[ins]);
  const loftRotation=dy.rotatingLoft?new THREE.Quaternion(_q.x,s*_q.y,s*_q.z,_q.w):null;
  /* 肌腹只跟随骨干的摆动；绕骨干长轴的旋转（肩内 / 外旋）只卷动止点，不应把肌腹从关节球上拧开 */
  armSwing(_q,_q);
  const swing=2*Math.acos(clamp(Math.abs(_q.w),0,1))/rad(1);   /* 止点骨段相对参考骨段的抬起角（不含绕长轴的旋转） */
  _q2.set(0,0,0,1).slerp(_q,dy.m||0);
  const part=p=>{_p.set(p[0]*s-c.x,p[1]-c.y,p[2]-c.z).applyQuaternion(_q2);return[(_p.x+c.x)*s,_p.y+c.y,_p.z+c.z];};
  /* 关节球在参考骨段坐标系中的位置（球心 = 止点骨段的关节中心） */
  const c0=[c.x*s,c.y,c.z],ball=dy.ball?{c:toRef(c0),r:dy.ball}:undefined;
  /* 肌束相对关节球所在的一侧：静止时的方位随骨干摆动一半 */
  if(ball)_q3.set(0,0,0,1).slerp(_q,.5);
  const sideOf=p=>{_p.set((p[0]-c0[0])*s,p[1]-c0[1],p[2]-c0[2]).applyQuaternion(_q3).normalize();return[_p.x*s,_p.y,_p.z];};
  const fromScap=dy.org==='scap';   /* 起于肩胛骨的肌肉（肩袖、大圆肌）：起点随肩胛骨滑动 */
  let d2,a,b,thicknessU,insertionFade,naturalParam;
  if(d.t==='s'){
    const O2=fromScap?d.O.map(scapNow):dy.clavOrigins?d.O.map((p,i)=>i<dy.clavOrigins?fromClavicle(p):p):d.O;
    const I2=d.I.map((p,i)=>i<(dy.clavInsertions||0)?fromClavicle(p):toRef(p));let M2=d.M,drape;
    if(d.M&&dy.drape){
      /* 绷紧的扇形肌：每条纤维各自从起点拉向止点，只保留越过胸壁所需的弧度（外加静止时的肌腹隆起，
         随跨度缩短而减小）。弧度方向固定在胸廓上，不随肱骨转动，所以手臂摆动时纤维不会被甩成帐篷。 */
      const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],span=(a,b)=>Math.hypot(...sub(a,b));
      const need=(a,b)=>{
        let h=0;
        for(const v of [.2,.35,.5,.65,.8]){const p=a.map((x,k)=>x+(b[k]-x)*v),q=p.slice();wrapPt(q,.003);h=Math.max(h,span(p,q)/(4*v*(1-v)));}
        return h;
      };
      const rest=d.drapeRest??=d.M.map((m,i)=>{
        const D=m.map((x,k)=>x-(d.O[i][k]+d.I[i][k])/2),h=Math.hypot(...D)||1e-9;
        return{dir:D.map(x=>x/h),mound:h-need(d.O[i],d.I[i]),span:span(d.O[i],d.I[i])};
      });
      // Past about 90 degrees of elevation the insertion crest points against the
      // origin edge and a ruled fan would cross itself. Converge the fibres on
      // the middle of the crest instead, as they bundle into one tendon.
      const perp=(w,axis)=>{const k=dot(w,axis);return[w[0]-k*axis[0],w[1]-k*axis[1],w[2]-k*axis[2]];};
      const w=sub(I2[I2.length-1],I2[0]),aligned=dot(nrm(perp(sub(d.I[d.I.length-1],d.I[0]),nrm(sub(crv(d.I,.5),crv(d.O,.5))))),perp(w,nrm(sub(crv(I2,.5),crv(O2,.5)))))/(Math.hypot(...w)||1);
      const footprint=1-(1-(dy.drapeFootprint??.35))*sm(-aligned/.8),Ic=crv(I2,.5);
      // The more the crest turns away from the origin edge, the longer the run over
      // which the shell thins into the twisting tendon.
      insertionFade=.1+.4*(1-clamp(aligned));
      const I3=footprint<1?I2.map(p=>p.map((x,k)=>Ic[k]+footprint*(x-Ic[k]))):I2;
      const M3=d.M.map((m,i)=>{
        const r=rest[i],extension=sm(Math.max(0,_q.x)/.3),h=Math.max(0,need(O2[i],I3[i])+r.mound*Math.min(1,span(O2[i],I3[i])/r.span)*(1-.12*extension));
        return O2[i].map((x,k)=>(x+I3[i][k])/2+r.dir[k]*h);
      });
      /* 起点边与止点边转到同一直线上时（如外展 90° 的锁骨部），纤维会叠成一条线、失去肌腹宽度。
         真实肌束此时仍是有横截面的一束：让相邻纤维在肌腹中段保持静止时的横向间距，两端附着点不动。 */
      const gap=(O,I,M,i)=>{
        const fibre=nrm(sub(I[i],O[i]).map((x,k)=>x+I[i+1][k]-O[i+1][k])),across=crs(fibre,rest[i].dir.map((x,k)=>x+rest[i+1].dir[k]));
        const l=Math.hypot(...across);if(l<.4)return null;
        const e=across.map(x=>x/l);return{e,a:dot(sub(M[i+1],M[i]),e)};
      };
      const widths=d.drapeWidths??=d.M.slice(1).map((m,i)=>gap(d.O,d.I,d.M,i));
      const push=widths.map((w0,i)=>{
        const now=w0&&gap(O2,I3,M3,i);if(!now)return[0,0,0];
        const sign=Math.sign(w0.a),deficit=Math.max(0,(dy.drapeWidth??.8)*Math.abs(w0.a)-now.a*sign);
        return now.e.map(x=>x*sign*deficit);
      });
      // Only the leading drapeGaps fibre intervals can collapse this way (the
      // clavicular head). The top border stays put, the bundle spreads away from
      // it, and the displacement fades out over the next three fibres.
      const gaps=dy.drapeGaps??push.length,anchor=dy.drapeAnchor??0,shift=M3.map(()=>[0,0,0]);
      for(let i=anchor-1;i>=0;i--)shift[i]=shift[i+1].map((x,k)=>x-push[i][k]);
      for(let i=anchor+1;i<M3.length;i++)shift[i]=i<=gaps?shift[i-1].map((x,k)=>x+push[i-1][k]):shift[gaps].map(x=>x*Math.max(0,1-(i-gaps)/3));
      // The spacing holds along the whole belly and closes only into the two
      // attachments; a mid-belly bump alone leaves knife-edged ends.
      const columns=new Map();
      drape=(u,v)=>{
        if(!columns.has(u))columns.set(u,[crv(O2,u),crv(M3,u),crv(I3,u),crv(shift,u)]);
        const [O,M,I,w]=columns.get(u),g=sm(v/.08)*sm((1-v)/.15);
        return O.map((x,k)=>2*(v-.5)*(v-1)*x-4*v*(v-1)*M[k]+2*v*(v-.5)*I[k]+w[k]*g);
      };
    }
    if(d.M&&fromScap)M2=d.M.map((m,i)=>{const o=scapNow(m),n=toRef(m),t=dy.mi??.35;return[o[0]+(n[0]-o[0])*t,o[1]+(n[1]-o[1])*t,o[2]+(n[2]-o[2])*t];});
    else if(d.M&&dy.md){   /* 肌腹控制点 = 新的“起点-止点”连线中点 + 静止时的隆起量（随关节转动一半） */
      M2=d.M.map((m,i)=>{const o=d.O[i],r=d.I[i],n=I2[i];
        _p.set((m[0]-(o[0]+r[0])/2)*s,m[1]-(o[1]+r[1])/2,m[2]-(o[2]+r[2])/2).applyQuaternion(_q2);
        const movedO=O2[i];
        return[(movedO[0]+n[0])/2+_p.x*s,(movedO[1]+n[1])/2+_p.y,(movedO[2]+n[2])/2+_p.z];});
    }else if(d.M&&dy.m)M2=d.M.map(part);
    let path;
    if(dy.sphericalFan){
      // Keep the broad adductor fan on the medial side of the hip during
      // deep flexion; a straight ruled surface can turn inside out there.
      const centre=new THREE.Vector3(c.x*s,c.y,c.z),rotation=new THREE.Quaternion(),point=new THREE.Vector3(),columns=new Map();
      const flexion=2*Math.atan2(Math.abs(_q.x),Math.abs(_q.w))/rad(1),wrap=sm((flexion-70)/40);
      path=(u,v)=>{
        if(!columns.has(u)){
          const origin=crv(O2,u),insertion=crv(I2,u),start=new THREE.Vector3(...origin).sub(centre),end=new THREE.Vector3(...insertion).sub(centre);
          const a=start.length(),b=end.length();start.normalize();end.normalize();
          columns.set(u,{origin,insertion,start,a,b,turn:new THREE.Quaternion().setFromUnitVectors(start,end)});
        }
        const {origin,insertion,start,a,b,turn}=columns.get(u);
        rotation.identity().slerp(turn,v);
        const arc=point.copy(start).applyQuaternion(rotation).multiplyScalar(a+(b-a)*v).add(centre).toArray();
        return arc.map((x,k)=>(origin[k]+(insertion[k]-origin[k])*v)*(1-wrap)+x*wrap);
      };
    }
    if(loftRotation){
      // Rotate the fan's transverse spread instead of linearly mixing opposing
      // origin/insertion edges, which collapses the clavicular sheet near 90°.
      const centre=pts=>crv(pts,.5),O0=centre(d.O),I0=centre(d.I),M0=centre(d.M),Oc=centre(O2),Ic=centre(I2),Mc=centre(M2);
      // The shared fan uses the mean frame of its clavicular and sternal
      // origins. Endpoint corrections retain their distinct attachments.
      const rotation=new THREE.Quaternion(),spread=new THREE.Vector3(),originSpread=new THREE.Vector3(),columns=new Map();
      path=(u,v)=>{
        if(!columns.has(u)){
          const o=crv(d.O,u),i=crv(d.I,u),m=crv(d.M,u),moved=crv(O2,u);
          const originRotation=new THREE.Quaternion().slerp(clavicleRotation,.6);
          originSpread.set(...o.map((x,k)=>x-O0[k])).applyQuaternion(originRotation);
          columns.set(u,{o,i,m,moved,originRotation,originOffset:originSpread.toArray()});
        }
        const {o,i,m,moved,originRotation,originOffset}=columns.get(u);
        const a=2*(v-.5)*(v-1),b=-4*v*(v-1),c=2*v*(v-.5);
        spread.set(...o.map((x,k)=>a*(x-O0[k])+b*(m[k]-M0[k])+c*(i[k]-I0[k])));
        rotation.copy(originRotation).slerp(loftRotation,v);spread.applyQuaternion(rotation);
        return [spread.x,spread.y,spread.z].map((x,k)=>x+a*Oc[k]+b*Mc[k]+c*Ic[k]+(1-v)*(moved[k]-Oc[k]-originOffset[k]));
      };
    }
    if(drape){
      /* dy.drape=[a,b]（抬起角，度）：a 以下完全使用绷紧路径；超过水平后止点嵴与起点边反向，
         直纹扇面会自相交叉，故在 a–b 之间过渡到旋转放样路径（及其随抬高变薄的壳厚）。
         过渡只取决于姿态，同一母曲面切出的各肌头因此始终相接。 */
      // Extension keeps the taut path: the proximal biceps now wraps on its
      // own, so the chest no longer needs to cover an underlying penetration.
      const [from,to]=dy.drape,other=path,w=other?sm((swing-from)/(to-from)):0;
      if(w<1)path=(u,v)=>{
        const p=drape(u,v);if(w<=0)return p;
        const q=other(u,v);return p.map((x,k)=>x+(q[k]-x)*w);
      };
      const taper=1+(-.985*sm((swing-60)/115))*w;
      thicknessU=()=>taper;naturalParam=w;
      if(insertionFade)insertionFade=.1+(insertionFade-.1)*(1-w);
    }
    if(ball){
      /* 仅按“起点-止点”连线铺面时，手臂一摆动连线就会穿过关节球。
         这里让每条肌束的肌腹控制点留在它静止时所在的那一侧（随关节转动一半），并保持在球面之外。 */
      const side=d.M||d.O.map((o,i)=>[(o[0]+d.I[i][0])/2,(o[1]+d.I[i][1])/2,(o[2]+d.I[i][2])/2]);
      ball.E=side.map(sideOf);
      M2=(M2||O2.map((o,i)=>[(o[0]+I2[i][0])/2,(o[1]+I2[i][1])/2,(o[2]+I2[i][2])/2])).map((m,i)=>liftOut(m,ball,ball.E[i],ball.r+.002));
      /* 每条肌束整体朝同一侧绕开：取该肌束离球心最近的一点所在的方向（绷紧的带子就是朝这一侧滑出去的），
         穿得越深越偏向解剖上的那一侧，相邻肌束之间连续过渡 */
      ball.V=[];ball.D=[];
      ball.E=ball.E.map((e,i)=>{
        const O=O2[i],Mi=M2[i],I=I2[i];let best=1e9,q=e,vb=.5;
        for(let j=0;j<=24;j++){const v=j/24,x=[0,0,0];
          const curved=path&&path(i/(O2.length-1),v);
          for(let k=0;k<3;k++)x[k]=(curved?curved[k]:2*(v-.5)*(v-1)*O[k]-4*v*(v-1)*Mi[k]+2*v*(v-.5)*I[k])-ball.c[k];
          const l=Math.hypot(x[0],x[1],x[2]);if(l<best){best=l;vb=v;q=l>1e-6?[x[0]/l,x[1]/l,x[2]/l]:e;}}
        // Long sheets may pass almost through the joint centre at full elevation.
        // Keep their anatomical wrapping side instead of flipping to the nearest side.
        const w=clamp(best/(.5*ball.r)),E=dy.stableSide?e:nrm([q[0]*w+e[0]*(1-w),q[1]*w+e[1]*(1-w),q[2]*w+e[2]*(1-w)]);
        /* 该肌束整体弯出的幅度：把最深的一点带回球面，逐点修正就只剩很小的量 */
        const A=Math.max(0,ball.r-best);ball.V.push([vb,0,0]);ball.D.push([E[0]*A,E[1]*A,E[2]*A]);return E;});
    }
    d2={...d,O:O2,I:I2,M:M2,ball,path,thicknessU,insertionFade,naturalParam};a=crv(O2,.5);b=crv(I2,.5);}
  else{
    const n=d.P.length,k=dy.n||1;if(ball)ball.E=[sideOf(crv(d.P,.5))];
    d2={...d,ball,P:d.P.map((p,i)=>{
      if(i>=n-k)return toRef(p);
      if(fromScap){const o=scapNow(p),e=toRef(p),t=i/(n-1);return[o[0]+(e[0]-o[0])*t,o[1]+(e[1]-o[1])*t,o[2]+(e[2]-o[2])*t];}
      return dy.m&&i>0?part(p):p;})};
    a=d2.P[0];b=d2.P[n-1];
    if(dy.jointArc){
      // A short common tendon slides around the anterior/medial hip instead
      // of folding a Catmull-Rom path back on itself during deep flexion.
      const centre=new THREE.Vector3(...ball.c),start=new THREE.Vector3(...a).sub(centre),end=new THREE.Vector3(...b).sub(centre);
      const r0=start.length(),r1=end.length();start.normalize();end.normalize();
      const turn=new THREE.Quaternion().setFromUnitVectors(start,end),rotation=new THREE.Quaternion(),point=new THREE.Vector3();
      d2.frameNormal=new THREE.Vector3().crossVectors(start,end).normalize().toArray();
      d2.path=v=>point.copy(start).applyQuaternion(rotation.identity().slerp(turn,v)).multiplyScalar(r0+(r1-r0)*v).add(centre).toArray();
    }
  }
  if(dy.fixedTendons){fill(build(fixedTendonSheet(d,d2)));return;}
  const kk=clamp(Math.sqrt(P.Lr/(Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2])||P.Lr)),.78,dy.kmax||1.4);
  if(d.t==='s')d2.T=d.T*kk;else{d2.w=d.w*kk;d2.d=d.d*kk;}
  if(loftRotation){
    // Visual shell thickness tapers at high elevation so the offset surface
    // cannot curl over the tightly bent belly. This is not a volume simulation.
    const elevation=Math.acos(clamp(1-2*(loftRotation.x**2+loftRotation.z**2),-1,1))/rad(1);
    d2.T*=1-.95*sm((elevation-60)/115);
  }
  fill(build(d2));
}
/* 肩胛骨、盂唇与锁骨整体刚性运动：rebuild + 单骨段蒙皮的组合是一个仿射变换。
   用同一条计算路径求出该变换，再一次性作用于静止网格与静止法线，
   免去逐顶点重建与每帧重算法线（与逐顶点结果仅差浮点舍入）。 */
function rigidPoint(P,x,y,z,out,i){
  const s=P.s,q=[x*s,y,z],r=P.d.dyn.scap?shoulderState.point(q):clavicleAt(q),pr=P.pairs[0],c=pr.c;
  xf(pr,0,r[0]*s-c.x,r[1]-c.y,r[2]-c.z,out,i);
}
const _affine=new Float64Array(12);
function skinRigid(P){
  if(!P.restPos){
    // Rest pose = b + o in this side's coordinates; its normals are computed once.
    const rest=new Float64Array(3*P.n);for(let j=0;j<rest.length;j++)rest[j]=P.b[j]+P.o[j];
    P.pos.set(rest);updateDeformedNormals(P.geo);
    if(P.seam)smoothMuscleSeam(P.geo,P.seam,P.seamCount);
    P.restPos=rest;P.restNormal=Float32Array.from(P.geo.attributes.normal.array);
  }
  const F=_affine;
  rigidPoint(P,0,0,0,F,0);rigidPoint(P,1,0,0,F,3);rigidPoint(P,0,1,0,F,6);rigidPoint(P,0,0,1,F,9);
  const tx=F[0],ty=F[1],tz=F[2];
  const xx=F[3]-tx,xy=F[4]-ty,xz=F[5]-tz,yx=F[6]-tx,yy=F[7]-ty,yz=F[8]-tz,zx=F[9]-tx,zy=F[10]-ty,zz=F[11]-tz;
  const rest=P.restPos,restNormal=P.restNormal,pos=P.pos,normal=P.geo.attributes.normal.array;
  for(let j=0;j<rest.length;j+=3){
    const x=rest[j],y=rest[j+1],z=rest[j+2];
    pos[j]=tx+xx*x+yx*y+zx*z;pos[j+1]=ty+xy*x+yy*y+zy*z;pos[j+2]=tz+xz*x+yz*y+zz*z;
    const a=restNormal[j],b=restNormal[j+1],c=restNormal[j+2];
    normal[j]=xx*a+yx*b+zx*c;normal[j+1]=xy*a+yy*b+zy*c;normal[j+2]=xz*a+yz*b+zz*c;
  }
  P.geo.attributes.position.needsUpdate=true;P.geo.attributes.normal.needsUpdate=true;
}
function skinAll({visibleOnly=false}={}){
  body.updateMatrixWorld(true);
  skinVersion++;
  for(const k in seg){
    SM[k]=seg[k].matrixWorld;
    if(!previousMatrices[k]||matrixChanged(SM[k],previousMatrices[k])){
      changedAt[k]=skinVersion;
      (previousMatrices[k]??=new THREE.Matrix4()).copy(SM[k]);
      (inverseMatrices[k]??=new THREE.Matrix4()).copy(SM[k]).invert();
      seg[k].getWorldQuaternion(SQ[k]??=new THREE.Quaternion());
    }
  }
  // One rigid frame per vertebra (never per-vertex stretch). The same torso
  // blend as the muscles keeps the new bones registered to existing actions.
  if(['root','lumbar','thorax'].some(k=>changedAt[k]===skinVersion))axial.update(center=>{
    const [A,B,w]=torsoW(center[1]),c=piv[depth[B]>=depth[A]?B:A];
    const a=c.clone().sub(piv[A]).applyMatrix4(SM[A]);
    const b=c.clone().sub(piv[B]).applyMatrix4(SM[B]);
    const qa=SQ[A],qb=SQ[B],sign=qa.dot(qb)<0?-1:1;
    const rotation=new THREE.Quaternion(qa.x*(1-w)+qb.x*w*sign,qa.y*(1-w)+qb.y*w*sign,qa.z*(1-w)+qb.z*w*sign,qa.w*(1-w)+qb.w*w*sign).normalize();
    const translation=a.lerp(b,w).sub(c.clone().applyQuaternion(rotation));
    return new THREE.Matrix4().compose(translation,rotation,new THREE.Vector3(1,1,1));
  });
  for(const P of parts){
    if(visibleOnly&&!P.mesh.visible)continue;
    const rebuilt=P.d.dyn&&shapeChanged(P);
    if(!rebuilt&&!P.pairs.some(pr=>changedAt[pr.A]>P.lastSkin||changedAt[pr.B]>P.lastSkin))continue;
    if(rebuilt&&!P.rigid){if(canMirrorShape(P))mirrorShape(P);else rebuild(P);}
    for(const pr of P.pairs){
      const a=SQ[pr.A],b=SQ[pr.B],sg=(a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w)<0?-1:1,q=pr.q,t=pr.t;
      q[0]=a.x;q[1]=a.y;q[2]=a.z;q[3]=a.w;q[4]=b.x*sg;q[5]=b.y*sg;q[6]=b.z*sg;q[7]=b.w*sg;
      _v.copy(pr.c).sub(piv[pr.A]).applyMatrix4(SM[pr.A]);t[0]=_v.x;t[1]=_v.y;t[2]=_v.z;
      _v.copy(pr.c).sub(piv[pr.B]).applyMatrix4(SM[pr.B]);t[3]=_v.x;t[4]=_v.y;t[5]=_v.z;
    }
    if(P.rigid){skinRigid(P);P.lastSkin=skinVersion;continue;}
    let k=1;
    if(P.L0>.02){
      for(let e=0;e<2;e++){const E=P.ends[e],pr=P.pairs[E.pr],c=pr.c;xf(pr,E.w,E.p[0]-c.x,E.p[1]-c.y,E.p[2]-c.z,_e,3*e);}
      k=clamp(Math.sqrt(P.L0/(Math.hypot(_e[0]-_e[3],_e[1]-_e[4],_e[2]-_e[5])||P.L0)),.8,P.d.kmax||1.38);
    }
    const b=P.b,o=P.o,pos=P.pos,prs=P.pairs,pi=P.pr,w=P.w;
    for(let i=0,j=0;i<P.n;i++,j+=3){const pr=prs[pi[i]],c=pr.c;xf(pr,w[i],b[j]-c.x+k*o[j],b[j+1]-c.y+k*o[j+1],b[j+2]-c.z+k*o[j+2],pos,j);}
    if(P.m?.id==='supra'){
      const side=P.s>0?'L':'R';
      guideSupraspinatus(P,SQ['girdle'+side],shoulderState,seg['uarm'+side].rotation.y);
    }
    P.geo.attributes.position.needsUpdate=true;updateDeformedNormals(P.geo);
    if(P.seam)smoothMuscleSeam(P.geo,P.seam,P.seamCount);
    P.lastSkin=skinVersion;
  }
}

/* ---------- 蒙皮的底层：躯干、锁骨与膝韧带 ---------- */
makePart({t:'torso',name:'abdominal-underlayer',y0:.825,y1:1.30,interiorCover:true,mid:true,stops:[[0,'T'],[1,'T']]},baseMat);
makePart({t:'torso',name:'thoracic-underlayer',y0:1.30,y1:1.662,mid:true,stops:[[0,'T'],[1,'T']]},baseMat);
makePart({t:'clavicle',name:'clavicle',bone:true,geometry:buildClavicle(),dyn:{ref:'thorax',clavicle:true}},boneMat);
makePart({t:'manubrium',name:'manubrium',bone:true,mid:true,geometry:buildManubrium(),seg:'thorax'},boneMat);
const ligamentMat=new THREE.MeshStandardMaterial({color:0xe0cda9,roughness:.75,side:THREE.DoubleSide});
for(const [name,origin,insertion,from,w,d] of [
  ['patellar-ligament',PATELLAR_APEX,TUBEROSITY,'patella',.011,.0025],
  ['anterior-cruciate',[.103,.507,-.013],[.093,.471,.011],'hip',.0035,.0025],
  ['posterior-cruciate',[.086,.506,.007],[.096,.467,-.023],'hip',.004,.003],
  ['tibial-collateral',[.058,.508,.001],[.075,.418,.001],'hip',.006,.002],
  ['fibular-collateral',[.132,.507,-.002],FIBULAR_HEAD,'hip',.003,.0025],
])makePart({t:'t',name,bone:true,P:[origin,insertion],w,d,tau:1,ax:[.095,0],
  pathStops:[[0,from],[1,'knee']],dyn:{ref:'root'}},ligamentMat);
// Rigid scapula and fibrocartilaginous glenoid rim share exactly the same frame.
const SCAP={ref:'thorax',scap:true};
makePart({name:'scapula',bone:true,geometry:buildScapula(),dyn:SCAP},boneMat);
const labrumMat=new THREE.MeshStandardMaterial({color:0x8fb7ae,roughness:.72,side:THREE.DoubleSide});
makePart({name:'glenoid-labrum',bone:true,geometry:buildGlenoidLabrum(),dyn:SCAP},labrumMat);

/* ---------- 各肌肉的形状（左侧，自动镜像到右侧） ---------- */
const sh=(O,I,T,o)=>({t:'s',O,I,T,...o}), tu=(P,w,d,o)=>({t:'t',P,w,d,...o,...(o?.pathStops?{dyn:{ref:'root',ins:'hip'}}:{})});
const TH_ARM=[[0,'thorax'],[.7,'thorax'],[1,'uarm']],DELT=[[0,'girdle'],[.2,'girdle'],[.75,'uarm'],[1,'uarm']],TT=[[0,'T'],[1,'T']];
const HEAD=.043,ARMD={ref:'thorax',ins:'uarm'},ARMB={...ARMD,ball:HEAD},CUFF={...ARMB,org:'scap'},ONSCAP={ref:'thorax',ins:'scap'},ARM={ax:[.2,0]},LEG={ax:[.095,0]};
const QUAD={...LEG,pathExtensorWrap:{joint:'knee',parent:'hip',r:.040,femoralWrap:true},pathStops:[[0,'hip'],[.75,'hip'],[1,'patella']]};
// Triceps tendon wraps the posterior distal humerus/trochlea (bone radius ≤ 15 mm plus tendon thickness).
const TRI={...ARM,nv:24,pathExtensorWrap:{joint:'elbow',parent:'uarm',r:.022}};
const SHAPES={
 /* 胸大肌（锁骨部、胸肋部）：独立水密圆润封闭实心放样肌腹，浅深双层止点附于肱骨大结节嵴，锁骨胸肌沟自然相接 */
 pec_clav:[{t:'loft',name:'pectoralis-clavicular',dyn:{ref:'thorax',ins:'uarm',loft:'pec_clav'}}],
 pec_stern:[{t:'loft',name:'pectoralis-sternocostal',dyn:{ref:'thorax',ins:'uarm',loft:'pec_stern'}}],
 pec_minor:[sh([S(34,1.375,.002),S(38,1.335,.002),S(43,1.295,.002)],[[.163,1.458,.034],[.166,1.455,.036],[.169,1.452,.036]],.013,{stops:[[0,'thorax'],[.6,'thorax'],[1,'girdle']],t1:.15})],
 // Exposed inferior digitations on the rib cage. Their posterior continuation
 // beneath latissimus/scapula and the superior slips are not resolved here.
 serratus:[0,1,2,3].map(i=>{const y=1.337-i*.036,th=39+i*5;
   return sh([S(th+10,y+.012,.002),S(th,y,.002),S(th+10,y-.012,.002)],
     [S(105,y+.052),S(105,y+.040),S(105,y+.028)],.009,
     {seg:'thorax',nu:8,nv:20,t0:.005,t1:.02});}),
 /* 三角肌（前、中、后三束）：独立水密圆润封闭实心放样肌腹，贴合锁骨外侧、肩峰与肩胛冈并汇于肱骨三角肌粗隆 */
 delt_ant:[{t:'loft',name:'deltoid-anterior',dyn:{ref:'thorax',ins:'uarm',loft:'delt_ant'}}],
 delt_mid:[{t:'loft',name:'deltoid-middle',dyn:{ref:'thorax',ins:'uarm',loft:'delt_mid'}}],
 delt_post:[{t:'loft',name:'deltoid-posterior',dyn:{ref:'thorax',ins:'uarm',loft:'delt_post'}}],
 trap:[sh([[.012,1.654,-.076],[.012,1.555,-.056],[.012,1.515,-.066]],[clavicleAttachment(.67,0,-.006),clavicleAttachment(.88,0,-.010),[.201,1.472,-.024]],.022,{M:[[.042,1.574,-.045],[.075,1.53,-.04],[.095,1.505,-.06]],dyn:{...ONSCAP,clavInsertions:2}}),
   sh([S(178,1.505),S(178,1.46),S(178,1.415)],[[.201,1.472,-.024],scapularPoint(-.028,.015,-.028),scapularPoint(-.100,.009,-.008)],.018,{t0:.1,dyn:ONSCAP}),
   sh([S(178,1.41),S(178,1.31),S(178,1.225)],[scapularPoint(-.100,.009,-.008),scapularPoint(-.112,.008,-.006),scapularPoint(-.119,.004,-.004)],.014,{dyn:ONSCAP,t0:.12})],
 /* 菱形肌：小菱形肌（C7–T1 → 肩胛冈根部）与大菱形肌（T2–T5 → 内侧缘至下角），纤维斜向外下，止点随肩胛骨滑动 */
 rhomboid:[sh([S(178,1.522,.012),S(178,1.502,.012)],[scapularPoint(-.116,.025,-.003),scapularPoint(-.120,.010,-.003)],.009,{dyn:ONSCAP,nu:4,nv:10,t0:.1,t1:.06,eu:[0,.7]}),
   sh([S(178,1.497,.012),S(178,1.452,.012),S(178,1.405,.012)],[scapularPoint(-.119,.004,-.003),scapularPoint(-.113,-.055,-.003),scapularPoint(-.085,-.122,-.003)],.011,{dyn:ONSCAP,nu:8,nv:10,t0:.1,t1:.06,eu:[.7,0]})],
 levator:[tu([S(118,1.59,.003),S(142,1.535,.006),scapularPoint(-.115,.036,-.003)],.011,.008,{dyn:ONSCAP,tau:.5,t0:.05,t1:.12})],
 /* 肩袖：起于肩胛骨（随肩胛骨滑动），肌腱包绕肱骨头，止于大、小结节 */
 supra:[cuffSheet('supra')],
 subscap:[cuffSheet('subscap')],
 // Translate the belly guide with the endpoint midpoint and let its offset
 // follow a small part of humeral swing so the sheet clears the head in flexion.
 lat:[sh([S(177,1.3),S(177,1.17),S(174,1.04),S(152,.995),S(122,1)],[[.176,1.365,.012],[.177,1.355,.014],[.178,1.345,.016],[.179,1.335,.018],[.18,1.325,.02]],.024,
   {M:[S(128,1.335,.006),S(122,1.275,.01),S(116,1.21,.01),S(116,1.15,.008),S(114,1.09,.006)],dyn:{ref:'thorax',ins:'uarm',st:TT,ball:HEAD+.003,stableSide:true,md:true,m:.15,fixedTendons:true},nu:14,nv:36,t0:.22,t1:.1})],
 teres:[tu([scapularPoint(-.080,-.119,-.004),[.165,1.358,-.044],[.184,1.37,.008]],.027,.021,{dyn:CUFF,t0:.05,t1:.2,ax:[.1,0]})],
 infra:[cuffSheet('infra')],
 teres_minor:[tu([scapularPoint(-.040,-.073,-.004),[.165,1.402,-.056],[.21,1.428,-.036]],.015,.012,{dyn:CUFF,ax:[.1,0],t1:.22})],
 /* 竖脊肌三柱：棘肌（贴棘突）、最长肌（中间、最粗）、髂肋肌（外侧，向上逐节止于肋角） */
 erector:[tu([S(176,1.1,.003),S(176,1.24,.006),S(176,1.38,.006),S(176,1.475,.002)],.011,.009,{stops:TT,t0:.1,t1:.1,tau:.4,nv:22}),
   tu([S(173,.975,.004),S(171,1.08,.01),S(170,1.21,.01),S(169,1.35,.007),S(170,1.47,.003),S(166,1.545,.002)],.021,.016,{stops:TT,t0:.08,t1:.14,tau:.4,g:.7,nv:32}),
   tu([S(167,.985,.004),S(164,1.07,.009),S(162,1.19,.008),S(161,1.31,.005),S(162,1.435,.002)],.017,.012,{stops:TT,t0:.08,t1:.12,tau:.4,g:.75,nv:28})],
 biceps:[tu([[.185,1.455,.03],[.2,1.36,.04],[.2,1.25,.046],[.2,1.15,.03],ARM_INSERTIONS.biceps],.035,.031,{...ARM,nv:28,t0:.18,t1:.25,pathFlexorBow:.012,pathShoulderWrap:true,pathStops:[[0,'girdle'],[.25,'uarm'],[.75,'uarm'],[1,'elbow']]})],
 coraco:[tu([[.17,1.455,.03],[.18,1.38,.018],[.186,1.3,.01]],.017,.014,{...ARM,stops:[[0,'girdle'],[.3,'uarm'],[1,'uarm']]})],
 brachialis:[tu([[.210,1.27,.014],[.208,1.2,.022],[.206,1.12,.024],ARM_INSERTIONS.brachialis],.03,.02,{...ARM,nv:28,t1:.28,pathFlexorBow:.004,pathStops:[[0,'uarm'],[2/3,'uarm'],[1,'elbow']]})],
 triceps:[tu([[.172,1.4,-.03],[.18,1.32,-.045],[.19,1.24,-.045],[.2,1.16,-.034],ARM_INSERTIONS.triceps],.033,.029,{...TRI,t1:.28,pathExtensorWrap:{...TRI.pathExtensorWrap,ball:{origin:'girdle',R:.046,soft:.006}},pathStops:[[0,'girdle'],[.25,'uarm'],[.75,'uarm'],[1,'elbow']]}),
   tu([[.222,1.38,-.022],[.233,1.3,-.03],[.223,1.22,-.036],[.203,1.16,-.034],ARM_INSERTIONS.triceps],.027,.025,{...TRI,t1:.3,pathStops:[[0,'uarm'],[.75,'uarm'],[1,'elbow']]}),
   tu([[.185,1.24,-.02],[.18,1.18,-.03],ARM_INSERTIONS.triceps],.02,.016,{...TRI,pathStops:[[0,'uarm'],[.5,'uarm'],[1,'elbow']]})],
 brachiorad:[tu([[.226,1.2,0],[.233,1.13,.018],[.223,.97,.018],[.22,.885,.012]],.021,.019,
   {...ARM,name:'brachioradialis',nv:28,t1:.4,pathFlexorBow:.012,pathProximalFlexor:true,pathStops:[[0,'uarm'],[1/3,'elbow'],[1,'elbow']]})],
 fflex:[tu([[.172,1.14,0],[.174,1.07,.02],[.185,.98,.022],[.195,.885,.016]],.036,.024,{...ARM,t1:.4,stops:[[0,'uarm'],[.12,'elbow'],[1,'elbow']]}),
   tu([[.172,1.14,-.004],[.167,1.06,-.006],[.176,.97,-.004],[.184,.885,0]],.02,.018,{...ARM,t1:.4,stops:[[0,'uarm'],[.12,'elbow'],[1,'elbow']]})],
 fext:[tu([[.228,1.14,-.006],[.233,1.07,-.016],[.223,.98,-.02],[.208,.885,-.016]],.03,.02,{...ARM,t1:.4,stops:[[0,'uarm'],[.12,'elbow'],[1,'elbow']]}),
   tu([[.226,1.135,-.012],[.212,1.06,-.03],[.2,.97,-.026],[.19,.885,-.018]],.02,.016,{...ARM,t1:.4,stops:[[0,'uarm'],[.12,'elbow'],[1,'elbow']]})],
 ...(()=>{
   // Metre-scale landmarks for this generic torso, not patient measurements.
   const pubis=.900,umbilicus=1.105,costal=1.305;
   const anterior=(x,y,h=.003)=>{const [a,b]=tprof(y);return[x,y,b*Math.pow(Math.max(0,1-Math.pow(x/a,TN)),1/TN)+h];};
   // A broad strap with a rounded semilunar border, narrowing only near pubis.
   const borders=v=>crv([[.003,.028,0],[.004,.053,0],[.007,.068,0],[.008,.073,0],[.007,.070,0]],v);
   const rectusPath=(u,v)=>{const [med,lat]=borders(v),y=pubis+(costal-pubis)*v-.012*u*Math.pow(v,6);
     return anterior(med+(lat-med)*u,y);};
   const rectus=sh([rectusPath(0,0),rectusPath(1,0)],[rectusPath(0,1),rectusPath(1,1)],.015,
     {path:rectusPath,wrap:false,stops:TT,nu:14,nv:64,t0:.055,t1:.025,
       mod:(u,v)=>{
         const y=pubis+(costal-pubis)*v;
         // Three shallow, gently oblique anterior inscriptions. The underlying
         // belly stays continuous, including the longer infraumbilical segment.
         let t=0;
         for(const [j,level] of [umbilicus,1.183,1.263].entries()){
           const curve=.004*Math.sin(Math.PI*u)+.004*(u-.5)*(j===1?-1:1);
           const d=Math.abs(y-level-curve)/.008;
           t=Math.max(t,1-sm(d));
         }
         const belly=.82+.18*Math.sin(Math.PI*v);
         return {h:belly*(1-.32*t)/(1-.41*t),t:.82*t,posteriorH:belly};
       }});
   // Rib border is scalloped between serratus digitations. Fibres descend
   // medially; posterior fibres descend more vertically to the iliac crest.
   const O=[S(39,1.337,.002),S(44,1.313,.002),S(49,1.301,.002),S(54,1.277,.002),
     S(59,1.265,.002),S(64,1.241,.002),S(69,1.229,.002),S(80,1.215,.002),S(95,1.19,.002),S(110,1.165,.002)];
   const I=[S(26,1.268),S(28,1.239),S(30,1.21),S(32,1.181),S(34,1.152),S(36,1.123),S(39,1.094),S(48,1.065),S(72,1.033),S(105,1.002)];
   const oblique=sh(O,I,.012,{stops:TT,nu:36,nv:24,t0:.005,t1:.24});
   // Exposed lateral aponeurosis. The anterior rectus sheath is shown opened
   // over rectus, so its muscle belly remains visible in this dissection view.
   const apronPath=(u,v)=>{
     const outer=crv(I,v),innerY=outer[1]-.102*sm((1.12-outer[1])/.118);
     const rv=clamp((innerY-pubis)/(costal-pubis)),innerX=borders(rv)[1]+.0015;
     return anterior(innerX+(outer[0]-innerX)*u,innerY+(outer[1]-innerY)*u,.0015);
   };
   const apron=sh([apronPath(0,0),apronPath(1,0)],[apronPath(0,1),apronPath(1,1)],.001,
     {path:apronPath,wrap:false,stops:TT,nu:12,nv:36,t0:.01,t1:.01,mod:()=>({h:1,t:1})});
   return {rectus:[rectus],oblique:[oblique,apron]};
 })(),
 int_oblique:[sh([S(100,1,.001),S(70,.99,.001),S(45,.985,.001)],[S(95,1.16,.001),S(60,1.19,.001),S(24,1.12,.001)],.011,{stops:TT,t1:.2})],
 scm:[tu([[.017,1.484,.068],[.033,1.515,.047],[.047,1.55,.030],[.052,1.592,.003],MASTOID_TIP],.009,.006,{seg:'thorax',tau:.4}),
   sh([clavicleAttachment(.20,.006),clavicleAttachment(.11,.006)],[[.047,1.549,.029],[.044,1.54,.036]],.004,
     {M:[[.051,1.51,.05],[.043,1.512,.048]],dyn:{ref:'thorax',ins:'thorax',clavOrigins:2},t0:.2,t1:.1})],
 // Deep iliopsoas: lumbar fusiform belly and iliac fan converge on the
 // posteromedial proximal femur. Do not project these internal muscles onto S.
 iliopsoas:[
   tu([[.033,1.25,-.025],[.039,1.16,-.018],[.053,1.07,.005],[.073,.985,.045],[.084,.94,.071]],.024,.021,
     {name:'psoas-major',...LEG,nv:28,tau:.25,t0:.07,t1:.16,stops:TT}),
   sh([iliacPoint(1.04,-.025,-.007),iliacPoint(1.065,-.006,-.007),iliacPoint(1.04,.025,-.007),iliacPoint(1.005,.04,-.007)],
     [[.078,.942,.070],[.082,.941,.071],[.086,.940,.072],[.090,.939,.072]],.010,
     {name:'iliacus',wrap:false,seg:'root',nu:14,nv:24,t0:.04,t1:.20,depthDirection:[0,0,1]}),
   tu([[.084,.94,.071],FEMUR_LANDMARKS.lesserTrochanter],.005,.004,
     {name:'iliopsoas-tendon',...LEG,nv:24,tau:1,tendon:true,dyn:{ref:'root',ins:'hip',n:1,ball:.064,jointArc:true}})],
 // Broad superficial oblique sheet. Upper fibres reach the posterior IT band;
 // the deeper inferior part ends on the posterolateral femoral tuberosity.
 glute_max:[sh([iliacPoint(1.054,-.055,.007),[.050,1.006,-.050],[.020,.951,-.061],[.008,.895,-.055]],
   [[.193,.87,.006],[.185,.835,-.008],[.151,.800,-.027],[.126,.782,-.038]],.034,
   {name:'gluteus-maximus',M:[[.156,.975,-.095],[.145,.931,-.127],[.115,.888,-.132],[.072,.847,-.115]],
     wrap:false,depthDirection:[.18,0,-1],dyn:{ref:'root',ins:'hip',md:true,m:.35,ball:.065,stableSide:true},nu:18,nv:22,ax:[.055,0],t0:.04,t1:.30,
     mod:(u,v)=>({h:.005+.995*(1-sm((v-.4)/.3)),t:0})})],
 // Fan from the outer iliac wing to the lateral/superior greater trochanter;
 // posterior fibres lie beneath maximus while the superior crescent stays exposed.
 glute_med:[sh([iliacPoint(1.045,-.050,.007),iliacPoint(1.073,-.018,.007),iliacPoint(1.065,.025,.007),iliacPoint(1.010,.060,.007)],
   [[.145,.928,-.025],[.153,.923,-.012],[.155,.916,.004],[.149,.908,.020]],.019,
   {name:'gluteus-medius',M:[S(129,.984,.010),S(110,.995,.012),S(90,.987,.012),S(72,.972,.008)],
     wrap:false,dyn:{ref:'root',ins:'hip',md:true,m:.3,ball:.065,stableSide:true},nu:16,nv:20,t0:.035,t1:.20,ax:[.095,0]})],
 tfl:tensorFasciaeLatae(crv),
 // Four distinct quadriceps heads converge above/on the patella. The vasti
 // originate on the femur; only rectus has a pelvic origin. Do not pull their
 // patellar attachments onto the tibia when the knee flexes.
 rf:[tu([PELVIC_LANDMARKS.aiis,[.105,.85,.094],[.099,.73,.100],[.096,.61,.084],[.095,.536,.040]],.032,.024,
   {...QUAD,name:'rectus-femoris',nv:26,t0:.13,t1:.22,tau:.25,pathStops:[[0,'root'],[.25,'hip'],[.75,'hip'],[1,'patella']]})],
 vl:[tu([[.15,.905,.002],[.163,.82,.028],[.159,.70,.039],[.140,.60,.048],[.111,.531,.040]],.050,.038,
   {...QUAD,name:'vastus-lateralis',nv:26,t0:.05,t1:.17,tau:.12})],
 vm:[tu([[.074,.875,.020],[.055,.78,.033],[.044,.67,.049],[.052,.59,.063],[.079,.529,.041]],.039,.032,
   {...QUAD,name:'vastus-medialis',nv:26,g:1.65,t0:.06,t1:.09})],
 vi:[tu([[.105,.872,.041],[.102,.78,.054],[.098,.67,.058],[.096,.59,.055],[.095,.5365,.034]],.047,.027,
   {...QUAD,name:'vastus-intermedius',nv:26,t0:.04,t1:.19})],
 sartorius:[tu([PELVIC_LANDMARKS.asis,[.1,.88,.096],[.052,.75,.092],[.022,.62,.05],[.036,.52,.002],[.066,.455,.025]],.017,.011,{...LEG,tau:.55,nv:24,stops:[[0,'root'],[.12,'hip'],[.85,'hip'],[1,'knee']]})],
 // Adductors are layered fans ending along the femur, not parallel cords
 // all running to the knee. Gracilis alone continues to the pes anserinus.
 add:[
   sh([[.020,.908,.044],[.023,.901,.046],[.027,.893,.043]],
     [[.068,.775,-.032],[.064,.717,-.034],[.062,.655,-.030]],.018,
     {name:'adductor-longus',wrap:false,oriented:true,nu:16,nv:22,
       mod:()=>({h:1,t:0,posteriorH:.1}),
       M:[[.037,.846,.049],[.028,.805,.036],[.027,.759,.018]],dyn:{ref:'root',ins:'hip',md:true,m:.35},t0:.12,t1:.15}),
   sh([[.025,.900,.025],[.028,.885,.017],[.031,.870,.008]],
     [[.073,.845,-.025],[.069,.808,-.030],[.067,.765,-.034]],.011,
     {name:'adductor-brevis',wrap:false,oriented:true,nu:12,nv:18,dyn:{ref:'root',ins:'hip'},t0:.08,t1:.12,mod:()=>({h:1,t:0,posteriorH:.1})}),
   sh([[.028,.905,.015],[.030,.895,.003],[.032,.884,-.010],[.034,.873,-.022]],
     [[.080,.845,-.043],[.073,.748,-.043],[.066,.650,-.033],[.060,.575,-.022]],.026,
     {name:'adductor-magnus',wrap:false,oriented:true,nu:18,nv:24,
       mod:()=>({h:1,t:0,posteriorH:.1}),
       dyn:{ref:'root',ins:'hip',sphericalFan:true},t0:.05,t1:.18}),
   tu([[.063,.880,-.060],[.047,.80,-.048],[.038,.69,-.043],[.047,.59,-.030],[.057,.535,-.016]],.026,.021,
     {...LEG,name:'adductor-magnus-hamstring',nv:26,t0:.10,t1:.24,pathStops:[[0,'root'],[.25,'hip'],[1,'hip']]}),
   sh([[.026,.918,.043],[.043,.918,.043],[.060,.918,.043]],
     [[.076,.811,-.030],[.075,.832,-.025],[.074,.853,-.018]],.010,
     {name:'pectineus',wrap:false,oriented:true,nu:10,nv:16,dyn:{ref:'root',ins:'hip'},t0:.06,t1:.12,mod:()=>({h:1,t:0,posteriorH:.1})}),
   tu([[.017,.889,.025],[.018,.79,.015],[.022,.66,.005],[.035,.55,-.012],[.051,.485,-.005],[.064,.454,.023]],.012,.010,
     {...LEG,name:'gracilis',nv:28,tau:.25,t1:.35,pathStops:[[0,'root'],[.18,'hip'],[.78,'hip'],[1,'knee']]})],
 // Long biceps and semitendinosus share an ischial region under maximus;
 // short biceps starts on the femur. Preserve separate lateral/medial tendons.
 bf:[
   tu([[.064,.881,-.064],[.101,.80,-.077],[.123,.70,-.078],[.137,.59,-.060],FIBULAR_HEAD],.031,.029,
     {...LEG,name:'biceps-femoris-long',nv:28,t0:.12,t1:.28,pathHipWrap:true,pathStops:[[0,'root'],[.25,'hip'],[.82,'hip'],[1,'knee']]}),
   tu([[.127,.76,-.035],[.141,.695,-.043],[.146,.61,-.044],[.146,.545,-.045],FIBULAR_HEAD],.023,.018,
     {...LEG,name:'biceps-femoris-short',nv:26,t0:.07,t1:.35,tau:.16,pathStops:[[0,'hip'],[.75,'hip'],[1,'knee']]})],
 semi:[
   tu([[.061,.881,-.065],[.070,.80,-.087],[.066,.695,-.090],[.047,.59,-.063],[.041,.52,-.036],[.064,.450,.020]],.025,.024,
     {...LEG,name:'semitendinosus',nv:30,t0:.10,t1:.40,tau:.16,pathHipWrap:true,pathStops:[[0,'root'],[.24,'hip'],[.8,'hip'],[1,'knee']]}),
   tu([[.072,.889,-.059],[.058,.80,-.052],[.045,.68,-.057],[.050,.58,-.052],[.070,.460,-.030]],.033,.023,
     {...LEG,name:'semimembranosus',nv:28,g:1.4,t0:.23,t1:.16,pathHipWrap:true,pathStops:[[0,'root'],[.25,'hip'],[.84,'hip'],[1,'knee']]})],
 // Superficial gastrocnemius heads converge with the deeper soleus aponeurosis.
 // Render their common Achilles once (owned by soleus for picking/deep view).
 gastro:[
   tu([[.075,.515,-.023],[.064,.425,-.080],[.069,.35,-.080],[.085,.27,-.066],[.095,.16,-.052]],.035,.027,
     {...LEG,name:'gastrocnemius-medial',nv:28,t0:.14,t1:.28,tau:.12,pathGastrocnemius:true,pathStops:[[0,'hip'],[.25,'knee'],[1,'knee']]}),
   tu([[.118,.515,-.022],[.126,.425,-.075],[.125,.375,-.075],[.108,.30,-.063],[.095,.16,-.052]],.029,.024,
     {...LEG,name:'gastrocnemius-lateral',nv:28,t0:.14,t1:.30,tau:.12,pathGastrocnemius:true,pathStops:[[0,'hip'],[.25,'knee'],[1,'knee']]})],
 soleus:[
   tu([[.105,.454,-.028],[.099,.385,-.047],[.095,.28,-.052],[.095,.205,-.053],[.095,.16,-.052]],.052,.020,
     {...LEG,name:'soleus-belly',nv:28,t0:.06,t1:.13,stops:[[0,'knee']]}),
   tu([[.095,.16,-.052],[.095,.13,-.059],[.095,.08,-.067],[.095,.04,-.074]],.008,.005,
     {...LEG,name:'achilles-common',nv:24,tau:1,tendon:true,pathStops:[[0,'knee'],[1/3,'knee'],[1,'ankle']]})],
 tib:[
   tu([[.121,.462,.027],[.122,.40,.036],[.118,.31,.043],[.113,.23,.04]],.022,.020,
     {...LEG,name:'tibialis-anterior-belly',nv:26,t0:.08,t1:.22,stops:[[0,'knee']]}),
   tu([[.113,.23,.04],[.108,.15,.04],[.095,.10,.046],[.078,.065,.055],[.057,.035,.09]],.003,.0025,
     {...LEG,name:'tibialis-anterior-tendon',nv:26,tau:1,tendon:true,pathStops:[[0,'knee'],[.5,'knee'],[.75,'ankle'],[1,'ankle']]})],
 peroneus:[
   tu([[.140,.454,-.006],[.146,.405,-.008],[.143,.32,-.014],[.139,.235,-.019]],.019,.015,
     {...LEG,name:'fibularis-longus-belly',nv:26,t0:.06,t1:.22,stops:[[0,'knee']]}),
   // Longus passes behind the lateral malleolus, then under the cuboid to the medial forefoot.
   tu([[.139,.235,-.019],[.139,.15,-.026],[.134,.085,-.028],[.14,.05,-.012],[.138,.025,.045],[.11,.006,.066],[.08,.008,.086],[.061,.021,.09]],.003,.0025,
     {...LEG,name:'fibularis-longus-tendon',nv:36,tau:1,tendon:true,pathStops:[[0,'knee'],[2/7,'knee'],[4/7,'ankle'],[1,'ankle']]}),
   tu([[.134,.355,-.005],[.137,.29,.002],[.135,.215,-.004],[.131,.145,-.012]],.014,.010,
     {...LEG,name:'fibularis-brevis-belly',nv:24,t0:.08,t1:.22,stops:[[0,'knee']]}),
   // Brevis is anterior to longus at the malleolus and stays on the lateral foot.
   tu([[.131,.145,-.012],[.132,.102,-.02],[.135,.072,-.021],[.139,.047,.022],[.135,.030,.084]],.003,.0025,
     {...LEG,name:'fibularis-brevis-tendon',nv:26,tau:1,tendon:true,pathStops:[[0,'knee'],[.25,'knee'],[.75,'ankle'],[1,'ankle']]})],
};
const C_NORMAL=[0xb94b43,0xae423c,0xc15349],C_TEND=0xe9dfcf;
MUSCLES.forEach((m,idx)=>{
  m.mat=new THREE.MeshPhysicalMaterial({
    vertexColors:true,...muscleSurface,normalScale:new THREE.Vector2(.48,.32),
    roughness:.62,metalness:0,ior:1.38,
    // Without explicit tangents, anisotropic highlights sparkle at thin mesh
    // silhouettes. The shared color/normal maps retain the directional fibres.
    anisotropy:0,
    clearcoat:.12,clearcoatRoughness:.48,
    side:shoulderLoftSet.has(m.id)?THREE.FrontSide:THREE.DoubleSide,
  });
  m.base=C_NORMAL[idx%3];m.meshes=[];m.parts=[];
  (SHAPES[m.id]||[]).forEach(d=>makePart(d,m.mat,m));
  if(!m.parts.length)console.warn('no shape',m.id);
});
const _c1=new THREE.Color(),_c2=new THREE.Color();
function paint(P,hex,tendHex){
  _c1.setHex(hex);_c2.setHex(tendHex);
  const c=P.col,t=P.tend;
  for(let i=0,j=0;i<P.n;i++,j+=3){
    const k=sm(t[i])*.96,shade=P.shade[i]*(1-k)+k;
    c[j]=(_c1.r+(_c2.r-_c1.r)*k)*shade;
    c[j+1]=(_c1.g+(_c2.g-_c1.g)*k)*shade;
    c[j+2]=(_c1.b+(_c2.b-_c1.b)*k)*shade;
  }
  P.geo.attributes.color.needsUpdate=true;
}
function setCol(m,hex,tendHex){
  m.colors=[hex,tendHex];
  for(const P of m.parts)paint(P,hex,tendHex);
}

/* ---------- 姿态 ---------- */
const Lt=.43,Ls=.42,QI=new THREE.Quaternion();
const _eu=new THREE.Euler(0,0,0,'YZX'),_qh=new THREE.Quaternion(),_qg=new THREE.Quaternion();
function applyPose(p,side){
  const a=rad(p.thighA),b=rad(p.shinB),T=rad(p.tilt);
  let ry=0,rz=0;
  const roll=p.tiptoe>0.001?rad(Math.max(0,p.ankle)):0;
  if(roll){
    const dy=FOREFOOT_SUPPORT[1]-piv.ankleL.y,z=FOREFOOT_SUPPORT[2];
    ry=dy*(1-Math.cos(roll))+z*Math.sin(roll);
    rz=z*(1-Math.cos(roll))-dy*Math.sin(roll);
  }
  seg.root.rotation.x=T;
  const closedGlide=tibialGlide(a+b);
  ry+=closedGlide*Math.sin(b);rz-=closedGlide*Math.cos(b);
  seg.root.position.set(0,.08+Ls*Math.cos(b)+Lt*Math.cos(a)+.05*Math.cos(T)+ry, Ls*Math.sin(b)-Lt*Math.sin(a)+.05*Math.sin(T)+rz);
  seg.lumbar.rotation.x=seg.thorax.rotation.x=rad(p.trunk)*.5;
  shoulderState=shoulderKinematics(p);
  clavicleRotation.copy(shoulderState.clavicleRotation);
  for(const [S,s] of [['L',1],['R',-1]]){
    const sh=seg['shoulder'+S];
    // GH is the residual rotation: requested elevation is never counted twice.
    const q=shoulderState.rotation,g=seg['girdle'+S],centre=shoulderState.point([.13,1.43,0]);
    g.quaternion.set(q.x,s*q.y,s*q.z,q.w);
    g.position.set(s*centre[0],centre[1]-piv.thorax.y,centre[2]);
    _qg.copy(g.quaternion).invert();
    _eu.set(-rad(p.shFlex),-s*rad(p.shHoriz),s*rad(p.shAbd));_qh.setFromEuler(_eu);sh.quaternion.copy(_qg).multiply(_qh);
    seg['uarm'+S].rotation.y=s*rad(p.shRot);
    seg['elbow'+S].rotation.x=-rad(p.elbow);
    const on=(!side||side===S)?1:0;
    const hip=seg['hip'+S];
    hip.rotation.set(...hipRotation(p,s,!!on));
    const knee=seg['knee'+S],flexion=(a+b)+on*rad(p.knee),glide=tibialGlide(flexion);
    knee.rotation.x=flexion;
    knee.position.copy(piv['knee'+S]).sub(piv['hip'+S]);
    knee.position.y-=glide*Math.sin(flexion);knee.position.z+=glide*Math.cos(flexion);
    positionPatella(seg['patella'+S],piv['hip'+S],flexion,s);
    seg['ankle'+S].rotation.x=-b+on*rad(p.ankle);
    const toeAngle=-on*roll;
    for(let i=1;i<=TOE_JOINTS.length;i++)seg['toe'+i+S].rotation.x=toeAngle;
    footSurfaces[S].morphTargetInfluences[0]=Math.sin(toeAngle);
    footSurfaces[S].morphTargetInfluences[1]=1-Math.cos(toeAngle);
  }
}

const interiorCovers=pickables.filter(mesh=>parts.some(p=>p.geo===mesh.geometry&&p.d.interiorCover));
const torsoCovers=parts.filter(p=>p.d.t==='torso').map(p=>p.mesh);
const setDepthMode=(deep,skeleton=false)=>{
  for(const mesh of headParts)mesh.visible=mesh.userData.bone?skeleton:!skeleton;
  for(const mesh of extremityCovers)mesh.visible=!deep&&!skeleton;
  for(const mesh of extremityBones)mesh.visible=deep||skeleton;
  for(const mesh of torsoCovers)mesh.visible=!skeleton;
  for(const mesh of interiorCovers)mesh.visible=!deep&&!skeleton;
};
return { body, seg, piv, parts, pickables, MUSCLES, axial, C_TEND, applyPose, skinAll, setCol, setDepthMode, sphereGeo, baseMat, boneMat };
}
