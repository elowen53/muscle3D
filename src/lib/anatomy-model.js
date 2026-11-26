import * as THREE from 'three';
import { MUSCLES as muscleData } from '../data/anatomy.js';
import { createAnatomySkinning } from './anatomy-skinning.js';
import { S, TN, clamp, crv, rad, sm, tprof } from './anatomy-surfaces.js';
import { buildClavicle, buildManubrium, claviclePoint, CLAVICLE_SC } from './clavicle.js';
import { buildArmBones, CARPALS, ARM_INSERTIONS } from './arm-bones.js';
import { createAxialSkeleton } from './axial-skeleton.js';
import { buildHead, MASTOID_TIP } from './head-neck.js';
import { buildPelvisBones, PELVIS, PELVIC_LANDMARKS, FEMUR_LANDMARKS, iliacPoint, hipRotation } from './pelvis.js';
import { shoulderKinematics } from './shoulder-kinematics.js';
import { createShoulderLoftEngine, shoulderLoftIds } from './shoulder-loft.js';
import { buildScapula, buildGlenoidLabrum, scapularPoint } from './scapula.js';
import { cuffSheet } from './rotator-cuff.js';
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

// All scapular landmarks share one rigid frame, including muscle attachments.
let shoulderState=shoulderKinematics({});

// The clavicle is a rigid strut pivoting at SC, not a stretchable muscle tube.
const clavicleRotation=new THREE.Quaternion(),clavicleOrigin=new THREE.Vector3(...CLAVICLE_SC);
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

const { parts, makePart, skinAll: updateSkinning, setCol } = createAnatomySkinning({
  body, seg, piv, depth, axial, pickables, loftEngine, clavicleRotation, clavicleOrigin,
});
function skinAll(options){
  updateSkinning(shoulderState,options);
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
const TT=[[0,'T'],[1,'T']];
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
     mod:(_,v)=>({h:.005+.995*(1-sm((v-.4)/.3)),t:0})})],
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

/* ---------- 姿态 ---------- */
const Lt=.43,Ls=.42;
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
