import * as THREE from 'three';
import { buildSheet, buildTorso, buildTube, clamp, crs, crv, dot, liftOut, nrm, rad, sheetPoint, sm, surfaceBuffer, wrapPt } from './anatomy-surfaces.js';
import { smoothMuscleSeam, updateDeformedNormals } from './muscle-surface.js';
import { armSwing } from './shoulder-kinematics.js';
import { createWrapFrame } from './shoulder-loft.js';

export function createAnatomySkinning({ body, seg, piv, depth, axial, pickables, loftEngine, scapularEngine, cuffEngine, clavicleRotation, clavicleOrigin }) {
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

  const clavicleVector=new THREE.Vector3(),_loftVec=new THREE.Vector3();
  function clavicleAt(p){
    return clavicleVector.fromArray(p).sub(clavicleOrigin)
      .applyQuaternion(clavicleRotation).add(clavicleOrigin).toArray();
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
      }else if(dy.scapular){
        add('girdle');add('thorax');add('lumbar');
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
    const R=d.geometry||(d.t==='cuff'?cuffEngine.buildTopology(d.dyn.cuff):d.t==='loft'?loftEngine.buildTopology(d.dyn.loft):d.t==='scapular'?scapularEngine.buildTopology(d.dyn.scapular):d.t==='s'?buildSheet(d):d.t==='torso'?buildTorso(d):buildTube(d));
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
  function rebuild(P,shoulderState){
    const d=P.d,dy=d.dyn,s=P.s,sd=x=>(x==='root'||x==='lumbar'||x==='thorax')?x:x+(s>0?'L':'R');
    if(dy.cuff){
      // Convert arm-to-blade pivot coordinates to atlas coordinates for the left-frame solver.
      const arm=sd('uarm'),blade=P.shapeRef;
      _m.makeTranslation(-piv[arm].x,-piv[arm].y,-piv[arm].z).premultiply(P.shapeSources[0].matrix);
      const e=_m.elements;
      e[12]+=piv[blade].x;e[13]+=piv[blade].y;e[14]+=piv[blade].z;
      if(s<0){e[1]*=-1;e[2]*=-1;e[4]*=-1;e[8]*=-1;e[12]*=-1;}
      cuffEngine.updateInto(dy.cuff,_m,P.b);
      if(s<0)for(let j=0;j<P.b.length;j+=3)P.b[j]=-P.b[j];
      return;
    }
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
    if(dy.scapular){
      scapularEngine.updateInto(dy.scapular,shoulderState,skinVersion,P.b,s);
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
    if(dy.fixedTendons&&ball)ball.lateralWrap=sm((swing-145)/25)*sm((-_q.x-.65)/.3);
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
        const M3=d.M.map((_,i)=>{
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
        const widths=d.drapeWidths??=d.M.slice(1).map((_,i)=>gap(d.O,d.I,d.M,i));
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
      if(d.M&&fromScap)M2=d.M.map(m=>{const o=scapNow(m),n=toRef(m),t=dy.mi??.35;return[o[0]+(n[0]-o[0])*t,o[1]+(n[1]-o[1])*t,o[2]+(n[2]-o[2])*t];});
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
  function rigidPoint(P,x,y,z,out,i,shoulderState){
    const s=P.s,q=[x*s,y,z],r=P.d.dyn.scap?shoulderState.point(q):clavicleAt(q),pr=P.pairs[0],c=pr.c;
    xf(pr,0,r[0]*s-c.x,r[1]-c.y,r[2]-c.z,out,i);
  }
  const _affine=new Float64Array(12);
  function skinRigid(P,shoulderState){
    if(!P.restPos){
      // Rest pose = b + o in this side's coordinates; its normals are computed once.
      const rest=new Float64Array(3*P.n);for(let j=0;j<rest.length;j++)rest[j]=P.b[j]+P.o[j];
      P.pos.set(rest);updateDeformedNormals(P.geo);
      if(P.seam)smoothMuscleSeam(P.geo,P.seam,P.seamCount);
      P.restPos=rest;P.restNormal=Float32Array.from(P.geo.attributes.normal.array);
    }
    const F=_affine;
    rigidPoint(P,0,0,0,F,0,shoulderState);rigidPoint(P,1,0,0,F,3,shoulderState);
    rigidPoint(P,0,1,0,F,6,shoulderState);rigidPoint(P,0,0,1,F,9,shoulderState);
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
  function skinAll(shoulderState,{visibleOnly=false}={}){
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
      if(rebuilt&&!P.rigid){if(canMirrorShape(P))mirrorShape(P);else rebuild(P,shoulderState);}
      for(const pr of P.pairs){
        const a=SQ[pr.A],b=SQ[pr.B],sg=(a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w)<0?-1:1,q=pr.q,t=pr.t;
        q[0]=a.x;q[1]=a.y;q[2]=a.z;q[3]=a.w;q[4]=b.x*sg;q[5]=b.y*sg;q[6]=b.z*sg;q[7]=b.w*sg;
        _v.copy(pr.c).sub(piv[pr.A]).applyMatrix4(SM[pr.A]);t[0]=_v.x;t[1]=_v.y;t[2]=_v.z;
        _v.copy(pr.c).sub(piv[pr.B]).applyMatrix4(SM[pr.B]);t[3]=_v.x;t[4]=_v.y;t[5]=_v.z;
      }
      if(P.rigid){skinRigid(P,shoulderState);P.lastSkin=skinVersion;continue;}
      let k=1;
      if(P.L0>.02){
        for(let e=0;e<2;e++){const E=P.ends[e],pr=P.pairs[E.pr],c=pr.c;xf(pr,E.w,E.p[0]-c.x,E.p[1]-c.y,E.p[2]-c.z,_e,3*e);}
        k=clamp(Math.sqrt(P.L0/(Math.hypot(_e[0]-_e[3],_e[1]-_e[4],_e[2]-_e[5])||P.L0)),.8,P.d.kmax||1.38);
      }
      const b=P.b,o=P.o,pos=P.pos,prs=P.pairs,pi=P.pr,w=P.w;
      for(let i=0,j=0;i<P.n;i++,j+=3){const pr=prs[pi[i]],c=pr.c;xf(pr,w[i],b[j]-c.x+k*o[j],b[j+1]-c.y+k*o[j+1],b[j+2]-c.z+k*o[j+2],pos,j);}
      P.geo.attributes.position.needsUpdate=true;updateDeformedNormals(P.geo);
      if(P.seam)smoothMuscleSeam(P.geo,P.seam,P.seamCount);
      P.lastSkin=skinVersion;
    }
  }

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

  return { parts, makePart, skinAll, setCol };
}
