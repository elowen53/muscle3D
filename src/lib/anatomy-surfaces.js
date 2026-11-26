import * as THREE from 'three';

export const rad=d=>d*Math.PI/180;
/* ---------- 数学小工具 ---------- */
export const clamp=(x,a=0,b=1)=>Math.min(b,Math.max(a,x));
export const sm=t=>{t=clamp(t);return t*t*(3-2*t);};
const cr=(a,b,c,d,u)=>.5*(2*b+(-a+c)*u+(2*a-5*b+4*c-d)*u*u+(-a+3*b-3*c+d)*u*u*u);
export function crv(pts,t){               // 过控制点的 Catmull-Rom 曲线
  const n=pts.length;if(n===1)return pts[0].slice();
  const f=clamp(t)*(n-1),i=Math.min(n-2,Math.floor(f)),u=f-i;
  const p0=pts[Math.max(0,i-1)],p1=pts[i],p2=pts[i+1],p3=pts[Math.min(n-1,i+2)];
  return [cr(p0[0],p1[0],p2[0],p3[0],u),cr(p0[1],p1[1],p2[1],p3[1],u),cr(p0[2],p1[2],p2[2],p3[2],u)];
}
export const nrm=v=>{const l=Math.hypot(v[0],v[1],v[2])||1;return [v[0]/l,v[1]/l,v[2]/l];};
export const crs=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
export const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];

/* ---------- 躯干解析曲面：各高度的 半宽 / 前厚 / 后厚 ---------- */
const TP=[[.825,.02,.015,.02],[.845,.085,.05,.06],[.88,.135,.075,.085],[.93,.165,.09,.1],[.99,.16,.092,.092],
 [1.06,.14,.09,.08],[1.12,.135,.092,.078],[1.2,.148,.098,.09],[1.3,.165,.108,.105],[1.38,.172,.105,.108],
 [1.44,.165,.09,.1],[1.475,.13,.065,.085],[1.5,.08,.052,.068],[1.53,.056,.049,.058],
 [1.557,.051,.048,.058],[1.59,.048,.045,.061],[1.62,.049,.042,.065],[1.65,.043,.038,.059],[1.662,.038,.034,.054]];
export const TN=2.4;
export function tprof(y){
  const n=TP.length;y=clamp(y,TP[0][0],TP[n-1][0]);let i=0;while(i<n-2&&y>TP[i+1][0])i++;
  const u=(y-TP[i][0])/(TP[i+1][0]-TP[i][0]),p0=TP[Math.max(0,i-1)],p1=TP[i],p2=TP[i+1],p3=TP[Math.min(n-1,i+2)];
  return [1,2,3].map(k=>Math.max(.005,cr(p0[k],p1[k],p2[k],p3[k],u)));
}
/* 躯干表面上的点：th 为绕身体的角度（0=正前，90=左侧，180=正后），h 为离开表面的高度 */
export function S(th,y,h=0){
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
export function wrapPt(p,h){               // 把落入躯干内部的点推到表面之外
  if(p[1]<.84||p[1]>TP_TOP)return;
  // Same arithmetic as tprof(), inlined: this runs for every sampled fibre point.
  const n=TP.length,y=clamp(p[1],TP[0][0],TP_TOP);let i=0;while(i<n-2&&y>TP[i+1][0])i++;
  const u=(y-TP[i][0])/(TP[i+1][0]-TP[i][0]),p0=TP[Math.max(0,i-1)],p1=TP[i],p2=TP[i+1],p3=TP[Math.min(n-1,i+2)],k=p[2]>=0?2:3;
  const a=Math.max(.005,cr(p0[1],p1[1],p2[1],p3[1],u)),b=Math.max(.005,cr(p0[k],p1[k],p2[k],p3[k],u)),r=Math.hypot(p[0],p[2]);if(r<1e-5)return;
  const f=Math.pow(Math.pow(Math.abs(p[0]/a),TN)+Math.pow(Math.abs(p[2]/b),TN),1/TN),need=r/f+h;
  if(r<need){p[0]*=need/r;p[2]*=need/r;}
}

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
export function liftOut(p,ball,e,R){
  const c=ball.c,x=p[0]-c[0],y=p[1]-c[1],z=p[2]-c[2],b=x*e[0]+y*e[1]+z*e[2],q=x*x+y*y+z*z-R*R;
  if(q>=0)return p;
  const t=-b+Math.sqrt(b*b-q);return[p[0]+e[0]*t,p[1]+e[1]*t,p[2]+e[2]*t];
}

/* 片状 / 扇形肌：起点边 O → 止点边 I（可选中间边 M 让纤维呈弧形），沿表面铺开并带厚度 */
const sheetColumns=new WeakMap();
export function sheetPoint(d,u,v){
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
    if(d.wrap!==false)wrapPt(p,.003);
    if(d.ball?.lateralWrap){
      // In terminal forward reach all latissimus fibres pass the lateral
      // side of the same head. A common tangent avoids opposite radial exits.
      const [cx,cy,cz]=d.ball.c,r=d.ball.r;
      const offset=r-((p[1]-cy)**2+(p[2]-cz)**2)/(2*r)-(p[0]-cx);
      p[0]+=Math.max(0,offset)*d.ball.lateralWrap*sm(v/.35)*sm((1-v)/.06);
    }
    if(d.ball)wrapBall(p,d.ball,column.E);return p;
}
export function surfaceBuffer(n,topology=false){
  return {b:new Float64Array(3*n),o:new Float64Array(3*n),tend:new Float64Array(n),v:new Float64Array(n),uv:topology?new Float64Array(2*n):null,idx:topology?[]:null};
}
export function buildSheet(d,buffer){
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
const _turnQ=new THREE.Quaternion(),_prevT=new THREE.Vector3(),_currT=new THREE.Vector3(),_prevN=new THREE.Vector3();
/* 梭形肌：沿路径 P 的管状肌腹，两端收细为肌腱 */
export function buildTube(d,buffer){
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
      _turnQ.setFromUnitVectors(_prevT.set(previousT[0],previousT[1],previousT[2]),_currT.set(T[0],T[1],T[2]));
      _prevN.set(previousN[0],previousN[1],previousN[2]).applyQuaternion(_turnQ);
      Nn=[_prevN.x,_prevN.y,_prevN.z];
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
export function buildTorso(d){
  const ny=60,na=44,R={b:[],o:[],tend:[],v:[],uv:[],idx:[]};
  for(let j=0;j<=ny;j++){const y=d.y0+(d.y1-d.y0)*j/ny;
    for(let a=0;a<=na;a++){R.b.push(...S(360*a/na,y));R.o.push(0,0,0);R.tend.push(0);R.v.push(0);R.uv.push(a/na,j/ny);}}
  for(let j=0;j<ny;j++)for(let a=0;a<na;a++){const p=j*(na+1)+a,q=p+na+1;R.idx.push(p,p+1,q,p+1,q+1,q);}
  R.e0=[0,0,0];R.e1=[0,0,0];return R;
}
