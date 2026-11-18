import { Vector3, CatmullRomCurve3, BufferGeometry, Float32BufferAttribute } from 'three'
import { surface } from './arm-bones.js'
import { sacrumField } from './axial-skeleton.js'

// Adult reference configuration in metres; +X left, +Y superior, +Z anterior.
// These are explicit modelling dimensions, not patient-specific measurements.
export const PELVIS = Object.freeze({
  hip: Object.freeze([.095,.93,0]), headRadius:.024, socketRadius:.027,
  acetabularInclination:50, acetabularAnteversion:20, symphysisGap:.004,
})
export const PELVIC_LANDMARKS = Object.freeze({
  asis:Object.freeze([.127,1.014,.069]), aiis:Object.freeze([.113,.976,.056]),
  psis:Object.freeze([.067,1.020,-.065]), ischialTuberosity:Object.freeze([.064,.869,-.052]),
  pubicTubercle:Object.freeze([.018,.914,.065]),
})
export const FEMUR_LANDMARKS = Object.freeze({
  head:PELVIS.hip, neckBase:Object.freeze([.133,.895,-.010]),
  greaterTrochanter:Object.freeze([.149,.919,-.015]),
  lesserTrochanter:Object.freeze([.113,.865,-.027]),
})
const radians=d=>d*Math.PI/180
const inclination=radians(PELVIS.acetabularInclination),version=radians(PELVIS.acetabularAnteversion)
// Inclination is the projected frontal rim-plane angle; version is the axial
// opening direction. These definitions are not prosthetic radiographic angles.
export const ACETABULAR_AXIS=Object.freeze(new Vector3(Math.sin(inclination),-Math.cos(inclination),Math.sin(inclination)*Math.tan(version)).normalize().toArray())
const clamp=(x,a=0,b=1)=>Math.max(a,Math.min(b,x))
const ell=(x,y,z,a,b,c,rx,ry,rz)=>(Math.hypot((x-a)/rx,(y-b)/ry,(z-c)/rz)-1)*Math.min(rx,ry,rz)
function capsule(x,y,z,a,b,r) {
  const dx=b[0]-a[0],dy=b[1]-a[1],dz=b[2]-a[2],px=x-a[0],py=y-a[1],pz=z-a[2]
  const t=clamp((px*dx+py*dy+pz*dz)/(dx*dx+dy*dy+dz*dz))
  return Math.hypot(px-t*dx,py-t*dy,pz-t*dz)-r
}
const union=(a,b,k=.003)=>{if(!Number.isFinite(a))return b;const h=clamp(.5+.5*(b-a)/k);return b+(a-b)*h-k*h*(1-h)}
const wingOutline=new CatmullRomCurve3([[1.020,-.065],[1.068,-.055],[1.090,-.005],[1.067,.050],[1.014,.069],[.976,.056],[.951,.018],[.960,-.035],[.990,-.061]].map(([y,z])=>new Vector3(0,y,z)),true,'centripetal')
const WING=Array.from({length:36},(_,i)=>{const p=wingOutline.getPoint(i/36);return [p.y,p.z]})
const wingX=(y,z)=>{
  const u=clamp((y-.95)/.13),q=clamp(z/.075,-1,1)
  return .075+.050*u+.022*(1-q*q)+.030*Math.max(0,q)-.050*Math.max(0,-q)**2
}
export const iliacPoint=(y,z,offset=0)=>[wingX(y,z)+offset,y,z]
function polygon(y,z) {
  let inside=false,distance=Infinity
  for(let i=0,j=WING.length-1;i<WING.length;j=i++) {
    const [ay,az]=WING[j],[by,bz]=WING[i],dy=by-ay,dz=bz-az
    const t=clamp(((y-ay)*dy+(z-az)*dz)/(dy*dy+dz*dz))
    distance=Math.min(distance,Math.hypot(y-ay-t*dy,z-az-t*dz))
    if((az>z)!==(bz>z)&&y<(by-ay)*(z-az)/(bz-az)+ay)inside=!inside
  }
  return inside?-distance:distance
}
const CREST=WING.slice(0,17).map(([y,z])=>[wingX(y,z),y,z])
const RAMI=[
  [[.087,.960,.011],[.084,.936,-.018],.019],
  [[.083,.932,-.022],[.072,.901,-.046],.014],
  [[.072,.901,-.046],[.064,.869,-.052],.013],
  [[.064,.869,-.052],[.055,.859,-.022],.011],
  [[.055,.859,-.022],[.028,.873,.033],.008],
  [[.028,.873,.033],[.009,.896,.063],.009],
  [[.009,.896,.063],[.009,.914,.065],.011],
  [[.009,.914,.065],[.046,.928,.049],.009],
  [[.046,.928,.049],[.083,.938,.014],.011],
  // Posterior iliac buttress meets the sacral auricular surface.
  [[.050,1.005,-.022],[.080,1.012,-.043],.021],
  [[.080,1.012,-.043],[.088,.974,-.027],.018],
]

/** One fused adult os coxae, with a thin iliac blade and actual holes. */
export function pelvisField(x,y,z) {
  return pelvisFromSlice(x,y,z,polygon(y,z),wingX(y,z))
}
function pelvisFromSlice(x,y,z,sliceOutline,sliceX) {
  let f=Math.max(Math.abs(x-sliceX)-.0045,sliceOutline)
  for(let i=1;i<CREST.length;i++)f=union(f,capsule(x,y,z,CREST[i-1],CREST[i],.005))
  for(const [a,b,r] of RAMI)f=union(f,capsule(x,y,z,a,b,r))
  f=union(f,ell(x,y,z-.75*(y-1.002),.060,1.002,-.02125,.036,.030,.025))
  for(const [p,r] of [[PELVIC_LANDMARKS.asis,.007],[PELVIC_LANDMARKS.aiis,.007],[PELVIC_LANDMARKS.ischialTuberosity,.014]])f=union(f,ell(x,y,z,...p,r,r*.8,r))
  // Ischial spine separates the greater and lesser sciatic notches.
  f=union(f,capsule(x,y,z,[.071,.911,-.043],[.047,.914,-.051],.005))
  const dx=x-PELVIS.hip[0],dy=y-PELVIS.hip[1],dz=z-PELVIS.hip[2],radius=Math.hypot(dx,dy,dz)
  const opening=dx*ACETABULAR_AXIS[0]+dy*ACETABULAR_AXIS[1]+dz*ACETABULAR_AXIS[2]
  f=union(f,Math.max(radius-.0345,opening-.001),.002)
  // Entire adjacent bone respects the concave socket; no hidden solid ball.
  f=Math.max(f,PELVIS.socketRadius-radius)
  // Inferior acetabular notch, open to the obturator region.
  if(dy<-.014)f=Math.max(f,Math.min(.007-Math.abs(dx),.009-Math.abs(dz-.006),-.014-dy))
  const holeAcross=(x-.045)*.76-(z-.012)*.65
  f=Math.max(f,(1-Math.hypot(holeAcross/.023,(y-.889)/.024))*.023)
  // Preserve the SI joint space and the midsagittal pubic symphysis gap.
  f=Math.max(f,-sacrumField(x-.002,y,z),PELVIS.symphysisGap/2-x)
  return f
}

const SHAFT=[[.518,.095,.005,.020],[.555,.098,.002,.017],[.68,.115,.007,.012],[.80,.130,-.002,.013],[.88,.135,-.010,.016]]
export function femurField(x,y,z) {
  let f=Infinity
  for(let i=1;i<SHAFT.length;i++) {
    const a=SHAFT[i-1],b=SHAFT[i],t=clamp((y-a[0])/(b[0]-a[0]))
    f=union(f,capsule(x,y,z,[a[1],a[0],a[2]],[b[1],b[0],b[2]],a[3]+t*(b[3]-a[3])))
  }
  f=union(f,capsule(x,y,z,FEMUR_LANDMARKS.neckBase,PELVIS.hip,.0105),.002)
  f=union(f,capsule(x,y,z,[.135,.872,-.010],FEMUR_LANDMARKS.neckBase,.016))
  f=union(f,ell(x,y,z,...FEMUR_LANDMARKS.greaterTrochanter,.014,.020,.016))
  f=union(f,ell(x,y,z,...FEMUR_LANDMARKS.lesserTrochanter,.008,.010,.008))
  f=union(f,capsule(x,y,z,[.131,.865,-.011],FEMUR_LANDMARKS.lesserTrochanter,.008))
  if(y<.56){
    // Paired rounded posterior condyles leave the intercondylar notch
    // open. Anteriorly they join at the floor of the patellar groove.
    for(const s of [-1,1]){
      f=union(f,ell(x,y,z,.095+s*.019,.500,-.0005,.020,.027,.027),.004)
      f=union(f,ell(x,y,z,.095+s*.014,.518,.009,.014,.029,.019+(s>0?.002:0)),.005)
    }
    f=union(f,ell(x,y,z,.095,.517,.007,.023,.025,.015),.004)
  }
  // Exact head centre remains the hip pivot through every pose.
  return Math.min(f,Math.hypot(x-PELVIS.hip[0],y-PELVIS.hip[1],z)-PELVIS.headRadius)
}

let templates
function sacroiliacGeometry() {
  // A closed patch sampled directly from the lateral sacral surface avoids
  // voxel islands in this thin 2 mm cartilage layer.
  const outer=(y,z)=>{
    let hi=.072,lo=hi-.001
    while(lo>0&&sacrumField(lo,y,z)>=0){hi=lo;lo-=.001}
    if(lo<=0)throw new Error('SI patch extends beyond the sacral articular surface')
    for(let k=0;k<14;k++){const mid=(lo+hi)/2;if(sacrumField(mid,y,z)<0)lo=mid;else hi=mid}
    return (lo+hi)/2
  }
  const rings=12,sides=48,positions=[],indices=[],count=1+rings*sides
  const id=(j,a)=>1+(j-1)*sides+(a+sides)%sides
  for(let layer=0;layer<2;layer++) {
    const centerZ=-.024+.75*(1.002-1.005)
    positions.push(outer(1.002,centerZ)+layer*.002,1.002,centerZ)
    for(let j=1;j<=rings;j++)for(let a=0;a<sides;a++){
      const angle=a/sides*Math.PI*2,y=1.002+.019*j/rings*Math.cos(angle),z=-.024+.75*(y-1.005)+.012*j/rings*Math.sin(angle)
      positions.push(outer(y,z)+layer*.002,y,z)
    }
    const triangle=(a,b,c)=>indices.push(...(layer?[a+count,b+count,c+count]:[a,c,b]))
    for(let a=0;a<sides;a++)triangle(0,id(1,a),id(1,a+1))
    for(let j=1;j<rings;j++)for(let a=0;a<sides;a++){
      triangle(id(j,a),id(j+1,a),id(j+1,a+1));triangle(id(j,a),id(j+1,a+1),id(j,a+1))
    }
  }
  for(let a=0;a<sides;a++){const p=id(rings,a),q=id(rings,a+1);indices.push(p,q,p+count,q,q+count,p+count)}
  const geometry=new BufferGeometry();geometry.setAttribute('position',new Float32BufferAttribute(positions,3));geometry.setIndex(indices)
  geometry.computeVertexNormals();geometry.computeBoundingBox();geometry.computeBoundingSphere();return geometry
}
export function buildPelvisBones() {
  if(!templates) {
    // Block traversal can revisit slices. Keep the cache local to this extraction.
    const sliceCache=new Map()
    const hip=surface((x,y,z)=>{
      let row=sliceCache.get(y)
      if(!row){row=new Map();sliceCache.set(y,row)}
      let slice=row.get(z)
      if(!slice){slice=[polygon(y,z),wingX(y,z)];row.set(z,slice)}
      return pelvisFromSlice(x,y,z,...slice)
    },[0,.838,-.085],[.166,1.103,.087],.002,12)
    const femur=surface(femurField,[.052,.469,-.048],[.174,.958,.038],.0018)
    const symphysis=surface((x,y,z)=>Math.max(Math.abs(x)-.002,ell(x,y,z,0,.904,.065,.012,.017,.010)),[-.005,.882,.051],[.005,.926,.079],.001)
    const sacroiliac=sacroiliacGeometry()
    templates=[{name:'os-coxae',segment:'root',geometry:hip},{name:'femur',segment:'hip',geometry:femur},{name:'sacroiliac-cartilage',segment:'root',geometry:sacroiliac,cartilage:true},{name:'pubic-symphysis',segment:'root',geometry:symphysis,cartilage:true,mid:true}]
  }
  return templates.map(spec=>({...spec,geometry:spec.geometry.clone()}))
}

// Limits constrain this atlas's supported teaching motions, not an individual
// patient's physiological ROM. Closed-chain thigh/tilt values remain separate.
export function hipRotation(p,side,active=true) {
  const flex=active?clamp(p.hipFlex,-20,110):0,abd=active?clamp(p.hipAbd,-20,45):0
  return [radians(-p.thighA-p.tilt-flex),0,radians(side*abd)]
}
