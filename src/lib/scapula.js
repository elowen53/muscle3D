import { Vector3 } from 'three'
import { surface } from './arm-bones.js'
import { SHOULDER, SCAPULA_REST } from './shoulder-kinematics.js'
import { ACROMION_CONTACT } from './clavicle.js'

// Left scapular frame: u lateral, v superior, w anterior (costal face).
// The blade is a single solid, not a deformable skin sheet.
const origin=new Vector3(...SHOULDER.bladeOrigin)
export const scapularPoint=(u,v,w=0)=>new Vector3(u,v,w+bladeDepth(u,v)).applyQuaternion(SCAPULA_REST).add(origin).toArray()
const basis=[new Vector3(1,0,0),new Vector3(0,1,0),new Vector3(0,0,1)].map(v=>v.applyQuaternion(SCAPULA_REST).toArray())
const outline=[[-.115,.036],[-.120,.010],[-.113,-.055],[-.083,-.125],[-.030,-.059],[.008,-.010],[-.006,.025],[-.068,.037]]
// Reference curvature used to register the blade, spine and neck.
export function bladeDepth(u,v) {
  const across=Math.max(0,Math.min(1,(u+.125)/.14))
  const hollow=.021*Math.sin(Math.PI*across)*Math.max(0,1-((v+.025)/.16)**2)
  // Rest-shape curvature along the medial border clears the upper ribs as
  // the inferior angle swings laterally. Landmarks use this same surface.
  const medial=Math.max(0,Math.min(1,-u/.120))
  return -hollow-.012*medial**2
}
export const SCAPULAR_LANDMARKS=Object.freeze({
  superior:scapularPoint(-.115,.036), medial:scapularPoint(-.120,.010),
  inferior:scapularPoint(-.083,-.125), spineRoot:scapularPoint(-.116,.008,-.003),
  acromion:ACROMION_CONTACT, coracoid:[.166,1.461,.032],
  glenoid:[.17604,1.430,-.00872], head:SHOULDER.head,
})
const clamp=x=>Math.max(0,Math.min(1,x))
const union=(a,b,k=.002)=>{const h=clamp(.5+.5*(b-a)/k);return b+(a-b)*h-k*h*(1-h)}
function polygonDistance(x,y) {
  let inside=false,d=Infinity
  for(let i=0,j=outline.length-1;i<outline.length;j=i++) {
    const a=outline[j],b=outline[i],dx=b[0]-a[0],dy=b[1]-a[1]
    const t=clamp(((x-a[0])*dx+(y-a[1])*dy)/(dx*dx+dy*dy))
    d=Math.min(d,Math.hypot(x-a[0]-t*dx,y-a[1]-t*dy))
    if((a[1]>y)!==(b[1]>y)&&x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0])inside=!inside
  }
  return inside?-d:d
}
const spineHeight=u=>.008+(u+.116)*.09
function bladeFloor(u,v) {
  // The costal dish follows the long axis of the triangular blade. The broad
  // posterior fossae share its thin floor, with buttresses at the spine and rim.
  const du=(u+.065-.22*(v+.030))/.061, dv=(v+.030)/.095
  const bowl=Math.max(0,1-du*du-dv*dv)
  return bladeDepth(u,v)-.003*bowl*bowl
}
const halfThickness=edge=>.0016+.0013*Math.exp(-Math.abs(edge)/.005)
function dorsalRelief(u,v,edge){
  const height=v-spineHeight(u)
  const apron=Math.max(0,1-(height/(height>0?.014:.040))**2)
  const rim=Math.max(0,1-(edge/.020)**2)
  return .008*apron*apron+.006*rim*rim
}
// Parameterize a point on the actual osseous face in the atlas rest frame.
export function fossaPoint(u,v,costal,clearance=0) {
  const edge=polygonDistance(u,v),half=halfThickness(edge)
  const w=bladeFloor(u,v)+(costal?half:-half-dorsalRelief(u,v,edge))
  const normal=basis[2],sign=costal?1:-1
  const p=new Vector3(u,v,w).applyQuaternion(SCAPULA_REST).add(origin)
  // Include the smooth junctions with the spine and neck in a footprint.
  for(let i=0;i<12;i++){
    const depth=-scapulaField(p.x,p.y,p.z)
    if(depth<.000001)break
    p.x+=sign*normal[0]*depth;p.y+=sign*normal[1]*depth;p.z+=sign*normal[2]*depth
  }
  return p.toArray().map((x,k)=>x+sign*normal[k]*clearance)
}
function capsule(x,y,z,a,b,r) {
  const dx=b[0]-a[0],dy=b[1]-a[1],dz=b[2]-a[2],px=x-a[0],py=y-a[1],pz=z-a[2]
  const t=clamp((px*dx+py*dy+pz*dz)/(dx*dx+dy*dy+dz*dz))
  return Math.hypot(px-t*dx,py-t*dy,pz-t*dz)-r
}
const spine=[scapularPoint(-.116,.008,-.003),scapularPoint(-.075,.011,-.014),scapularPoint(-.028,.015,-.025),[.180,1.466,-.036]]
const acromion=[[.180,1.466,-.036],[.205,1.468,-.022],[.211,1.472,.003],ACROMION_CONTACT]
const scaledAcromion=acromion.map(([x,y,z])=>[x,y*2,z])
const coracoid=[scapularPoint(-.012,.002),[.160,1.449,-.023],[.164,1.469,-.007],[.166,1.470,.015],SCAPULAR_LANDMARKS.coracoid]
const neck=[scapularPoint(-.015,-.005,0),[.171,1.430,-.012]]
// Glenoid height 38 mm, width 26 mm; a shallow pear-shaped socket facing
// laterally and slightly anteriorly. Bone ends outside the 46 mm humeral head.
export function glenoidPoint(angle) {
  const v=.019*Math.cos(angle),u=.013*(1-.12*Math.cos(angle))*Math.sin(angle)
  const h=-.0255+(u*u+v*v)/.080
  return [.2+.9396926*h-.3420201*u,1.43+v,.3420201*h+.9396926*u]
}
export function scapulaField(x,y,z) {
  const px=x-origin.x,py=y-origin.y,pz=z-origin.z
  const u=basis[0][0]*px+basis[0][1]*py+basis[0][2]*pz
  const v=basis[1][0]*px+basis[1][1]*py+basis[1][2]*pz
  const w=basis[2][0]*px+basis[2][1]*py+basis[2][2]*pz
  const edge=polygonDistance(u,v),floor=bladeFloor(u,v),half=halfThickness(edge)
  let d=Math.max(edge,w-floor-half,floor-half-dorsalRelief(u,v,edge)-w)
  // Spine rises from the posterior blade into a broad crest (continuous solid).
  const spineV=spineHeight(u),crest=.004+.024*clamp((u+.116)/.11)
  const fin=Math.max(-.116-u,u-.012,Math.abs(v-spineV)-.0045, -w+bladeDepth(u,v)-crest,w-floor)
  d=union(d,fin)
  for(let i=1;i<spine.length;i++)d=union(d,capsule(x,y,z,spine[i-1],spine[i],.004))
  // Flatten the acromion in Y, keeping a broad roof above the cuff.
  for(let i=1;i<acromion.length;i++){
    d=union(d,capsule(x,y*2,z,scaledAcromion[i-1],scaledAcromion[i],.007))
  }
  for(let i=1;i<coracoid.length;i++)d=union(d,capsule(x,y,z,coracoid[i-1],coracoid[i],.0055))
  d=union(d,capsule(x,y,z,...neck,.010))
  const dx=x-.2,dy=y-1.43,h=.9396926*dx+.3420201*z,t=-.3420201*dx+.9396926*z
  const width=.013*(1-.12*Math.max(-1,Math.min(1,dy/.019)))
  const rim=(Math.hypot(t/width,dy/.019)-1)*.013
  const glenoidFloor=-.0255+(t*t+dy*dy)/.080
  d=union(d,Math.max(rim,Math.abs(h-glenoidFloor+.0018)-.002),.001)
  return Math.max(d,.024-Math.hypot(dx,dy,z))
}
function toPart(geometry) {
  const b=Array.from(geometry.attributes.position.array),n=b.length/3
  const R={b,o:Array(3*n).fill(0),tend:Array(n).fill(0),v:Array(n).fill(0),uv:Array(2*n).fill(0),idx:Array.from(geometry.index.array),e0:[0,0,0],e1:[0,0,0]}
  geometry.dispose();return R
}
let cached
export function buildScapula() {
  return cached??=toPart(surface(scapulaField,[.025,1.285,-.17],[.225,1.505,.045],.0016))
}
export function buildGlenoidLabrum() {
  const R={b:[],o:[],tend:[],v:[],uv:[],idx:[],e0:[0,0,0],e1:[0,0,0]},nu=80,nv=12
  for(let i=0;i<nu;i++)for(let j=0;j<nv;j++){
    const a=i*2*Math.PI/nu,b=j*2*Math.PI/nv,c=glenoidPoint(a)
    const radial=new Vector3(-.3420201*Math.sin(a),Math.cos(a),.9396926*Math.sin(a))
    const off=radial.multiplyScalar(.0016*Math.cos(b)).addScaledVector(new Vector3(.9396926,0,.3420201),.0016*Math.sin(b)+.0008)
    R.b.push(...c);R.o.push(...off.toArray());R.tend.push(0);R.v.push(0);R.uv.push(i/nu,j/nv)
    const p=i*nv+j,q=((i+1)%nu)*nv+j,r=i*nv+(j+1)%nv,s=((i+1)%nu)*nv+(j+1)%nv
    R.idx.push(p,q,r,q,s,r)
  }
  return R
}
