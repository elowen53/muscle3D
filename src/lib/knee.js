import { BufferGeometry, Float32BufferAttribute } from 'three'
import { surface } from './arm-bones.js'

// Left limb in the atlas rest frame, in metres. +X lateral, +Z anterior.
export const KNEE = [.095, .5, 0]
export const PATELLA = [.095, .517, .036]
export const PATELLAR_APEX = [.095, .498, .037]
export const TUBEROSITY = [.095, .440, .029]
export const FIBULAR_HEAD = [.141, .454, -.0184]
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x))
// Anterior excursion of the tibia in its own sagittal frame represents
// femoral rollback. It grows smoothly with flexion (metres, radians).
export const tibialGlide = angle => .022*(1-Math.cos(clamp(angle,0,Math.PI)))/2
const oval = (x,y,z, a,b,c, rx,ry,rz) =>
  (Math.hypot((x-a)/rx, (y-b)/ry, (z-c)/rz)-1)*Math.min(rx,ry,rz)
function blend(a,b,k=.003) {
  return Math.min(a,b)-Math.max(0,k-Math.abs(a-b))**2/(4*k)
}

// Transverse sections run from ankle to knee. The anterior crest of the
// tibia fades as its triangular shaft flares into the ankle mortise.
const tibialSections = [
  [.096,.093,0,.023,.018], [.112,.093,0,.022,.018],
  [.17,.092,.002,.014,.013], [.27,.091,.004,.014,.016],
  [.36,.092,.005,.017,.018], [.43,.095,.002,.023,.023],
  [.457,.095,-.001,.033,.025],
]
const fibularSections = [
  [.080,.124,-.005,.008,.010], [.114,.124,-.004,.006,.008],
  [.23,.128,-.009,.005,.006], [.34,.132,-.011,.006,.007],
  [.416,.133,-.013,.006,.007], [.446,.131,-.013,.006,.007],
]
function shaft(sections,x,y,z,crest=0) {
  let i=0
  while(i<sections.length-2 && y>sections[i+1][0])i++
  const a=sections[i], b=sections[i+1], t=clamp((y-a[0])/(b[0]-a[0]),0,1)
  const dx=x-(a[1]+t*(b[1]-a[1])), dz=z-(a[2]+t*(b[2]-a[2]))
  const rx=a[3]+t*(b[3]-a[3]), rz=a[4]+t*(b[4]-a[4])
  const ridge=crest*clamp((y-.12)/.10,0,1)*Math.exp(-1.6*(dx/rx)**2)
  const section=(Math.hypot(dx/rx,dz/(rz+(dz>0?ridge:0)))-1)*Math.min(rx,rz)
  return Math.max(section,sections[0][0]-y,y-sections.at(-1)[0])
}
const plateauY = (x,z,cx) => .4705+.0016*((x-cx)/.021)**2+.0016*(z/.028)**2+.035*z
// Oblique facet below the lateral plateau and the distal fibular notch.
const fibularFacet = (y,z) => .129+.54*(y-.454)+.24*(z+.013)
export function tibiaField(x,y,z) {
  let f=shaft(tibialSections,x,y,z,.006)
  if(y>.415){
    for(const cx of [.076,.113]){
      const condyle=oval(x,y,z,cx,.461,-.001,.023,.023,.030)
      f=blend(f,Math.max(condyle,y-plateauY(x,z,cx)))
    }
    for(const cx of [.091,.100])f=blend(f,oval(x,y,z,cx,.468,-.002,.005,.009,.012),.002)
    f=blend(f,oval(x,y,z,.095,.439,.022,.012,.017,.008))
  }
  if(y>.435 && z<.005)f=Math.max(f,Math.min(x-fibularFacet(y,z),.005-z,y-.435))
  if(y<.14)f=blend(f,oval(x,y,z,.071,.094,.002,.007,.018,.013))
  return f
}
export function fibulaField(x,y,z) {
  let f=shaft(fibularSections,x,y,z)
  if(y>.43)f=Math.max(blend(f,oval(x,y,z,.133,.451,-.013,.010,.012,.010)),fibularFacet(y,z)+.001-x)
  if(y<.13)f=blend(f,oval(x,y,z,.124,.082,-.006,.008,.017,.012))
  return f
}
export function patellaField(x,y,z) {
  const h=(y-PATELLA[1])/.020
  const width=.021*clamp(.87+.44*h,.36,1.08)
  // The posterior ridge separates the smaller medial and larger lateral facet.
  const dx=x-PATELLA[0], ridge=Math.max(0,1-Math.abs(dx+.002)/.019)
  const dz=z-PATELLA[2], depth=dz<0?.006+.005*ridge:.009
  return (Math.hypot(dx/width,h,dz/depth)-1)*.009
}

// Patellar tilt follows flexion. Constrain the apex–tuberosity distance
// while the centre tracks an arc around the femoral trochlea. The anterior
// circle intersection is continuous from extension through deep flexion.
export function positionPatella(segment,hipPivot,flexion,side) {
  const tilt=.68*flexion, cs=Math.cos(tilt), sn=Math.sin(tilt)
  const ay=PATELLAR_APEX[1]-PATELLA[1], az=PATELLAR_APEX[2]-PATELLA[2]
  const ty=TUBEROSITY[1]-KNEE[1], tz=TUBEROSITY[2]+tibialGlide(flexion)
  const y=ty*Math.cos(flexion)-tz*Math.sin(flexion)-(ay*cs-az*sn)
  const z=ty*Math.sin(flexion)+tz*Math.cos(flexion)-(ay*sn+az*cs)
  const radius=Math.hypot(PATELLA[1]-KNEE[1],PATELLA[2])-.003*Math.sin(tilt)**2
  const length=Math.hypot(PATELLAR_APEX[1]-TUBEROSITY[1],PATELLAR_APEX[2]-TUBEROSITY[2])
  const distance=Math.hypot(y,z)
  const angle=Math.atan2(-y,z)-Math.acos(clamp((radius**2+distance**2-length**2)/(2*radius*distance),-1,1))
  segment.position.set(side*KNEE[0]-hipPivot.x,KNEE[1]-radius*Math.sin(angle)-hipPivot.y,radius*Math.cos(angle)-hipPivot.z)
  segment.rotation.x=tilt
}

// Tapered horns point toward the intercondylar area. Each closed wedge
// thickens toward the peripheral rim and follows its own tibial plateau.
function meniscus(lateral) {
  const cx=lateral?.113:.076, direction=lateral?1:-1
  const arc=lateral?2.65:2.22, positions=[], indices=[], steps=44, sides=12
  for(let i=0;i<=steps;i++){
    const t=i/steps, angle=(2*t-1)*arc, width=.001+.003*Math.sin(Math.PI*t)**.55
    for(let j=0;j<sides;j++){
      const a=2*Math.PI*j/sides, u=Math.cos(a), v=Math.sin(a)
      const x=cx+direction*(.016+width*u)*Math.cos(angle)
      const z=(.023+width*u)*Math.sin(angle)-.001
      const halfHeight=(.00055+.00085*(1+u))*width/.004
      positions.push(x,plateauY(x,z,cx)+halfHeight*(1+v),z)
      if(i<steps){
        const p=i*sides+j,q=i*sides+(j+1)%sides
        indices.push(p,q,p+sides,q,q+sides,p+sides)
      }
    }
  }
  for(let j=1;j<sides-1;j++)indices.push(0,j+1,j,steps*sides,steps*sides+j,steps*sides+j+1)
  if(!lateral)for(let i=0;i<indices.length;i+=3)[indices[i],indices[i+1]]=[indices[i+1],indices[i]]
  const geometry=new BufferGeometry()
  geometry.setAttribute('position',new Float32BufferAttribute(positions,3))
  geometry.setIndex(indices);geometry.computeVertexNormals();geometry.computeBoundingBox();geometry.computeBoundingSphere()
  return geometry
}

let templates
export function buildKneeBones() {
  templates??=[
    {name:'tibia',segment:'knee',geometry:surface(tibiaField,[.049,.072,-.037],[.141,.482,.038],.0021)},
    {name:'fibula',segment:'knee',geometry:surface(fibulaField,[.112,.061,-.028],[.148,.468,.011],.0016)},
    {name:'patella',segment:'patella',geometry:surface(patellaField,[.070,.494,.022],[.121,.541,.050],.0013)},
    {name:'talus',segment:'ankle',geometry:surface((x,y,z)=>{
      const dome=Math.max(Math.hypot(y-.08,z)-.015,Math.abs(x-.095)-.016)
      return blend(dome,oval(x,y,z,.094,.069,.014,.017,.012,.019))
    },[.073,.053,-.019],[.116,.100,.037],.0016)},
    ...[false,true].map(lateral=>({name:lateral?'lateral-meniscus':'medial-meniscus',segment:'knee',cartilage:true,geometry:meniscus(lateral)})),
  ]
  return templates.map(spec=>({...spec,geometry:spec.geometry.clone()}))
}
