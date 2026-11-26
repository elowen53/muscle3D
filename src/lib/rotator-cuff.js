import { CatmullRomCurve3, Vector3 } from 'three'
import { armBoneField } from './arm-bones.js'
import { fossaPoint } from './scapula.js'

// Each fibre has a medial origin, a lateral limit of bony attachment (both
// in blade u,v), then a guide on its way around the glenohumeral joint.
// Rows run in opposite directions on opposing faces for outward mesh normals.
export const cuffRegions={
  supra:{
    fibres:[
      [[-.107,.016],[-.036,.023],[.183,1.453,-.013]],
      [[-.110,.024],[-.034,.028],[.183,1.455,-.007]],
      [[-.110,.032],[-.035,.029],[.183,1.456,-.001]],
    ], exit:[[.002,.030],[.002,.036]], crown:[.214,1.460,-.014], thickness:.007, glide:.78,
  },
  infra:{
    fibres:[
      [[-.083,-.109],[-.057,-.083],[.170,1.395,-.050]],
      [[-.106,-.064],[-.043,-.047],[.175,1.410,-.053]],
      [[-.112,-.008],[-.030,-.002],[.178,1.431,-.053]],
    ], exit:[[-.012,-.053],[-.010,-.010]], crown:[.211,1.423,-.033], thickness:.012, glide:.69,
  },
  subscap:{
    fibres:[
      [[-.111,.028],[-.032,.022],[.168,1.440,.014]],
      [[-.110,-.039],[-.026,-.028],[.166,1.422,.012]],
      [[-.084,-.106],[-.055,-.078],[.163,1.397,.009]],
    ], exit:[[-.010,.016],[-.014,-.055]], crown:[.194,1.421,.029], thickness:.010, glide:.64,
  },
}
const lerp=(a,b,t)=>a+(b-a)*t
const originEnd = .45, insertionStart = .90
const smoothstep = x => {
  const t = Math.max(0, Math.min(1, x))
  return t * t * (3 - 2 * t)
}

function guideWeight(v, start, rise, fall, end) {
  return smoothstep((v - start) / (rise - start)) * smoothstep((end - v) / (end - fall))
}

const _guideOffset = new Vector3()

// Guide both skin layers along the same path in the moving scapular frame.
// Each window has zero slope where it meets the adjoining span or footprint.
export function guideSupraspinatus(part, scapulaRotation, { elevation, plane }, humeralTwist) {
  const { pos, geo, s } = part
  const uv = geo.attributes.uv
  const axial = humeralTwist * s * 180 / Math.PI
  const coronal = smoothstep((elevation - 145) / 14) * (1 - smoothstep(plane / 9))
    * (1 - smoothstep(Math.abs(axial) / 24))
  const overhead = smoothstep((elevation - 138) / 12) * smoothstep((axial - 45) / 35)
  for (let i = 0; i < uv.count; i++) {
    const v = uv.getY(i)
    if (v <= originEnd || v >= insertionStart) continue
    const exit = guideWeight(v, originEnd, .475, .495, .56)
    const spine = guideWeight(v, .55, .62, .663, .75)
    const rim = coronal * guideWeight(v, .76, .85, .87, insertionStart)
    const tubercle = overhead * guideWeight(v, .70, .75, .83, insertionStart)
    // Millimetre-scale clearance at the fossa exit, under the scapular spine,
    // past the glenoid rim, and over the externally rotated greater tubercle.
    _guideOffset.set(
      s * (.70 * exit + .90 * spine + .64 * rim - .27 * tubercle),
      .45 * exit + .25 * spine - .48 * rim + .90 * tubercle,
      -.75 * exit + .70 * spine - .28 * rim - .30 * tubercle,
    ).multiplyScalar(.001).applyQuaternion(scapulaRotation)
    pos[3 * i] += _guideOffset.x
    pos[3 * i + 1] += _guideOffset.y
    pos[3 * i + 2] += _guideOffset.z
  }
}

export function cuffFibreAt(rows,u) {
  return rows[0].map((point,j)=>point.map((x,k)=>{
    const middle=rows[1][j][k], end=rows[2][j][k]
    return lerp(lerp(x,middle,u),lerp(middle,end,u),u)
  }))
}

// Intersect each insertion ray with the same solid used for the humerus mesh.
// The two parameters cover a patch of the tubercle, including its distal edge.
export function cuffInsertion(id,u,v) {
  let start,direction
  if(id==='subscap'){
    start=[.208+.008*(1-.65*u)*v,1.424-.014*u,.014]; direction=[0,0,1]
  }else if(id==='supra'){
    start=[.218+(.004+.004*u)*v,1.423,-.007+.010*u]; direction=[0,1,0]
  }else{
    const angle=(-65+35*v)*Math.PI/180
    start=[.221,1.417+.014*u,-.003]; direction=[Math.cos(angle),0,Math.sin(angle)]
  }
  let lo=0,hi=.035
  for(let i=0;i<19;i++){
    const t=(lo+hi)/2
    if(armBoneField('humerus',...start.map((x,k)=>x+t*direction[k]))<0)lo=t
    else hi=t
  }
  return start.map((x,k)=>x+hi*direction[k])
}

export function cuffSheet(id) {
  const {fibres,exit,crown,thickness,glide}=cuffRegions[id], costal=id==='subscap'
  const columns=new Map()
  function column(u){
    if(!columns.has(u)){
      const [medial,lateral,guide]=cuffFibreAt(fibres,u)
      const onBlade=t=>fossaPoint(lerp(medial[0],lateral[0],t),lerp(medial[1],lateral[1],t),costal)
      const lip=exit[0].map((x,k)=>lerp(x,exit[1][k],u))
      const leavingBlade=t=>fossaPoint(lerp(lateral[0],lip[0],t),lerp(lateral[1],lip[1],t),costal,(costal?.008:.005)*t*t)
      const nearInsertion=cuffInsertion(id,u,0)
      // Retain transverse fibre order around the head into the tendon.
      const overHead=crown.map((x,k)=>x+.65*(nearInsertion[k]-middleInsertion[k]))
      const route=new CatmullRomCurve3([leavingBlade(.85),leavingBlade(1),guide,overHead,nearInsertion].map(p=>new Vector3(...p)))
      columns.set(u,{onBlade,leavingBlade,route})
    }
    return columns.get(u)
  }
  const middleInsertion=cuffInsertion(id,.5,0)
  const path=(u,v)=>{
    const {onBlade,leavingBlade,route}=column(u)
    if(v<=originEnd)return onBlade(v/originEnd)
    if(v<.60)return leavingBlade((v-originEnd)/.15)
    if(v>=insertionStart)return cuffInsertion(id,u,(v-insertionStart)/.10)
    return route.getPoint(.25+.75*(v-.60)/.30).toArray()
  }
  return {
    t:'s', O:[0,.5,1].map(u=>path(u,0)), I:[0,.5,1].map(u=>path(u,1)),
    path,wrappedPath:true,oriented:true,T:thickness,nu:12,nv:27,t0:.025,t1:.25,
    // Build outward from a bone-facing sheet. Only the free span blends the
    // two bone frames; the origin bed and tubercle footprint follow rigidly.
    mod:(_u,v)=>{
      const t=Math.max(0,Math.min(1,(v-.55)/.27))
      return {h:1-.85*t*t*(3-2*t),t:0,posteriorH:0}
    },
    stops:[[0,'girdle'],[glide,'girdle'],[insertionStart,'uarm'],[1,'uarm']],
  }
}
