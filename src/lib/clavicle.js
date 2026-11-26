import { CatmullRomCurve3, Vector3, Shape, ExtrudeGeometry } from 'three'

// Metres; +X lateral on the left, +Y superior, +Z anterior.
// A representative adult, scaled to the atlas (not a patient-specific reconstruction).
// Bernat et al. 2014, doi:10.1002/ca.22288; see docs/clavicle-anatomy.md.
export const CLAVICLE_SC = Object.freeze([.026, 1.482, .066])
export const CLAVICLE_AC = Object.freeze([.179, 1.478, .019])
export const ACROMION_CONTACT = Object.freeze([.182, 1.478, .019])
const path = new CatmullRomCurve3([
  CLAVICLE_SC, [.050, 1.483, .073], [.080, 1.483, .068],
  [.110, 1.481, .047], [.140, 1.479, .025], [.161, 1.478, .017], CLAVICLE_AC,
].map(p => new Vector3(...p)), false, 'centripetal')
// Arc-length stations: superior/inferior and anterior/posterior SEMI-diameters.
const sections = [[0,.009,.0105],[.10,.008,.009],[.35,.006,.0065],
  [.55,.0055,.006],[.70,.0045,.0075],[.88,.0038,.011],[1,.0042,.009]]

export function claviclePoint(t) { return path.getPointAt(t).toArray() }

function radii(t) {
  let i = 0
  while (i < sections.length - 2 && t > sections[i + 1][0]) i++
  const a = sections[i], b = sections[i + 1], u = (t - a[0]) / (b[0] - a[0])
  const w = u * u * (3 - 2 * u)
  return [a[1] + (b[1] - a[1]) * w, a[2] + (b[2] - a[2]) * w]
}

/** Closed bone loft, with anatomical section axes and broad articular faces. */
export function buildClavicle() {
  const nv = 64, na = 24, R = { b:[], o:[], tend:[], v:[], uv:[], idx:[], seam:na, seamCount:(nv+1)*(na+1) }
  const add = (c, offset, u, v) => {
    R.b.push(...c); R.o.push(...offset); R.tend.push(0); R.v.push(v); R.uv.push(u,v)
  }
  for (let j=0;j<=nv;j++) {
    const t=j/nv, c=path.getPointAt(t), tangent=path.getTangentAt(t)
    const up=new Vector3(0,1,0).addScaledVector(tangent,-tangent.y).normalize()
    const anterior=new Vector3().crossVectors(tangent,up).normalize()
    const [height,depth]=radii(t)
    for(let a=0;a<=na;a++) {
      const angle=2*Math.PI*a/na
      const offset=up.clone().multiplyScalar(height*Math.cos(angle))
        .addScaledVector(anterior,depth*Math.sin(angle))
      add(c.toArray(),offset.toArray(),a/na,t)
    }
  }
  for(let j=0;j<nv;j++)for(let a=0;a<na;a++) {
    const p=j*(na+1)+a,q=p+na+1
    R.idx.push(p,p+1,q,p+1,q+1,q)
  }
  // Separate cap vertices keep flat articular faces without shrinking the ends to points.
  for(const [ring,t] of [[0,0],[nv,1]]) {
    const centre=R.tend.length,c=claviclePoint(t)
    add(c,[0,0,0],.5,t)
    for(let a=0;a<=na;a++) {
      const k=(ring*(na+1)+a)*3
      add(c,R.o.slice(k,k+3),a/na,t)
    }
    for(let a=0;a<na;a++) {
      const p=centre+1+a
      R.idx.push(...(t===0?[centre,p+1,p]:[centre,p,p+1]))
    }
  }
  R.e0=CLAVICLE_SC; R.e1=CLAVICLE_AC
  return R
}

/** Small manubrium landmark, including the jugular notch and paired SC facets. */
export function buildManubrium() {
  const shape=new Shape()
  shape.moveTo(0,1.477)
  shape.quadraticCurveTo(.009,1.477,.016,1.489)
  shape.lineTo(.022,1.489); shape.lineTo(.023,1.473)
  shape.lineTo(.014,1.434); shape.lineTo(-.014,1.434)
  shape.lineTo(-.023,1.473); shape.lineTo(-.022,1.489)
  shape.lineTo(-.016,1.489); shape.quadraticCurveTo(-.009,1.477,0,1.477)
  const geometry=new ExtrudeGeometry(shape,{depth:.010,bevelEnabled:true,bevelThickness:.001,bevelSize:.001,bevelSegments:2,steps:1,curveSegments:8})
  const positions=geometry.attributes.position.array
  const R={b:[],o:[],tend:[],v:[],uv:[],idx:[],e0:[0,0,0],e1:[0,0,0]}
  const welded=new Map()
  for(let i=0;i<positions.length;i+=3) {
    const [x,y,z]=positions.slice(i,i+3)
    const px=x,py=y,pz=z+.055+(1.49-y)*.48
    const key=`${Math.round(px*1e6)},${Math.round(py*1e6)},${Math.round(pz*1e6)}`
    let id=welded.get(key)
    if(id===undefined){
      id=R.tend.length
      welded.set(key,id)
      R.b.push(px,py,pz);R.o.push(0,0,0)
      R.tend.push(0);R.v.push(0);R.uv.push(0,0)
    }
    R.idx.push(id)
  }
  geometry.dispose()
  return R
}
