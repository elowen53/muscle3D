import { BufferGeometry, Float32BufferAttribute } from 'three'

// Metres in the atlas rest frame: +X lateral on the left, +Z anterior.
// Anatomical landmarks and modelling limits: docs/arm-bones.md.
const clamp = (x, lo = 0, hi = 1) => Math.max(lo, Math.min(hi, x))
const blend = (a, b, k = .003) => {
  const h = clamp(.5 + .5 * (b - a) / k)
  return b + (a - b) * h - k * h * (1 - h)
}
const ellipsoid = (x, y, z, cx, cy, cz, rx, ry, rz) =>
  (Math.hypot((x - cx) / rx, (y - cy) / ry, (z - cz) / rz) - 1) * Math.min(rx, ry, rz)

// Cross sections follow the actual shaft bow rather than an oversized cylinder.
function shaft(sections, x, y, z) {
  let i = 0
  while (i < sections.length - 2 && y > sections[i + 1][0]) i++
  const a = sections[i], b = sections[i + 1], u = clamp((y - a[0]) / (b[0] - a[0]))
  const t = u * u * (3 - 2 * u), at = k => a[k] + (b[k] - a[k]) * t
  const rx = at(3), rz = at(4)
  const radial = (Math.hypot((x - at(1)) / rx, (z - at(2)) / rz) - 1) * Math.min(rx, rz)
  return Math.max(radial, sections[0][0] - y, y - sections.at(-1)[0])
}
const HUMERAL_SHAFT = [
  [1.142,.200,-.007,.023,.010], [1.169,.201,-.007,.019,.009],
  [1.215,.202,-.001,.011,.010], [1.285,.204,-.002,.0105,.010],
  [1.355,.209,-.002,.0115,.011], [1.412,.211,-.002,.014,.014],
]
const RADIAL_SHAFT = [
  [.884,.212,0,.017,.011], [.915,.218,-.001,.011,.008],
  [.975,.224,-.002,.007,.006], [1.035,.224,-.002,.0065,.006],
  [1.087,.219,0,.006,.006], [1.108,.219,.001,.0065,.0065],
]
const ULNAR_SHAFT = [
  [.889,.181,-.003,.006,.006], [.925,.181,-.004,.0055,.0055],
  [.99,.181,-.006,.0065,.006], [1.055,.184,-.008,.008,.008],
  [1.104,.190,-.010,.010,.011], [1.127,.191,-.017,.010,.010],
]
export const ARM_INSERTIONS = Object.freeze({
  biceps: Object.freeze([.211,1.080,.008]),
  brachialis: Object.freeze([.192,1.091,.013]),
  triceps: Object.freeze([.191,1.144,-.027]),
})

export function armBoneField(name, x, y, z) {
  if (name === 'humerus') {
    let d = shaft(HUMERAL_SHAFT, x, y, z)
    // Medially offset head, surgical neck, lateral greater/anterior lesser tubercles.
    for (const e of [
      [.200,1.430,0,.023,.022,.0215],
      [.221,1.423,-.003,.012,.017,.013],
      [.211,1.416,.014,.010,.012,.008],
      [.212,1.290,.001,.0045,.024,.008], // deltoid tuberosity
      [.174,1.141,-.001,.009,.009,.010], // medial epicondyle
      [.227,1.140,-.001,.007,.008,.009], // lateral epicondyle
      [.219,1.130,.002,.012,.012,.012], // capitulum
    ]) d = blend(d, ellipsoid(x, y, z, ...e))
    // Pulley-shaped trochlea, centred on the existing flexion axis.
    const u = clamp((x - .180) / .023), radius = .0115 + .0035 * Math.pow(2 * u - 1, 2)
    const trochlea = Math.max(Math.hypot(y - 1.13, z) - radius, .180 - x, x - .203)
    d = blend(d, trochlea, .002)
    // Intertubercular groove and posterior/anterior fossae remain depressions.
    for (const e of [
      [.221,1.414,.018,.004,.024,.006],
      [.191,1.153,-.021,.017,.020,.015],
      [.191,1.153,.012,.014,.016,.017],
      [.218,1.153,.013,.012,.014,.016],
    ]) d = Math.max(d, -ellipsoid(x, y, z, ...e))
    return d
  }
  if (name === 'radius') {
    let d = shaft(RADIAL_SHAFT, x, y, z)
    for (const e of [
      [.219,1.111,.002,.0115,.006,.0115], // disc-like head
      [.215,1.078,.004,.006,.011,.007], // medial radial tuberosity
      [.212,.884,0,.018,.015,.0125], // wide distal radius
      [.226,.869,-.001,.005,.010,.007], // radial styloid, longer than ulnar
    ]) d = blend(d, ellipsoid(x, y, z, ...e), .002)
    // Shallow head cup and distal ulnar notch; a sloping radiocarpal face.
    d = Math.max(d, -ellipsoid(x,y,z,.219,1.123,.002,.010,.008,.010))
    d = Math.max(d, -ellipsoid(x,y,z,.185,.889,-.003,.009,.012,.010))
    return Math.max(d, .869 - .25 * (x - .212) - y)
  }
  if (name === 'ulna') {
    let d = shaft(ULNAR_SHAFT, x, y, z)
    // Olecranon and coronoid surround an anteriorly open trochlear notch.
    for (const e of [
      [.191,1.135,-.017,.011,.019,.010],
      [.191,1.145,-.018,.011,.009,.010],
      [.191,1.111,.003,.011,.010,.014],
      [.192,1.091,.005,.008,.012,.009], // ulnar tuberosity
      [.181,.889,-.003,.0085,.008,.008],
      [.176,.877,-.007,.0035,.008,.004],
    ]) d = blend(d, ellipsoid(x,y,z,...e), .002)
    // The notch follows the hinge cylinder, with clearance for the trochlea.
    const radial = Math.hypot(y - 1.13, z)
    d = Math.max(d, .018 - radial)
    // Radial notch on the lateral face of the proximal ulna.
    return Math.max(d, -ellipsoid(x,y,z,.213,1.111,.002,.012,.008,.012))
  }
  throw new Error(`Unknown arm bone: ${name}`)
}

// Shared tetrahedral edges produce a closed, indexed surface; smooth union
// avoids seams between the shaft, tubercles and articular ends.
export function surface(field, min, max, spacing = .0018) {
  const count = min.map((v, i) => Math.ceil((max[i] - v) / spacing) + 1)
  const [nx, ny, nz] = count, step = min.map((v,i) => (max[i] - v) / (count[i] - 1))
  const values = new Float32Array(nx * ny * nz), positions = [], indices = [], edges = new Map()
  const index = (x,y,z) => x + nx * (y + ny * z)
  const point = id => [min[0] + id % nx * step[0], min[1] + Math.floor(id / nx) % ny * step[1], min[2] + Math.floor(id / (nx * ny)) * step[2]]
  for (let z=0;z<nz;z++) for (let y=0;y<ny;y++) for (let x=0;x<nx;x++) {
    const id = index(x,y,z)
    const value = field(...point(id))
    // Keep crossings away from exact grid corners before Float32 conversion.
    values[id] = Math.abs(value) < 1e-6 ? (value < 0 ? -1e-6 : 1e-6) : value
  }
  function crossing(a,b) {
    if (a > b) [a,b] = [b,a]
    const key = a * values.length + b
    if (edges.has(key)) return edges.get(key)
    const p = point(a), q = point(b), t = values[a] / (values[a] - values[b]), id = positions.length / 3
    positions.push(...p.map((v,i) => v + (q[i] - v) * t)); edges.set(key,id)
    return id
  }
  function triangle(a,b,c,out) {
    const p = positions.slice(a*3,a*3+3), q = positions.slice(b*3,b*3+3).map((v,i)=>v-p[i]), r = positions.slice(c*3,c*3+3).map((v,i)=>v-p[i])
    const normal = [q[1]*r[2]-q[2]*r[1],q[2]*r[0]-q[0]*r[2],q[0]*r[1]-q[1]*r[0]]
    indices.push(...(normal.reduce((s,v,i)=>s+v*out[i],0)>0 ? [a,b,c] : [a,c,b]))
  }
  const tetrahedra = [[0,1,3,7],[0,3,2,7],[0,2,6,7],[0,6,4,7],[0,4,5,7],[0,5,1,7]]
  for(let z=0;z<nz-1;z++) for(let y=0;y<ny-1;y++) for(let x=0;x<nx-1;x++) {
    const cube = [index(x,y,z),index(x+1,y,z),index(x,y+1,z),index(x+1,y+1,z),index(x,y,z+1),index(x+1,y,z+1),index(x,y+1,z+1),index(x+1,y+1,z+1)]
    if(cube.every(i=>values[i]>=0)||cube.every(i=>values[i]<0)) continue
    for(const tet of tetrahedra) {
      const inside = tet.map(i=>cube[i]).filter(i=>values[i]<0), outside = tet.map(i=>cube[i]).filter(i=>values[i]>=0)
      if(!inside.length||!outside.length) continue
      const direction = point(outside[0]).map((v,i)=>v-point(inside[0])[i])
      if(inside.length===2) {
        const [a,b,c,d] = [crossing(inside[0],outside[0]),crossing(inside[0],outside[1]),crossing(inside[1],outside[1]),crossing(inside[1],outside[0])]
        triangle(a,b,c,direction);triangle(a,c,d,direction)
      } else {
        const solo = inside.length===1?inside:outside, others = inside.length===1?outside:inside
        triangle(...others.map(b=>crossing(solo[0],b)),direction)
      }
    }
  }
  const geometry = new BufferGeometry()
  geometry.setAttribute('position',new Float32BufferAttribute(positions,3));geometry.setIndex(indices)
  geometry.computeVertexNormals();geometry.computeBoundingBox();geometry.computeBoundingSphere()
  return geometry
}

let templates
export function buildArmBones() {
  templates ??= [
    {name:'humerus',segment:'uarm',min:[.160,1.110,-.030],max:[.238,1.457,.030]},
    {name:'radius',segment:'elbow',min:[.185,.855,-.020],max:[.239,1.121,.020]},
    {name:'ulna',segment:'elbow',min:[.168,.865,-.033],max:[.209,1.158,.023]},
  ].map(spec=>({...spec,geometry:surface((...p)=>armBoneField(spec.name,...p),spec.min,spec.max,spec.name==='ulna'?.0012:.0018)}))
  // Each model owns its geometries; disposal must not invalidate other scenes.
  return templates.map(({name,segment,geometry})=>({name,segment,geometry:geometry.clone()}))
}

// Two rows, lateral (thumb) to medial; pisiform sits on the palmar triquetrum.
export const CARPALS = [
  ['scaphoid',.218,.858,-.001,.011,.009,.009],
  ['lunate',.201,.856,-.001,.008,.009,.010],
  ['triquetrum',.184,.854,-.002,.009,.008,.009],
  ['pisiform',.182,.854,.010,.005,.006,.005],
  ['trapezium',.226,.839,.001,.009,.008,.009],
  ['trapezoid',.213,.839,-.002,.006,.007,.008],
  ['capitate',.200,.836,-.001,.009,.011,.010],
  ['hamate',.183,.836,-.001,.009,.010,.009],
]
