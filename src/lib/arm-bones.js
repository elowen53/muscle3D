import { BufferAttribute, BufferGeometry } from 'three'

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
  const t = u * u * (3 - 2 * u)
  const cx = a[1] + (b[1] - a[1]) * t, cz = a[2] + (b[2] - a[2]) * t
  const rx = a[3] + (b[3] - a[3]) * t, rz = a[4] + (b[4] - a[4]) * t
  const radial = (Math.hypot((x - cx) / rx, (z - cz) / rz) - 1) * Math.min(rx, rz)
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

const HUMERAL_LANDMARKS = [
  [.200,1.430,0,.023,.022,.0215],
  [.221,1.423,-.003,.012,.017,.013],
  [.211,1.416,.014,.010,.012,.008],
  [.212,1.290,.001,.0045,.024,.008], // deltoid tuberosity
  [.174,1.141,-.001,.009,.009,.010], // medial epicondyle
  [.227,1.140,-.001,.007,.008,.009], // lateral epicondyle
  [.219,1.130,.002,.012,.012,.012], // capitulum
]
const HUMERAL_FOSSAE = [
  [.221,1.414,.018,.004,.024,.006],
  [.191,1.153,-.021,.017,.020,.015],
  [.191,1.153,.012,.014,.016,.017],
  [.218,1.153,.013,.012,.014,.016],
]

// Avoid constructing landmark arrays or spreading argument lists on each cuff contact.
function boneEllipsoid(e, x, y, z) {
  return ellipsoid(x, y, z, e[0], e[1], e[2], e[3], e[4], e[5])
}

export function armBoneField(name, x, y, z) {
  if (name === 'humerus') {
    let d = shaft(HUMERAL_SHAFT, x, y, z)
    // Medially offset head, surgical neck, lateral greater/anterior lesser tubercles.
    for (const e of HUMERAL_LANDMARKS) d = blend(d, boneEllipsoid(e, x, y, z))
    // Pulley-shaped trochlea, centred on the existing flexion axis.
    const u = clamp((x - .180) / .023), radius = .0115 + .0035 * Math.pow(2 * u - 1, 2)
    const trochlea = Math.max(Math.hypot(y - 1.13, z) - radius, .180 - x, x - .203)
    d = blend(d, trochlea, .002)
    // Intertubercular groove and posterior/anterior fossae remain depressions.
    for (const e of HUMERAL_FOSSAE) d = Math.max(d, -boneEllipsoid(e, x, y, z))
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
//
// For a field with a known gradient bound, refine blocks only where a zero
// crossing is possible. Other fields need sampling at every grid vertex.
const SURFACE_BLOCK = 16
const TETRAHEDRA = [[0,1,3,7],[0,3,2,7],[0,2,6,7],[0,6,4,7],[0,4,5,7],[0,5,1,7]]
export function surface(field, min, max, spacing = .0018, gradientBound = Infinity) {
  const count = min.map((v, i) => Math.ceil((max[i] - v) / spacing) + 1)
  const [nx, ny, nz] = count, step = min.map((v,i) => (max[i] - v) / (count[i] - 1))
  const [sx, sy, sz] = step, [mx, my, mz] = min, nxy = nx * ny
  const prune = Number.isFinite(gradientBound) && gradientBound > 0
  const values = new Float32Array(nx * ny * nz)
  if (prune) values.fill(NaN)
  const index = (x,y,z) => x + nx * (y + ny * z)
  const sample = (x,y,z) => {
    const id = index(x,y,z)
    if (prune && !Number.isNaN(values[id])) return values[id]
    const value = field(mx + x * sx, my + y * sy, mz + z * sz)
    // Keep crossings away from exact grid corners before Float32 conversion.
    values[id] = Math.abs(value) < 1e-6 ? (value < 0 ? -1e-6 : 1e-6) : value
    return values[id]
  }
  // Cells (indexed by their minimum corner) that may straddle the surface.
  const active = prune ? new Uint8Array(values.length) : null
  const refine = (x0,y0,z0,size) => {
    const x1 = Math.min(x0 + size, nx - 1), y1 = Math.min(y0 + size, ny - 1), z1 = Math.min(z0 + size, nz - 1)
    if (x1 <= x0 || y1 <= y0 || z1 <= z0) return
    if (size === 1) {
      sample(x0,y0,z0); sample(x1,y0,z0); sample(x0,y1,z0); sample(x1,y1,z0)
      sample(x0,y0,z1); sample(x1,y0,z1); sample(x0,y1,z1); sample(x1,y1,z1)
      active[x0 + nx * (y0 + ny * z0)] = 1
      return
    }
    const a = sample(x0,y0,z0), corners = [sample(x1,y0,z0),sample(x0,y1,z0),sample(x1,y1,z0),sample(x0,y0,z1),sample(x1,y0,z1),sample(x0,y1,z1),sample(x1,y1,z1)]
    let low = Math.abs(a), same = true
    for (const c of corners) { if ((c < 0) !== (a < 0)) same = false; low = Math.min(low, Math.abs(c)) }
    // Every point of the block lies within half a diagonal of some corner.
    const halfDiagonal = .5 * Math.hypot((x1 - x0) * sx, (y1 - y0) * sy, (z1 - z0) * sz)
    if (same && low > gradientBound * halfDiagonal + 1e-6) return
    const half = size >> 1
    for (let dz = 0; dz < size; dz += half) for (let dy = 0; dy < size; dy += half) for (let dx = 0; dx < size; dx += half)
      refine(x0 + dx, y0 + dy, z0 + dz, half)
  }
  if (prune) {
    for (let z=0;z<nz-1;z+=SURFACE_BLOCK) for (let y=0;y<ny-1;y+=SURFACE_BLOCK) for (let x=0;x<nx-1;x+=SURFACE_BLOCK) refine(x,y,z,SURFACE_BLOCK)
  } else {
    for (let z=0;z<nz;z++) for (let y=0;y<ny;y++) for (let x=0;x<nx;x++) sample(x,y,z)
  }

  let positions = new Float64Array(3 * 65536), vertexCount = 0, indices = new Uint32Array(3 * 65536), indexCount = 0
  const edges = new Map(), total = values.length
  function crossing(a,b) {
    if (a > b) { const t = a; a = b; b = t }
    const key = a * total + b
    const known = edges.get(key)
    if (known !== undefined) return known
    const t = values[a] / (values[a] - values[b])
    const ax = mx + a % nx * sx, ay = my + Math.floor(a / nx) % ny * sy, az = mz + Math.floor(a / nxy) * sz
    const bx = mx + b % nx * sx, by = my + Math.floor(b / nx) % ny * sy, bz = mz + Math.floor(b / nxy) * sz
    if (3 * vertexCount + 3 > positions.length) { const grown = new Float64Array(positions.length * 2); grown.set(positions); positions = grown }
    const p = 3 * vertexCount
    positions[p] = ax + (bx - ax) * t; positions[p + 1] = ay + (by - ay) * t; positions[p + 2] = az + (bz - az) * t
    edges.set(key, vertexCount)
    return vertexCount++
  }
  function triangle(a,b,c,ox,oy,oz) {
    const pa = 3 * a, pb = 3 * b, pc = 3 * c
    const qx = positions[pb] - positions[pa], qy = positions[pb + 1] - positions[pa + 1], qz = positions[pb + 2] - positions[pa + 2]
    const rx = positions[pc] - positions[pa], ry = positions[pc + 1] - positions[pa + 1], rz = positions[pc + 2] - positions[pa + 2]
    const facing = 0 + (qy*rz-qz*ry)*ox + (qz*rx-qx*rz)*oy + (qx*ry-qy*rx)*oz
    if (indexCount + 3 > indices.length) { const grown = new Uint32Array(indices.length * 2); grown.set(indices); indices = grown }
    indices[indexCount++] = a
    if (facing > 0) { indices[indexCount++] = b; indices[indexCount++] = c }
    else { indices[indexCount++] = c; indices[indexCount++] = b }
  }
  const cube = new Array(8), inside = [0,0,0,0], outside = [0,0,0,0]
  for(let z=0;z<nz-1;z++) for(let y=0;y<ny-1;y++) for(let x=0;x<nx-1;x++) {
    const base = index(x,y,z)
    if (active && !active[base]) continue
    cube[0]=base;cube[1]=base+1;cube[2]=base+nx;cube[3]=base+nx+1
    cube[4]=base+nxy;cube[5]=base+nxy+1;cube[6]=base+nxy+nx;cube[7]=base+nxy+nx+1
    let negative = 0
    for (let k = 0; k < 8; k++) if (values[cube[k]] < 0) negative++
    if (negative === 0 || negative === 8) continue
    for(const tet of TETRAHEDRA) {
      let ni = 0, no = 0
      for (let k = 0; k < 4; k++) { const id = cube[tet[k]]; if (values[id] < 0) inside[ni++] = id; else outside[no++] = id }
      if(!ni||!no) continue
      const i0 = inside[0], o0 = outside[0]
      const ox = (mx + o0 % nx * sx) - (mx + i0 % nx * sx)
      const oy = (my + Math.floor(o0 / nx) % ny * sy) - (my + Math.floor(i0 / nx) % ny * sy)
      const oz = (mz + Math.floor(o0 / nxy) * sz) - (mz + Math.floor(i0 / nxy) * sz)
      if(ni===2) {
        const a = crossing(inside[0],outside[0]), b = crossing(inside[0],outside[1]), c = crossing(inside[1],outside[1]), d = crossing(inside[1],outside[0])
        triangle(a,b,c,ox,oy,oz);triangle(a,c,d,ox,oy,oz)
      } else if (ni===1) {
        const s = inside[0]
        triangle(crossing(s,outside[0]),crossing(s,outside[1]),crossing(s,outside[2]),ox,oy,oz)
      } else {
        const s = outside[0]
        triangle(crossing(s,inside[0]),crossing(s,inside[1]),crossing(s,inside[2]),ox,oy,oz)
      }
    }
  }
  const geometry = new BufferGeometry()
  geometry.setAttribute('position',new BufferAttribute(Float32Array.from(positions.subarray(0, 3 * vertexCount)),3))
  const used = indices.subarray(0, indexCount)
  geometry.setIndex(new BufferAttribute(vertexCount > 65535 ? used.slice() : Uint16Array.from(used), 1))
  geometry.computeVertexNormals();geometry.computeBoundingBox();geometry.computeBoundingSphere()
  return geometry
}

let templates
export function buildArmBones() {
  // Allow for the changing shaft centre and radii as well as the SDF primitives.
  const gradientBound = 5
  templates ??= [
    {name:'humerus',segment:'uarm',min:[.160,1.110,-.030],max:[.238,1.457,.030]},
    {name:'radius',segment:'elbow',min:[.185,.855,-.020],max:[.239,1.121,.020]},
    {name:'ulna',segment:'elbow',min:[.168,.865,-.033],max:[.209,1.158,.023]},
  ].map(spec=>({...spec,geometry:surface((...p)=>armBoneField(spec.name,...p),spec.min,spec.max,spec.name==='ulna'?.0012:.0018,gradientBound)}))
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
