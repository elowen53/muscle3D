import { Quaternion, Vector3 } from 'three'
import { LOFT_ROWS as rows, LOFT_TURNS as turns } from './shoulder-loft.js'
import { ribEnvelopeOffset } from './scapulothoracic.js'
import { scapulaField } from './scapula.js'
import { ribSectionLift } from './scapular-ribs.hot.js'
import { cervicalCapsuleOffset } from './shoulder-obstacles.hot.js'

const start = new Vector3(), end = new Vector3(), aux = new Vector3(), p = new Vector3()
const tangent = new Vector3(), prior = new Vector3(), b = new Vector3(), n = new Vector3(), span = new Vector3()
const aim = new Vector3(), cross = new Vector3(), transport = new Quaternion()
const lipA = new Vector3(), lipB = new Vector3(), lipC = new Vector3(), grad = new Vector3(), localT = new Vector3(), pushVec = new Vector3()

const halfTurns = turns / 2
const halfStride = halfTurns + 1
const cos = Float64Array.from({ length: halfStride }, (_, i) => Math.cos(2 * Math.PI * i / turns))
const sin = Float64Array.from({ length: halfStride }, (_, i) => Math.sin(2 * Math.PI * i / turns))
const fibres = 7, stride = turns + 1, count = rows + 1
const fibreSin = Float64Array.from({ length: fibres }, (_, f) => .40 + .60 * Math.sin(Math.PI * (f + .5) / fibres))

// Reusable per-bundle scratch buffers (zero heap allocations in hot path).
const ringNBuf = new Float64Array(3 * count)
const ringNTmp = new Float64Array(3 * count)
const ringTBuf = new Float64Array(3 * count)
const ringBBuf = new Float64Array(3 * count)
const thickBuf = new Float64Array(count)
const widthBuf = new Float64Array(count)
const dispRaw = new Float64Array(3 * count)
const dispSmooth = new Float64Array(3 * count)
const ribRaw = new Float64Array(count * fibres)
const ribSmooth = new Float64Array(count * fibres)
const scapPush = new Float64Array(3 * count * fibres)
const scapSmooth = new Float64Array(3 * count * fibres)
const spreadCol = new Float64Array(count)
const magCol = new Float64Array(count)
const dirXCol = new Float64Array(count)
const dirYCol = new Float64Array(count)
const dirZCol = new Float64Array(count)
const rowTmp = new Float64Array(3 * fibres)

const clamp = (x, lo = 0, hi = 1) => Math.min(hi, Math.max(lo, x))
const smooth = x => { x = clamp(x); return x * x * (3 - 2 * x) }
const bellyAt = s => smooth(s / .28) * smooth((1 - s) / .38)
const layerAt = s => smooth(s / .26) * smooth((1 - s) / .38)

export function splatSoftBed(positions, len, soft) {
  const { step, u0, v0, nx, ny, wallZ, raw } = soft
  const inv = 1 / step
  for (let i = 0; i < len; i += 3) {
    const ix = Math.round((positions[i] - u0) * inv)
    const iy = Math.round((positions[i + 1] - v0) * inv)
    if (ix < 0 || iy < 0 || ix >= nx || iy >= ny) continue
    const j = iy * nx + ix
    const bump = wallZ[j] - positions[i + 2]
    if (bump > raw[j]) raw[j] = bump
  }
}

export function smoothSoftBed(soft) {
  const { nx, ny, raw, bump, tmp } = soft
  for (let y = 0; y < ny; y++) {
    const row = y * nx
    for (let x = 0; x < nx; x++) {
      let m = raw[row + x]
      if (x > 0 && raw[row + x - 1] > m) m = raw[row + x - 1]
      if (x + 1 < nx && raw[row + x + 1] > m) m = raw[row + x + 1]
      tmp[row + x] = m
    }
  }
  for (let y = 0; y < ny; y++) {
    const row = y * nx, ym = (y - 1) * nx, yp = (y + 1) * nx
    for (let x = 0; x < nx; x++) {
      let m = tmp[row + x]
      if (y > 0 && tmp[ym + x] > m) m = tmp[ym + x]
      if (y + 1 < ny && tmp[yp + x] > m) m = tmp[yp + x]
      bump[row + x] = m
    }
  }
  for (let pass = 0; pass < 3; pass++) {
    for (let y = 0; y < ny; y++) {
      const row = y * nx
      for (let x = 0; x < nx; x++) {
        const l = x > 0 ? bump[row + x - 1] : bump[row + x]
        const r = x + 1 < nx ? bump[row + x + 1] : bump[row + x]
        tmp[row + x] = .25 * l + .5 * bump[row + x] + .25 * r
      }
    }
    for (let y = 0; y < ny; y++) {
      const ym = y > 0 ? (y - 1) * nx : y * nx
      const yp = y + 1 < ny ? (y + 1) * nx : y * nx
      const row = y * nx
      for (let x = 0; x < nx; x++) {
        const val = .25 * tmp[ym + x] + .5 * tmp[row + x] + .25 * tmp[yp + x]
        bump[row + x] = pass === 0 ? Math.max(val, raw[row + x]) : val
      }
    }
  }
}

function sampleGrid(grid, field, px, py) {
  const x = (px - grid.u0) / grid.step, y = (py - grid.v0) / grid.step
  const i = Math.floor(x), j = Math.floor(y)
  if (i < 0 || j < 0 || i >= grid.nx - 1 || j >= grid.ny - 1) return 0
  const tx = x - i, ty = y - j, r0 = j * grid.nx + i, r1 = r0 + grid.nx
  return (1 - ty) * ((1 - tx) * field[r0] + tx * field[r0 + 1])
    + ty * ((1 - tx) * field[r1] + tx * field[r1 + 1])
}

function bedDepth(beds, field, px, py) {
  const x = (px - beds.u0) / beds.step, y = (py - beds.v0) / beds.step
  const i = Math.floor(x), j = Math.floor(y)
  if (i < 0 || j < 0 || i >= beds.nx - 1 || j >= beds.ny - 1) return NaN
  let depth = 0, weight = 0
  for (let v = 0; v <= 1; v++) for (let u = 0; u <= 1; u++) {
    const z = field[(j + v) * beds.nx + i + u]
    if (!Number.isFinite(z)) continue
    const w = (u ? x - i : 1 - x + i) * (v ? y - j : 1 - y + j)
    depth += w * z; weight += w
  }
  return weight > .01 ? depth / weight : NaN
}

function fastScapulaField(sdf, x, y, z) {
  const fx = (x - sdf.x0) / sdf.step, fy = (y - sdf.y0) / sdf.step, fz = (z - sdf.z0) / sdf.step
  const ix = Math.floor(fx), iy = Math.floor(fy), iz = Math.floor(fz)
  if (ix < 0 || iy < 0 || iz < 0 || ix >= sdf.nx - 1 || iy >= sdf.ny - 1 || iz >= sdf.nz - 1) return .05
  const tx = fx - ix, ty = fy - iy, tz = fz - iz
  const sy = sdf.nx, sz = sdf.nx * sdf.ny, d = sdf.data
  const base = iz * sz + iy * sy + ix
  const c00 = d[base] + tx * (d[base + 1] - d[base])
  const c10 = d[base + sy] + tx * (d[base + sy + 1] - d[base + sy])
  const c01 = d[base + sz] + tx * (d[base + sz + 1] - d[base + sz])
  const c11 = d[base + sz + sy] + tx * (d[base + sz + sy + 1] - d[base + sz + sy])
  const c0 = c00 + ty * (c10 - c00), c1 = c01 + ty * (c11 - c01)
  return c0 + tz * (c1 - c0)
}

function fastScapulaGrad(sdf, x, y, z, out) {
  const h = .0025
  out.set(
    fastScapulaField(sdf, x + h, y, z) - fastScapulaField(sdf, x - h, y, z),
    fastScapulaField(sdf, x, y + h, z) - fastScapulaField(sdf, x, y - h, z),
    fastScapulaField(sdf, x, y, z + h) - fastScapulaField(sdf, x, y, z - h),
  )
}

function footprint(f, out) {
  out.copy(f.point).applyMatrix4(f.matrix)
  if (f.next) out.lerp(aux.copy(f.next.point).applyMatrix4(f.next.matrix), f.w)
}

function avoidBlade(d, pt, scene, clearance) {
  const beds = scene.beds, e = scene.toBlade.elements
  const x = pt.x, y = pt.y, z = pt.z
  const lx = e[0] * x + e[4] * y + e[8] * z + e[12]
  const ly = e[1] * x + e[5] * y + e[9] * z + e[13]
  const mask = sampleGrid(beds, beds.mask, lx, ly)
  if (mask <= 1e-4) return
  const depth = bedDepth(beds, d.route === 'costal' ? beds.costal : beds.dorsal, lx, ly)
  if (!Number.isFinite(depth)) return
  const lz = e[2] * x + e[6] * y + e[10] * z + e[14]
  const delta = depth - lz
  const lift = d.route === 'costal' ? Math.max(0, delta + clearance) : Math.min(0, delta - clearance)
  if (lift !== 0) {
    const scale = lift * mask, bn = scene.bladeNormal
    pt.x += bn.x * scale; pt.y += bn.y * scale; pt.z += bn.z * scale
  }
}

function project(d, pt, s, scene, thick) {
  const w = bellyAt(s), lw = layerAt(s), margin = (thick + .001) * w
  if (d.route === 'costal' || d.route === 'chest') {
    const contact = d.route === 'costal' ? 1 : 1 - smooth((s - .2) / .35)
    const r = Math.hypot(pt.x, pt.z), gap = ribEnvelopeOffset(pt)
    if (r > 1e-7 && gap < margin + d.layer * lw) {
      const scale = 1 + (margin + d.layer * lw - gap) * contact * w / r
      pt.x *= scale; pt.z *= scale
    }
    if (d.route === 'costal') avoidBlade(d, pt, scene, (.0018 + thick) * lw)
    return
  }
  const idx = clamp((pt.y - 1.18) / .002, 0, 249.999), lo = Math.floor(idx), t = idx - lo
  const a = scene.beds.wall[lo], c = scene.beds.wall[lo + 1]
  const width = a[0] + t * (c[0] - a[0]), depth = a[2] + t * (c[2] - a[2])
  if (pt.x < width && d.route !== 'levator') {
    const wallZ = -depth * Math.max(0, 1 - (Math.abs(pt.x) / width) ** 2.4) ** (1 / 2.4)
    const bump = d.mid === 'trap' ? sampleGrid(scene.soft, scene.soft.bump, pt.x, pt.y) : 0
    const targetZ = wallZ - bump
    const extra = bump > .0005 ? .0015 * lw : d.layer * lw
    pt.z -= w * Math.max(0, pt.z - targetZ + margin + extra)
  }
  if (d.route === 'neck' || d.route === 'levator') {
    const lift = margin - cervicalCapsuleOffset(pt.x, pt.y, pt.z)
    if (lift > 0) {
      const r = Math.hypot(pt.x, pt.z + .018) || 1
      pt.x += w * lift * pt.x / r; pt.z += w * lift * (pt.z + .018) / r
    }
  }
  avoidBlade(d, pt, scene, margin + d.layer * lw)
}

function spreadDisp1D(raw, out, radius) {
  let any = false
  for (let j = 1; j < rows; j++) {
    const k = 3 * j, m = Math.hypot(raw[k], raw[k + 1], raw[k + 2])
    magCol[j] = m
    if (m > 1e-9) any = true
  }
  if (!any) { out.fill(0); return }
  magCol[0] = 0; magCol[rows] = 0
  spreadCol[0] = 0; spreadCol[rows] = 0
  const invR = 1 / (radius + 1)
  for (let j = 1; j < rows; j++) {
    let peak = magCol[j], sx = 0, sy = 0, sz = 0
    const lo = Math.max(1, j - radius), hi = Math.min(rows - 1, j + radius)
    for (let k = lo; k <= hi; k++) {
      const m = magCol[k]
      if (m <= 1e-9) continue
      const delta = (k - j) * invR, q1 = 1 - delta * delta, q = q1 * q1
      const cand = m * q
      if (cand > peak) peak = cand
      sx += raw[3 * k] * q; sy += raw[3 * k + 1] * q; sz += raw[3 * k + 2] * q
    }
    spreadCol[j] = peak
    const dl = Math.hypot(sx, sy, sz)
    if (dl > 1e-9) { dirXCol[j] = sx / dl; dirYCol[j] = sy / dl; dirZCol[j] = sz / dl }
    else { dirXCol[j] = 0; dirYCol[j] = 0; dirZCol[j] = 0 }
  }
  out[0] = out[1] = out[2] = 0
  out[3 * rows] = out[3 * rows + 1] = out[3 * rows + 2] = 0
  for (let j = 1; j < rows; j++) {
    const blur = .12 * (spreadCol[Math.max(0, j - 2)] + spreadCol[Math.min(rows, j + 2)])
      + .22 * (spreadCol[j - 1] + spreadCol[j + 1]) + .32 * spreadCol[j]
    const fade = smooth(j / 4) * smooth((rows - j) / 4)
    const mag = Math.max(magCol[j], blur * fade)
    const k = 3 * j
    out[k] = dirXCol[j] * mag; out[k + 1] = dirYCol[j] * mag; out[k + 2] = dirZCol[j] * mag
  }
}

function routeFibre(d, f, scene, rest) {
  footprint(d.O[f], start); footprint(d.I[f], end)
  const base = 3 * f * count, arc = f * count, path = d.path, samples = d.samples
  const sx = start.x, sy = start.y, sz = start.z, ex = end.x, ey = end.y, ez = end.z
  const r0 = Math.hypot(sx, sz), r1 = Math.hypot(ex, ez)
  const a0 = Math.atan2(sz, sx), a1 = Math.atan2(ez, ex)
  const chord = Math.hypot(ex - sx, ey - sy, ez - sz)
  if (rest) d.restChord[f] = chord
  const half = 1.35 * d.halfThickness / clamp((chord / d.restChord[f] - .18) / .82, .65, 1.35)
  const costal = d.route === 'costal'
  for (let j = 0; j < count; j++) {
    const t = j / rows, k = base + 3 * j
    path[k + 1] = sy + (ey - sy) * t
    if (costal) {
      const angle = a0 + t * (a1 - a0), r = r0 + (r1 - r0) * t
      path[k] = r * Math.cos(angle); path[k + 2] = r * Math.sin(angle)
    } else {
      path[k] = sx + (ex - sx) * t; path[k + 2] = sz + (ez - sz) * t
    }
  }
  for (let pass = 0; pass < 2; pass++) {
    dispRaw.fill(0)
    for (let j = 1; j < rows; j++) {
      const k = base + 3 * j
      const bx = path[k], by = path[k + 1], bz = path[k + 2]
      p.set(bx, by, bz)
      project(d, p, j / rows, scene, half)
      dispRaw[3 * j] = p.x - bx; dispRaw[3 * j + 1] = p.y - by; dispRaw[3 * j + 2] = p.z - bz
    }
    spreadDisp1D(dispRaw, dispSmooth, pass === 0 ? 9 : 6)
    for (let j = 1; j < rows; j++) {
      const k = base + 3 * j
      path[k] += dispSmooth[3 * j]; path[k + 1] += dispSmooth[3 * j + 1]; path[k + 2] += dispSmooth[3 * j + 2]
    }
  }
  for (let pass = 0; pass < 2; pass++) {
    for (let j = 1; j < rows; j++) {
      const k = base + 3 * j
      d.next[3 * j] = .5 * path[k] + .25 * (path[k - 3] + path[k + 3])
      d.next[3 * j + 1] = .5 * path[k + 1] + .25 * (path[k - 2] + path[k + 4])
      d.next[3 * j + 2] = .5 * path[k + 2] + .25 * (path[k - 1] + path[k + 5])
    }
    for (let j = 3; j < 3 * rows; j++) path[base + j] = d.next[j]
  }
  let length = 0
  d.arc[arc] = 0
  for (let j = 1; j < count; j++) {
    const k = base + 3 * j
    length += Math.hypot(path[k] - path[k - 3], path[k + 1] - path[k - 2], path[k + 2] - path[k - 1])
    d.arc[arc + j] = length
  }
  if (rest) d.restLength[f] = length
  const tendon = Math.min(.09 * d.restLength[f], .22 * length)
  let segment = 1
  for (let j = 0; j < count; j++) {
    const s = j / rows
    const at = s < .09 ? tendon * s / .09 : s > .91 ? length - tendon * (1 - s) / .09 : tendon + (length - 2 * tendon) * (s - .09) / .82
    while (segment < rows && d.arc[arc + segment] < at) segment++
    const prev = d.arc[arc + segment - 1], t = clamp((at - prev) / Math.max(1e-12, d.arc[arc + segment] - prev))
    const aIdx = base + 3 * (segment - 1), bIdx = base + 3 * segment, dst = 3 * (j * fibres + f)
    samples[dst] = path[aIdx] + (path[bIdx] - path[aIdx]) * t
    samples[dst + 1] = path[aIdx + 1] + (path[bIdx + 1] - path[aIdx + 1]) * t
    samples[dst + 2] = path[aIdx + 2] + (path[bIdx + 2] - path[aIdx + 2]) * t
  }
  return length
}

// Fast O(1) scapula clearance via the cached trilinear SDF table, refining with
// exact scapulaField only near thin processes (coracoid/acromion) on neck bundles.
function fibreScapulaPush(px, py, pz, ringN, ringT, h, scene, margin, exactRefine, outPush) {
  outPush.set(0, 0, 0)
  const e = scene.toScapula.elements
  const lx = e[0] * px + e[4] * py + e[8] * pz + e[12]
  if (lx < .015 || lx > .235) return
  const ly = e[1] * px + e[5] * py + e[9] * pz + e[13]
  if (ly < 1.275 || ly > 1.515) return
  const lz = e[2] * px + e[6] * py + e[10] * pz + e[14]
  if (lz < -.180 || lz > .060) return
  const dnx = (e[0] * ringN.x + e[4] * ringN.y + e[8] * ringN.z) * h
  const dny = (e[1] * ringN.x + e[5] * ringN.y + e[9] * ringN.z) * h
  const dnz = (e[2] * ringN.x + e[6] * ringN.y + e[10] * ringN.z) * h
  lipA.set(lx + dnx, ly + dny, lz + dnz)
  lipB.set(lx - dnx, ly - dny, lz - dnz)
  lipC.set(lx, ly, lz)
  const sdf = scene.beds.sdf
  let da = fastScapulaField(sdf, lipA.x, lipA.y, lipA.z)
  let db = fastScapulaField(sdf, lipB.x, lipB.y, lipB.z)
  let dc = fastScapulaField(sdf, lipC.x, lipC.y, lipC.z)
  const pad = exactRefine ? .0045 : 0
  if (da >= margin + pad && db >= margin + pad && dc >= margin + pad) return
  if (exactRefine) {
    da = scapulaField(lipA.x, lipA.y, lipA.z)
    db = scapulaField(lipB.x, lipB.y, lipB.z)
    dc = scapulaField(lipC.x, lipC.y, lipC.z)
    if (da >= margin && db >= margin && dc >= margin) return
  }
  localT.copy(ringT).applyQuaternion(scene.invScapulaRotation).normalize()
  for (let pass = 0; pass < 6; pass++) {
    let dist = da, q = lipA
    if (db < dist) { dist = db; q = lipB }
    if (dc < dist) { dist = dc; q = lipC }
    if (dist >= margin) break
    if (exactRefine) {
      const eps = .00025
      grad.set(
        scapulaField(q.x + eps, q.y, q.z) - scapulaField(q.x - eps, q.y, q.z),
        scapulaField(q.x, q.y + eps, q.z) - scapulaField(q.x, q.y - eps, q.z),
        scapulaField(q.x, q.y, q.z + eps) - scapulaField(q.x, q.y, q.z - eps),
      )
    } else {
      fastScapulaGrad(sdf, q.x, q.y, q.z, grad)
    }
    const glen = grad.length()
    if (glen < 1e-9) break
    grad.divideScalar(glen)
    grad.addScaledVector(localT, -grad.dot(localT))
    const plen = grad.length()
    if (plen < .08) break
    grad.divideScalar(plen).multiplyScalar(Math.min(.018, (margin - dist + .0002) / Math.max(.32, plen)))
    lipA.add(grad); lipB.add(grad); lipC.add(grad); outPush.add(grad)
    da = exactRefine ? scapulaField(lipA.x, lipA.y, lipA.z) : fastScapulaField(sdf, lipA.x, lipA.y, lipA.z)
    db = exactRefine ? scapulaField(lipB.x, lipB.y, lipB.z) : fastScapulaField(sdf, lipB.x, lipB.y, lipB.z)
    dc = exactRefine ? scapulaField(lipC.x, lipC.y, lipC.z) : fastScapulaField(sdf, lipC.x, lipC.y, lipC.z)
  }
  if (outPush.lengthSq() > 0) outPush.applyQuaternion(scene.scapulaRotation)
}

function smoothScalarFibres(rawBuf, outBuf, radius) {
  const invR = 1 / (radius + 1)
  for (let f = 0; f < fibres; f++) {
    let any = false
    for (let j = 0; j < count; j++) {
      if (rawBuf[j * fibres + f] > 0) { any = true; break }
    }
    if (!any) {
      for (let j = 0; j < count; j++) outBuf[j * fibres + f] = 0
      continue
    }
    spreadCol[0] = 0; spreadCol[rows] = 0
    for (let j = 1; j < rows; j++) {
      let peak = rawBuf[j * fibres + f]
      const lo = Math.max(1, j - radius), hi = Math.min(rows - 1, j + radius)
      for (let k = lo; k <= hi; k++) {
        const delta = (k - j) * invR, q = 1 - delta * delta
        const cand = rawBuf[k * fibres + f] * q * q
        if (cand > peak) peak = cand
      }
      spreadCol[j] = peak
    }
    outBuf[f] = 0; outBuf[rows * fibres + f] = 0
    for (let j = 1; j < rows; j++) {
      const blur = .12 * (spreadCol[Math.max(0, j - 2)] + spreadCol[Math.min(rows, j + 2)])
        + .22 * (spreadCol[j - 1] + spreadCol[j + 1]) + .32 * spreadCol[j]
      const fade = smooth(j / 3) * smooth((rows - j) / 3)
      outBuf[j * fibres + f] = Math.max(rawBuf[j * fibres + f], blur * fade)
    }
  }
}

function smoothVectorFibres(rawBuf, outBuf, radius) {
  const invR = 1 / (radius + 1)
  for (let f = 0; f < fibres; f++) {
    let any = false
    magCol[0] = 0; magCol[rows] = 0
    for (let j = 1; j < rows; j++) {
      const idx = 3 * (j * fibres + f)
      const m = Math.hypot(rawBuf[idx], rawBuf[idx + 1], rawBuf[idx + 2])
      magCol[j] = m
      if (m > 1e-9) any = true
    }
    if (!any) {
      for (let j = 0; j < count; j++) {
        const idx = 3 * (j * fibres + f)
        outBuf[idx] = 0; outBuf[idx + 1] = 0; outBuf[idx + 2] = 0
      }
      continue
    }
    spreadCol[0] = 0; spreadCol[rows] = 0
    for (let j = 1; j < rows; j++) {
      let peak = magCol[j], sx = 0, sy = 0, sz = 0
      const lo = Math.max(1, j - radius), hi = Math.min(rows - 1, j + radius)
      for (let k = lo; k <= hi; k++) {
        const m = magCol[k]
        if (m <= 1e-9) continue
        const delta = (k - j) * invR, q1 = 1 - delta * delta, q = q1 * q1
        const cand = m * q
        if (cand > peak) peak = cand
        const rk = 3 * (k * fibres + f)
        sx += rawBuf[rk] * q; sy += rawBuf[rk + 1] * q; sz += rawBuf[rk + 2] * q
      }
      spreadCol[j] = peak
      const dl = Math.hypot(sx, sy, sz)
      if (dl > 1e-9) { dirXCol[j] = sx / dl; dirYCol[j] = sy / dl; dirZCol[j] = sz / dl }
      else { dirXCol[j] = 0; dirYCol[j] = 0; dirZCol[j] = 0 }
    }
    outBuf[3 * f] = outBuf[3 * f + 1] = outBuf[3 * f + 2] = 0
    const endIdx = 3 * (rows * fibres + f)
    outBuf[endIdx] = outBuf[endIdx + 1] = outBuf[endIdx + 2] = 0
    for (let j = 1; j < rows; j++) {
      const blur = .12 * (spreadCol[Math.max(0, j - 2)] + spreadCol[Math.min(rows, j + 2)])
        + .22 * (spreadCol[j - 1] + spreadCol[j + 1]) + .32 * spreadCol[j]
      const fade = smooth(j / 4) * smooth((rows - j) / 4)
      const mag = Math.max(magCol[j], blur * fade)
      const idx = 3 * (j * fibres + f)
      outBuf[idx] = dirXCol[j] * mag; outBuf[idx + 1] = dirYCol[j] * mag; outBuf[idx + 2] = dirZCol[j] * mag
    }
  }
  // Cross-fibre max-envelope: spreads lift to adjacent fibres without ever reducing peak clearance.
  for (let j = 1; j < rows; j++) {
    const base = 3 * j * fibres
    for (let f = 0; f < fibres; f++) {
      const k = base + 3 * f
      const cx = outBuf[k], cy = outBuf[k + 1], cz = outBuf[k + 2]
      let peak = Math.hypot(cx, cy, cz)
      let sx = cx, sy = cy, sz = cz
      if (f > 0) {
        const lm = base + 3 * (f - 1)
        const lx = outBuf[lm], ly = outBuf[lm + 1], lz = outBuf[lm + 2]
        const ml = Math.hypot(lx, ly, lz) * .65
        if (ml > peak) peak = ml
        sx += lx * .35; sy += ly * .35; sz += lz * .35
      }
      if (f + 1 < fibres) {
        const rm = base + 3 * (f + 1)
        const rx = outBuf[rm], ry = outBuf[rm + 1], rz = outBuf[rm + 2]
        const mr = Math.hypot(rx, ry, rz) * .65
        if (mr > peak) peak = mr
        sx += rx * .35; sy += ry * .35; sz += rz * .35
      }
      const sl = Math.hypot(sx, sy, sz)
      if (sl > 1e-9 && peak > 1e-9) {
        const scale = peak / sl
        rowTmp[3 * f] = sx * scale; rowTmp[3 * f + 1] = sy * scale; rowTmp[3 * f + 2] = sz * scale
      } else {
        rowTmp[3 * f] = 0; rowTmp[3 * f + 1] = 0; rowTmp[3 * f + 2] = 0
      }
    }
    for (let f = 0; f < fibres; f++) {
      const k = base + 3 * f
      outBuf[k] = rowTmp[3 * f]; outBuf[k + 1] = rowTmp[3 * f + 1]; outBuf[k + 2] = rowTmp[3 * f + 2]
    }
  }
}

function buildSmoothFrames(d, samples, lambda, rest, recordRestWidth) {
  const aponeuroticOrigin = d.mid === 'rhomboid' || d.mid === 'trap'
  for (let j = 0; j < count; j++) {
    const s = j / rows, w = bellyAt(s), base = 3 * j * fibres
    const pIdx = 3 * (Math.max(0, j - 1) * fibres + 3)
    const nIdx = 3 * (Math.min(rows, j + 1) * fibres + 3)
    tangent.set(samples[nIdx] - samples[pIdx], samples[nIdx + 1] - samples[pIdx + 1], samples[nIdx + 2] - samples[pIdx + 2]).normalize()
    span.set(samples[base + 18] - samples[base], samples[base + 19] - samples[base + 1], samples[base + 20] - samples[base + 2])
    aim.copy(span).addScaledVector(tangent, -span.dot(tangent))
    const width = aim.length()
    if (j === 0) {
      b.copy(aim).normalize()
      if (width < 1e-6) b.set(0, 0, -1).cross(tangent).normalize()
    } else {
      b.applyQuaternion(transport.setFromUnitVectors(prior, tangent))
      if (width > .0001) {
        aim.divideScalar(width)
        const rotation = Math.atan2(tangent.dot(cross.crossVectors(b, aim)), b.dot(aim))
        b.applyAxisAngle(tangent, clamp(rotation, -.10, .10) * smooth(width / .008))
      }
    }
    prior.copy(tangent)
    n.crossVectors(tangent, b).normalize()
    const k = 3 * j
    ringTBuf[k] = tangent.x; ringTBuf[k + 1] = tangent.y; ringTBuf[k + 2] = tangent.z
    ringBBuf[k] = b.x; ringBBuf[k + 1] = b.y; ringBBuf[k + 2] = b.z
    ringNBuf[k] = n.x; ringNBuf[k + 1] = n.y; ringNBuf[k + 2] = n.z
    if (recordRestWidth && rest) d.restWidth[j] = width
    widthBuf[j] = width
    const originTaper = aponeuroticOrigin ? smooth(s / .30) * smooth((1 - s) / .28) : w
    thickBuf[j] = (.00065 + (d.halfThickness - .00065) * originTaper)
      * (1 + w * (clamp(d.restWidth[j] / Math.max(.0001, width), .78, 1.24) / lambda - 1))
  }
  for (let pass = 0; pass < 6; pass++) {
    for (let j = 0; j < count; j++) {
      const k = 3 * j, km = 3 * Math.max(0, j - 1), kp = 3 * Math.min(rows, j + 1)
      const x = .5 * ringNBuf[k] + .25 * (ringNBuf[km] + ringNBuf[kp])
      const y = .5 * ringNBuf[k + 1] + .25 * (ringNBuf[km + 1] + ringNBuf[kp + 1])
      const z = .5 * ringNBuf[k + 2] + .25 * (ringNBuf[km + 2] + ringNBuf[kp + 2])
      const inv = 1 / (Math.hypot(x, y, z) || 1)
      ringNTmp[k] = x * inv; ringNTmp[k + 1] = y * inv; ringNTmp[k + 2] = z * inv
    }
    ringNBuf.set(ringNTmp)
  }
  for (let j = 0; j < count; j++) {
    const k = 3 * j
    const tx = ringTBuf[k], ty = ringTBuf[k + 1], tz = ringTBuf[k + 2]
    const nx = ringNBuf[k], ny = ringNBuf[k + 1], nz = ringNBuf[k + 2]
    let bx = ny * tz - nz * ty, by = nz * tx - nx * tz, bz = nx * ty - ny * tx
    const inv = 1 / (Math.hypot(bx, by, bz) || 1)
    ringBBuf[k] = bx * inv; ringBBuf[k + 1] = by * inv; ringBBuf[k + 2] = bz * inv
  }
}

export function fillScapularRibbon(d, scene, out, rest = false) {
  let length = 0
  for (let f = 0; f < fibres; f++) {
    const l = routeFibre(d, f, scene, rest)
    if (f === 3) length = l
  }
  const neutral = d.restLength[3], lambda = clamp((length - .18 * neutral) / (.82 * neutral), .72, 1.35)
  const samples = d.samples
  const checkRibs = d.route === 'costal' || d.route === 'chest'

  buildSmoothFrames(d, samples, lambda, rest, true)

  // Apply collinear minimum-width boost before scapula clearance so widening
  // during overhead elevation can never push a lateral sidewall into bone.
  for (let j = 1; j < rows; j++) {
    const s = j / rows, w = bellyAt(s)
    const boost = Math.max(0, .45 * d.restWidth[j] - widthBuf[j]) * w
    if (boost <= 0) continue
    const base = 3 * j * fibres, rk = 3 * j
    const bx = ringBBuf[rk], by = ringBBuf[rk + 1], bz = ringBBuf[rk + 2]
    for (let f = 0; f < fibres; f++) {
      const sp = (f / (fibres - 1) - .5) * boost, k = base + 3 * f
      samples[k] += bx * sp; samples[k + 1] += by * sp; samples[k + 2] += bz * sp
    }
  }

  const exactNeck = d.route === 'neck'
  const neckExtra = exactNeck ? .0038 : 0
  scapPush.fill(0)
  for (let j = 1; j < rows; j++) {
    const s = j / rows, w = bellyAt(s), base = 3 * j * fibres, th = thickBuf[j]
    const margin = .0018 + .0010 * w + neckExtra
    const rk = 3 * j
    tangent.set(ringTBuf[rk], ringTBuf[rk + 1], ringTBuf[rk + 2])
    n.set(ringNBuf[rk], ringNBuf[rk + 1], ringNBuf[rk + 2])
    for (let f = 0; f < fibres; f++) {
      const k = base + 3 * f
      const h = exactNeck ? th + .0008 : th * fibreSin[f] + .0006
      fibreScapulaPush(samples[k], samples[k + 1], samples[k + 2], n, tangent, h, scene, margin, exactNeck, pushVec)
      scapPush[k] = pushVec.x; scapPush[k + 1] = pushVec.y; scapPush[k + 2] = pushVec.z
    }
  }
  smoothVectorFibres(scapPush, scapSmooth, 6)
  for (let j = 1; j < rows; j++) {
    const base = 3 * j * fibres
    for (let f = 0; f < fibres; f++) {
      const k = base + 3 * f
      samples[k] += scapSmooth[k]; samples[k + 1] += scapSmooth[k + 1]; samples[k + 2] += scapSmooth[k + 2]
    }
  }

  if (checkRibs) {
    ribRaw.fill(0)
    const costal = d.route === 'costal'
    for (let j = 1; j < rows; j++) {
      const base = 3 * j * fibres, th = thickBuf[j]
      for (let f = 0; f < fibres; f++) {
        const k = base + 3 * f
        const sx = samples[k], sy = samples[k + 1], sz = samples[k + 2]
        const h = th * fibreSin[f]
        p.set(sx, sy, sz)
        const env = ribEnvelopeOffset(p)
        if (env < h + .012) {
          let lift = ribSectionLift(sx, sy, sz, scene.ribs, h + .0006)
          if (costal && env < h + .0008) lift = Math.max(lift, h + .0008 - env)
          ribRaw[j * fibres + f] = lift
        }
      }
    }
    smoothScalarFibres(ribRaw, ribSmooth, 6)
    for (let j = 1; j < rows; j++) {
      const base = 3 * j * fibres
      for (let f = 0; f < fibres; f++) {
        const lift = ribSmooth[j * fibres + f]
        if (lift <= 0) continue
        const k = base + 3 * f
        const r = Math.hypot(samples[k], samples[k + 2])
        if (r > 1e-7) { samples[k] += samples[k] / r * lift; samples[k + 2] += samples[k + 2] / r * lift }
      }
    }
    if (costal) {
      scapPush.fill(0)
      for (let j = 1; j < rows; j++) {
        const s = j / rows, w = bellyAt(s), base = 3 * j * fibres, th = thickBuf[j]
        const rk = 3 * j
        tangent.set(ringTBuf[rk], ringTBuf[rk + 1], ringTBuf[rk + 2])
        n.set(ringNBuf[rk], ringNBuf[rk + 1], ringNBuf[rk + 2])
        for (let f = 0; f < fibres; f++) {
          const k = base + 3 * f
          fibreScapulaPush(samples[k], samples[k + 1], samples[k + 2], n, tangent, th * fibreSin[f] + .0005, scene, .0014 + .0008 * w, false, pushVec)
          scapPush[k] = pushVec.x; scapPush[k + 1] = pushVec.y; scapPush[k + 2] = pushVec.z
        }
      }
      smoothVectorFibres(scapPush, scapSmooth, 6)
      for (let j = 1; j < rows; j++) {
        const base = 3 * j * fibres
        for (let f = 0; f < fibres; f++) {
          const k = base + 3 * f
          samples[k] += scapSmooth[k]; samples[k + 1] += scapSmooth[k + 1]; samples[k + 2] += scapSmooth[k + 2]
        }
      }
    }
  }

  buildSmoothFrames(d, samples, lambda, rest, false)

  // Pass 3: direct scalar writes (zero polymorphic Vector3.toArray overhead).
  const bladeWidth = d.route === 'costal' ? .016 : d.route === 'chest' ? .012 : 0
  const isLevator = d.route === 'levator'
  for (let j = 0; j < count; j++) {
    const s = j / rows, base = 3 * j * fibres, rk = 3 * j
    const cx = samples[base + 9], cy = samples[base + 10], cz = samples[base + 11]
    const tx = ringTBuf[rk], ty = ringTBuf[rk + 1], tz = ringTBuf[rk + 2]
    const bx = ringBBuf[rk], by = ringBBuf[rk + 1], bz = ringBBuf[rk + 2]
    const nx = ringNBuf[rk], ny = ringNBuf[rk + 1], nz = ringNBuf[rk + 2]
    const extraSpan = bladeWidth * Math.sin(Math.PI * s) ** 1.5
    const thickness = thickBuf[j]
    const levScale = isLevator ? -.24 * smooth(s / .32) * smooth((1 - s) / .34) : 0
    const idx = j * stride

    for (let a = 0; a <= halfTurns; a++) {
      const u = (1 + cos[a]) * .5, kf = u * (fibres - 1), i = Math.min(fibres - 2, Math.floor(kf)), frac = kf - i
      const ia = base + 3 * i, ib = ia + 3
      let px = samples[ia] + (samples[ib] - samples[ia]) * frac
      let py = samples[ia + 1] + (samples[ib + 1] - samples[ia + 1]) * frac
      let pz = samples[ia + 2] + (samples[ib + 2] - samples[ia + 2]) * frac
      if (levScale !== 0) {
        const dx = px - cx, dy = py - cy, dz = pz - cz
        const along = dx * tx + dy * ty + dz * tz
        px += (dx - tx * along) * levScale
        py += (dy - ty * along) * levScale
        pz += (dz - tz * along) * levScale
      }
      const sp = (u - .5) * extraSpan
      px += bx * sp; py += by * sp; pz += bz * sp
      const h = sin[a] * thickness
      const hx = nx * h, hy = ny * h, hz = nz * h
      const oA = 3 * (idx + a)
      out[oA] = px + hx; out[oA + 1] = py + hy; out[oA + 2] = pz + hz
      if (a !== halfTurns) {
        const oB = 3 * (idx + turns - a)
        out[oB] = px - hx; out[oB + 1] = py - hy; out[oB + 2] = pz - hz
      }
    }
  }

  const sideVertices = count * stride
  for (let endIdx = 0; endIdx < 2; endIdx++) for (let a = 0; a < turns; a++) {
    const src = 3 * (endIdx * rows * stride + a), dst = 3 * (sideVertices + endIdx * turns + a)
    out[dst] = out[src]; out[dst + 1] = out[src + 1]; out[dst + 2] = out[src + 2]
  }
}
