import { Vector3 } from 'three'
import { armBoneField } from './arm-bones.js'
import { SCAPULA_REST, SHOULDER } from './scapula-frame.js'
import { buildScapula, scapulaField } from './scapula.js'
import { tprof } from './anatomy-surfaces.js'

// Rasterize both sides of the actual blade once in its u,v frame, then smoothly
// extrapolate a feathered halo so crossing the blade silhouette never creates a
// height cliff. Also cache a 5 mm trilinear SDF table for broad-phase clearance.
const step = .0025, u0 = -.13, v0 = -.14, nx = 85, ny = 83
const sdfStep = .004, sdfX0 = .015, sdfY0 = 1.275, sdfZ0 = -.180
const sdfNx = 56, sdfNy = 61, sdfNz = 61
const humStep = .0035, humX0 = .150, humY0 = 1.280, humZ0 = -.060
const humNx = 34, humNy = 62, humNz = 35
let cached, cachedHumerus

export function accumulateBed(local, idx, grid) {
  const { step: h, u0: ox, v0: oy, nx: w, ny: ht, dorsal, costal } = grid
  for (let i = 0; i < idx.length; i += 3) {
    const a = 3 * idx[i], b = 3 * idx[i + 1], c = 3 * idx[i + 2]
    const ax = local[a], ay = local[a + 1], bx = local[b], by = local[b + 1], cx = local[c], cy = local[c + 1]
    const det = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    if (Math.abs(det) < 1e-15) continue
    for (let y = Math.max(0, Math.ceil((Math.min(ay, by, cy) - oy) / h)); y <= Math.min(ht - 1, (Math.max(ay, by, cy) - oy) / h); y++) {
      for (let x = Math.max(0, Math.ceil((Math.min(ax, bx, cx) - ox) / h)); x <= Math.min(w - 1, (Math.max(ax, bx, cx) - ox) / h); x++) {
        const dx = ox + x * h - ax, dy = oy + y * h - ay
        const s = (dx * (cy - ay) - dy * (cx - ax)) / det, t = ((bx - ax) * dy - (by - ay) * dx) / det
        if (s < 0 || t < 0 || s + t > 1) continue
        const z = local[a + 2] + s * (local[b + 2] - local[a + 2]) + t * (local[c + 2] - local[a + 2]), j = y * w + x
        dorsal[j] = Math.min(dorsal[j], z)
        if (costal) costal[j] = Math.max(costal[j], z)
      }
    }
  }
}

function featherBladeBeds(dorsal, costal, w, ht) {
  const n = w * ht
  const mask = new Float32Array(n)
  const inside = new Uint8Array(n)
  for (let i = 0; i < n; i++) {
    if (Number.isFinite(dorsal[i])) { mask[i] = 1; inside[i] = 1 }
  }
  // Extrapolate dorsal/costal depths into a 6-cell (15 mm) smooth halo around the blade.
  const nextD = new Float32Array(dorsal), nextC = new Float32Array(costal)
  for (let pass = 0; pass < 6; pass++) {
    nextD.set(dorsal); nextC.set(costal)
    for (let y = 0; y < ht; y++) {
      for (let x = 0; x < w; x++) {
        const j = y * w + x
        if (Number.isFinite(dorsal[j])) continue
        let sd = 0, sc = 0, cnt = 0
        for (const [dx, dy] of [[-1, 0], [1, 0], [0, -1], [0, 1]]) {
          const xx = x + dx, yy = y + dy
          if (xx < 0 || yy < 0 || xx >= w || yy >= ht) continue
          const k = yy * w + xx
          if (!Number.isFinite(dorsal[k])) continue
          sd += dorsal[k]; sc += costal[k]; cnt++
        }
        if (cnt > 0) { nextD[j] = sd / cnt; nextC[j] = sc / cnt }
      }
    }
    dorsal.set(nextD); costal.set(nextC)
  }
  // Smoothly decay mask outside the actual blade silhouette while keeping interior = 1.
  const tmp = new Float32Array(n)
  for (let pass = 0; pass < 6; pass++) {
    for (let y = 0; y < ht; y++) {
      for (let x = 0; x < w; x++) {
        const j = y * w + x
        if (inside[j]) { tmp[j] = 1; continue }
        const l = x > 0 ? mask[j - 1] : 0, r = x + 1 < w ? mask[j + 1] : 0
        const d = y > 0 ? mask[j - w] : 0, u = y + 1 < ht ? mask[j + w] : 0
        tmp[j] = .2 * (mask[j] + l + r + d + u)
      }
    }
    mask.set(tmp)
  }
  return mask
}

function buildScapulaSdfTable() {
  const data = new Float32Array(sdfNx * sdfNy * sdfNz)
  let ptr = 0
  for (let iz = 0; iz < sdfNz; iz++) {
    const z = sdfZ0 + iz * sdfStep
    for (let iy = 0; iy < sdfNy; iy++) {
      const y = sdfY0 + iy * sdfStep
      for (let ix = 0; ix < sdfNx; ix++) {
        data[ptr++] = scapulaField(sdfX0 + ix * sdfStep, y, z)
      }
    }
  }
  return { x0: sdfX0, y0: sdfY0, z0: sdfZ0, step: sdfStep, nx: sdfNx, ny: sdfNy, nz: sdfNz, data }
}

// Precompute a 3 mm trilinear SDF table covering the humeral head, tubercles,
// bicipital groove and proximal shaft for fast cuff and teres major clearance.
export function humerusSdfTable() {
  if (cachedHumerus) return cachedHumerus
  const data = new Float32Array(humNx * humNy * humNz)
  let ptr = 0
  for (let iz = 0; iz < humNz; iz++) {
    const z = humZ0 + iz * humStep
    for (let iy = 0; iy < humNy; iy++) {
      const y = humY0 + iy * humStep
      for (let ix = 0; ix < humNx; ix++) {
        data[ptr++] = armBoneField('humerus', humX0 + ix * humStep, y, z)
      }
    }
  }
  cachedHumerus = { x0: humX0, y0: humY0, z0: humZ0, step: humStep, nx: humNx, ny: humNy, nz: humNz, data }
  return cachedHumerus
}

export function createSoftBed(wall) {
  const h = .008, ox = -.01, oy = 1.18, w = 34, ht = 66
  const wallZ = new Float32Array(w * ht)
  for (let y = 0; y < ht; y++) {
    const py = oy + y * h
    const idx = Math.max(0, Math.min(249.999, (py - 1.18) / .002))
    const lo = Math.floor(idx), t = idx - lo
    const a = wall[lo], c = wall[lo + 1]
    const width = a[0] + t * (c[0] - a[0]), depth = a[2] + t * (c[2] - a[2])
    for (let x = 0; x < w; x++) {
      const px = ox + x * h
      wallZ[y * w + x] = px < width
        ? -depth * Math.max(0, 1 - (Math.abs(px) / width) ** 2.4) ** (1 / 2.4)
        : 0
    }
  }
  return {
    step: h, u0: ox, v0: oy, nx: w, ny: ht, wallZ,
    bump: new Float32Array(w * ht),
    raw: new Float32Array(w * ht),
    tmp: new Float32Array(w * ht),
  }
}

export function scapularBeds() {
  if (cached) return cached
  const origin = new Vector3(...SHOULDER.bladeOrigin), inverse = SCAPULA_REST.clone().invert()
  const { b, idx } = buildScapula(), p = new Vector3(), local = new Float64Array(b.length)
  for (let i = 0; i < b.length; i += 3) p.fromArray(b, i).sub(origin).applyQuaternion(inverse).toArray(local, i)
  const dorsal = new Float32Array(nx * ny).fill(Infinity), costal = new Float32Array(nx * ny).fill(-Infinity)
  const wall = Array.from({ length: 251 }, (_, i) => tprof(1.18 + i * .002))
  const grid = { step, u0, v0, nx, ny, dorsal, costal, wall }
  accumulateBed(local, idx, grid)
  grid.mask = featherBladeBeds(dorsal, costal, nx, ny)
  grid.sdf = buildScapulaSdfTable()
  cached = grid
  return cached
}
