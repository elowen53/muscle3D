import { sampleSdf, clearRoundedCuff } from './cuff-contact.hot.js'
import { Matrix4, Quaternion, Vector3 } from 'three'
import { armBoneField } from './arm-bones.js'
import { scapulaField } from './scapula.js'
import { armSwing } from './shoulder-kinematics.js'
import { LOFT_ROWS as rows, LOFT_TURNS as turns, shoulderLoftTopology } from './shoulder-loft.js'

export const fibreCount = 7
const count = rows + 1, middle = (fibreCount - 1) / 2, stride = turns + 1, halfTurns = turns / 2
const clamp = (x, a, b) => Math.max(a, Math.min(b, x))
const smooth = x => { const t = clamp(x, 0, 1); return t * t * (3 - 2 * t) }

const seed = new Vector3(), chord = new Vector3(), span = new Vector3(), width = new Vector3()
const tangent = new Vector3(), lastTangent = new Vector3(), normal = new Vector3()
const grad = new Vector3(), pref = new Vector3(), localT = new Vector3(), localP = new Vector3()
const localPref = new Vector3(), lipA = new Vector3(), lipB = new Vector3(), lipC = new Vector3()
const midPt = new Vector3(), pushVec = new Vector3(), endSpan = new Vector3()
const identity = new Quaternion(), rot = new Quaternion(), invRot = new Quaternion()
const swing = new Quaternion(), half = new Quaternion(), turn = new Quaternion()
const inverse = new Matrix4()

const sin = new Float64Array(halfTurns + 1), acrossTable = new Float64Array(halfTurns + 1)
for (let a = 0; a <= halfTurns; a++) {
  const k = 2 * Math.PI * a / turns
  sin[a] = a === halfTurns ? 0 : Math.sin(k)
  acrossTable[a] = (1 + Math.cos(k)) * .5
}
const { sideVertexCount } = shoulderLoftTopology

// Reusable module-level scratch buffers (zero per-frame heap allocations).
const ringTBuf = new Float64Array(3 * count)
const ringBBuf = new Float64Array(3 * count)
const ringNBuf = new Float64Array(3 * count)
const ringNTmp = new Float64Array(3 * count)
const widthBuf = new Float64Array(count)
const thickBuf = new Float64Array(count)
const sheetBuf = new Float64Array(3 * fibreCount * count)
const dispBuf = new Float64Array(3 * fibreCount * count)
const dispTmp = new Float64Array(3 * fibreCount * count)
const arcBuf = new Float64Array(count)
const fibreExp = new Float64Array(fibreCount)
const bVals = new Float64Array(fibreCount)
const tVals = new Float64Array(fibreCount)
const nVals = new Float64Array(fibreCount)

// Fast O(1) trilinear lookup and gradient on precomputed 3D bone SDF tables.
function sampleSdfGrad(sdf, x, y, z, out) {
  const h = sdf.step * .5
  out.set(
    sampleSdf(sdf, x + h, y, z) - sampleSdf(sdf, x - h, y, z),
    sampleSdf(sdf, x, y + h, z) - sampleSdf(sdf, x, y - h, z),
    sampleSdf(sdf, x, y, z + h) - sampleSdf(sdf, x, y, z - h),
  )
}

// Guard gradients against flipping to the wrong anatomical side of thin scapular walls.
function applyScapCompartmentGuard(mid, pt, face) {
  if (mid === 'supra') {
    // Keep supraspinatus tendon above the glenoid/spine floor, and once near the top of the
    // fossa redirect upward pushes anteriorly (+Z) into the open subacromial passage so it
    // never pokes above the scapular spine through the trapezius.
    if (pt.y < 1.450 && grad.y < .15) grad.y = .55
    if (pt.y > 1.474 && grad.y > 0) {
      grad.z += grad.y * .85
      grad.y *= .20
    }
    return
  }
  if (mid === 'subscap') {
    // Pass strictly anterior/inferior to the coracoid process and anterior to the scapula blade.
    if (pt.x > .135 && pt.y > 1.420 && grad.y > .10) {
      grad.y = -.28
      grad.addScaledVector(face, .85)
    }
  }
  const dotF = grad.x * face.x + grad.y * face.y + grad.z * face.z
  if (dotF < .32) grad.addScaledVector(face, .88 - dotF)
}

function projectScapula(pt, sdf, mid, face, tx, ty, tz, margin, exact) {
  let d = sampleSdf(sdf, pt.x, pt.y, pt.z)
  if (exact) {
    if (d >= margin + .007) return false
    d = scapulaField(pt.x, pt.y, pt.z)
  }
  if (d >= margin) return false
  if (exact) {
    const e = .00025
    grad.set(
      scapulaField(pt.x + e, pt.y, pt.z) - scapulaField(pt.x - e, pt.y, pt.z),
      scapulaField(pt.x, pt.y + e, pt.z) - scapulaField(pt.x, pt.y - e, pt.z),
      scapulaField(pt.x, pt.y, pt.z + e) - scapulaField(pt.x, pt.y, pt.z - e),
    )
  } else {
    sampleSdfGrad(sdf, pt.x, pt.y, pt.z, grad)
  }
  const glen = grad.length()
  if (glen > 1e-9) grad.divideScalar(glen)
  else grad.copy(face)
  applyScapCompartmentGuard(mid, pt, face)
  const g2 = grad.length()
  if (g2 > 1e-9) grad.divideScalar(g2)
  const dotT = grad.x * tx + grad.y * ty + grad.z * tz
  grad.x -= tx * dotT; grad.y -= ty * dotT; grad.z -= tz * dotT
  let plen = grad.length()
  if (plen < .18) {
    grad.copy(face)
    const ft = grad.x * tx + grad.y * ty + grad.z * tz
    grad.x -= tx * ft; grad.y -= ty * ft; grad.z -= tz * ft
    plen = grad.length()
    if (plen < .10) return false
  }
  const step = Math.min(.016, (margin - d + .0003) / Math.max(.40, plen))
  pt.x += grad.x * (step / plen)
  pt.y += grad.y * (step / plen)
  pt.z += grad.z * (step / plen)
  if (exact) {
    const d2 = scapulaField(pt.x, pt.y, pt.z)
    if (d2 < margin) {
      const s2 = Math.min(.012, (margin - d2 + .0003) / Math.max(.45, plen))
      pt.x += grad.x * (s2 / plen)
      pt.y += grad.y * (s2 / plen)
      pt.z += grad.z * (s2 / plen)
    }
  }
  return true
}

function projectHumerus(pt, sdf, mid, lPref, ltx, lty, ltz, margin, exact) {
  let d = sampleSdf(sdf, pt.x, pt.y, pt.z)
  if (exact) {
    if (d >= margin + .0035) return false
    d = armBoneField('humerus', pt.x, pt.y, pt.z)
  }
  if (d >= margin) return false
  if (exact) {
    const e = .00025
    grad.set(
      armBoneField('humerus', pt.x + e, pt.y, pt.z) - armBoneField('humerus', pt.x - e, pt.y, pt.z),
      armBoneField('humerus', pt.x, pt.y + e, pt.z) - armBoneField('humerus', pt.x, pt.y - e, pt.z),
      armBoneField('humerus', pt.x, pt.y, pt.z + e) - armBoneField('humerus', pt.x, pt.y, pt.z - e),
    )
  } else {
    sampleSdfGrad(sdf, pt.x, pt.y, pt.z, grad)
  }
  const glen = grad.length()
  if (glen > 1e-9) grad.divideScalar(glen)
  else grad.copy(lPref)
  // Teres major always passes medial to the humeral shaft; supraspinatus always passes
  // superiorly over the humeral head (never looping underneath into the axilla in 100% flexion).
  if (mid === 'teres') {
    if (pt.x > .204 && grad.x > .12) {
      grad.x = -.82
      grad.z = Math.min(grad.z, -.25)
      grad.normalize()
    }
  } else if (mid === 'supra') {
    const dotP = grad.x * lPref.x + grad.y * lPref.y + grad.z * lPref.z
    if (dotP < .25) grad.addScaledVector(lPref, .85 - dotP).normalize()
  } else if (d < -.008) {
    const dotP = grad.x * lPref.x + grad.y * lPref.y + grad.z * lPref.z
    if (dotP < .10) grad.addScaledVector(lPref, .80 - dotP).normalize()
  }
  const dotT = grad.x * ltx + grad.y * lty + grad.z * ltz
  grad.x -= ltx * dotT; grad.y -= lty * dotT; grad.z -= ltz * dotT
  let plen = grad.length()
  if (plen < .18) {
    grad.copy(lPref)
    const ft = grad.x * ltx + grad.y * lty + grad.z * ltz
    grad.x -= ltx * ft; grad.y -= lty * ft; grad.z -= tzDot(lPref, ltx, lty, ltz) * ltz
    plen = grad.length()
    if (plen < .10) return false
  }
  const step = Math.min(.016, (margin - d + .0002) / Math.max(.40, plen))
  pt.x += grad.x * (step / plen)
  pt.y += grad.y * (step / plen)
  pt.z += grad.z * (step / plen)
  return true
}

function tzDot(v, x, y, z) {
  return v.x * x + v.y * y + v.z * z
}

// Route all 7 fibres simultaneously as a cohesive sheet using O(1) 3D bone SDF tables.
function routeSheet(d, relative, tables) {
  const ie = inverse.elements, re = relative.elements, relRow = d.releaseRow
  for (let f = 0; f < fibreCount; f++) {
    const { path, live, along, across } = d.fibres[f]
    for (let r = 0; r <= relRow; r++) live[r].copy(path[r])
    live[rows].copy(path[rows]).applyMatrix4(relative)
    chord.subVectors(live[rows], live[relRow])
    const ratio = chord.length() / Math.max(1e-6, d.fibres[f].length)
    const swingKeep = clamp(Math.abs(swing.w), 0, 1)
    const bow = clamp(ratio, .28, 1) * (d.fusiform ? swingKeep * swingKeep : .38 + .62 * swingKeep * swingKeep)
    fibreExp[f] = d.fusiform
      ? clamp(Math.sqrt(1 / Math.max(.68, ratio)), .84, 1.20)
      : clamp(ratio ** -.32, .86, 1.15)
    for (let r = relRow + 1; r < rows; r++) {
      const t = (r - relRow) / (rows - relRow)
      turn.slerpQuaternions(half, swing, smooth((t - .25) / .75))
      seed.copy(across[r]).applyQuaternion(turn)
      const fraction = t + (along[r] - t) * bow
      live[r].copy(live[relRow]).addScaledVector(chord, fraction).addScaledVector(seed, bow)
      const blend = 1 - smooth((r - relRow) / (d.fusiform ? 3.5 : 4.5))
      if (blend > 0) live[r].lerp(path[r], blend)
    }
  }

  for (let pass = 0; pass < 8; pass++) {
    for (let f = 0; f < fibreCount; f++) {
      const fibre = d.fibres[f], live = fibre.live, expScale = fibreExp[f]
      const prevF = f > 0 ? d.fibres[f - 1].live : null
      const nextF = f < fibreCount - 1 ? d.fibres[f + 1].live : null
      const base = f * count
      for (let r = relRow + 1; r < rows; r++) {
        const prev = live[r - 1], cur = live[r], next = live[r + 1]
        const smoothW = .44 * smooth((r - relRow) / 3)
        let px = cur.x + smoothW * (.5 * (prev.x + next.x) - cur.x)
        let py = cur.y + smoothW * (.5 * (prev.y + next.y) - cur.y)
        let pz = cur.z + smoothW * (.5 * (prev.z + next.z) - cur.z)
        // Supraspinatus turns around the suprascapular/subacromial pulley (r=15..23):
        // gently restore toward its anatomical fossa-exit curve so Laplacian smoothing
        // never pulls it backward into the scapular spine root or launches it above the fossa.
        if ((d.mid === 'supra' || d.mid === 'subscap') && r < rows - 3) {
          const pulley = .65 * (1 - smooth((r - relRow - 5) / 11))
          const restP = fibre.path[r]
          px += (restP.x - px) * pulley
          py += (restP.y - py) * pulley
          pz += (restP.z - pz) * pulley
        }
        if (prevF && nextF) {
          const coh = .24 * smooth((r - relRow) / 3) * smooth((rows - r) / 3)
          px += coh * (.5 * (prevF[r].x + nextF[r].x) - px)
          py += coh * (.5 * (prevF[r].y + nextF[r].y) - py)
          pz += coh * (.5 * (prevF[r].z + nextF[r].z) - pz)
        }
        let tx = next.x - prev.x, ty = next.y - prev.y, tz = next.z - prev.z
        const tl = Math.hypot(tx, ty, tz) || 1
        tx /= tl; ty /= tl; tz /= tl

        const t = (r - relRow) / (rows - relRow)
        const attachFade = smooth((rows - r) / 3.5)
        const margin = (fibre.h[r] * expScale + .0014) * attachFade

        seed.set(px, py, pz)
        const scapHit = projectScapula(seed, tables.scapula, d.mid, d.face, tx, ty, tz, margin, false)

        if (d.mid === 'supra') {
          pref.set(0, 1, 0)
        } else {
          turn.slerpQuaternions(half, swing, smooth((t - .25) / .75))
          pref.copy(d.face).applyQuaternion(turn)
        }
        localPref.copy(pref).applyQuaternion(invRot).normalize()

        localP.set(
          ie[0] * seed.x + ie[4] * seed.y + ie[8] * seed.z + ie[12],
          ie[1] * seed.x + ie[5] * seed.y + ie[9] * seed.z + ie[13],
          ie[2] * seed.x + ie[6] * seed.y + ie[10] * seed.z + ie[14],
        )
        localT.set(tx, ty, tz).applyQuaternion(invRot).normalize()
        const humHit = projectHumerus(localP, tables.humerus, d.mid, localPref, localT.x, localT.y, localT.z, margin, false)
        if (humHit) {
          seed.set(
            re[0] * localP.x + re[4] * localP.y + re[8] * localP.z + re[12],
            re[1] * localP.x + re[5] * localP.y + re[9] * localP.z + re[13],
            re[2] * localP.x + re[6] * localP.y + re[10] * localP.z + re[14],
          )
        }
        if (scapHit && humHit) {
          pref.copy(d.face)
          const dotT = pref.x * tx + pref.y * ty + pref.z * tz
          pref.x -= tx * dotT; pref.y -= ty * dotT; pref.z -= tz * dotT
          const fl = pref.length()
          if (fl > .2) seed.addScaledVector(pref, .0018 / fl)
        }

        const k = 3 * (base + r)
        sheetBuf[k] = seed.x; sheetBuf[k + 1] = seed.y; sheetBuf[k + 2] = seed.z
      }
    }
    for (let f = 0; f < fibreCount; f++) {
      const live = d.fibres[f].live, base = f * count
      for (let r = relRow + 1; r < rows; r++) {
        const k = 3 * (base + r)
        live[r].set(sheetBuf[k], sheetBuf[k + 1], sheetBuf[k + 2])
      }
    }
  }
  // Redistribute free-span vertices evenly by arc length so curved regions near the
  // glenoid rim or lateral scapular border never bunch up or stretch unevenly.
  for (let f = 0; f < fibreCount; f++) {
    const live = d.fibres[f].live, base = f * count
    arcBuf[relRow] = 0
    for (let r = relRow + 1; r <= rows; r++) {
      arcBuf[r] = arcBuf[r - 1] + live[r].distanceTo(live[r - 1])
    }
    const total = arcBuf[rows]
    if (total < 1e-6) continue
    let j = relRow
    for (let r = relRow + 1; r < rows; r++) {
      const target = total * (r - relRow) / (rows - relRow)
      while (j < rows - 1 && arcBuf[j + 1] < target) j++
      const seg = arcBuf[j + 1] - arcBuf[j]
      const frac = seg > 1e-9 ? (target - arcBuf[j]) / seg : 0
      const a = live[j], b = live[j + 1], k = 3 * (base + r)
      sheetBuf[k] = a.x + (b.x - a.x) * frac
      sheetBuf[k + 1] = a.y + (b.y - a.y) * frac
      sheetBuf[k + 2] = a.z + (b.z - a.z) * frac
    }
    for (let r = relRow + 1; r < rows; r++) {
      const k = 3 * (base + r)
      live[r].set(sheetBuf[k], sheetBuf[k + 1], sheetBuf[k + 2])
    }
  }
}

// Build a parallel-transported frame that smoothly distributes total origin-to-insertion
// twist across the entire free span so high-angle arm elevation never pinches or snaps.
function buildFrames(d, lambda, calibrate) {
  const mid = d.fibres[middle], line = mid.live, relRow = d.releaseRow
  // Pass 1: pure parallel transport of binormal from r = 0..rows along centerline.
  for (let r = 0; r <= rows; r++) {
    tangent.subVectors(line[Math.min(rows, r + 1)], line[Math.max(0, r - 1)]).normalize()
    span.subVectors(d.fibres[fibreCount - 1].live[r], d.fibres[0].live[r])
    span.addScaledVector(tangent, -span.dot(tangent))
    const w = span.length()
    if (calibrate) d.restWidth[r] = w
    widthBuf[r] = w
    span.multiplyScalar(1 / Math.max(w, 1e-12))
    if (r === 0) {
      width.copy(span)
    } else {
      turn.setFromUnitVectors(lastTangent, tangent)
      width.applyQuaternion(turn)
      // Track fossa span strictly before relRow.
      if (r <= relRow && w > .002 && width.dot(span) > .15) {
        normal.crossVectors(width, span)
        const angle = Math.atan2(normal.dot(tangent), width.dot(span))
        width.applyAxisAngle(tangent, clamp(angle, -.20, .20))
      }
    }
    lastTangent.copy(tangent)
    const k = 3 * r
    ringTBuf[k] = tangent.x; ringTBuf[k + 1] = tangent.y; ringTBuf[k + 2] = tangent.z
    ringBBuf[k] = width.x; ringBBuf[k + 1] = width.y; ringBBuf[k + 2] = width.z
    const belly = Math.sin(Math.PI * r / rows) ** 1.6 * (1 - smooth((r - rows + 7) / 4))
    const expansion = d.fusiform
      ? clamp(Math.sqrt(1 / lambda), .84, 1.18)
      : clamp(lambda ** -.28, .86, 1.12)
    thickBuf[r] = mid.h[r] * (1 + belly * (expansion - 1))
  }

  // Distribute exact residual twist from relRow..rows smoothly (no sudden cliff at r=30..31).
  const ek = 3 * rows
  tangent.set(ringTBuf[ek], ringTBuf[ek + 1], ringTBuf[ek + 2])
  width.set(ringBBuf[ek], ringBBuf[ek + 1], ringBBuf[ek + 2])
  endSpan.subVectors(d.fibres[fibreCount - 1].live[rows], d.fibres[0].live[rows])
  endSpan.addScaledVector(tangent, -endSpan.dot(tangent)).normalize()
  normal.crossVectors(width, endSpan)
  const rawTwist = Math.atan2(normal.dot(tangent), clamp(width.dot(endSpan), -1, 1))
  const totalTwist = d.fusiform ? clamp(rawTwist, -1.35, 1.35) : rawTwist
  for (let r = relRow + 1; r <= rows; r++) {
    const k = 3 * r
    const frac = smooth((r - relRow) / (rows - relRow))
    tangent.set(ringTBuf[k], ringTBuf[k + 1], ringTBuf[k + 2])
    width.set(ringBBuf[k], ringBBuf[k + 1], ringBBuf[k + 2])
    width.applyAxisAngle(tangent, totalTwist * frac)
    ringBBuf[k] = width.x; ringBBuf[k + 1] = width.y; ringBBuf[k + 2] = width.z
  }

  for (let r = 0; r <= rows; r++) {
    const k = 3 * r
    const tx = ringTBuf[k], ty = ringTBuf[k + 1], tz = ringTBuf[k + 2]
    const bx = ringBBuf[k], by = ringBBuf[k + 1], bz = ringBBuf[k + 2]
    const nx = ty * bz - tz * by, ny = tz * bx - tx * bz, nz = tx * by - ty * bx
    const inv = 1 / (Math.hypot(nx, ny, nz) || 1)
    ringNBuf[k] = nx * inv; ringNBuf[k + 1] = ny * inv; ringNBuf[k + 2] = nz * inv
  }

  // Low-pass filter section normals along the ribbon so |dn/ds| * h << 1 everywhere.
  for (let pass = 0; pass < 14; pass++) {
    for (let r = 0; r <= rows; r++) {
      const k = 3 * r, km = 3 * Math.max(0, r - 1), kp = 3 * Math.min(rows, r + 1)
      const x = .5 * ringNBuf[k] + .25 * (ringNBuf[km] + ringNBuf[kp])
      const y = .5 * ringNBuf[k + 1] + .25 * (ringNBuf[km + 1] + ringNBuf[kp + 1])
      const z = .5 * ringNBuf[k + 2] + .25 * (ringNBuf[km + 2] + ringNBuf[kp + 2])
      const inv = 1 / (Math.hypot(x, y, z) || 1)
      ringNTmp[k] = x * inv; ringNTmp[k + 1] = y * inv; ringNTmp[k + 2] = z * inv
    }
    ringNBuf.set(ringNTmp)
  }
  for (let r = 0; r <= rows; r++) {
    const k = 3 * r
    const tx = ringTBuf[k], ty = ringTBuf[k + 1], tz = ringTBuf[k + 2]
    const nx = ringNBuf[k], ny = ringNBuf[k + 1], nz = ringNBuf[k + 2]
    const bx = ny * tz - nz * ty, by = nz * tx - nx * tz, bz = nx * ty - ny * tx
    const inv = 1 / (Math.hypot(bx, by, bz) || 1)
    ringBBuf[k] = bx * inv; ringBBuf[k + 1] = by * inv; ringBBuf[k + 2] = bz * inv
  }
}

// Keep transverse fibres strictly monotonic along the helically-twisted binormal so
// large humeral twists never pinch the ribbon to zero width or swap adjacent fibres.
function regularizeFreeSpan(d, lambda, smoothAlong = true) {
  const relRow = d.releaseRow
  const fusiScale = d.fusiform ? clamp(Math.sqrt(1 / lambda), .88, 1.15) : 1
  for (let r = relRow + 1; r < rows; r++) {
    const rk = 3 * r
    const tx = ringTBuf[rk], ty = ringTBuf[rk + 1], tz = ringTBuf[rk + 2]
    const bx = ringBBuf[rk], by = ringBBuf[rk + 1], bz = ringBBuf[rk + 2]
    const nx = ringNBuf[rk], ny = ringNBuf[rk + 1], nz = ringNBuf[rk + 2]
    const ctr = d.fibres[middle].live[r]
    const restHalf = .5 * d.restWidth[r] * fusiScale
    const halfSpan = d.fusiform ? restHalf : Math.max(.5 * widthBuf[r], .34 * d.restWidth[r])
    const maxHalf = (d.fusiform ? 1.05 : 1.24) * restHalf
    const blend = smooth((r - relRow) / 3) * smooth((rows - r) / (d.fusiform ? 3.5 : 2.5))
    const shearDamp = 1 - (d.fusiform ? .82 : .62) * smooth((r - relRow) / 7) * smooth((rows - r) / 4)
    for (let f = 0; f < fibreCount; f++) {
      const pt = d.fibres[f].live[r]
      const dx = pt.x - ctr.x, dy = pt.y - ctr.y, dz = pt.z - ctr.z
      tVals[f] = (dx * tx + dy * ty + dz * tz) * shearDamp
      const alongB = dx * bx + dy * by + dz * bz
      const alongN = dx * nx + dy * ny + dz * nz
      nVals[f] = alongN * (1 - (d.fusiform ? .75 : .64) * blend)
      const frac = (f / (fibreCount - 1) - .5) * 2
      const targetB = frac * Math.min(halfSpan, maxHalf)
      if (d.fusiform) {
        // Fusiform bellies (teres minor & major) preserve a smooth rounded cross-section
        // without pinching to an hourglass or twisting flat into a ribbon above 90 deg.
        bVals[f] = alongB * (1 - blend) + targetB * blend
      } else {
        const sign = Math.sign(targetB)
        let finalB = alongB
        if (sign !== 0) {
          const minMag = Math.abs(targetB) * .58
          const maxMag = Math.abs(frac) * maxHalf
          const curMag = alongB * sign
          if (curMag < minMag) finalB = alongB * (1 - blend) + sign * minMag * blend
          else if (curMag > maxMag) finalB = alongB * (1 - blend) + sign * maxMag * blend
        }
        bVals[f] = finalB
      }
    }
    // Enforce strict pairwise monotonicity from center outward so no two fibres can swap sides.
    const minStep = Math.max(.0011, .14 * Math.min(halfSpan, maxHalf))
    for (let f = middle + 1; f < fibreCount; f++) {
      if (bVals[f] < bVals[f - 1] + minStep) bVals[f] = bVals[f - 1] + minStep
    }
    for (let f = middle - 1; f >= 0; f--) {
      if (bVals[f] > bVals[f + 1] - minStep) bVals[f] = bVals[f + 1] - minStep
    }
    for (let f = 0; f < fibreCount; f++) {
      if (f === middle) continue
      d.fibres[f].live[r].set(
        ctr.x + tx * tVals[f] + bx * bVals[f] + nx * nVals[f],
        ctr.y + ty * tVals[f] + by * bVals[f] + ny * nVals[f],
        ctr.z + tz * tVals[f] + bz * bVals[f] + nz * nVals[f],
      )
    }
  }
  if (!smoothAlong) return
  // Gentle longitudinal smoothing after span regularization prevents adjacent rings
  // from overtaking each other on the concave deep side during extreme elevation.
  for (let pass = 0; pass < 2; pass++) {
    for (let f = 0; f < fibreCount; f++) {
      const live = d.fibres[f].live, base = f * count
      for (let r = relRow + 1; r < rows; r++) {
        const k = 3 * (base + r), prev = live[r - 1], cur = live[r], next = live[r + 1]
        sheetBuf[k] = .60 * cur.x + .20 * (prev.x + next.x)
        sheetBuf[k + 1] = .60 * cur.y + .20 * (prev.y + next.y)
        sheetBuf[k + 2] = .60 * cur.z + .20 * (prev.z + next.z)
      }
    }
    for (let f = 0; f < fibreCount; f++) {
      const live = d.fibres[f].live, base = f * count
      for (let r = relRow + 1; r < rows; r++) {
        const k = 3 * (base + r)
        live[r].set(sheetBuf[k], sheetBuf[k + 1], sheetBuf[k + 2])
      }
    }
  }
}

// Check (+th, 0, -th) along smoothed normal against both bone SDFs, using fast O(1)
// table broad-phase and exact analytical refinement only on close contacts.
function clearPointPair(pt, d, r, th, relative, tables, exact) {
  const ie = inverse.elements, re = relative.elements, relRow = d.releaseRow
  const rk = 3 * r
  const tx = ringTBuf[rk], ty = ringTBuf[rk + 1], tz = ringTBuf[rk + 2]
  const nx = ringNBuf[rk], ny = ringNBuf[rk + 1], nz = ringNBuf[rk + 2]
  const lnx = ie[0] * nx + ie[4] * ny + ie[8] * nz
  const lny = ie[1] * nx + ie[5] * ny + ie[9] * nz
  const lnz = ie[2] * nx + ie[6] * ny + ie[10] * nz
  localT.set(tx, ty, tz).applyQuaternion(invRot).normalize()
  const endFade = smooth((r - relRow) / 2.5) * smooth((rows - r) / 3.5)
  const scapMargin = .0014 * endFade + .0004
  const humMargin = .0014 * endFade + .0004

  lipA.set(pt.x + nx * th, pt.y + ny * th, pt.z + nz * th)
  lipB.set(pt.x - nx * th, pt.y - ny * th, pt.z - nz * th)
  lipC.set(pt.x, pt.y, pt.z)
  let da = sampleSdf(tables.scapula, lipA.x, lipA.y, lipA.z)
  let db = sampleSdf(tables.scapula, lipB.x, lipB.y, lipB.z)
  let dc = sampleSdf(tables.scapula, lipC.x, lipC.y, lipC.z)
  let worst = da, q = lipA
  if (db < worst) { worst = db; q = lipB }
  if (dc < worst) { worst = dc; q = lipC }
  if (worst < scapMargin + (exact ? .007 : 0)) {
    pushVec.copy(q)
    if (projectScapula(pushVec, tables.scapula, d.mid, d.face, tx, ty, tz, scapMargin, exact)) {
      pt.x += pushVec.x - q.x; pt.y += pushVec.y - q.y; pt.z += pushVec.z - q.z
    }
  }

  const lx = ie[0] * pt.x + ie[4] * pt.y + ie[8] * pt.z + ie[12]
  const ly = ie[1] * pt.x + ie[5] * pt.y + ie[9] * pt.z + ie[13]
  const lz = ie[2] * pt.x + ie[6] * pt.y + ie[10] * pt.z + ie[14]
  lipA.set(lx + lnx * th, ly + lny * th, lz + lnz * th)
  lipB.set(lx - lnx * th, ly - lny * th, lz - lnz * th)
  lipC.set(lx, ly, lz)
  da = sampleSdf(tables.humerus, lipA.x, lipA.y, lipA.z)
  db = sampleSdf(tables.humerus, lipB.x, lipB.y, lipB.z)
  dc = sampleSdf(tables.humerus, lipC.x, lipC.y, lipC.z)
  worst = da; q = lipA
  if (db < worst) { worst = db; q = lipB }
  if (dc < worst) { worst = dc; q = lipC }
  if (worst < humMargin + (exact ? .0035 : 0)) {
    if (d.mid === 'supra') {
      pref.set(0, 1, 0)
    } else {
      const t = (r - relRow) / (rows - relRow)
      turn.slerpQuaternions(half, swing, smooth((t - .25) / .75))
      pref.copy(d.face).applyQuaternion(turn)
    }
    localPref.copy(pref).applyQuaternion(invRot).normalize()
    pushVec.copy(q)
    if (projectHumerus(pushVec, tables.humerus, d.mid, localPref, localT.x, localT.y, localT.z, humMargin, exact)) {
      const dx = pushVec.x - q.x, dy = pushVec.y - q.y, dz = pushVec.z - q.z
      pt.x += re[0] * dx + re[4] * dy + re[8] * dz
      pt.y += re[1] * dx + re[5] * dy + re[9] * dz
      pt.z += re[2] * dx + re[6] * dy + re[10] * dz
    }
  }
}

// Apply 2D (along-fibre + cross-fibre) max-envelope diffusion to the displacement field
// so adjacent fibres lift smoothly together instead of zig-zagging on sharp bone rims.
function diffuseMaxEnvelope(relRow) {
  // Pass A: cross-fibre non-shrinking envelope (f-1, f, f+1).
  for (let f = 0; f < fibreCount; f++) {
    const base = f * count
    const fm = Math.max(0, f - 1) * count, fp = Math.min(fibreCount - 1, f + 1) * count
    for (let r = relRow + 1; r < rows; r++) {
      const k = 3 * (base + r), km = 3 * (fm + r), kp = 3 * (fp + r)
      const cx = dispBuf[k], cy = dispBuf[k + 1], cz = dispBuf[k + 2]
      const ax = .50 * cx + .25 * (dispBuf[km] + dispBuf[kp])
      const ay = .50 * cy + .25 * (dispBuf[km + 1] + dispBuf[kp + 1])
      const az = .50 * cz + .25 * (dispBuf[km + 2] + dispBuf[kp + 2])
      const cLen = Math.hypot(cx, cy, cz), aLen = Math.hypot(ax, ay, az)
      if (aLen > 1e-9 && cLen > aLen) {
        const s = (aLen + .75 * (cLen - aLen)) / aLen
        dispTmp[k] = ax * s; dispTmp[k + 1] = ay * s; dispTmp[k + 2] = az * s
      } else {
        dispTmp[k] = ax; dispTmp[k + 1] = ay; dispTmp[k + 2] = az
      }
    }
  }
  // Pass B: longitudinal non-shrinking envelope (r-1, r, r+1).
  for (let f = 0; f < fibreCount; f++) {
    const base = f * count
    for (let r = relRow + 1; r < rows; r++) {
      const k = 3 * (base + r)
      const km = 3 * (base + Math.max(relRow + 1, r - 1))
      const kp = 3 * (base + Math.min(rows - 1, r + 1))
      const cx = dispTmp[k], cy = dispTmp[k + 1], cz = dispTmp[k + 2]
      const ax = .56 * cx + .22 * (dispTmp[km] + dispTmp[kp])
      const ay = .56 * cy + .22 * (dispTmp[km + 1] + dispTmp[kp + 1])
      const az = .56 * cz + .22 * (dispTmp[km + 2] + dispTmp[kp + 2])
      const cLen = Math.hypot(cx, cy, cz), aLen = Math.hypot(ax, ay, az)
      if (aLen > 1e-9 && cLen > aLen) {
        const s = (aLen + .75 * (cLen - aLen)) / aLen
        dispBuf[k] = ax * s; dispBuf[k + 1] = ay * s; dispBuf[k + 2] = az * s
      } else {
        dispBuf[k] = ax; dispBuf[k + 1] = ay; dispBuf[k + 2] = az
      }
    }
  }
}

function refineEnvelope(d, lambda, relative, tables) {
  const relRow = d.releaseRow
  for (let pass = 0; pass < 2; pass++) {
    const exact = pass === 1
    dispBuf.fill(0)
    for (let r = relRow + 1; r < rows; r++) {
      const th = thickBuf[r]
      for (let f = 0; f < fibreCount; f++) {
        const pt = d.fibres[f].live[r]
        midPt.copy(pt)
        clearPointPair(midPt, d, r, th, relative, tables, exact)
        const k = 3 * (f * count + r)
        dispBuf[k] = midPt.x - pt.x
        dispBuf[k + 1] = midPt.y - pt.y
        dispBuf[k + 2] = midPt.z - pt.z
      }
      for (let f = 0; f < fibreCount - 1; f++) {
        const a = d.fibres[f].live[r], b = d.fibres[f + 1].live[r]
        if (a.distanceToSquared(b) < .0001) continue
        midPt.set(.5 * (a.x + b.x), .5 * (a.y + b.y), .5 * (a.z + b.z))
        const ox = midPt.x, oy = midPt.y, oz = midPt.z
        clearPointPair(midPt, d, r, th, relative, tables, exact)
        const dx = midPt.x - ox, dy = midPt.y - oy, dz = midPt.z - oz
        if (dx * dx + dy * dy + dz * dz > 1e-10) {
          const ka = 3 * (f * count + r), kb = 3 * ((f + 1) * count + r)
          dispBuf[ka] += dx; dispBuf[ka + 1] += dy; dispBuf[ka + 2] += dz
          dispBuf[kb] += dx; dispBuf[kb + 1] += dy; dispBuf[kb + 2] += dz
        }
      }
    }
    diffuseMaxEnvelope(relRow)
    if (d.fusiform) diffuseMaxEnvelope(relRow)
    for (let f = 0; f < fibreCount; f++) {
      const live = d.fibres[f].live, base = f * count
      for (let r = relRow + 1; r < rows; r++) {
        const k = 3 * (base + r)
        live[r].x += dispBuf[k]; live[r].y += dispBuf[k + 1]; live[r].z += dispBuf[k + 2]
      }
    }
    if (pass === 0) {
      for (let f = 0; f < fibreCount; f++) {
        const live = d.fibres[f].live, base = f * count
        for (let r = relRow + 1; r < rows; r++) {
          const k = 3 * (base + r), prev = live[r - 1], cur = live[r], next = live[r + 1]
          sheetBuf[k] = .72 * cur.x + .14 * (prev.x + next.x)
          sheetBuf[k + 1] = .72 * cur.y + .14 * (prev.y + next.y)
          sheetBuf[k + 2] = .72 * cur.z + .14 * (prev.z + next.z)
        }
      }
      for (let f = 0; f < fibreCount; f++) {
        const live = d.fibres[f].live, base = f * count
        for (let r = relRow + 1; r < rows; r++) {
          const k = 3 * (base + r)
          live[r].set(sheetBuf[k], sheetBuf[k + 1], sheetBuf[k + 2])
        }
      }
      regularizeFreeSpan(d, lambda, false)
    }
  }
}

// Fair the longitudinal free fibres while preserving their endpoints and the fixed origin bed.
function fairFreeFibres(d, passes) {
  const first=d.releaseRow-2
  for(let pass=0;pass<passes;pass++) for(const f of d.fibres) {
    const live=f.live
    for(let r=first;r<rows;r++) {
      const k=3*r, a=live[r-1], b=live[r], c=live[r+1]
      const w=.30*smooth((r-first+1)/4)
      sheetBuf[k]=b.x+w*(a.x+c.x-2*b.x)
      sheetBuf[k+1]=b.y+w*(a.y+c.y-2*b.y)
      sheetBuf[k+2]=b.z+w*(a.z+c.z-2*b.z)
    }
    for(let r=first;r<rows;r++) live[r].set(sheetBuf[3*r],sheetBuf[3*r+1],sheetBuf[3*r+2])
  }
}

// The relaxed free fibres can leave the pre-contact section plane. Use their
// final ordered transverse span to orient the rounded section at the bone.
function alignFinalNormals(d) {
  const line = d.fibres[middle].live
  for (let r = 0; r <= rows; r++) {
    tangent.subVectors(line[Math.min(rows, r+1)], line[Math.max(0, r-1)]).normalize()
    span.subVectors(d.fibres[fibreCount-1].live[r], d.fibres[0].live[r])
    normal.crossVectors(tangent, span).normalize()
    const k = 3*r
    ringNTmp[k] = normal.x; ringNTmp[k+1] = normal.y; ringNTmp[k+2] = normal.z
  }
  for (let r = 0; r <= rows; r++) {
    const k = 3*r, prev = Math.max(0,k-3), next = Math.min(3*rows,k+3)
    normal.set(2*ringNTmp[k]+ringNTmp[prev]+ringNTmp[next],
      2*ringNTmp[k+1]+ringNTmp[prev+1]+ringNTmp[next+1],
      2*ringNTmp[k+2]+ringNTmp[prev+2]+ringNTmp[next+2]).normalize()
    ringNBuf[k]=normal.x;ringNBuf[k+1]=normal.y;ringNBuf[k+2]=normal.z
  }
}

export function buildCuffPositions(d, relative, tables, pos, calibrate = false) {
  inverse.copy(relative).invert()
  rot.setFromRotationMatrix(relative)
  invRot.copy(rot).invert()
  armSwing(rot, swing)
  half.slerpQuaternions(identity, swing, .5)

  routeSheet(d, relative, tables)

  const mid = d.fibres[middle], line = mid.live, relRow = d.releaseRow
  let freeLen = 0
  for (let r = relRow + 1; r <= rows; r++) freeLen += line[r].distanceTo(line[r - 1])
  if (calibrate) d.restFreeLength = freeLen
  const lambda = clamp(freeLen / Math.max(1e-6, d.restFreeLength), .68, 1.38)

  buildFrames(d, lambda, calibrate)
  regularizeFreeSpan(d, lambda, true)
  refineEnvelope(d, lambda, relative, tables)
  if (!d.fusiform) {
    if (d.mid === 'supra') {
      // As the tubercle turns medial, approach it around the anterior lip of
      // the glenoid rather than routing the tendon through the socket.
      const medial = smooth((.193-line[rows].x)/.018)
      const anterior = smooth((line[rows].z+.003)/.011)
      const posterior = smooth((.212-line[rows].x)/.020)*smooth((-line[rows].z-.006)/.013)
      for (let r=relRow+1;r<rows;r++) {
        const window = Math.sin(Math.PI*smooth((r-23)/(rows-23)))
        const a=line[r-1], b=line[r+1]
        tangent.subVectors(b,a).normalize()
        pref.set(0,0,1).addScaledVector(tangent,-tangent.z).normalize()
        for(const f of d.fibres) f.live[r].addScaledVector(pref,(.011*medial*anterior-.012*posterior)*window)
      }
    }
    fairFreeFibres(d, 8)
    buildFrames(d, lambda, false)
    refineEnvelope(d, lambda, relative, tables)
    fairFreeFibres(d, 5)
    alignFinalNormals(d)
    clearRoundedCuff(d, ringNBuf, thickBuf, tables, inverse, relative)
  }

  // Direct scalar typed-array loft writes (zero polymorphic Vector3.toArray overhead).
  for (let r = 0; r <= rows; r++) {
    const rk = 3 * r, idx = r * stride
    const nx = ringNBuf[rk], ny = ringNBuf[rk + 1], nz = ringNBuf[rk + 2]
    const th = thickBuf[r]
    for (let a = 0; a <= halfTurns; a++) {
      const u = acrossTable[a], kf = u * (fibreCount - 1)
      const i = Math.min(fibreCount - 2, Math.floor(kf)), frac = kf - i
      const pA = d.fibres[i].live[r], pB = d.fibres[i + 1].live[r]
      const px = pA.x + (pB.x - pA.x) * frac
      const py = pA.y + (pB.y - pA.y) * frac
      const pz = pA.z + (pB.z - pA.z) * frac
      const h = sin[a] * th
      const hx = nx * h, hy = ny * h, hz = nz * h
      const oA = 3 * (idx + a)
      pos[oA] = px + hx; pos[oA + 1] = py + hy; pos[oA + 2] = pz + hz
      if (a !== halfTurns) {
        const oB = 3 * (idx + turns - a)
        pos[oB] = px - hx; pos[oB + 1] = py - hy; pos[oB + 2] = pz - hz
      }
    }
  }

  for (let end = 0; end < 2; end++) {
    const first = 3 * end * rows * stride
    pos.copyWithin(3 * (sideVertexCount + end * turns), first, first + 3 * turns)
  }
}
