import { Euler, Quaternion, Vector3 } from 'three'
import { CLAVICLE_AC, CLAVICLE_SC } from './clavicle.js'
import { SCAPULA_REST, SHOULDER } from './scapula-frame.js'
import { scapulaField } from './scapula.js'
import { scapulothoracicGaps } from './scapulothoracic.js'
import { radians, shoulderRhythm } from './shoulder-rhythm.hot.js'

const sc = new Vector3(...CLAVICLE_SC)
const restAC = new Vector3(...CLAVICLE_AC)
const strut = new Vector3().subVectors(restAC, sc)
const longitudinal = new Vector3().copy(strut).normalize()
const inverseRest = new Quaternion().copy(SCAPULA_REST).invert()
const swing = new Quaternion(), roll = new Quaternion(), relativeAC = new Quaternion()
const seedInverse = new Quaternion(), rotation = new Quaternion(), clavicle = new Quaternion()
const dir = new Vector3(), ac = new Vector3()
const euler = new Euler(0, 0, 0, 'YZX')
const anatomical = new Quaternion()
const measured = new Euler(0, 0, 0, 'YZX')
const humeralRotation = new Quaternion(), relativeArm = new Quaternion(), axial = new Quaternion()
const yAxis = new Vector3(0, 1, 0), contact = new Vector3(), head = new Vector3(...SHOULDER.head)
const fullRhythm = new Float64Array(5), requested = new Float64Array(5)
const gaps = new Float64Array(2)
// Frozen costal soft tissue offsets, in metres, independent of drawn muscle.
// Neutral bind-pose footprint measured on the same rib envelope.
export const TS_OFFSET = scapulothoracicGaps(new Quaternion(), restAC)[1]
export const AI_MINIMUM = .020
const variables = 5, equations = 7
const desired = new Float64Array(variables), q = new Float64Array(variables)
const next = new Float64Array(variables), residual = new Float64Array(equations)
const probe = new Float64Array(equations), jac = new Float64Array(equations * variables)
const normal = new Float64Array(variables * variables), delta = new Float64Array(variables)
let upward, tilt, internal, posteriorRoll

function clavicleSwing(elevation, retraction) {
  swing.setFromEuler(euler.set(0, retraction * radians, elevation * radians))
  dir.copy(longitudinal).applyQuaternion(swing)
  swing.setFromUnitVectors(longitudinal, dir)
}

function forward(x) {
  clavicleSwing(x[0], x[1])
  ac.copy(strut).applyQuaternion(swing).add(sc)
  // The AC chart is relative to the analytic SC seed. Its moving axes do
  // not inherit the arbitrary roll of a fixed thoracic Euler frame.
  anatomical.setFromEuler(euler.set((SHOULDER.anteriorTilt - x[3]) * radians,
    -(SHOULDER.internal + x[4]) * radians, (SHOULDER.upward + x[2]) * radians))
  relativeAC.copy(seedInverse).multiply(anatomical).multiply(inverseRest)
  measured.setFromQuaternion(relativeAC, 'YZX')
  // Coracoclavicular coupling on the twist-free shaft frame (degrees).
  posteriorRoll = 31 * Math.tanh((.94 * measured.z - .78 * measured.x - .14 * measured.y) / (31 * radians))
  roll.setFromAxisAngle(longitudinal, -posteriorRoll * radians)
  clavicle.copy(swing).multiply(roll)
  relativeAC.premultiply(roll.invert())
  rotation.copy(clavicle).multiply(relativeAC).normalize()
  measured.setFromQuaternion(anatomical.copy(rotation).multiply(SCAPULA_REST), 'YZX')
  upward = measured.z / radians - SHOULDER.upward
  tilt = SHOULDER.anteriorTilt - measured.x / radians
  internal = -measured.y / radians - SHOULDER.internal
  scapulothoracicGaps(rotation, ac, gaps)
}

function evaluate(x, out, wing) {
  forward(x)
  out[0] = .65 * (x[0] - desired[0])
  out[1] = .65 * (x[1] - desired[1])
  out[2] = 7 * (upward - desired[2])
  out[3] = 4 * (tilt - desired[3])
  out[4] = 3 * (internal - desired[4])
  out[5] = 1400 * (gaps[1] - TS_OFFSET)
  out[6] = (gaps[0] < AI_MINIMUM ? 6500 : wing) * (gaps[0] - AI_MINIMUM)
  let cost = 0
  for (let i = 0; i < equations; i++) cost += out[i] ** 2
  return cost
}

// Project the remaining unilateral residual onto the SC swing sphere.
// Use the gradient in both swing coordinates: retraction alone can be
// tangent to the costal envelope. Length and AC contact remain exact.
function projectInferior(x) {
  forward(x)
  for (let i = 0; i < 4 && gaps[0] < AI_MINIMUM; i++) {
    const gap = gaps[0], e = x[0], r = x[1], h = .001
    x[0] = e + h
    forward(x)
    const de = (gaps[0] - gap) / h
    x[0] = e
    x[1] = r + h
    forward(x)
    const dr = (gaps[0] - gap) / h
    const scale = (AI_MINIMUM + 1e-8 - gap) / Math.max(1e-14, de * de + dr * dr)
    x[0] = e + scale * de
    x[1] = r + scale * dr
    forward(x)
  }
}

// Positive definite damped normal equations, solved in-place by Cholesky.
function increment(damping) {
  for (let i = 0; i < variables; i++) {
    let rhs = 0
    for (let k = 0; k < equations; k++) rhs -= jac[k * variables + i] * residual[k]
    for (let j = 0; j <= i; j++) {
      let sum = i === j ? damping : 0
      for (let k = 0; k < equations; k++) sum += jac[k * variables + i] * jac[k * variables + j]
      for (let k = 0; k < j; k++) sum -= normal[i * variables + k] * normal[j * variables + k]
      normal[i * variables + j] = i === j ? Math.sqrt(sum) : sum / normal[j * variables + j]
    }
    for (let j = 0; j < i; j++) rhs -= normal[i * variables + j] * delta[j]
    delta[i] = rhs / normal[i * variables + i]
  }
  for (let i = variables - 1; i >= 0; i--) {
    for (let j = i + 1; j < variables; j++) delta[i] -= normal[j * variables + i] * delta[j]
    delta[i] /= normal[i * variables + i]
  }
}

function clearanceAt(blend, humerus) {
  for (let i = 0; i < variables; i++) desired[i] = fullRhythm[i] + blend * (requested[i] - fullRhythm[i])
  anatomical.setFromEuler(euler.set((SHOULDER.anteriorTilt - desired[3]) * radians,
    -(SHOULDER.internal + desired[4]) * radians, (SHOULDER.upward + desired[2]) * radians))
  relativeArm.copy(anatomical).multiply(inverseRest).invert().multiply(humeralRotation)
  for (let i = 0; i < humerus.length; i += 3) {
    contact.set(humerus[i], humerus[i + 1], humerus[i + 2]).applyQuaternion(relativeArm).add(head)
    if (scapulaField(contact.x, contact.y, contact.z) < .0012) return false
  }
  return true
}

// A requested voluntary lock can be unreachable at high HT elevation.
// Keep the most locking adjustment on the bracket with bone clearance.
// This projection precedes the eight LM steps and uses no prior-frame data.
function mixReachable(p, out, humerus) {
  shoulderRhythm(p, requested, out)
  shoulderRhythm(p, fullRhythm, out, 1, null)
  humeralRotation.setFromEuler(euler.set(-(p.shFlex || 0) * radians, -(p.shHoriz || 0) * radians, (p.shAbd || 0) * radians))
    .multiply(axial.setFromAxisAngle(yAxis, (p.shRot || 0) * radians))
  if (clearanceAt(1, humerus)) return 1
  let safe = 0, blocked = 1
  for (let step = 0; step < 12; step++) {
    const mid = (safe + blocked) * .5
    if (clearanceAt(mid, humerus)) safe = mid
    else blocked = mid
  }
  for (let i = 0; i < variables; i++) desired[i] = fullRhythm[i] + safe * (requested[i] - fullRhythm[i])
  return safe
}

// Output belongs to the caller. Every solve overwrites all pose-dependent
// state, including the LM initial estimate and damping.
export function solveShoulderIK(p, out, humerus) {
  if ((p.rhythmWeight ?? 1) !== 1 || p.girdleOffset) {
    out.voluntaryFraction = mixReachable(p, out, humerus)
  } else {
    shoulderRhythm(p, desired, out)
    out.voluntaryFraction = 1
  }
  q.set(desired)
  clavicleSwing(q[0], q[1])
  seedInverse.copy(swing).invert()
  // The dependent arm carries no voluntary adduction preload at bind pose.
  // Bring in the inferior spring smoothly over the first seven degrees.
  const load = Math.min(1, (out.elevation + Math.abs(p.shRot || 0) + 16 * Math.abs(p.shrug || 0)) / 7)
  const wing = 350 * load * load * (3 - 2 * load) * Math.sqrt(Math.max(0, p.wingStiffness ?? 1))
  let damping = .08
  for (let step = 0; step < 8; step++) {
    const cost = evaluate(q, residual, wing)
    for (let j = 0; j < variables; j++) {
      next.set(q)
      next[j] += .0001
      evaluate(next, probe, wing)
      for (let i = 0; i < equations; i++) jac[i * variables + j] = (probe[i] - residual[i]) / .0001
    }
    increment(damping)
    for (let j = 0; j < variables; j++) next[j] = q[j] + delta[j]
    if (evaluate(next, probe, wing) <= cost) {
      q.set(next)
      damping = Math.max(.00001, damping * .35)
    } else damping *= 8
  }
  projectInferior(q)
  out.rotation.copy(rotation)
  out.clavicleRotation.copy(clavicle)
  out.translation.copy(restAC).applyQuaternion(rotation).negate().add(ac)
  ac.toArray(out.ac)
  out.upward = upward
  out.posteriorTilt = tilt
  out.internalDelta = internal
  out.posteriorRoll = posteriorRoll
  out.tsGap = gaps[1]
  out.aiGap = gaps[0]
  return out
}
