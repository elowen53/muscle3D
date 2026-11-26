import { Euler, Quaternion, Vector3 } from 'three'

export const radians = Math.PI / 180
const orientation = new Quaternion()
const angles = new Euler(0, 0, 0, 'YZX')
const shaft = new Vector3()
const clamp = (x, lo = 0, hi = 1) => Math.max(lo, Math.min(hi, x))
const smooth = x => { x = clamp(x); return x * x * (3 - 2 * x) }

function hermite(x, a, b, y0, y1, m0, m1) {
  const t = (x - a) / (b - a)
  return y0 + (y1 - y0) * smooth(t)
    + (b - a) * t * (1 - t) * (m0 * (1 - t) - m1 * t)
}

function upwardAt(e, knee) {
  const atKnee = .195 * knee
  if (e < knee) return hermite(e, 0, knee, 0, atKnee, .10, .31)
  if (e < 90) return hermite(e, knee, 90, atKnee, 26.5, .31, .37)
  if (e < 150) return hermite(e, 90, 150, 26.5, 42.3, .37, .18)
  return hermite(e, 150, 180, 42.3, 56.2, .18, .68)
}

// SC elevation / retraction and blade upward rotation / posterior tilt /
// internal rotation, in degrees. Voluntary offsets use the same coordinates.
export function shoulderRhythm(p, desired, state, gain = clamp(p.rhythmWeight ?? 1), offset = p.girdleOffset) {
  const flex = p.shFlex || 0, abd = p.shAbd || 0, horiz = p.shHoriz || 0
  orientation.setFromEuler(angles.set(-flex * radians, -horiz * radians, abd * radians))
  shaft.set(0, -1, 0).applyQuaternion(orientation)
  const transverse = Math.hypot(shaft.x, shaft.z)
  state.elevation = Math.atan2(transverse, -shaft.y) / radians
  state.plane = transverse < 1e-10 ? 0 : Math.atan2(shaft.z, shaft.x) / radians
  const e = flex < 0 ? Math.abs(abd) : state.elevation
  const forward = Math.sin(clamp(state.plane, 0, 90) * radians) ** 2
  const planeWeight = forward * Math.sin(e * radians)
  const reach = clamp(-flex / 50), back = smooth(reach)
  const shrug = clamp(p.shrug || 0, -1, 1) * (1 - .75 * smooth(e / 90))
  const axial = (p.shRot || 0) * (1 - smooth(e / 90))
  const horizontal = (Math.min(0, horiz) + Math.max(0, horiz - 90)) * smooth(e / 60)
  const terminal = smooth((e - 143) / 37)
  desired[0] = gain * (10 * smooth(e / 150) + 2 * back) + 16 * shrug
  desired[1] = gain * (21 * smooth(e / 130) - 13 * planeWeight - .16 * horizontal
    + 4 * back + .06 * axial) + 5 * shrug
  desired[2] = gain * (upwardAt(e, 30 + 25 * forward) * (1 - .055 * planeWeight) + 6 * back) + 12 * shrug
  desired[3] = gain * (22 * smooth(e / 160) + 4 * terminal + 3 * smooth(reach / .6)
    - 5 * smooth((reach - .6) / .4)) - 2 * shrug
  desired[4] = gain * (-4 * smooth(e / 150) + 28 * terminal + 16 * planeWeight
    + .18 * horizontal - 5 * back - .08 * axial) - 4 * shrug
  if (offset) for (let i = 0; i < desired.length; i++) desired[i] += offset[i] ?? 0
}
