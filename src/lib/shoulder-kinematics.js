import { Vector3 } from 'three'
import { createShoulderSolver } from './shoulder-ik.js'
export { SHOULDER, SCAPULA_REST } from './scapula-frame.js'

const restArmAxis = new Vector3(0, -1, 0)
const fallbackSwingAxis = new Vector3(0, 0, 1)
const _armAxis = new Vector3()

/** Twist-free Donders swing of the humeral shaft axis (0,-1,0) under rotation q,
 * free of the 180-degree (0, q.y, 0, q.w) projection singularity. */
export function armSwing(q, out) {
  _armAxis.copy(restArmAxis).applyQuaternion(q)
  if (_armAxis.y > .999999) return out.setFromAxisAngle(fallbackSwingAxis, Math.PI)
  return out.setFromUnitVectors(restArmAxis, _armAxis.normalize())
}

// Standalone callers own their snapshot. Models reuse a solver per instance.
export function shoulderKinematics(pose) {
  return createShoulderSolver()(pose)
}
