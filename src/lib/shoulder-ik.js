import { Quaternion, Vector3 } from 'three'
import { solveShoulderIK } from './shoulder-ik.hot.js'
import { proximalHumerusWitnesses } from './shoulder-contact.js'

// Each model owns its output. point(p) retains the existing array
// contract, including callers that retain the result or detach the method.
export function createShoulderSolver() {
  const vector = new Vector3()
  const humerus = proximalHumerusWitnesses()
  const state = {
    rotation: new Quaternion(), translation: new Vector3(), clavicleRotation: new Quaternion(),
    ac: [0, 0, 0],
    point(p, out = []) {
      return vector.fromArray(p).applyQuaternion(state.rotation).add(state.translation).toArray(out)
    },
  }
  return pose => solveShoulderIK(pose, state, humerus)
}
