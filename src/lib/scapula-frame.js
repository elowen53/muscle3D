import { Euler, Quaternion, Vector3 } from 'three'

const rad = x => x * Math.PI / 180

export const SHOULDER = Object.freeze({
  head: Object.freeze([.200, 1.430, 0]), headRadius: .023,
  bladeOrigin: Object.freeze([.160, 1.440, -.030]),
  // Representative resting orientation, not a patient-specific measurement.
  internal: 35, upward: 5, anteriorTilt: 13,
})

export const scapulaOrientation = (internal, upward, anterior) => new Quaternion()
  .setFromEuler(new Euler(rad(anterior), -rad(internal), rad(upward), 'YZX'))

export const SCAPULA_REST = scapulaOrientation(SHOULDER.internal, SHOULDER.upward, SHOULDER.anteriorTilt)

export function bladeDepth(u, v) {
  const across = Math.max(0, Math.min(1, (u + .125) / .14))
  const hollow = .021 * Math.sin(Math.PI * across) * Math.max(0, 1 - ((v + .025) / .16) ** 2)
  const medial = Math.max(0, Math.min(1, -u / .120))
  return -hollow - .012 * medial ** 2
}

const origin = new Vector3(...SHOULDER.bladeOrigin)
export const scapularPoint = (u, v, w = 0) => new Vector3(u, v, w + bladeDepth(u, v))
  .applyQuaternion(SCAPULA_REST).add(origin).toArray()
