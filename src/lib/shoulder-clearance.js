import { Euler, Quaternion, Triangle, Vector3 } from 'three'
import { SCAPULAR_LANDMARKS, scapulaField } from './scapula.js'
import { SHOULDER } from './scapula-frame.js'

// On-demand measurements in the thoracic frame of the rendered model.
// Keep these independent of the solver's two costal contact constraints.
export function createShoulderClearanceProbe(model) {
  const head = new Vector3(...SHOULDER.head)
  const arm = model.pickables.find(mesh => mesh.name === 'humerusL').geometry
  const humerus = [], ribs = [], walls = []
  const p = new Vector3(), tri = new Triangle()
  function collect(geometry, list, minY) {
    const positions = geometry.attributes.position, index = geometry.index.array
    for (let i = 0; i < positions.count; i++) {
      p.fromBufferAttribute(positions, i)
      if (p.y >= minY) list.push(p.clone())
    }
    for (let i = 0; i < index.length; i += 3) {
      tri.a.fromBufferAttribute(positions, index[i])
      tri.b.fromBufferAttribute(positions, index[i + 1])
      tri.c.fromBufferAttribute(positions, index[i + 2])
      tri.getMidpoint(p)
      if (p.y >= minY) list.push(p.clone())
    }
  }
  collect(arm, humerus, 1.395)
  for (const sample of humerus) sample.sub(head)
  for (let i = 1; i <= 9; i++) {
    collect(model.axial.group.getObjectByName(`rib-${i}L`).geometry, ribs, -Infinity)
  }
  for (const part of model.parts.filter(part => part.d.t === 'torso')) {
    const index = part.geo.index.array
    for (let i = 0; i < index.length; i += 3) {
      const wall = new Triangle()
      wall.a.fromArray(part.b, 3 * index[i])
      wall.b.fromArray(part.b, 3 * index[i + 1])
      wall.c.fromArray(part.b, 3 * index[i + 2])
      walls.push(wall)
    }
  }
  const landmark = new Vector3(...SCAPULAR_LANDMARKS.inferior), tip = new Vector3()
  const blade = model.parts.find(part => part.s === 1 && part.d.name === 'scapula')
  let nearest = Infinity
  for (let i = 0; i < blade.b.length; i += 3) {
    p.fromArray(blade.b, i)
    const d = p.distanceToSquared(landmark)
    if (d < nearest) { nearest = d; tip.copy(p) }
  }
  const inverse = new Quaternion(), relative = new Quaternion(), axial = new Quaternion()
  const yAxis = new Vector3(0, 1, 0), angles = new Euler(0, 0, 0, 'YZX')
  const currentTip = new Vector3(), rad = Math.PI / 180
  return (pose, k) => {
    inverse.copy(k.rotation).invert()
    relative.setFromEuler(angles.set(-(pose.shFlex || 0) * rad, -(pose.shHoriz || 0) * rad, (pose.shAbd || 0) * rad))
    relative.premultiply(inverse).multiply(axial.setFromAxisAngle(yAxis, (pose.shRot || 0) * rad))
    let humerusGap = Infinity, ribGap = Infinity, torsoGap = Infinity
    for (const sample of humerus) {
      p.copy(sample).applyQuaternion(relative).add(head)
      humerusGap = Math.min(humerusGap, scapulaField(p.x, p.y, p.z))
    }
    for (const sample of ribs) {
      p.copy(sample).sub(k.translation).applyQuaternion(inverse)
      if (p.x < .020 || p.x > .230 || p.y < 1.280 || p.y > 1.510 || p.z < -.175 || p.z > .050) continue
      ribGap = Math.min(ribGap, scapulaField(p.x, p.y, p.z))
    }
    currentTip.copy(tip).applyQuaternion(k.rotation).add(k.translation)
    for (const triangle of walls) {
      triangle.closestPointToPoint(currentTip, p)
      torsoGap = Math.min(torsoGap, p.distanceTo(currentTip))
    }
    return { humerusGap, ribGap, torsoGap }
  }
}
