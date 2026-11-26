import { Vector3 } from 'three'

const center = new Vector3(), u = new Vector3(), v = new Vector3()
export function poseRibSections(ribs) {
  for (const rib of ribs) {
    const { rest, posed, matrix, box } = rib
    let minX = Infinity, minY = Infinity, minZ = Infinity
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity
    for (let k = 0; k < rest.length; k += 9) {
      center.set(rest[k], rest[k + 1], rest[k + 2]).applyMatrix4(matrix)
      u.set(rest[k + 3], rest[k + 4], rest[k + 5]).applyMatrix4(matrix).sub(center)
      v.set(rest[k + 6], rest[k + 7], rest[k + 8]).applyMatrix4(matrix).sub(center)
      const cx = center.x, cy = center.y, cz = center.z
      if (cx < minX) minX = cx; if (cx > maxX) maxX = cx
      if (cy < minY) minY = cy; if (cy > maxY) maxY = cy
      if (cz < minZ) minZ = cz; if (cz > maxZ) maxZ = cz
      posed[k] = cx; posed[k + 1] = cy; posed[k + 2] = cz
      const iu = 1 / u.lengthSq(), iv = 1 / v.lengthSq()
      posed[k + 3] = u.x * iu; posed[k + 4] = u.y * iu; posed[k + 5] = u.z * iu
      posed[k + 6] = v.x * iv; posed[k + 7] = v.y * iv; posed[k + 8] = v.z * iv
    }
    box[0] = minX - .015; box[1] = maxX + .015
    box[2] = minY - .015; box[3] = maxY + .015
    box[4] = minZ - .015; box[5] = maxZ + .015
  }
}

// Compute the radial outward lift needed to clear the nearest rib ellipse without
// mutating p directly, so callers can smooth the lift along the muscle length.
export function ribSectionLift(px, py, pz, ribs, h) {
  let maxLift = 0
  const r = Math.hypot(px, pz)
  if (r < 1e-7) return 0
  const dx = px / r, dz = pz / r
  const maxD2 = (.0065 + h) ** 2
  for (let ri = 0; ri < ribs.length; ri++) {
    const rib = ribs[ri], box = rib.box
    if (py < box[2] || py > box[3] || px < box[0] || px > box[1] || pz < box[4] || pz > box[5]) continue
    const q = rib.posed
    for (let k = 0; k < q.length - 9; k += 9) {
      let x = px - q[k], y = py - q[k + 1], z = pz - q[k + 2]
      if (x > .023 || x < -.023 || y > .023 || y < -.023 || z > .023 || z < -.023) continue
      const ax = q[k + 9] - q[k], ay = q[k + 10] - q[k + 1], az = q[k + 11] - q[k + 2]
      const aLen2 = ax * ax + ay * ay + az * az
      const t = Math.max(0, Math.min(1, (x * ax + y * ay + z * az) / aLen2))
      x -= ax * t; y -= ay * t; z -= az * t
      if (x * x + y * y + z * z > maxD2) continue
      const tangent = (x * ax + y * ay + z * az) / Math.sqrt(aLen2)
      if (tangent > .0012 || tangent < -.0012) continue
      const u0 = q[k + 3], u1 = q[k + 4], u2 = q[k + 5], v0 = q[k + 6], v1 = q[k + 7], v2 = q[k + 8]
      const su = 1 + h * Math.hypot(u0, u1, u2), sv = 1 + h * Math.hypot(v0, v1, v2)
      const a = (x * u0 + y * u1 + z * u2) / su, b = (x * v0 + y * v1 + z * v2) / sv
      const c = a * a + b * b - 1
      if (c >= 0) continue
      const du = (dx * u0 + dz * u2) / su, dv = (dx * v0 + dz * v2) / sv, A = du * du + dv * dv, B = a * du + b * dv
      if (A < 1) continue
      const lift = (Math.sqrt(B * B - A * c) - B) / A
      if (lift > maxLift) maxLift = lift
    }
  }
  return maxLift
}
