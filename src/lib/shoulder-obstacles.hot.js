// Thorax-local broad-phase fields, in metres. Elliptic scaling gives a
// conservative signed distance outside the surface. Rib clearance is
// measured independently against the sampled osseous envelope.
export const ThoraxEllipsoid = Object.freeze({
  x: 0, y: 1.285, z: -.006, rx: .171, ry: .225, rz: .106,
})
export const CervicalCapsule = Object.freeze({
  x: 0, y0: 1.501, y1: 1.602, z: -.018, rx: .043, ry: .032, rz: .041,
})

export function thoraxEllipsoidOffset(x, y, z) {
  const e = ThoraxEllipsoid
  return (Math.hypot((x-e.x)/e.rx, (y-e.y)/e.ry, (z-e.z)/e.rz) - 1) * e.rz
}

export function cervicalCapsuleOffset(x, y, z) {
  const c = CervicalCapsule
  const station = Math.max(c.y0, Math.min(c.y1, y))
  return (Math.hypot((x-c.x)/c.rx, (y-station)/c.ry, (z-c.z)/c.rz) - 1) * c.ry
}
