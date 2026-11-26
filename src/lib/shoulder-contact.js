import { buildArmBones } from './arm-bones.js'
import { SHOULDER } from './scapula-frame.js'

let witnesses
// One real isosurface vertex per spatial cell. Points inside the spherical
// glenoid cutout of scapulaField are clear for every humeral orientation.
export function proximalHumerusWitnesses() {
  if (witnesses) return witnesses
  const samples = [], occupied = new Set()
  const [hx, hy, hz] = SHOULDER.head
  for (const {name, geometry} of buildArmBones()) {
    if (name === 'humerus') {
      const pos = geometry.attributes.position
      for (let i = 0; i < pos.count; i++) {
        const x = pos.getX(i) - hx, y = pos.getY(i) - hy, z = pos.getZ(i) - hz
        if (y < -.037 || Math.hypot(x, y, z) < .0228) continue
        const cell = [x,y,z].map(v => Math.floor(v / .0018)).join(',')
        if (occupied.has(cell)) continue
        occupied.add(cell)
        samples.push(x, y, z)
      }
    }
    geometry.dispose()
  }
  witnesses = new Float64Array(samples)
  return witnesses
}
