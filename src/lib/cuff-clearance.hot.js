import { Vector3 } from 'three'
import { armBoneField } from './arm-bones.js'
import { scapulaField } from './scapula.js'

const local = new Vector3(), other = new Vector3(), normal = new Vector3()
const humerusField = (x,y,z) => armBoneField('humerus',x,y,z)
const smooth = x => { x = Math.max(0,Math.min(1,x)); return x*x*(3-2*x) }

// Correct both tendon faces together. Leave the fossa bed and tubercle
// footprint rigid, with room for the chord between adjacent mesh vertices.
function clearPair(part, i, j, field, bone, inverse, pivot, margin) {
  const {pos,s} = part
  local.set(pos[i], pos[i + 1], pos[i + 2]).applyMatrix4(inverse).add(pivot)
  other.set(pos[j], pos[j + 1], pos[j + 2]).applyMatrix4(inverse).add(pivot)
  local.x *= s; other.x *= s
  const d0 = field(local.x,local.y,local.z), d1 = field(other.x,other.y,other.z)
  const d = Math.min(d0,d1)
  if (d >= margin) return
  if (d1 < d0) local.copy(other)
  const {x,y,z} = local, h = .0001
  normal.set(s*(field(x+h,y,z)-field(x-h,y,z)),field(x,y+h,z)-field(x,y-h,z),
    field(x,y,z+h)-field(x,y,z-h)).transformDirection(bone).multiplyScalar(margin-d)
  pos[i] += normal.x; pos[i+1] += normal.y; pos[i+2] += normal.z
  pos[j] += normal.x; pos[j+1] += normal.y; pos[j+2] += normal.z
}

export function clearOverheadCuff(part, arm, armInv, armPivot, blade, bladeInv, bladePivot, weight) {
  const uv = part.geo.attributes.uv, half = part.n / 2
  for (let i = 0; i < half; i++) {
    const v = uv.getY(i)
    if (v <= .60 || v >= .90) continue
    const margin = .0018 * weight * smooth((v-.6)/.06) * smooth((.90-v)/.04)
    for (let pass = 0; pass < 3; pass++) {
      clearPair(part,3*i,3*(i+half),humerusField,arm,armInv,armPivot,margin)
      clearPair(part,3*i,3*(i+half),scapulaField,blade,bladeInv,bladePivot,margin)
    }
  }
}
