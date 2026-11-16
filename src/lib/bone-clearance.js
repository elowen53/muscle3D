import { Matrix4, Vector3 } from 'three'

// Test and rendering use the same bone dimensions and animated transforms.
// The extra margin keeps triangle chords and Float32 rounding off the bone face.
export const BONE_CLEARANCE = 0.0025
// Overlapping volumes converge iteratively; keep a small numerical reserve
// beyond the public clearance instead of relaxing the regression threshold.
const SOLVER_CLEARANCE = BONE_CLEARANCE + 0.0001

export function createBoneVolume(mesh, shape) {
  return { mesh, segment: mesh.parent.name, shape, inverse: new Matrix4(), matrix: new Matrix4(), bounds: new Float64Array(6) }
}

export function updateBoneVolumes(volumes, body) {
  const inverseBody = new Matrix4().copy(body.matrixWorld).invert()
  for (const volume of volumes) {
    volume.matrix.multiplyMatrices(inverseBody, volume.mesh.matrixWorld)
    volume.inverse.copy(volume.matrix).invert()
    scale.setFromMatrixScale(volume.matrix)
    volume.minScale = Math.min(scale.x, scale.y, scale.z)
    const e=volume.matrix.elements,b=volume.bounds
    const sphere=volume.shape.type==='sphere'
    const factor=1+SOLVER_CLEARANCE/volume.minScale
    const radius=(volume.shape.radius||0)+SOLVER_CLEARANCE
    for(let axis=0;axis<3;axis++){
      const extent=sphere
        ? Math.hypot(e[axis],e[axis+4],e[axis+8])*factor
        : Math.abs(e[axis+4])*volume.shape.halfLength+radius
      b[axis]=e[12+axis]-extent;b[axis+3]=e[12+axis]+extent
    }
  }
}

const local = new Vector3()
const scale = new Vector3()

/** Signed clearance to a bone in model space; positive means outside. */
export function boneDistance(point, volume) {
  local.copy(point).applyMatrix4(volume.inverse)
  if (volume.shape.type === 'sphere') {
    return (local.length() - 1) * volume.minScale
  }
  const { halfLength, radius } = volume.shape
  const y = local.y - Math.max(-halfLength, Math.min(halfLength, local.y))
  return Math.hypot(local.x, y, local.z) - radius
}

function projectOutside(point, volume, clearance) {
  const b=volume.bounds
  if(point.x<b[0]||point.y<b[1]||point.z<b[2]||point.x>b[3]||point.y>b[4]||point.z>b[5])return false
  local.copy(point).applyMatrix4(volume.inverse)
  if (volume.shape.type === 'sphere') {
    const radius = 1 + clearance / volume.minScale
    const distance = local.length()
    if (distance >= radius) return false
    if (distance < 1e-10) local.set(radius, 0, 0)
    else local.multiplyScalar(radius / distance)
  } else {
    const { halfLength, radius } = volume.shape
    const y = Math.max(-halfLength, Math.min(halfLength, local.y))
    const dy = local.y - y
    const distance = Math.hypot(local.x, dy, local.z)
    const outer = radius + clearance
    if (distance >= outer) return false
    if (distance < 1e-10) local.set(outer, y, 0)
    else {
      const factor = outer / distance
      local.set(local.x * factor, y + dy * factor, local.z * factor)
    }
  }
  point.copy(local).applyMatrix4(volume.matrix)
  return true
}

const point = new Vector3()

/** Project after posing, when bone and muscle vertices share model coordinates. */
export function enforceBoneClearance(positions, volumes) {
  for (let i = 0; i < positions.length; i += 3) {
    point.fromArray(positions, i)
    // Joint spheres and shafts overlap: revisit their union, not only one bone.
    for (let pass = 0; pass < 32; pass++) {
      let changed = false
      for (const volume of volumes) changed = projectOutside(point, volume, SOLVER_CLEARANCE) || changed
      if (!changed) break
    }
    point.toArray(positions, i)
  }
}
