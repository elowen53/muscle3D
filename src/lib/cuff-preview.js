import { BufferAttribute, BufferGeometry, Color, FrontSide, Group, Matrix4, Mesh, MeshStandardMaterial } from 'three'
import { createCuffEngine } from './cuff-muscles.js'
import { smoothMuscleSeam, updateDeformedNormals } from './muscle-surface.js'
import { LOFT_TURNS as turns, shoulderLoftTopology as topology } from './shoulder-loft.js'

export const cuffColours = { supra: 0xe1af59, infra: 0xbf6655, teres_minor: 0xb295c5, subscap: 0xcf926b, teres: 0x69a399 }

export function createCuffPreview(model) {
  const group = new Group(), bundles = []
  group.matrixAutoUpdate = false
  const bladeInverse = new Matrix4(), armWorld = new Matrix4(), relative = new Matrix4()
  const bind = (seg, pivot, out) => out.makeTranslation(-pivot.x, -pivot.y, -pivot.z).premultiply(seg.matrixWorld)
  function updateFrames() {
    model.body.updateMatrixWorld(true)
    bind(model.seg.girdleL, model.piv.girdleL, group.matrix)
    group.matrixWorldNeedsUpdate = true
    bladeInverse.copy(group.matrix).invert()
    bind(model.seg.uarmL, model.piv.uarmL, armWorld)
    relative.multiplyMatrices(bladeInverse, armWorld)
  }
  updateFrames()
  const engine = createCuffEngine(relative)
  const { indices, uv, totalVertexCount, tendon, sideVertexCount } = topology
  for (const [mid, tint] of Object.entries(cuffColours)) {
    const geo = new BufferGeometry()
    geo.setIndex(indices)
    geo.setAttribute('uv', new BufferAttribute(Float32Array.from(uv), 2))
    for (const attr of ['position', 'normal', 'color']) geo.setAttribute(attr, new BufferAttribute(new Float32Array(3 * totalVertexCount), 3))
    const color = new Color(), base = new Color(tint), white = new Color(0xe8d3b9)
    for (let i = 0; i < tendon.length; i++) color.copy(base).lerp(white, .82 * tendon[i]).toArray(geo.attributes.color.array, 3 * i)
    const mesh = new Mesh(geo, new MeshStandardMaterial({ side: FrontSide, vertexColors: true, roughness: .78 }))
    mesh.userData.mid = mid; mesh.name = mid; mesh.frustumCulled = false; group.add(mesh)
    bundles.push({ mid, mesh, geo })
  }
  function update() {
    updateFrames()
    for (const { mid, geo } of bundles) {
      engine.updateInto(mid, relative, geo.attributes.position.array)
      geo.attributes.position.needsUpdate = true
      updateDeformedNormals(geo)
      smoothMuscleSeam(geo, turns, sideVertexCount)
    }
  }
  update()
  return { group, bundles, update }
}
