import test from 'node:test'
import assert from 'node:assert/strict'
import { Raycaster, Vector3 } from 'three'
import { createAnatomyModel, REST_POSE } from '../src/lib/anatomy-model.js'

const model = createAnatomyModel()
model.applyPose(REST_POSE)
model.skinAll()
model.body.updateMatrixWorld(true)
const part = (id, side) => model.parts.find(p => p.m?.id === id && p.s === side)
const point = (p, i) => new Vector3().fromArray(p.pos, 3 * i)

// Both groove-facing rims are the first longitudinal row. Compare equal
// anatomical heights, not equal v: the deltoid insertion is more distal.
function rimAtHeight(p, y) {
  const count = Math.ceil(p.d.nv * 1.5)
  for (let i = 0; i < count; i++) {
    const a = point(p, i), b = point(p, i + 1)
    if (a.y >= y && b.y <= y) return a.lerp(b, (a.y - y) / (a.y - b.y))
  }
  throw new Error(`No rim at height ${y}`)
}

test('deltopectoral rims form a narrowing interval without a deep anterior step at rest', () => {
  for (const side of [-1, 1]) {
    const pec = part('pec_clav', side), delt = part('delt_ant', side)
    // Regression tolerances for this teaching model, not population norms.
    const proximal = point(pec, 0).distanceTo(point(delt, 0))
    assert.ok(proximal > .020 && proximal < .040, 'preserve the clavicular triangle')
    let previousWidth = Infinity
    for (const y of [1.47, 1.46, 1.45, 1.44]) {
      const p = rimAtHeight(pec, y), d = rimAtHeight(delt, y)
      const width = side * (d.x - p.x)
      assert.ok(width > .003 && width < .030, 'distinct, adjacent muscle borders')
      assert.ok(width < previousWidth, 'triangle should narrow inferiorly')
      assert.ok(Math.abs(d.z - p.z) < .022, 'avoid a deep step between anterior rims')
      previousWidth = width
    }
  }
})

test('anterior deltoid overlies the distal pectoral rim while remaining separately selectable', () => {
  const meshes = model.pickables.filter(p => ['pec_clav', 'delt_ant'].includes(p.userData.mid))
  for (const side of [-1, 1]) {
    const pec = part('pec_clav', side)
    const end = point(pec, Math.ceil(pec.d.nv * 1.5))
    const ray = new Raycaster(new Vector3(end.x, end.y, .4), new Vector3(0, 0, -1))
    const hits = ray.intersectObjects(meshes)
    assert.equal(hits[0]?.object.userData.mid, 'delt_ant')
    assert.ok(hits.some(hit => hit.object.userData.mid === 'pec_clav'))
  }
  for (const id of ['pec_clav', 'delt_ant']) {
    assert.equal(meshes.filter(p => p.userData.mid === id).length, 2)
  }
})
