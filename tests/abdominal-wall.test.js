import test from 'node:test'
import assert from 'node:assert/strict'
import { Raycaster, Vector3 } from 'three'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTIONS } from '../src/data/anatomy.js'

const model = createAnatomyModel()
const abdomen = model.parts.filter(p => ['rectus', 'oblique', 'serratus'].includes(p.m?.id))
function pose(p, side) {
  model.applyPose(p, side)
  model.skinAll()
  model.body.updateMatrixWorld(true)
}

test('rectus remains a broad continuous strap with three anterior, partial-depth inscriptions', () => {
  pose(REST_POSE)
  for (const p of abdomen.filter(p => p.m.id === 'rectus')) {
    const rows = Math.ceil(p.d.nv * 1.5) + 1, columns = p.n / 2 / rows
    const middle = Math.floor(columns / 2) * rows
    let bands = 0, inBand = false
    for (let j = 8; j < rows - 4; j++) {
      const tendon = p.tend[middle + j] > .5
      if (tendon && !inBand) bands++
      inBand = tendon
      assert.equal(p.tend[p.n / 2 + middle + j], 0, 'inscriptions must not cross the posterior surface')
      // No complete cut through the muscle at an inscription.
      const front = new Vector3().fromArray(p.pos, 3 * (middle + j))
      const back = new Vector3().fromArray(p.pos, 3 * (p.n / 2 + middle + j))
      assert.ok(front.distanceTo(back) > (tendon ? .012 : .005))
    }
    assert.equal(bands, 3)
    const width = j => Math.abs(p.pos[3 * ((columns - 1) * rows + j)] - p.pos[3 * j])
    assert.ok(width(Math.round(rows * .48)) > .055, 'avoid a narrow central cord')
    assert.ok(width(0) < .6 * width(Math.round(rows * .48)), 'taper toward pubic attachment')
  }
})

test('anterior rays find rectus and lateral aponeurosis in front of the torso underlayer', () => {
  pose(REST_POSE)
  const ray = new Raycaster()
  const meshes = model.pickables.filter(mesh => model.parts.some(p => p.geo === mesh.geometry &&
    (['rectus', 'oblique'].includes(p.m?.id) || p.d.t === 'torso')))
  for (const side of [-1, 1]) {
    for (const [x, y, expected] of [
      [.045, 1.00, 'rectus'], [.055, 1.10, 'rectus'], [.060, 1.20, 'rectus'],
      [.090, 1.04, 'oblique'], [.085, 1.10, 'oblique'], [.076, 1.20, 'oblique'],
    ]) {
      ray.set(new Vector3(side * x, y, .4), new Vector3(0, 0, -1))
      assert.equal(ray.intersectObjects(meshes)[0]?.object.userData.mid, expected, `${side}: ${x},${y}`)
    }
  }
})

test('abdominal surfaces stay finite and unfolded during trunk flexion, extension and elevation', () => {
  for (const id of ['tr_flex', 'tr_ext', 'sh_abd', 'ohp']) {
    const action = ACTIONS.find(a => a.id === id)
    for (let step = 0; step <= 12; step++) {
      pose(actionPose(action, step / 12), action.side)
      for (const p of abdomen) {
        assert.ok(p.pos.every(Number.isFinite))
        const n = p.geo.attributes.normal
        assert.ok(n.array.every(Number.isFinite))
        const rows = Math.ceil(p.d.nv * 1.5) + 1, columns = p.n / 2 / rows
        // Exclude the collapsed perimeter; inspect the rendered muscle/fascia belly.
        for (let u = 1; u < columns - 2; u++) for (let v = 2; v < rows - 3; v++) {
          const a = u * rows + v
          for (const delta of [1, rows]) {
            const b = a + delta
            const dot = n.getX(a) * n.getX(b) + n.getY(a) * n.getY(b) + n.getZ(a) * n.getZ(b)
            assert.ok(dot > 0, `${id} ${step}: ${p.m.id} folded at ${u},${v}`)
          }
        }
      }
    }
  }
})
