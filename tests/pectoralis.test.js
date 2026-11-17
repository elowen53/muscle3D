import test from 'node:test'
import assert from 'node:assert/strict'
import { Raycaster, Vector3 } from 'three'
import { ACTIONS } from '../src/data/anatomy.js'
import { createAnatomyModel, actionPose, REST_POSE } from '../src/lib/anatomy-model.js'

const model = createAnatomyModel()
const chest = model.parts.filter(part => ['pec_clav', 'pec_stern'].includes(part.m?.id))
const pose = (p, side) => { model.applyPose(p, side); model.skinAll(); model.body.updateMatrixWorld(true) }
const point = (part, index) => new Vector3().fromArray(part.pos, index * 3)

test('pectoralis heads remain adjacent on both surfaces throughout every action', () => {
  for (const action of ACTIONS) for (const progress of [0, .25, .5, .75, 1]) {
    pose(actionPose(action, progress), action.side)
    for (const side of [1, -1]) {
      const clav = chest.find(p => p.s === side && p.m.id === 'pec_clav')
      const stern = chest.find(p => p.s === side && p.m.id === 'pec_stern')
      const rows = Math.ceil(clav.d.nv * 1.5) + 1
      const lastRow = clav.n / 2 - rows
      for (const layer of [0, 1]) for (let j = 0; j < rows; j++) {
        const a = point(clav, layer * clav.n / 2 + lastRow + j)
        const b = point(stern, layer * stern.n / 2 + j)
        assert.ok(a.distanceTo(b) < 1e-6, `${action.id} ${progress}: separated chest boundary`)
      }
      for (const part of [clav, stern]) {
        assert.ok(part.pos.every(Number.isFinite))
        assert.ok(part.geo.attributes.normal.array.every(Number.isFinite))
      }
    }
  }
})

test('upper chest is covered by muscle rather than exposed torso at rest', () => {
  pose(REST_POSE)
  const meshes = model.pickables.filter(mesh => ['pec_clav', 'pec_stern'].includes(mesh.userData.mid))
  const torso = model.pickables.filter(mesh => model.parts.some(p => p.d.t === 'torso' && p.geo === mesh.geometry))
  const ray = new Raycaster()
  // Samples span the former wedge between the clavicle and upper sternocostal belly.
  for (const side of [1, -1]) for (const [x, y] of [[.055,1.45],[.075,1.445],[.095,1.43],[.115,1.415]]) {
    ray.set(new Vector3(side * x, y, .4), new Vector3(0, 0, -1))
    const muscle = ray.intersectObjects(meshes)[0]
    const wall = ray.intersectObjects(torso)[0]
    assert.ok(muscle && wall && muscle.distance < wall.distance, `${side} ${x},${y}: chest wall exposed`)
  }
  for (const id of ['pec_clav', 'pec_stern']) {
    assert.equal(meshes.filter(mesh => mesh.userData.mid === id).length, 2, 'heads remain independently selectable')
  }
})
