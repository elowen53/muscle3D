import test from 'node:test'
import assert from 'node:assert/strict'
import { BufferAttribute, BufferGeometry } from 'three'
import { ACTION_BY_ID } from '../src/data/anatomy.js'
import { actionPose, createAnatomyModel, REST_POSE } from '../src/lib/anatomy-model.js'
import { updateDeformedNormals } from '../src/lib/muscle-surface.js'

test('packed normal updates match Three.js, including degenerate faces', () => {
  const geometry = new BufferGeometry()
  geometry.setAttribute('position', new BufferAttribute(new Float32Array([
    0, 0, 0, 1, 0, 0, 0, 1, .3, -.2, 0, 1, 2, 2, 2,
  ]), 3))
  geometry.setIndex([0, 1, 2, 0, 2, 3, 4, 4, 4])
  geometry.computeVertexNormals()
  const expected = geometry.attributes.normal.array.slice()
  updateDeformedNormals(geometry)
  assert.deepEqual(geometry.attributes.normal.array, expected)
  geometry.dispose()
})

test('unchanged body parts keep their vertex buffers when an elbow moves', () => {
  const model = createAnatomyModel()
  const action = ACTION_BY_ID.el_flex
  model.applyPose(actionPose(action, 0))
  model.skinAll()
  const versions = model.parts.map(p => p.geo.attributes.position.version)
  model.skinAll()
  assert.deepEqual(model.parts.map(p => p.geo.attributes.position.version), versions)
  model.applyPose(actionPose(action, .65))
  model.skinAll()
  for (const id of ['pec_clav', 'lat', 'glute_max', 'gastro']) {
    const parts = model.parts.filter(p => p.m?.id === id)
    assert.ok(parts.length, id)
    for (const part of parts) assert.equal(part.geo.attributes.position.version, versions[model.parts.indexOf(part)], id)
  }
  assert.ok(model.parts.filter(p => p.m?.id === 'biceps').every(p => p.geo.attributes.position.version > versions[model.parts.indexOf(p)]))
})

test('hidden parts catch up to the current pose when shown, including unilateral transitions', () => {
  const visible = createAnatomyModel(), eager = createAnatomyModel()
  for (const model of [visible, eager]) { model.applyPose(REST_POSE); model.skinAll() }
  for (const [id, progress] of [['sh_flex', .8], ['squat', .7], ['kn_flex', .6], ['hip_flex', .9], ['tr_flex', .6], ['sh_ext', 1]]) {
    for (const part of visible.parts) part.mesh.visible = false
    const action = ACTION_BY_ID[id], pose = actionPose(action, progress)
    visible.applyPose(pose, action.side)
    visible.skinAll({ visibleOnly: true })
    eager.applyPose(pose, action.side)
    eager.skinAll()
    for (const part of visible.parts) part.mesh.visible = true
    visible.skinAll({ visibleOnly: true })
    for (let i = 0; i < visible.parts.length; i++) {
      const actual = visible.parts[i], expected = eager.parts[i], label = `${id}: ${actual.m?.id || actual.d.name || actual.d.t} ${actual.s}`
      assert.deepEqual(actual.pos, expected.pos, label)
      assert.deepEqual(actual.geo.attributes.normal.array, expected.geo.attributes.normal.array, label)
    }
  }
})
