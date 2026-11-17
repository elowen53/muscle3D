import test from 'node:test'
import assert from 'node:assert/strict'
import { Raycaster, Vector3 } from 'three'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTIONS } from '../src/data/anatomy.js'

const model = createAnatomyModel()
const ids = ['gastro', 'soleus', 'tib', 'peroneus']
const calves = model.parts.filter(p => ids.includes(p.m?.id))
model.parts.splice(0, model.parts.length, ...calves)
const pose = (p, side) => { model.applyPose(p, side); model.skinAll(); model.body.updateMatrixWorld(true) }
const find = (name, side) => calves.find(p => p.d.name === name && p.s === side)
function ringCentre(p, last = false) {
  const centre = new Vector3(), start = last ? p.n - 25 : 0
  for (let i = 0; i < 24; i++) centre.add(new Vector3().fromArray(p.pos, (start + i) * 3))
  return centre.multiplyScalar(1 / 24)
}
function attached(point, bone, side) {
  const name = `${bone}${side > 0 ? 'L' : 'R'}`
  return new Vector3(point[0] * side, point[1], point[2]).sub(model.piv[name]).applyMatrix4(model.seg[name].matrixWorld)
}

test('calf posterior layering places two gastrocnemius heads over the broad soleus', () => {
  pose(REST_POSE)
  const meshes = model.pickables.filter(m => ['gastro', 'soleus'].includes(m.userData.mid))
  for (const side of [-1, 1]) {
    for (const [x, head] of [[.07, 'medial'], [.125, 'lateral']]) {
      const hits = new Raycaster(new Vector3(x * side, .37, -.4), new Vector3(0, 0, 1)).intersectObjects(meshes)
      assert.equal(hits[0]?.object.name, `gastrocnemius-${head}${side > 0 ? 'L' : 'R'}`)
      assert.ok(hits.some(h => h.object.userData.mid === 'soleus'))
    }
    assert.equal(calves.filter(p => p.d.name === 'achilles-common' && p.s === side).length, 1)
  }
})

test('foot tendons reach distinct medial, lateral and posterior insertions', () => {
  pose(REST_POSE)
  for (const side of [-1, 1]) {
    const ta = ringCentre(find('tibialis-anterior-tendon', side), true)
    const pl = ringCentre(find('fibularis-longus-tendon', side), true)
    const pb = ringCentre(find('fibularis-brevis-tendon', side), true)
    const achilles = ringCentre(find('achilles-common', side), true)
    assert.ok(ta.x * side < .07 && pl.x * side < .07 && pb.x * side > .13)
    assert.ok(ta.z > .08 && pl.z > .08 && pb.z > .08)
    assert.ok(achilles.z < -.07 && achilles.y < .045)
    const longus = find('fibularis-longus-tendon', side)
    assert.ok(Array.from({ length: longus.n }, (_, i) => longus.pos[i * 3 + 1]).some(y => y < .008), 'longus must pass under the foot')
  }
})

test('soleus and anterior/lateral calf bellies follow the shin without spanning the knee or ankle', () => {
  pose(REST_POSE)
  const names = ['soleus-belly', 'tibialis-anterior-belly', 'fibularis-longus-belly', 'fibularis-brevis-belly']
  const bellies = calves.filter(p => names.includes(p.d.name))
  const rest = bellies.map(p => p.pos.slice())
  pose({ ...REST_POSE, ankle: 38 })
  bellies.forEach((p, i) => assert.deepEqual(p.pos, rest[i]))
  pose({ ...REST_POSE, knee: 120 })
  bellies.forEach(p => assert.ok(ringCentre(p).distanceTo(attached(p.d.P[0], 'knee', p.s)) < .002))
})

test('calf surfaces and shared Achilles connections remain continuous throughout knee and ankle actions', () => {
  for (const id of ['kn_flex', 'kn_ext', 'an_pf', 'an_df', 'squat', 'rdl']) {
    const action = ACTIONS.find(a => a.id === id)
    for (let step = 0; step <= 20; step++) {
      pose(actionPose(action, step / 20), action.side)
      for (const p of calves) {
        assert.ok(p.pos.every(Number.isFinite))
        const normal = p.geo.attributes.normal
        assert.ok(normal.array.every(Number.isFinite))
        for (let u = 1; u < p.n / 25 - 2; u++) for (let v = 2; v < 22; v++) {
          const a = u * 25 + v
          for (const delta of [1, 25]) {
            const b = a + delta
            const dot = normal.getX(a) * normal.getX(b) + normal.getY(a) * normal.getY(b) + normal.getZ(a) * normal.getZ(b)
            assert.ok(dot > 0, `${id}/${step}: ${p.d.name} ${p.s} at ${u},${v}`)
          }
        }
        if (p.d.pathStops) {
          assert.ok(ringCentre(p).distanceTo(attached(p.d.P[0], p.d.pathStops[0][1], p.s)) < .002)
          assert.ok(ringCentre(p, true).distanceTo(attached(p.d.P.at(-1), p.d.pathStops.at(-1)[1], p.s)) < .002)
        }
      }
      for (const side of [-1, 1]) {
        const junction = ringCentre(find('achilles-common', side))
        for (const name of ['gastrocnemius-medial', 'gastrocnemius-lateral', 'soleus-belly']) {
          assert.ok(ringCentre(find(name, side), true).distanceTo(junction) < .002, `${id}/${step}: ${name} Achilles junction`)
        }
      }
    }
  }
})
