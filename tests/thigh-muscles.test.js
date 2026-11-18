import test from 'node:test'
import assert from 'node:assert/strict'
import { Raycaster, Vector3 } from 'three'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTIONS } from '../src/data/anatomy.js'

const model = createAnatomyModel()
const ids = ['rf', 'vl', 'vm', 'vi', 'add', 'bf', 'semi']
const thighs = model.parts.filter(p => ids.includes(p.m?.id))
model.applyPose(REST_POSE)
model.skinAll()
// Keep the actual skeleton/deformer, but avoid rebuilding unrelated upper-body
// meshes in this focused suite. The full-model suite covers joint occlusion.
model.parts.splice(0, model.parts.length, ...thighs)
const pose = (p, side) => { model.applyPose(p, side); model.skinAll(); model.body.updateMatrixWorld(true) }
const find = (name, side) => thighs.find(p => p.d.name === name && p.s === side)
function ringCentre(p, last = false) {
  const centre = new Vector3(), start = last ? p.n - 25 : 0
  for (let i = 0; i < 24; i++) centre.add(new Vector3().fromArray(p.pos, (start + i) * 3))
  return centre.multiplyScalar(1 / 24)
}
function attached(point, bone, side) {
  const name = bone === 'root' ? bone : `${bone}${side > 0 ? 'L' : 'R'}`
  return new Vector3(point[0] * side, point[1], point[2]).sub(model.piv[name]).applyMatrix4(model.seg[name].matrixWorld)
}

test('thigh groups contain four quadriceps heads, five adductors and both biceps heads', () => {
  for (const side of [-1, 1]) {
    for (const name of ['rectus-femoris', 'vastus-lateralis', 'vastus-medialis', 'vastus-intermedius',
      'adductor-longus', 'adductor-brevis', 'adductor-magnus', 'adductor-magnus-hamstring', 'pectineus', 'gracilis',
      'biceps-femoris-long', 'biceps-femoris-short', 'semitendinosus', 'semimembranosus']) assert.ok(find(name, side), name)
  }
})

test('quadriceps proportions and posterior layering follow the visible anatomical compartments', () => {
  pose(REST_POSE)
  const meshes = model.pickables.filter(m => ids.includes(m.userData.mid))
  for (const side of [-1, 1]) {
    const posterior = model.pickables.filter(m => ['glute_max', 'bf', 'semi'].includes(m.userData.mid))
    const proximalHits = new Raycaster(new Vector3(.065 * side, .87, -.4), new Vector3(0, 0, 1)).intersectObjects(posterior)
    assert.equal(proximalHits[0]?.object.userData.mid, 'glute_max', 'ischial hamstring origin must lie beneath maximus')
    assert.ok(proximalHits.some(h => h.object.userData.mid === 'bf'))
    assert.ok(proximalHits.some(h => h.object.userData.mid === 'semi'))
    for (const [x, y, z, dz, superficial, deep] of [
      [.095, .73, .4, -1, 'rectus-femoris', 'vastus-intermedius'],
      [.064, .72, -.4, 1, 'semitendinosus', 'semimembranosus'],
      [.13, .67, -.4, 1, 'biceps-femoris-long', 'biceps-femoris-short'],
    ]) {
      const hits = new Raycaster(new Vector3(x * side, y, z), new Vector3(0, 0, dz)).intersectObjects(meshes)
      const suffix = side > 0 ? 'L' : 'R'
      assert.equal(hits[0]?.object.name, superficial + suffix)
      assert.ok(hits.some(h => h.object.name === deep + suffix))
    }
    // Compare rendered cross-sectional widths, not unmeasured population ratios.
    const widest = p => {
      let width = 0
      for (let i = 0; i < p.n; i += 25) {
        const x = Array.from({ length: 24 }, (_, k) => p.pos[(i + k) * 3])
        width = Math.max(width, Math.max(...x) - Math.min(...x))
      }
      return width
    }
    assert.ok(widest(find('vastus-lateralis', side)) > widest(find('rectus-femoris', side)))
    assert.ok(widest(find('vastus-intermedius', side)) > widest(find('rectus-femoris', side)))
    assert.ok(find('vastus-medialis', side).d.P[0][1] > .85, 'medialis must extend into the proximal thigh')
  }
})

test('vastus origins follow the femur and their insertions follow the gliding patella', () => {
  pose(REST_POSE)
  const vasti = thighs.filter(p => ['vl', 'vm', 'vi'].includes(p.m.id))
  const rest = vasti.map(p => ringCentre(p, true))
  pose({ ...REST_POSE, knee: 120 })
  vasti.forEach((p, index) => {
    assert.ok(ringCentre(p).distanceTo(attached(p.d.P[0], 'hip', p.s)) < .001)
    assert.ok(ringCentre(p, true).distanceTo(rest[index]) > .025)
    const target = attached(p.d.P.at(-1), 'patella', p.s)
    assert.ok(ringCentre(p, true).distanceTo(target) < .001)
  })
})

test('thigh surfaces stay smooth and biarticular tendon ends stay attached throughout hip/knee actions', () => {
  for (const id of ['hip_flex', 'hip_ext', 'hip_abd', 'hip_add', 'kn_flex', 'kn_ext', 'squat', 'rdl']) {
    const action = ACTIONS.find(a => a.id === id)
    for (let step = 0; step <= 20; step++) {
      pose(actionPose(action, step / 20), action.side)
      for (const p of thighs) {
        assert.ok(p.pos.every(Number.isFinite))
        const normal = p.geo.attributes.normal
        assert.ok(normal.array.every(Number.isFinite))
        const sheet = p.d.t === 's', rows = sheet ? Math.ceil(p.d.nv * 1.5) + 1 : 25
        const columns = p.n / rows / (sheet ? 2 : 1)
        for (let layer = 0; layer < (sheet ? 2 : 1); layer++) {
          for (let u = 1; u < columns - 2; u++) for (let v = 2; v < rows - 3; v++) {
            const a = layer * p.n / 2 + u * rows + v
            for (const delta of [1, rows]) {
              const b = a + delta
              const dot = normal.getX(a) * normal.getX(b) + normal.getY(a) * normal.getY(b) + normal.getZ(a) * normal.getZ(b)
              assert.ok(dot > 0, `${id}/${step}: ${p.d.name} side ${p.s} layer ${layer} at ${u},${v}`)
            }
          }
        }
        if (p.d.pathStops) {
          const originBone = p.d.pathStops[0][1], insertionBone = p.d.pathStops.at(-1)[1]
          assert.ok(ringCentre(p).distanceTo(attached(p.d.P[0], originBone, p.s)) < .002)
          assert.ok(ringCentre(p, true).distanceTo(attached(p.d.P.at(-1), insertionBone, p.s)) < .002)
        }
        if (sheet) {
          // Endpoints of the insertion edge remain on the femur; adductors
          // other than gracilis must not acquire a knee attachment.
          for (const [u, point] of [[0, p.d.I[0]], [columns - 1, p.d.I.at(-1)]]) {
            const actual = new Vector3().fromArray(p.pos, (u * rows + rows - 1) * 3)
            assert.ok(actual.distanceTo(attached(point, 'hip', p.s)) < 1e-6)
          }
        }
      }
    }
  }
})
