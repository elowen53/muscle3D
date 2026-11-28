import assert from 'node:assert/strict'
import test from 'node:test'
import { FrontSide, Raycaster, Vector3 } from 'three'
import { ACTIONS } from '../src/data/anatomy.js'
import { actionPose, createAnatomyModel, REST_POSE } from '../src/lib/anatomy-model.js'
import { armBoneField } from '../src/lib/arm-bones.js'
import { scapulaField } from '../src/lib/scapula.js'
import { SCAPULA_REST, SHOULDER } from '../src/lib/scapula-frame.js'
import { LOFT_ROWS as rows, LOFT_TURNS as turns } from '../src/lib/shoulder-loft.js'
import { assertClosedPositiveSolid, assertFullRingSmoothness, assertNoPinchCollapse,
  assertPositiveSolidVolume, measureRingSpans } from './helpers/solid-muscle-gates.js'

const model = createAnatomyModel(), stride = turns + 1
const ids = ['supra', 'infra', 'subscap', 'teres_minor', 'teres']
const cuff = model.parts.filter(p => ids.includes(p.m?.id))
const shoulderActions = ACTIONS.filter(a => ['shAbd', 'shFlex', 'shRot', 'shHoriz', 'shrug'].some(k => k in a.to || k in (a.from || {})))
function pose(p) {
  model.applyPose(p)
  model.skinAll({ visibleOnly: true })
}
function isolate() {
  for (const p of model.parts) p.mesh.visible = cuff.includes(p)
}

test('production cuff meshes retain selection IDs, outward topology, full-ring continuity and width through shoulder actions', () => {
  isolate()
  pose(REST_POSE)
  const widths = new Map()
  assert.equal(cuff.length, ids.length * 2)
  for (const p of cuff) {
    assert.equal(p.mesh.userData.mid, p.m.id)
    assert.ok(model.pickables.includes(p.mesh))
    assert.equal(p.mesh.material.side, FrontSide)
    assertClosedPositiveSolid(p, p.mesh.name, p.m.id === 'supra' ? 5e-6 : 1e-5)
    widths.set(p, measureRingSpans(p, { stride, turns, rowStart: 8, rowEnd: rows - 3 }))
  }
  for (const action of shoulderActions) {
    const steps = 20
    for (let i = 0; i <= steps; i++) {
      pose(actionPose(action, i / steps))
      for (const p of cuff) {
        const name = p.mesh.name + ' ' + action.id + '@' + i / steps
        const fusiform = ['teres', 'teres_minor'].includes(p.m.id)
        const highAbduction = action.id === 'sh_abd' && i >= steps / 2
        assertPositiveSolidVolume(p, name, p.m.id === 'supra' ? 5e-6 : 1e-5, true)
        assertFullRingSmoothness(p, name, { stride, turns, rowStart: 3, rowEnd: rows - (fusiform ? 3 : 2),
          minDot: fusiform ? (highAbduction ? .60 : .40) : 0 })
        assertNoPinchCollapse(p, name, { stride, turns, rowStart: 8, rowEnd: rows - 3, restSpans: widths.get(p),
          minRatio: fusiform && highAbduction ? .42 : .38, minAbs: fusiform ? (highAbduction ? .009 : .008) : .004 })
      }
    }
  }
})

test('all five production solids clear both anatomical fields and anchor on the blade and humerus', () => {
  isolate()
  const a = new Vector3(), b = new Vector3()
  for (const action of shoulderActions) for (let step = 0; step <= 20; step++) {
    const t = step / 20
    pose(actionPose(action, t))
    for (const p of cuff.filter(p => p.s === 1)) {
      const inv = model.seg.uarmL.matrixWorld.clone().invert()
      let originGap = Infinity, insertionGap = Infinity
      for (let r = 0; r <= rows; r++) for (let col = 0; col < turns; col++) {
        const index = 3 * (r * stride + col)
        a.fromArray(p.b, index)
        b.fromArray(p.pos, index).applyMatrix4(inv).add(model.piv.uarmL)
        const blade = scapulaField(a.x, a.y, a.z), arm = armBoneField('humerus', b.x, b.y, b.z)
        if (blade < -1e-6 || arm < -1e-6) assert.fail(`${p.mesh.name} ${action.id}@${t}, ring ${r}/${col}: blade ${blade}, humerus ${arm}`)
        if (r === 0) originGap = Math.min(originGap, Math.abs(blade))
        if (r === rows) insertionGap = Math.min(insertionGap, Math.abs(arm))
      }
      assert.ok(originGap < .002 && insertionGap < .002, p.mesh.name + ' detached footprint ' + [originGap, insertionGap])
    }
  }
})

test('tendon centres remain on their assigned facets and crest across humeral rotation', () => {
  isolate()
  const point = new Vector3(), opposite = new Vector3()
  for (const id of ['sh_ir', 'sh_er', 'ohp']) for (const t of [0, .5, 1]) {
    pose(actionPose(shoulderActions.find(a => a.id === id), t))
    for (const p of cuff) {
      const arm = 'uarm' + (p.s === 1 ? 'L' : 'R')
      const centre = rows * stride
      point.fromArray(p.pos, 3 * (centre + turns / 4))
      opposite.fromArray(p.pos, 3 * (centre + 3 * turns / 4))
      point.lerp(opposite, .5).applyMatrix4(model.seg[arm].matrixWorld.clone().invert()).add(model.piv[arm])
      const x = point.x * p.s, y = point.y, z = point.z
      const facet = { supra: x > .217 && y > 1.434, infra: x > .224 && z < -.007,
        subscap: z > .015 && x < .222, teres_minor: y < 1.417 && z < -.008,
        teres: y < 1.38 && x < .210 && z > .004 }
      assert.ok(facet[p.m.id], p.mesh.name + ' misplaced tendon ' + [x, y, z])
    }
  }
})

test('trapezius covers the medial supraspinous fossa', () => {
  isolate()
  const supra = cuff.find(p => p.m.id === 'supra' && p.s === 1)
  const trap = model.parts.filter(p => p.m?.id === 'trap' && p.s === 1)
  for (const p of trap) p.mesh.visible = true
  const ray = new Raycaster(), point = new Vector3(), up = new Vector3()
  const meshes = [supra.mesh, ...trap.map(p => p.mesh)]
  for (const q of [REST_POSE, actionPose(shoulderActions.find(a => a.id === 'sh_abd'), .5)]) {
    pose(q)
    up.set(0, 1, 0).transformDirection(model.seg.girdleL.matrixWorld)
    // Sample over the medial belly of the actual production meshes in the blade frame.
    for (const r of [3, 6, 9]) {
      point.fromArray(supra.pos, 3 * (r * stride + turns / 4)).lerp(
        new Vector3().fromArray(supra.pos, 3 * (r * stride + 3 * turns / 4)), .5)
      ray.set(point.addScaledVector(up, .13), up.clone().negate())
      const hits = ray.intersectObjects(meshes)
      assert.equal(hits[0]?.object.userData.mid, 'trap')
      assert.ok(hits.some(hit => hit.object === supra.mesh))
    }
  }
})

test('broad cuff origins cover their assigned fossae on opposite faces of the blade', () => {
  isolate()
  pose(REST_POSE)
  const areas = {}, origin = new Vector3(...SHOULDER.bladeOrigin), basis = SCAPULA_REST.clone().invert()
  const a = new Vector3(), b = new Vector3(), c = new Vector3(), d = new Vector3(), lip = new Vector3()
  function centre(part, r, col, out) {
    return out.fromArray(part.b, 3 * (r * stride + col)).lerp(lip.fromArray(part.b, 3 * (r * stride + turns - col)), .5)
  }
  for (const p of cuff.filter(p => p.s === 1 && ['supra', 'infra', 'subscap'].includes(p.m.id))) {
    let area = 0
    for (let r = 0; r < 12; r++) for (let col = 0; col < turns / 2; col++) {
      centre(p, r, col, a); centre(p, r, col + 1, b)
      centre(p, r + 1, col, c); centre(p, r + 1, col + 1, d)
      area += .5 * (b.clone().sub(a).cross(c.clone().sub(a)).length() + b.sub(d).cross(c.sub(d)).length())
      a.sub(origin).applyQuaternion(basis)
      const spine = .008 + (a.x + .116) * .09
      if (p.m.id === 'supra') assert.ok(a.y > spine)
      if (p.m.id === 'infra') assert.ok(a.y < spine)
    }
    areas[p.m.id] = area
  }
  assert.ok(areas.supra > .0006 && areas.infra > 2 * areas.supra && areas.subscap > 2 * areas.supra)
})

test('cuff buffers are reused, mirror on both sides, skip elbow-only motion and catch up from hidden poses', () => {
  isolate()
  pose(REST_POSE)
  const high = actionPose(shoulderActions.find(a => a.id === 'ohp'), 1)
  const capture = () => cuff.map(p => p.pos.slice())
  const rest = capture()
  const buffers = cuff.map(p => p.b)
  const versions = cuff.map(p => p.geo.attributes.position.version)
  pose({ ...REST_POSE, elbow: 103 })
  assert.deepEqual(cuff.map(p => p.geo.attributes.position.version), versions)
  pose(high)
  const elevated = capture()
  for (const p of cuff) {
    assert.deepEqual(p.shapeSources.map(s => s.name), ['uarm' + (p.s > 0 ? 'L' : 'R')])
    if (p.s < 0) for (let j = 0; j < p.b.length; j += 3) {
      assert.equal(p.b[j], -p.twin.b[j])
      assert.equal(p.b[j + 1], p.twin.b[j + 1])
      assert.equal(p.b[j + 2], p.twin.b[j + 2])
    }
  }
  pose(REST_POSE)
  cuff.forEach((part, i) => assert.ok(part.pos.every((v, j) => v === rest[i][j]), part.mesh.name + ' rest round trip'))
  for (const p of cuff) p.mesh.visible = p.s < 0
  pose(high)
  isolate()
  model.skinAll({visibleOnly: true})
  cuff.forEach((part, i) => assert.ok(part.pos.every((v, j) => v === elevated[i][j]), part.mesh.name + ' hidden catch-up'))
  cuff.forEach((p, i) => assert.equal(p.b, buffers[i]))
})

test('independent right-arm rotation rebuilds against its own blade and preserves the left cuff', () => {
  isolate()
  pose(REST_POSE)
  const left = cuff.filter(p => p.s === 1)
  const versions = left.map(p => p.geo.attributes.position.version)
  model.seg.uarmR.rotation.y = -.65
  model.skinAll({ visibleOnly: true })
  const right = left.map(p => p.twin.b.slice())
  assert.deepEqual(left.map(p => p.geo.attributes.position.version), versions)
  assert.ok(left.every(p => p.b.some((x, j) => Math.abs(x - (j % 3 === 0 ? -1 : 1) * p.twin.b[j]) > .001)))
  model.seg.uarmL.rotation.y = .65
  model.skinAll({ visibleOnly: true })
  left.forEach((p, i) => assert.ok(p.b.every((v, j) => v === (j % 3 === 0 ? -1 : 1) * right[i][j])))
})
