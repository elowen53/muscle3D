import test from 'node:test'
import assert from 'node:assert/strict'
import { FrontSide, Raycaster, Triangle, Vector3 } from 'three'
import { ACTIONS } from '../src/data/anatomy.js'
import { createAnatomyModel, actionPose, REST_POSE } from '../src/lib/anatomy-model.js'
import { armBoneField } from '../src/lib/arm-bones.js'
import { LOFT_ROWS, LOFT_TURNS } from '../src/lib/shoulder-loft.js'

const model = createAnatomyModel()
const chest = model.parts.filter(part => ['pec_clav', 'pec_stern'].includes(part.m?.id))
const pose = (p, side) => { model.applyPose(p, side); model.skinAll(); model.body.updateMatrixWorld(true) }
const point = (part, index, out = new Vector3()) => out.fromArray(part.pos, index * 3)

function verifyClosedSolid(part, label) {
  const pos = part.pos, idx = part.geo.index.array
  assert.ok(pos.every(Number.isFinite), `${label}: non-finite vertex`)
  assert.ok(part.geo.attributes.normal.array.every(Number.isFinite), `${label}: non-finite normal`)
  const keyOf = i => `${Math.round(pos[3 * i] * 1e6)},${Math.round(pos[3 * i + 1] * 1e6)},${Math.round(pos[3 * i + 2] * 1e6)}`
  const halfEdges = new Set()
  let volume = 0
  const a = new Vector3(), b = new Vector3(), c = new Vector3(), ab = new Vector3(), ac = new Vector3()
  for (let i = 0; i < idx.length; i += 3) {
    const ia = idx[i], ib = idx[i + 1], ic = idx[i + 2]
    point(part, ia, a); point(part, ib, b); point(part, ic, c)
    ab.copy(b).sub(a); ac.copy(c).sub(a)
    assert.ok(ab.cross(ac).length() > 1e-12, `${label}: degenerate triangle at ${i / 3}`)
    volume += a.dot(b.cross(c)) / 6
    const ka = keyOf(ia), kb = keyOf(ib), kc = keyOf(ic)
    halfEdges.add(`${ka}->${kb}`)
    halfEdges.add(`${kb}->${kc}`)
    halfEdges.add(`${kc}->${ka}`)
  }
  for (const edge of halfEdges) {
    const [u, v] = edge.split('->')
    assert.ok(halfEdges.has(`${v}->${u}`), `${label}: open boundary edge ${edge}`)
  }
  assert.ok(volume > 1e-5, `${label}: non-positive signed volume ${volume}`)
}

test('pectoralis heads are closed watertight solids that stay in sulcus contact throughout every action', () => {
  for (const part of chest) assert.equal(part.mesh.material.side, FrontSide)
  const stride = LOFT_TURNS + 1, half = LOFT_TURNS / 2
  const a = new Vector3(), b = new Vector3(), tri = new Triangle(), closest = new Vector3()

  pose(REST_POSE)
  for (const part of chest) verifyClosedSolid(part, `rest/${part.m.id}/${part.s}`)

  for (const action of ACTIONS) for (const progress of [0, .25, .5, .75, 1]) {
    pose(actionPose(action, progress), action.side)
    for (const side of [1, -1]) {
      const clav = chest.find(p => p.s === side && p.m.id === 'pec_clav')
      const stern = chest.find(p => p.s === side && p.m.id === 'pec_stern')
      for (const part of [clav, stern]) {
        assert.ok(part.pos.every(Number.isFinite))
        assert.ok(part.geo.attributes.normal.array.every(Number.isFinite))
      }
      // Mid-belly border between clavicular medial-inferior rim (col = 0, u = 1) and
      // sternocostal superior rim (col = half, u = 0) stays closely apposed.
      const sternIdx = stern.geo.index.array
      for (const row of [6, 12, 18, 24]) {
        point(clav, row * stride, a)
        let minDist = Infinity
        for (let i = 0; i < sternIdx.length; i += 3) {
          point(stern, sternIdx[i], tri.a)
          point(stern, sternIdx[i + 1], tri.b)
          point(stern, sternIdx[i + 2], tri.c)
          tri.closestPointToPoint(a, closest)
          minDist = Math.min(minDist, a.distanceTo(closest))
        }
        assert.ok(minDist < .024, `${action.id} ${progress} side ${side} row ${row}: separated clavipectoral border (${(minDist * 1000).toFixed(1)} mm)`)
      }
    }
  }
})

test('upper chest is covered by solid muscle at rest and clavicular lamina overlies sternocostal insertion', () => {
  pose(REST_POSE)
  const meshes = model.pickables.filter(mesh => ['pec_clav', 'pec_stern'].includes(mesh.userData.mid))
  const torso = model.pickables.filter(mesh => model.parts.some(p => p.d.t === 'torso' && p.geo === mesh.geometry))
  const ray = new Raycaster()
  for (const side of [1, -1]) {
    for (const [x, y] of [[.055, 1.45], [.075, 1.445], [.095, 1.43], [.115, 1.415]]) {
      ray.set(new Vector3(side * x, y, .4), new Vector3(0, 0, -1))
      const muscle = ray.intersectObjects(meshes)[0]
      const wall = ray.intersectObjects(torso)[0]
      assert.ok(muscle && wall && muscle.distance < wall.distance, `${side} ${x},${y}: chest wall exposed`)
    }
    // Bilaminar tendon layering near the humeral crest: anterior clavicular lamina lies superficial to sternocostal.
    const clav = chest.find(p => p.s === side && p.m.id === 'pec_clav')
    const distal = point(clav, (LOFT_ROWS - 1) * (LOFT_TURNS + 1) + LOFT_TURNS / 4)
    ray.set(new Vector3(distal.x, distal.y + .006, .4), new Vector3(0, 0, -1))
    const hits = ray.intersectObjects(meshes)
    assert.equal(hits[0]?.object.userData.mid, 'pec_clav', 'clavicular lamina is superficial')
    assert.ok(hits.some(h => h.object.userData.mid === 'pec_stern'), 'sternocostal lamina lies deep beneath clavicular')
  }
  for (const id of ['pec_clav', 'pec_stern']) {
    assert.equal(meshes.filter(mesh => mesh.userData.mid === id).length, 2, 'heads remain independently selectable')
  }
})

test('shoulder abduction keeps positive solid volume, smooth belly normals and humerus clearance', () => {
  const action = ACTIONS.find(item => item.id === 'sh_abd')
  const stride = LOFT_TURNS + 1
  const v = new Vector3()
  for (let step = 0; step <= 36; step++) {
    pose(actionPose(action, step / 36))
    for (const part of chest) {
      verifyClosedSolid(part, `sh_abd/${step}/${part.m.id}/${part.s}`)
      const normal = part.geo.attributes.normal
      // Check anterior superficial belly face (cols 20..28, rows 6..26) for smooth normal continuity.
      for (let r = 6; r < 26; r++) {
        for (let col = 20; col <= 28; col++) {
          const a = r * stride + col, b = (r + 1) * stride + col
          const dot = normal.getX(a) * normal.getX(b) + normal.getY(a) * normal.getY(b) + normal.getZ(a) * normal.getZ(b)
          assert.ok(dot > .2, `${part.m.id} side ${part.s} step ${step}: folded anterior belly at row ${r}, col ${col} (${dot.toFixed(3)})`)
        }
      }
      // Mid-belly vertices stay outside the humerus bone SDF.
      const armName = part.s > 0 ? 'uarmL' : 'uarmR'
      const invArm = model.seg[armName].matrixWorld.clone().invert()
      for (let r = 6; r <= 24; r += 3) {
        for (let col = 0; col < LOFT_TURNS; col += 4) {
          point(part, r * stride + col, v).applyMatrix4(invArm).add(model.piv[armName])
          const sdf = armBoneField('humerus', part.s * v.x, v.y, v.z)
          assert.ok(sdf > -.001, `${part.m.id} side ${part.s} step ${step}: belly penetrates humerus (${(sdf * 1000).toFixed(2)} mm)`)
        }
      }
    }
  }
})
