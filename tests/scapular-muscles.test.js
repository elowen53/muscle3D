import test from 'node:test'
import assert from 'node:assert/strict'
import { FrontSide, Matrix4, Raycaster, Vector3 } from 'three'
import { ACTIONS, ACTION_BY_ID } from '../src/data/anatomy.js'
import { actionPose, createAnatomyModel, REST_POSE } from '../src/lib/anatomy-model.js'
import { armBoneField } from '../src/lib/arm-bones.js'
import { scapulaField } from '../src/lib/scapula.js'
import { scapularMuscleIds } from '../src/lib/scapular-muscles.js'
import { LOFT_ROWS, LOFT_TURNS } from '../src/lib/shoulder-loft.js'
import {
  assertBoneFieldClearance, assertClosedPositiveSolid, assertPositiveSolidVolume,
  assertSmoothRingNormals, vertexPoint as point,
} from './helpers/solid-muscle-gates.js'

const model = createAnatomyModel()
const scapularParts = model.parts.filter(p => scapularMuscleIds.includes(p.m?.id))
const stride = LOFT_TURNS + 1
const pose = (p, side) => { model.applyPose(p, side); model.skinAll(); model.body.updateMatrixWorld(true) }

test('all five scapular muscles are FrontSide closed watertight solids with bilateral mirror symmetry', () => {
  const expectedCounts = { trap: 8, rhomboid: 4, levator: 2, pec_minor: 6, serratus: 20 }
  for (const [id, count] of Object.entries(expectedCounts)) {
    const group = scapularParts.filter(p => p.m.id === id)
    assert.equal(group.length, count, `${id} bundle count`)
    for (const part of group) assert.equal(part.mesh.material.side, FrontSide, `${id} FrontSide`)
  }

  pose(REST_POSE)
  for (const part of scapularParts) {
    assertClosedPositiveSolid(part, `rest/${part.d.name}/${part.s}`, 3e-6)
  }

  // Bilateral mirror symmetry check at rest and elevated pose.
  for (const p of [REST_POSE, actionPose(ACTION_BY_ID.sh_abd, .75)]) {
    pose(p)
    for (const left of scapularParts.filter(part => part.s === 1)) {
      const right = left.twin
      assert.ok(right && right.s === -1, `${left.d.name} missing mirror twin`)
      for (let i = 0; i < left.pos.length; i += 3) {
        assert.ok(Math.abs(left.pos[i] + right.pos[i]) < 1e-4, `${left.d.name} x mirror mismatch`)
        assert.ok(Math.abs(left.pos[i + 1] - right.pos[i + 1]) < 1e-4, `${left.d.name} y mirror mismatch`)
        assert.ok(Math.abs(left.pos[i + 2] - right.pos[i + 2]) < 1e-4, `${left.d.name} z mirror mismatch`)
      }
    }
  }
})

test('scapular muscles keep positive volume, smooth superficial bellies, and bone SDF clearance across actions', () => {
  const actionIds = ['sh_abd', 'sh_flex', 'sh_ext', 'sh_hadd', 'sh_habd', 'sh_er', 'sh_ir', 'shrug', 'ohp', 'tr_flex', 'squat', 'rdl']
  const smoothKeys = new Set(['trap-ac', 'trap-mid', 'trap-low', 'lev', 'pec-r3', 'pec-r4', 'pec-r5',
    'serr-上1', 'serr-上2', 'serr-中2', 'serr-中3', 'serr-下5', 'serr-下6', 'serr-下7', 'serr-下8', 'serr-下9'])
  const invBlade = new Matrix4(), v = new Vector3()

  for (const id of actionIds) {
    const action = ACTIONS.find(a => a.id === id)
    for (const progress of [0, .5, 1]) {
      pose(actionPose(action, progress), action.side)
      // Transform world vertices into left scapula rest space via girdleL matrixWorld.
      invBlade.copy(model.seg.girdleL.matrixWorld).invert()
      const pivGirdle = model.piv.girdleL
      for (const part of scapularParts) {
        const label = `${id}@${progress}/${part.d.name}/${part.s}`
        assertPositiveSolidVolume(part, label, 3e-6)
        if (part.s === 1 && smoothKeys.has(part.d.name)) {
          assertSmoothRingNormals(part, label, {
            stride, rowStart: 6, rowEnd: LOFT_ROWS - 6, colStart: 4, colEnd: 12, minDot: .2,
          })
        }
        if (part.s === 1) {
          assertBoneFieldClearance(part, model, {
            segmentBase: 'uarm', boneName: 'humerus', field: armBoneField,
            stride, rowStart: 4, rowEnd: LOFT_ROWS - 4, rowStep: 4, turns: LOFT_TURNS, colStep: 4, minSdf: -.001,
          }, label)
          for (let r = 4; r <= LOFT_ROWS - 4; r += 3) {
            for (let col = 0; col < LOFT_TURNS; col += 4) {
              point(part, r * stride + col, v).applyMatrix4(invBlade).add(pivGirdle)
              const sdf = scapulaField(v.x, v.y, v.z)
              assert.ok(sdf > -.0012, `${label}: penetrates scapula at r=${r} c=${col} (${(sdf * 1000).toFixed(2)} mm)`)
            }
          }
        }
      }
    }
  }
})

test('adjacent bundles stay apposed in sulcus contact and trapezius overlies deep rhomboids', () => {
  const a = new Vector3(), b = new Vector3()
  const half = LOFT_TURNS / 2
  const leftPart = name => scapularParts.find(p => p.s === 1 && p.d.name === name)

  // Mid/lower trapezius shared border (trap-mid u=1 col=0 <-> trap-low u=0 col=half) stays closed through 180°.
  for (const [label, p] of [
    ['rest', REST_POSE],
    ['sh_abd@0.5', actionPose(ACTION_BY_ID.sh_abd, .5)],
    ['sh_abd@1', actionPose(ACTION_BY_ID.sh_abd, 1)],
    ['ohp@1', actionPose(ACTION_BY_ID.ohp, 1)],
  ]) {
    pose(p)
    const mid = leftPart('trap-mid'), low = leftPart('trap-low')
    for (let r = 6; r <= 28; r += 4) {
      point(mid, r * stride + 0, a)
      point(low, r * stride + half, b)
      const gap = a.distanceTo(b)
      assert.ok(gap < .006, `${label} row ${r}: trap-mid/low split (${(gap * 1000).toFixed(1)} mm)`)
    }
  }

  // Rhomboid minor/major shared border and dorsal trapezius coverage at rest.
  pose(REST_POSE)
  const rMin = leftPart('rhom-min'), rMaj = leftPart('rhom-maj')
  for (let r = 6; r <= 28; r += 4) {
    point(rMin, r * stride + 0, a)
    point(rMaj, r * stride + half, b)
    assert.ok(a.distanceTo(b) < .005, `rest row ${r}: rhomboid minor/major split`)
  }

  const ray = new Raycaster()
  const backMeshes = scapularParts.filter(p => ['trap', 'rhomboid', 'levator'].includes(p.m.id)).map(p => p.mesh)
  const torsoMeshes = model.pickables.filter(m => model.parts.some(p => p.d.t === 'torso' && p.geo === m.geometry))
  for (const side of [1, -1]) {
    for (const [x, y] of [[.04, 1.44], [.05, 1.41], [.04, 1.37]]) {
      ray.set(new Vector3(side * x, y, -.5), new Vector3(0, 0, 1))
      const hits = ray.intersectObjects(backMeshes)
      const wall = ray.intersectObjects(torsoMeshes)[0]
      assert.equal(hits[0]?.object.userData.mid, 'trap', `side ${side} (${x},${y}): trapezius must be superficial`)
      assert.ok(hits.some(h => h.object.userData.mid === 'rhomboid'), `side ${side} (${x},${y}): rhomboid lies deep to trapezius`)
      assert.ok(wall && hits[0].distance < wall.distance, `side ${side} (${x},${y}): back wall exposed`)
    }
  }
})

test('scapular muscles skip rebuilds on unrelated elbow and knee motions', () => {
  pose(REST_POSE)
  const before = scapularParts.map(p => p.geo.attributes.position.version)
  for (const id of ['el_flex', 'kn_flex']) {
    pose(actionPose(ACTION_BY_ID[id], .7), ACTION_BY_ID[id].side)
    scapularParts.forEach((p, i) => {
      assert.equal(p.geo.attributes.position.version, before[i], `${id}: ${p.d.name} should not rebuild`)
    })
  }
})
