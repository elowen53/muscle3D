import test from 'node:test'
import assert from 'node:assert/strict'
import { FrontSide, Raycaster, Vector3 } from 'three'
import { ACTIONS } from '../src/data/anatomy.js'
import { actionPose, createAnatomyModel, REST_POSE } from '../src/lib/anatomy-model.js'
import { armBoneField } from '../src/lib/arm-bones.js'
import { SHOULDER } from '../src/lib/shoulder-kinematics.js'
import { LOFT_ROWS, LOFT_TURNS } from '../src/lib/shoulder-loft.js'

const model = createAnatomyModel()
const pose = p => { model.applyPose(p); model.skinAll(); model.body.updateMatrixWorld(true) }
const part = (id, side) => model.parts.find(p => p.m?.id === id && p.s === side)
const point = (p, i, out = new Vector3()) => out.fromArray(p.pos, 3 * i)
const stride = LOFT_TURNS + 1
const half = LOFT_TURNS / 2

// Groove-facing rim: col = 0 (across = 1, lateral edge) on pec_clav, col = half (across = 0, anterior-medial edge) on delt_ant.
function rimAtHeight(p, col, y) {
  const a = new Vector3(), b = new Vector3()
  for (let r = 0; r < LOFT_ROWS; r++) {
    point(p, r * stride + col, a)
    point(p, (r + 1) * stride + col, b)
    if ((a.y >= y && b.y <= y) || (a.y <= y && b.y >= y)) {
      return a.lerp(b, (a.y - y) / ((a.y - b.y) || 1))
    }
  }
  throw new Error(`No rim at height ${y} for ${p.m.id}`)
}

test('deltopectoral rims form a narrowing clavicular triangle without a deep anterior step at rest', () => {
  pose(REST_POSE)
  for (const side of [-1, 1]) {
    // Both pec_clav (u = 0) and delt_ant (u = 0) have their deltopectoral-facing border at col = half (across = 0).
    const pec = part('pec_clav', side), delt = part('delt_ant', side)
    const proximal = point(pec, half).distanceTo(point(delt, half))
    assert.ok(proximal > .018 && proximal < .042, `preserve the clavicular triangle (${(proximal * 1000).toFixed(1)} mm)`)
    let previousWidth = Infinity
    for (const y of [1.465, 1.455, 1.445, 1.435]) {
      const p = rimAtHeight(pec, half, y), d = rimAtHeight(delt, half, y)
      const width = side * (d.x - p.x)
      assert.ok(width > .001 && width < .034, `distinct, adjacent muscle borders at y=${y} (${(width * 1000).toFixed(1)} mm)`)
      assert.ok(width < previousWidth, 'triangle should narrow inferiorly')
      assert.ok(Math.abs(d.z - p.z) < .024, 'avoid a deep step between anterior rims')
      previousWidth = width
    }
  }
})

test('anterior deltoid overlies the distal pectoral insertion while all five heads remain separately selectable', () => {
  pose(REST_POSE)
  const ids = ['pec_clav', 'pec_stern', 'delt_ant', 'delt_mid', 'delt_post']
  const meshes = model.pickables.filter(p => ids.includes(p.userData.mid))
  for (const id of ids) {
    const group = meshes.filter(p => p.userData.mid === id)
    assert.equal(group.length, 2, `${id} has left and right selectable meshes`)
    for (const m of group) assert.equal(m.material.side, FrontSide)
  }
  for (const side of [-1, 1]) {
    const pec = part('pec_clav', side)
    const end = point(pec, LOFT_ROWS * stride + half)
    const ray = new Raycaster(new Vector3(end.x, end.y, .4), new Vector3(0, 0, -1))
    const hits = ray.intersectObjects(meshes)
    assert.equal(hits[0]?.object.userData.mid, 'delt_ant')
    assert.ok(hits.some(hit => hit.object.userData.mid === 'pec_clav'))
  }
})

test('all three deltoid heads remain closed positive-volume solids that hug the humeral head without tenting', () => {
  const deltoids = model.parts.filter(p => ['delt_ant', 'delt_mid', 'delt_post'].includes(p.m?.id))
  const shoulderActions = ACTIONS.filter(a => a.g === '肩关节' || a.id === 'ohp')
  const a = new Vector3(), b = new Vector3(), c = new Vector3(), v = new Vector3()

  for (const action of shoulderActions) {
    for (const t of [0, .5, .55, 1]) {
      pose(actionPose(action, t))
      for (const p of deltoids) {
        let volume = 0
        const idx = p.geo.index.array
        for (let i = 0; i < idx.length; i += 3) {
          point(p, idx[i], a); point(p, idx[i + 1], b); point(p, idx[i + 2], c)
          volume += a.dot(b.cross(c)) / 6
        }
        assert.ok(volume > 1e-5, `${action.id}/${t}/${p.m.id}/${p.s}: non-positive volume ${volume}`)

        const armName = p.s > 0 ? 'uarmL' : 'uarmR'
        const invArm = model.seg[armName].matrixWorld.clone().invert()
        for (let r = 5; r <= 26; r += 3) {
          for (let col = 0; col < LOFT_TURNS; col += 4) {
            point(p, r * stride + col, v).applyMatrix4(invArm).add(model.piv[armName])
            const sdf = armBoneField('humerus', p.s * v.x, v.y, v.z)
            assert.ok(sdf > -.0012, `${action.id}/${t}/${p.m.id}/${p.s}: belly penetrates humerus (${(sdf * 1000).toFixed(2)} mm)`)
          }
        }
      }

      // Guard against mid-elevation hollow tenting: at 55% abduction / OHP, the deep surface
      // of the middle deltoid sits within millimetres of the proximal humerus/tubercle bone surface
      // rather than arching centimetres into empty air above it.
      if ((action.id === 'sh_abd' || action.id === 'ohp') && t === .55) {
        for (const side of [1, -1]) {
          const mid = part('delt_mid', side)
          const armName = side > 0 ? 'uarmL' : 'uarmR'
          const invArm = model.seg[armName].matrixWorld.clone().invert()
          let minBoneGap = Infinity
          for (let r = 4; r <= 22; r++) {
            for (let col = 0; col < LOFT_TURNS; col++) {
              point(mid, r * stride + col, v).applyMatrix4(invArm).add(model.piv[armName])
              minBoneGap = Math.min(minBoneGap, armBoneField('humerus', side * v.x, v.y, v.z))
            }
          }
          assert.ok(minBoneGap < .008, `${action.id} 55% side ${side}: deltoid tents ${(minBoneGap * 1000).toFixed(1)} mm above humerus`)
        }
      }
    }
  }
})
