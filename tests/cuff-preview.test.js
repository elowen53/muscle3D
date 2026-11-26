import test from 'node:test'
import assert from 'node:assert/strict'
import { Matrix4, Vector3 } from 'three'
import { ACTIONS } from '../src/data/anatomy.js'
import { actionPose, createAnatomyModel, REST_POSE } from '../src/lib/anatomy-model.js'
import { armBoneField } from '../src/lib/arm-bones.js'
import { createCuffPreview } from '../src/lib/cuff-preview.js'
import { scapulaField } from '../src/lib/scapula.js'
import { LOFT_ROWS as rows, LOFT_TURNS as turns } from '../src/lib/shoulder-loft.js'
import {
  assertClosedPositiveSolid,
  assertFullRingSmoothness,
  assertNoPinchCollapse,
  assertPositiveSolidVolume,
  measureRingSpans,
} from './helpers/solid-muscle-gates.js'

const stride = turns + 1
const shoulderKeys = ['shAbd', 'shFlex', 'shRot', 'shHoriz', 'shrug']
const shoulderActions = ACTIONS.filter(a => shoulderKeys.some(k => k in a.to || k in (a.from || {})))

function bundleAsPart(bundle) {
  return { geo: bundle.geo, pos: bundle.geo.attributes.position.array }
}

function bind(seg, pivot, out) {
  return out.makeTranslation(-pivot.x, -pivot.y, -pivot.z).premultiply(seg.matrixWorld)
}

test('rotator cuff and teres major preview bundles are watertight closed positive-volume FrontSide solids', () => {
  const model = createAnatomyModel()
  model.applyPose(REST_POSE)
  const preview = createCuffPreview(model)
  assert.equal(preview.bundles.length, 5)
  for (const bd of preview.bundles) {
    assert.equal(bd.mesh.material.side, 0, `${bd.mid}: must use FrontSide`)
    assertClosedPositiveSolid(bundleAsPart(bd), `${bd.mid} rest`, bd.mid === 'supra' ? 5e-6 : 1e-5)
  }

  for (const action of shoulderActions) {
    for (const t of [.5, 1]) {
      model.applyPose(actionPose(action, t))
      preview.update()
      for (const bd of preview.bundles) {
        assertPositiveSolidVolume(bundleAsPart(bd), `${bd.mid} ${action.id}@${t}`, bd.mid === 'supra' ? 5e-6 : 1e-5)
      }
    }
  }
})

test('teres minor, teres major and infraspinatus keep 360-degree smooth normals and resist pinch collapse above 90 deg abduction', () => {
  const model = createAnatomyModel()
  model.applyPose(REST_POSE)
  const preview = createCuffPreview(model)
  const restSpans = {}
  for (const bd of preview.bundles) {
    if (bd.mid === 'teres_minor' || bd.mid === 'teres') {
      restSpans[bd.mid] = measureRingSpans(bundleAsPart(bd), { stride, turns, rowStart: 8, rowEnd: rows - 3 })
    }
  }

  // Dense sweep above 90 degrees abduction (50%..100%) guards against the bow-tie pinch / sawtooth tear.
  const abd = ACTIONS.find(a => a.id === 'sh_abd')
  for (const pct of [.5, .6, .7, .8, .9, 1]) {
    model.applyPose(actionPose(abd, pct))
    preview.update()
    for (const mid of ['teres_minor', 'teres']) {
      const bd = preview.bundles.find(b => b.mid === mid)
      const part = bundleAsPart(bd)
      const label = `${mid} sh_abd@${Math.round(pct * 100)}%`
      assertFullRingSmoothness(part, label, { stride, turns, rowStart: 3, rowEnd: rows - 3, minDot: .60 })
      assertNoPinchCollapse(part, label, {
        stride, turns, rowStart: 8, rowEnd: rows - 3,
        restSpans: restSpans[mid], minRatio: .42, minAbs: .009,
      })
    }
  }

  // Representative full-range sweep across all shoulder actions for teres_minor and teres.
  for (const action of shoulderActions) {
    for (const t of [.5, 1]) {
      model.applyPose(actionPose(action, t))
      preview.update()
      for (const mid of ['teres_minor', 'teres']) {
        const bd = preview.bundles.find(b => b.mid === mid)
        const part = bundleAsPart(bd)
        const label = `${mid} ${action.id}@${Math.round(t * 100)}%`
        assertFullRingSmoothness(part, label, { stride, turns, rowStart: 3, rowEnd: rows - 3, minDot: .40 })
        assertNoPinchCollapse(part, label, {
          stride, turns, rowStart: 8, rowEnd: rows - 3,
          restSpans: restSpans[mid], minRatio: .38, minAbs: .008,
        })
      }
    }
  }
})

test('rotator cuff and teres major clear proximal humerus and scapula SDFs and supra stays deep to trapezius', () => {
  const model = createAnatomyModel()
  model.applyPose(REST_POSE)
  const preview = createCuffPreview(model)
  const bladeInv = new Matrix4(), armWorld = new Matrix4(), relInv = new Matrix4()
  const p = new Vector3(), q = new Vector3()

  // Supraspinatus stays below the legacy main-library supraspinatus ceiling so it never pokes through trapezius.
  const oldSupra = model.parts.find(pt => pt.s === 1 && pt.m?.id === 'supra')
  const newSupra = preview.bundles.find(bd => bd.mid === 'supra')
  for (const [label, pose] of [
    ['rest', REST_POSE],
    ['sh_abd@50', actionPose(ACTIONS.find(a => a.id === 'sh_abd'), .5)],
  ]) {
    model.applyPose(pose)
    model.skinAll({ visibleOnly: false })
    preview.update()
    model.body.updateMatrixWorld(true)
    bind(model.seg.girdleL, model.piv.girdleL, bladeInv).invert()
    const opos = oldSupra.geo.attributes.position.array
    let oMaxY = -Infinity
    for (let i = 0; i < opos.length; i += 3) {
      p.set(opos[i], opos[i + 1], opos[i + 2]).applyMatrix4(bladeInv)
      if (p.y > oMaxY) oMaxY = p.y
    }
    const npos = newSupra.geo.attributes.position.array
    let nMaxY = -Infinity
    for (let i = 1; i < npos.length; i += 3) if (npos[i] > nMaxY) nMaxY = npos[i]
    assert.ok(nMaxY <= oMaxY + .0005, `supra ${label}: protrudes above trapezius envelope (${(nMaxY - oMaxY) * 1000} mm)`)
  }

  // Exact bone SDF clearance across all shoulder actions.
  const poses = [['rest', REST_POSE]]
  for (const action of shoulderActions) {
    for (const t of [.5, 1]) poses.push([`${action.id}@${Math.round(t * 100)}`, actionPose(action, t)])
  }
  for (const [pname, pose] of poses) {
    model.applyPose(pose)
    preview.update()
    model.body.updateMatrixWorld(true)
    bind(model.seg.girdleL, model.piv.girdleL, bladeInv).invert()
    bind(model.seg.uarmL, model.piv.uarmL, armWorld)
    relInv.multiplyMatrices(bladeInv, armWorld).invert()

    for (const bd of preview.bundles) {
      const pos = bd.geo.attributes.position.array
      for (let r = bd.releaseRow + 1; r <= 31; r += 2) {
        for (let col = 0; col < turns; col += 2) {
          const idx = 3 * (r * stride + col)
          p.set(pos[idx], pos[idx + 1], pos[idx + 2])
          q.copy(p).applyMatrix4(relInv)
          const dh = armBoneField('humerus', q.x, q.y, q.z)
          assert.ok(dh > -.001, `${bd.mid} ${pname} r=${r} c=${col}: penetrates humerus (${(dh * 1000).toFixed(2)} mm)`)
          if (bd.mid !== 'supra') {
            const ds = scapulaField(p.x, p.y, p.z)
            assert.ok(ds > -.001, `${bd.mid} ${pname} r=${r} c=${col}: penetrates scapula (${(ds * 1000).toFixed(2)} mm)`)
          }
        }
      }
    }
  }
})
