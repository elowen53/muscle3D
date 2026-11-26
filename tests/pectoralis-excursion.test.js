import test from 'node:test'
import assert from 'node:assert/strict'
import { ACTIONS } from '../src/data/anatomy.js'
import { createAnatomyModel, actionPose, REST_POSE } from '../src/lib/anatomy-model.js'
import { LOFT_ROWS, LOFT_TURNS } from '../src/lib/shoulder-loft.js'

const model = createAnatomyModel()
const chest = model.parts.filter(p => ['pec_clav', 'pec_stern'].includes(p.m?.id))
const heads = chest.filter(p => p.m.id === 'pec_clav')
model.parts.splice(0, model.parts.length, ...chest)
const pose = p => { model.applyPose(p); model.skinAll() }
const action = id => ACTIONS.find(a => a.id === id)
const distance = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2])

/** Fibre and cross-section metrics on the closed solid loft (part.b). */
function measure(part) {
  const stride = LOFT_TURNS + 1, half = LOFT_TURNS / 2
  const at = (col, row) => {
    const i = (row * stride + col) * 3
    return [part.b[i], part.b[i + 1], part.b[i + 2]]
  }
  const tendinous = (col, row) => part.tend[row * stride + col]
  // Sample longitudinal paths across the superficial face (cols 1..half-1) from origin to insertion.
  const cols = []
  for (let c = 1; c < half; c++) cols.push(c)
  let belly = 0, tendon = 0, arc = 0, chord = 0
  for (const col of cols) {
    for (let row = 1; row <= LOFT_ROWS; row++) {
      const length = distance(at(col, row), at(col, row - 1))
      arc += length
      if (Math.max(tendinous(col, row), tendinous(col, row - 1)) < .5) belly += length
      else if (Math.min(tendinous(col, row), tendinous(col, row - 1)) > .5) tendon += length
    }
    chord += distance(at(col, 0), at(col, LOFT_ROWS))
  }
  // Mid-belly solid transverse width between opposite lateral borders (col = 0 and col = half),
  // projected orthogonal to the local longitudinal tangent.
  const mid = Math.floor(LOFT_ROWS / 2)
  const p = at(0, mid), q = at(half, mid)
  const a = at(half / 2, mid + 1), b = at(half / 2, mid - 1)
  const t = [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
  const d = [p[0] - q[0], p[1] - q[1], p[2] - q[2]]
  const along = (d[0] * t[0] + d[1] * t[1] + d[2] * t[2]) / (Math.hypot(...t) || 1)
  const width = Math.sqrt(Math.max(0, d[0] * d[0] + d[1] * d[1] + d[2] * d[2] - along * along))
  const nCols = cols.length
  return { belly: belly / nCols, tendon: tendon / nCols, slack: arc / chord, width }
}

pose(REST_POSE)
const rest = heads.map(measure)
const chestRest = chest.map(measure)
const POSES = [['sh_flex', .25], ['sh_flex', .45], ['sh_abd', .25], ['sh_abd', .45], ['sh_hadd', 0], ['sh_hadd', .5], ['sh_hadd', 1], ['rdl', 1]]

test('clavicular fibres keep their tendon length and stay taut instead of buckling', () => {
  for (const [id, progress] of POSES) {
    pose(actionPose(action(id), progress))
    heads.forEach((part, i) => {
      const now = measure(part), label = `${id} ${progress}, side ${part.s}`
      const tendon = now.tendon / rest[i].tendon - 1
      assert.ok(Math.abs(tendon) < .06, `${label}: tendon length changes ${(tendon * 100).toFixed(1)}%`)
      assert.ok(now.slack < rest[i].slack + .06, `${label}: fibres buckle (arc/chord ${now.slack.toFixed(2)}, rest ${rest[i].slack.toFixed(2)})`)
    })
  }
})

test('clavicular head keeps a solid belly width when its attachments line up with the fibres', () => {
  for (const [id, progress] of [['sh_flex', .45], ['sh_abd', .45], ['sh_hadd', 0], ['sh_hadd', 1], ['rdl', 1]]) {
    pose(actionPose(action(id), progress))
    heads.forEach((part, i) => {
      const width = measure(part).width / rest[i].width
      assert.ok(width > .56, `${id} ${progress}, side ${part.s}: mid-belly width falls to ${(width * 100).toFixed(0)}% of rest`)
    })
  }
})

test('clavicular belly shortens continuously through horizontal adduction', () => {
  let previous
  for (let step = 0; step <= 20; step++) {
    pose(actionPose(action('sh_hadd'), step / 20))
    const now = heads.map(measure)
    if (previous) heads.forEach((part, i) => assert.ok(now[i].belly < previous[i].belly, `side ${part.s}: belly does not shorten at step ${step}`))
    previous = now
  }
  heads.forEach((part, i) => {
    const change = previous[i].belly / rest[i].belly - 1
    assert.ok(change < -.28, `side ${part.s}: belly shortens only ${(change * 100).toFixed(1)}% at full horizontal adduction`)
  })
})

test('both sides match and the rest shape does not depend on the pose history', () => {
  for (const [id, progress] of POSES) {
    pose(actionPose(action(id), progress))
    const [left, right] = heads.map(measure)
    assert.ok(Math.abs(left.belly - right.belly) < 1e-6 && Math.abs(left.width - right.width) < 1e-6, `${id} ${progress}: sides differ`)
  }
  pose(actionPose(action('sh_flex'), 1)); pose(REST_POSE)
  heads.map(measure).forEach((now, i) => assert.ok(
    Math.abs(now.belly - rest[i].belly) < 1e-9 && Math.abs(now.slack - rest[i].slack) < 1e-9,
    'rest shape changed after a full elevation',
  ))
})

test('both chest heads keep their tendon length and width through the full shoulder extension', () => {
  for (let step = 0; step <= 20; step++) {
    pose(actionPose(action('sh_ext'), step / 20))
    chest.forEach((part, i) => {
      const now = measure(part), reference = chestRest[i]
      assert.ok(Math.abs(now.tendon / reference.tendon - 1) < .06,
        `${part.m.id}, side ${part.s}, step ${step}: extension stretches the tendon`)
      assert.ok(now.slack < reference.slack + .065,
        `${part.m.id}, side ${part.s}, step ${step}: extension buckles the belly`)
      assert.ok(now.width / reference.width > .7,
        `${part.m.id}, side ${part.s}, step ${step}: extension collapses the belly width`)
    })
  }
})
