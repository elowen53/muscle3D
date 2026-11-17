import { performance } from 'node:perf_hooks'
import { ACTION_BY_ID } from '../src/data/anatomy.js'
import { actionPose, createAnatomyModel } from '../src/lib/anatomy-model.js'

// CPU-only benchmark: no renderer, no frame-rate cap, and no timing assertions.
// Run without other CPU-heavy jobs for a useful before/after comparison.
const model = createAnatomyModel()
for (const part of model.parts) if (part.m) part.mesh.visible = !part.m.deep
const results = []
for (const id of ['el_flex', 'kn_flex', 'sh_flex', 'squat', 'ohp']) {
  const action = ACTION_BY_ID[id], samples = []
  for (let frame = 0; frame < 90; frame++) {
    const start = performance.now()
    model.applyPose(actionPose(action, (frame % 45) / 44), action.side)
    model.skinAll({ visibleOnly: true })
    if (frame >= 45) samples.push(performance.now() - start)
  }
  samples.sort((a, b) => a - b)
  results.push({ action: action.cn, meanMs: +(samples.reduce((a, b) => a + b, 0) / samples.length).toFixed(2), p95Ms: +samples[Math.floor(samples.length * .95)].toFixed(2) })
}
console.table(results)
