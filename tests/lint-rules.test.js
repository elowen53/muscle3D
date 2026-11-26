import test from 'node:test'
import assert from 'node:assert/strict'
import { ESLint } from 'eslint'

const eslint = new ESLint()

async function lint(code, filePath) {
  const [result] = await eslint.lintText(code, { filePath })
  return result.messages.map(({ ruleId }) => ruleId)
}

test('lint allows 800 lines and rejects 801, counting comments and blanks', async () => {
  const file = 'src/lib/example.js'
  const atLimit = '// Comment line\n'.repeat(799) + '\n'
  assert.deepEqual(await lint(atLimit, file), [])
  assert.deepEqual(await lint(atLimit + 'export const value = 1\n', file), ['max-lines'])
})

test('lint rejects the shoulder projection removed in 3b130c7', async () => {
  const file = 'src/lib/anatomy-model.js'
  assert.deepEqual(await lint(`
    export function swing(q, out) {
      const _q = q, _q3 = out
      if (_q.y*_q.y+_q.w*_q.w>1e-8){_q3.set(0,_q.y,0,_q.w).normalize().invert();_q.multiply(_q3);}
    }
  `, file), ['anatomy/no-y-axis-quaternion-projection'])
  assert.deepEqual(await lint(`
    import { Quaternion as Q } from 'three'
    export const project = q => new Q(0, q['y'], 0, q.w)
  `, file), ['anatomy/no-y-axis-quaternion-projection'])
  assert.deepEqual(await lint(`
    import { armSwing } from './shoulder-kinematics.js'
    export function swing(q, out) { return armSwing(q, out) }
    export function reset(out) { return out.set(0, 0, 0, 1) }
  `, file), [])
})

test('lint rejects the per-frame camera allocations introduced in f8a5173', async () => {
  assert.deepEqual(await lint(`
    import * as THREE from 'three'
    export function updCam(key, camera, cam) {
      key.position.copy(camera.position).add(new THREE.Vector3(1.5,3,0).applyAxisAngle(new THREE.Vector3(0,1,0),cam.theta));
    }
  `, 'src/lib/atlas-scene.js'), Array(2).fill('anatomy/no-frame-allocations'))
})

test('lint checks direct Three.js constructors in hot modules and permits setup', async () => {
  const file = 'src/lib/example.hot.js'
  assert.deepEqual(await lint(`
    import { Vector3 as Vec, CatmullRomCurve3 as Curve } from 'three'
    import * as Three from 'three'
    export const update = () => new Three['BufferGeometry']()
    export const route = () => new Curve([new Vec()])
  `, file), Array(3).fill('anatomy/no-frame-allocations'))
  assert.deepEqual(await lint(`
    import { Vector3 as Vec } from 'three'
    const scratch = new Vec()
    export function update(out) { return out.copy(scratch.set(0, 1, 0)) }
    export function unrelated(Vec) { return new Vec() }
  `, file), [])
})

test('lint flags the two-sided material used before the closed shoulder lofts in 3b130c7', async () => {
  assert.deepEqual(await lint(`
    import * as THREE from 'three'
    export const material = new THREE.MeshPhysicalMaterial({
      clearcoat:.12,clearcoatRoughness:.48,side:THREE.DoubleSide,
    });
  `, 'src/lib/anatomy-model.js'), ['anatomy/no-double-sided-model-material'])
  assert.deepEqual(await lint(`
    import { DoubleSide as Both } from 'three'
    export const side = Both
  `, 'src/lib/example.js'), ['anatomy/no-double-sided-model-material'])
  assert.deepEqual(await lint(`
    import { FrontSide, MeshPhysicalMaterial } from 'three'
    export const material = new MeshPhysicalMaterial({ side: FrontSide })
  `, 'src/lib/example.js'), [])
})
