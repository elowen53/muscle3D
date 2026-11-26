import test from 'node:test'
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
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

test('lint rejects single-axis quaternion projections across X, Y and Z axes', async () => {
  const file = 'src/lib/anatomy-model.js'
  assert.deepEqual(await lint(`
    export function swing(q, out) {
      const _q = q, _q3 = out
      if (_q.y*_q.y+_q.w*_q.w>1e-8){_q3.set(0,_q.y,0,_q.w).normalize().invert();_q.multiply(_q3);}
    }
  `, file), ['anatomy/no-y-axis-quaternion-projection'])
  assert.deepEqual(await lint(`
    import { Quaternion as Q } from 'three'
    export const projectX = q => new Q(q.x, 0, 0, q.w)
    export const projectY = q => new Q(0, q['y'], 0, q.w)
    export const projectZ = (q, out) => out.set(0, 0, q.z, q.w)
  `, file), Array(3).fill('anatomy/no-y-axis-quaternion-projection'))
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

test('lint checks Three.js constructors, typed arrays and allocating methods in hot modules while permitting setup', async () => {
  const file = 'src/lib/example.hot.js'
  assert.deepEqual(await lint(`
    import { Vector3 as Vec, Quaternion as Quat, CatmullRomCurve3 as Curve } from 'three'
    import * as Three from 'three'
    export const update = () => new Three['BufferGeometry']()
    export const route = () => new Curve([new Vec()])
    export const spin = () => new Quat()
    export const scratch = () => new Float64Array(12)
    export const arr = () => [new Array(4), Array.from({ length: 4 })]
    export const methods = (v, geo, buf) => {
      geo.computeVertexNormals()
      geo.dispose()
      for (let i = 0; i < 6; i += 3) {
        v.fromArray(buf, i)
        v.toArray(buf, i)
      }
      return [v.clone(), v.toArray()]
    }
  `, file), Array(13).fill('anatomy/no-frame-allocations'))
  assert.deepEqual(await lint(`
    import { Vector3 as Vec } from 'three'
    const scratch = new Vec()
    const weights = new Float32Array(8)
    export function update(out, buf) {
      scratch.set(weights[0], 1, 0)
      scratch.toArray(buf)
      return out.copy(scratch)
    }
    export function unrelated(Vec, Float32Array) { return [new Vec(), new Float32Array()] }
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

test('lint blocks open thin-shell muscle definitions and unflipped negative mirror scales', async () => {
  const file = 'src/lib/example.js'
  assert.deepEqual(await lint(`
    export const legacy = { t: 's', name: 'open-ribbon' }
    export const callHelper = sh => sh([], [], .01)
  `, file), Array(2).fill('anatomy/no-open-muscle-shell'))
  assert.deepEqual(await lint(`
    export function badMirror(mesh, geo, s) {
      mesh.scale.x = s
      mesh.scale.set(-1, 1, 1)
      geo.scale(-1, 1, 1)
    }
  `, file), Array(3).fill('anatomy/no-mirror-negative-scale'))
  assert.deepEqual(await lint(`
    export function validMirror(mesh, geo, sx, sy, sz) {
      mesh.scale.set(sx, sy, sz)
      mesh.scale.x = 1
      {
        geo.scale(-1, 1, 1)
        const indices = geo.index.array
        for (let i = 0; i < indices.length; i += 3) {
          const a = indices[i]; indices[i] = indices[i + 1]; indices[i + 1] = a
        }
      }
    }
  `, file), [])
})

test('AGENTS.md and CLAUDE.md stay strictly synchronized', () => {
  assert.equal(readFileSync('AGENTS.md', 'utf8'), readFileSync('CLAUDE.md', 'utf8'))
})
