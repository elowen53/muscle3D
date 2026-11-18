import assert from 'node:assert/strict'
import test from 'node:test'
import { BufferGeometry, Float32BufferAttribute } from 'three'
import { surface } from '../src/lib/arm-bones.js'
import { buildShadowProxy } from '../src/lib/shadow-proxy.js'

test('shadow clustering preserves distinct depth cells and collapses nearby vertices', () => {
  const geometry = new BufferGeometry()
  geometry.setAttribute('position', new Float32BufferAttribute([
    0, 0, 0, .004, 0, 0, 0, 0, .004, .001, 0, 0,
  ], 3))
  geometry.setIndex([0, 1, 2, 0, 3, 2])
  const proxy = buildShadowProxy(geometry)

  assert.equal(proxy.attributes.position.count, 3)
  assert.deepEqual([...proxy.index.array], [0, 1, 2])
  assert.ok(proxy.attributes.position.getZ(2) > .003)
})

test('surface pruning is opt-in and preserves the full mesh for a bounded field', () => {
  const min = [0, 0, 0], max = [1, 1, 1], spacing = 1 / 16
  const sphere = (x, y, z) => Math.hypot(x - .5, y - .5, z - .5) - .2
  const steepSphere = (x, y, z) => 100 * sphere(x, y, z)
  const full = surface(sphere, min, max, spacing)
  const pruned = surface(sphere, min, max, spacing, 1)
  const steep = surface(steepSphere, min, max, spacing)

  assert.ok(full.index.count > 0)
  assert.deepEqual(pruned.index.array, full.index.array)
  assert.deepEqual(pruned.attributes.position.array, full.attributes.position.array)
  assert.deepEqual(steep.index.array, full.index.array)
})
