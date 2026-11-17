import test from 'node:test'
import assert from 'node:assert/strict'
import { Triangle, Vector3 } from 'three'
import { createAnatomyModel, REST_POSE } from '../src/lib/anatomy-model.js'

const model = createAnatomyModel()
const biceps = model.parts.filter(p => p.m?.id === 'biceps')
model.parts.splice(0, model.parts.length, ...biceps)
const pose = p => { model.applyPose({...REST_POSE, ...p}); model.skinAll() }

test('extended shoulder clears the biceps itself without relying on chest coverage', () => {
  const triangle = new Triangle(), point = new Vector3(), centre = new Vector3()
  for (const trunk of [0, 30]) for (let angle = 15; angle <= 50; angle += 2.5) {
    pose({shFlex: -angle, trunk})
    for (const part of biceps) {
      model.seg[part.s > 0 ? 'uarmL' : 'uarmR'].getWorldPosition(centre)
      const index = part.geo.index.array
      for (let i = 0; i < index.length; i += 3) {
        triangle.setFromAttributeAndIndices(part.geo.attributes.position, index[i], index[i+1], index[i+2])
        triangle.closestPointToPoint(centre, point)
        assert.ok(point.distanceTo(centre) > .033,
          `${angle} degrees, trunk ${trunk}, side ${part.s}: biceps enters the humeral head`)
      }
    }
  }
})

test('shoulder wrapping preserves neutral geometry, attachments and bilateral symmetry', () => {
  pose({})
  const rest = biceps.map(p => p.pos.slice())
  // The rest reference is the same tube with wrapping disabled, not a snapshot
  // that could accidentally bless a newly deformed neutral shape.
  biceps.forEach(p => { p.d.pathShoulderWrap = false })
  pose({})
  biceps.forEach((p, i) => assert.deepEqual(p.pos, rest[i]))
  biceps.forEach(p => { p.d.pathShoulderWrap = true })
  for (const shFlex of [-50, -35, -15, 0, 90, 175]) {
    pose({shFlex})
    const [left, right] = biceps
    for (let i = 0; i < left.pos.length; i += 3) {
      assert.ok(Math.abs(left.pos[i]+right.pos[i]) < 1e-6)
      assert.ok(Math.abs(left.pos[i+1]-right.pos[i+1]) < 1e-6)
      assert.ok(Math.abs(left.pos[i+2]-right.pos[i+2]) < 1e-6)
    }
    const ends = biceps.map(p => [p.b.slice(0, 3), p.b.slice(-3)])
    biceps.forEach(p => { p.d.pathShoulderWrap = false })
    pose({shFlex})
    biceps.forEach((p, i) => {
      assert.deepEqual(p.b.slice(0, 3), ends[i][0])
      assert.deepEqual(p.b.slice(-3), ends[i][1])
      p.d.pathShoulderWrap = true
    })
  }
  pose({})
  biceps.forEach((p, i) => assert.deepEqual(p.pos, rest[i]))
})
