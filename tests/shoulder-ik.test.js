import test from 'node:test'
import assert from 'node:assert/strict'
import { REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { createShoulderSolver } from '../src/lib/shoulder-ik.js'
import { shoulderKinematics } from '../src/lib/shoulder-kinematics.js'
import { AI_MINIMUM } from '../src/lib/shoulder-ik.hot.js'

test('compound action controls interpolate from the isolated rhythm defaults', () => {
  const pose = actionPose({to:{rhythmWeight:.2, wingStiffness:0, girdleOffset:[-4,2]}}, .5)
  assert.equal(pose.rhythmWeight,.6)
  assert.equal(pose.wingStiffness,.5)
  assert.deepEqual(pose.girdleOffset,[-2,1,0,0,0])
})

test('reused model IK and independent snapshots agree on first frame, return and lock limits', () => {
  const solve = createShoulderSolver()
  const high = { ...REST_POSE, shAbd: 175, rhythmWeight: 0 }
  const first = shoulderKinematics(high)
  const expected = first.point([.13, 1.43, 0])
  assert.ok(first.voluntaryFraction > 0 && first.voluntaryFraction < 1)
  for (const pose of [high, REST_POSE, { ...REST_POSE, shFlex: -50 }, high, REST_POSE]) {
    const state = solve(pose), independent = shoulderKinematics(pose)
    assert.deepEqual(state.ac, independent.ac)
    assert.deepEqual(state.rotation.toArray(), independent.rotation.toArray())
    assert.ok(state.aiGap >= AI_MINIMUM)
  }
  assert.deepEqual(first.point([.13, 1.43, 0]), expected)
  assert.deepEqual(solve(high).point([.13, 1.43, 0]), expected)
})
