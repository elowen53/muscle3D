import test from 'node:test'
import assert from 'node:assert/strict'
import { ACTIONS, AGROUPS, MUSCLES, MUSCLE_BY_ID, REGIONS } from '../src/data/anatomy.js'
import { CYCLE_DURATION, createAtlasStore, getCycleFrame, seekTime } from '../src/lib/atlas-store.js'

test('all original muscles and actions have valid groups and muscle references', () => {
  assert.equal(new Set(MUSCLES.map((muscle) => muscle.id)).size, MUSCLES.length)
  assert.equal(new Set(ACTIONS.map((action) => action.id)).size, ACTIONS.length)
  for (const muscle of MUSCLES) assert.ok(REGIONS.includes(muscle.r), muscle.id)
  for (const action of ACTIONS) {
    assert.ok(AGROUPS.includes(action.g), action.id)
    for (const role of ['ago', 'syn', 'ant']) {
      for (const id of action[role]) assert.ok(MUSCLE_BY_ID[id], `${action.id}: ${id}`)
    }
  }
})

test('selecting a deep muscle reveals it and stops the previous demonstration', () => {
  const store = createAtlasStore()
  store.selectAction(ACTIONS[0].id)
  const deep = MUSCLES.find((muscle) => muscle.deep)
  store.selectMuscle(deep.id)
  assert.equal(store.getSnapshot().tab, 'm')
  assert.equal(store.getSnapshot().action, null)
  assert.equal(store.getSnapshot().deep, true)
  store.toggleDeep()
  assert.equal(store.getSnapshot().muscle, null)
  const superficial = MUSCLES.find((muscle) => muscle.cover)
  store.selectMuscle(superficial.id)
  assert.equal(store.getSnapshot().deep, false)
  store.toggleDeep()
  assert.equal(store.getSnapshot().muscle, null)
})

test('actions reset playback, scrubbing pauses, and tabs end the demonstration', () => {
  const store = createAtlasStore()
  store.selectAction(ACTIONS[0].id)
  store.seek(0.65)
  assert.equal(store.getSnapshot().playing, false)
  assert.equal(store.getPlaybackSnapshot().progress, 0.65)
  store.togglePlaying()
  assert.equal(store.getSnapshot().playing, true)
  store.selectAction(ACTIONS[1].id)
  assert.equal(store.getPlaybackSnapshot().progress, 0)
  store.setTab('m')
  assert.equal(store.getSnapshot().action, null)
})

test('camera shortcuts stop rotation and subscriptions release correctly', () => {
  const store = createAtlasStore()
  let notifications = 0
  const unsubscribe = store.subscribe(() => { notifications++ })
  store.setSpin(true)
  store.lookFrom(180)
  assert.equal(store.getSnapshot().spin, false)
  assert.equal(store.getSnapshot().view.angle, 180)
  assert.equal(notifications, 2)
  unsubscribe()
  store.clearSelection()
  assert.equal(notifications, 2)
})

test('animation preserves concentric, hold, eccentric and rest phases', () => {
  assert.ok(Math.abs(getCycleFrame(0.8).progress - 0.5) < 1e-10)
  assert.equal(getCycleFrame(0.8).direction, 1)
  assert.deepEqual(getCycleFrame(1.8), { progress: 1, direction: 0 })
  assert.ok(Math.abs(getCycleFrame(2.95).progress - 0.5) < 1e-10)
  assert.equal(getCycleFrame(2.95).direction, -1)
  assert.deepEqual(getCycleFrame(4), { progress: 0, direction: 0 })
  assert.equal(getCycleFrame(CYCLE_DURATION).progress, 0)
})

test('resuming after a scrub keeps the selected pose throughout the range', () => {
  for (const progress of [0, 0.05, 0.25, 0.5, 0.75, 0.95, 1]) {
    assert.ok(Math.abs(getCycleFrame(seekTime(progress)).progress - progress) < 1e-10)
  }
})
