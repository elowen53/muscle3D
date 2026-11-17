import test from 'node:test'
import assert from 'node:assert/strict'
import { ACTIONS, MUSCLES, MUSCLE_BY_ID } from '../src/data/anatomy.js'
import { ANATOMY_SOURCES, CONTENT_REVIEW_DATE } from '../src/data/anatomy-sources.js'

test('every content card has resolvable, uniquely listed sources', () => {
  assert.match(CONTENT_REVIEW_DATE, /^\d{4}-\d{2}-\d{2}$/)
  for (const entry of [...MUSCLES, ...ACTIONS]) {
    assert.ok(entry.sources?.length, `${entry.id}: missing sources`)
    assert.equal(new Set(entry.sources).size, entry.sources.length, entry.id)
    for (const id of entry.sources) {
      const source = ANATOMY_SOURCES[id]
      assert.ok(source?.label && source?.kind, `${entry.id}: unknown source ${id}`)
      assert.equal(new URL(source.url).protocol, 'https:')
    }
  }
})

test('action colors resolve to muscles and do not assign conflicting whole-muscle roles', () => {
  for (const action of ACTIONS) {
    const ids = [...action.ago, ...action.syn, ...action.ant]
    assert.equal(new Set(ids).size, ids.length, `${action.id}: duplicate or conflicting roles`)
    for (const id of ids) assert.ok(MUSCLE_BY_ID[id], `${action.id}: unknown muscle ${id}`)
  }
})

test('displayed demonstration ranges agree with the existing angle readings', () => {
  for (const action of ACTIONS) {
    const expected = action.angs.map(([label, from, to]) =>
      `${label.replace(' %', '')} ${from}→${to}${label.includes('%') ? '%' : '°'}`
    ).join(' · ')
    assert.equal(action.rom, expected, action.id)
  }
})
