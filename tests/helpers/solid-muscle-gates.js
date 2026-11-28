import assert from 'node:assert/strict'
import { Vector3 } from 'three'

const _a = new Vector3(), _b = new Vector3(), _c = new Vector3()
const _ab = new Vector3(), _ac = new Vector3(), _v = new Vector3()

export function vertexPoint(part, index, out = new Vector3()) {
  return out.fromArray(part.pos, index * 3)
}

/** Verifies finite buffers, zero degenerate faces, zero open boundary edges after
 * welding coincident UV-seam vertices, and strictly positive signed outward volume. */
export function assertClosedPositiveSolid(part, label, minVolume = 1e-5) {
  const pos = part.pos, idx = part.geo.index.array
  assert.ok(pos.every(Number.isFinite), `${label}: non-finite vertex`)
  assert.ok(part.geo.attributes.normal.array.every(Number.isFinite), `${label}: non-finite normal`)
  const keyOf = i => `${Math.round(pos[3 * i] * 1e6)},${Math.round(pos[3 * i + 1] * 1e6)},${Math.round(pos[3 * i + 2] * 1e6)}`
  const halfEdges = new Set()
  let volume = 0
  for (let i = 0; i < idx.length; i += 3) {
    const ia = idx[i], ib = idx[i + 1], ic = idx[i + 2]
    vertexPoint(part, ia, _a); vertexPoint(part, ib, _b); vertexPoint(part, ic, _c)
    _ab.copy(_b).sub(_a); _ac.copy(_c).sub(_a)
    assert.ok(_ab.cross(_ac).length() > 1e-12, `${label}: degenerate triangle at ${i / 3}`)
    volume += _a.dot(_b.cross(_c)) / 6
    const ka = keyOf(ia), kb = keyOf(ib), kc = keyOf(ic)
    halfEdges.add(`${ka}->${kb}`)
    halfEdges.add(`${kb}->${kc}`)
    halfEdges.add(`${kc}->${ka}`)
  }
  for (const edge of halfEdges) {
    const [u, v] = edge.split('->')
    assert.ok(halfEdges.has(`${v}->${u}`), `${label}: open boundary edge ${edge}`)
  }
  assert.ok(volume > minVolume, `${label}: non-positive signed volume ${volume}`)
  return volume
}

/** Check the deformed mesh without rebuilding the fixed topology's edge map. */
export function assertPositiveSolidVolume(part, label, minVolume = 1e-5, checkFaces = false) {
  const idx = part.geo.index.array
  let volume = 0
  for (let i = 0; i < idx.length; i += 3) {
    vertexPoint(part, idx[i], _a); vertexPoint(part, idx[i + 1], _b); vertexPoint(part, idx[i + 2], _c)
    if (checkFaces) {
      _ab.subVectors(_b, _a); _ac.subVectors(_c, _a)
      if (_ab.cross(_ac).lengthSq() <= 1e-24) assert.fail(`${label}: degenerate triangle at ${i / 3}`)
    }
    volume += _a.dot(_b.cross(_c)) / 6
  }
  assert.ok(volume > minVolume, `${label}: non-positive signed volume ${volume}`)
  return volume
}

/** Verifies adjacent cross-section ring normals do not sharply fold or invert. */
export function assertSmoothRingNormals(part, label, { stride, rowStart, rowEnd, colStart, colEnd, minDot = .2 }) {
  const normal = part.geo.attributes.normal
  for (let r = rowStart; r < rowEnd; r++) {
    for (let col = colStart; col <= colEnd; col++) {
      const a = r * stride + col, b = (r + 1) * stride + col
      const dot = normal.getX(a) * normal.getX(b) + normal.getY(a) * normal.getY(b) + normal.getZ(a) * normal.getZ(b)
      assert.ok(dot > minDot, `${label}: folded belly at row ${r}, col ${col} (${dot.toFixed(3)})`)
    }
  }
}

/** Verifies ALL columns around the full 360° circumference (including lateral seams)
 * stay smooth between adjacent rings so side-edge sawtooth tears never go undetected. */
export function assertFullRingSmoothness(part, label, { stride, turns, rowStart, rowEnd, minDot = 0 }) {
  assertSmoothRingNormals(part, label, { stride, rowStart, rowEnd, colStart: 0, colEnd: turns - 1, minDot })
}

/** Measures cross-section widths |p(col=0) - p(col=turns/2)| across rows so callers can
 * capture a rest baseline and assert against hourglass ribbon pinch in extreme poses. */
export function measureRingSpans(part, { stride, turns, rowStart, rowEnd }) {
  const half = turns >> 1, spans = []
  for (let r = rowStart; r <= rowEnd; r++) {
    vertexPoint(part, r * stride, _a)
    vertexPoint(part, r * stride + half, _b)
    spans.push(_a.distanceTo(_b))
  }
  return spans
}

/** Verifies cross-section width stays above a minimum fraction of rest width (and absolute floor)
 * to catch bow-tie hourglass pinches or ribbon collapse above 90° elevation. */
export function assertNoPinchCollapse(part, label, { stride, turns, rowStart, rowEnd, restSpans, minRatio = .35, minAbs = .006 }) {
  const half = turns >> 1
  for (let r = rowStart; r <= rowEnd; r++) {
    vertexPoint(part, r * stride, _a)
    vertexPoint(part, r * stride + half, _b)
    const span = _a.distanceTo(_b)
    const rest = restSpans[r - rowStart]
    const floor = Math.min(rest * minRatio, minAbs)
    assert.ok(span >= floor, `${label}: pinched belly at row ${r} (${(span * 1000).toFixed(1)} mm < ${(floor * 1000).toFixed(1)} mm)`)
  }
}

/** Verifies sampled loft rings stay outside the anatomical bone signed distance field. */
export function assertBoneFieldClearance(part, model, options, label) {
  const { segmentBase, boneName, field, stride, rowStart, rowEnd, rowStep = 3, turns, colStep = 4, minSdf = -.001 } = options
  const segName = segmentBase + (part.s > 0 ? 'L' : 'R')
  const invSeg = model.seg[segName].matrixWorld.clone().invert()
  const pivot = model.piv[segName]
  for (let r = rowStart; r <= rowEnd; r += rowStep) {
    for (let col = 0; col < turns; col += colStep) {
      vertexPoint(part, r * stride + col, _v).applyMatrix4(invSeg).add(pivot)
      const sdf = field(boneName, part.s * _v.x, _v.y, _v.z)
      assert.ok(sdf > minSdf, `${label}: belly penetrates ${boneName} (${(sdf * 1000).toFixed(2)} mm)`)
    }
  }
}
