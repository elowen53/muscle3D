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

/** Fast signed-volume check for dense pose sweeps when topology is fixed. */
export function assertPositiveSolidVolume(part, label, minVolume = 1e-5) {
  const idx = part.geo.index.array
  let volume = 0
  for (let i = 0; i < idx.length; i += 3) {
    vertexPoint(part, idx[i], _a); vertexPoint(part, idx[i + 1], _b); vertexPoint(part, idx[i + 2], _c)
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
