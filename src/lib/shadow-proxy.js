import { BufferAttribute, BufferGeometry } from 'three'

/** Shadow-only stand-in for a dense rigid mesh: vertices are clustered on a
 * cell grid (in the mesh's local frame) and collapsed triangles dropped. The
 * 2048² shadow map resolves about 1.5 mm per texel over the body, so a few
 * millimetres of simplification is invisible in the cast shadow, while the
 * camera still renders the full-resolution surface. */
export function buildShadowProxy(geometry, cell = .003) {
  const source = geometry.attributes.position.array, count = source.length / 3
  const index = geometry.index ? geometry.index.array : Uint32Array.from({ length: count }, (_, i) => i)
  const clusters = new Map(), remap = new Uint32Array(count), sums = []
  for (let i = 0; i < count; i++) {
    const x = source[3 * i], y = source[3 * i + 1], z = source[3 * i + 2]
    const key = `${Math.floor(x / cell)},${Math.floor(y / cell)},${Math.floor(z / cell)}`
    let id = clusters.get(key)
    if (id === undefined) { id = clusters.size; clusters.set(key, id); sums.push(0, 0, 0, 0) }
    remap[i] = id
    sums[4 * id] += x; sums[4 * id + 1] += y; sums[4 * id + 2] += z; sums[4 * id + 3]++
  }
  const positions = new Float32Array(3 * clusters.size)
  for (let id = 0; id < clusters.size; id++) {
    const n = sums[4 * id + 3]
    positions[3 * id] = sums[4 * id] / n; positions[3 * id + 1] = sums[4 * id + 1] / n; positions[3 * id + 2] = sums[4 * id + 2] / n
  }
  const triangles = clusters.size > 65535 ? new Uint32Array(index.length) : new Uint16Array(index.length)
  let used = 0
  for (let i = 0; i < index.length; i += 3) {
    const a = remap[index[i]], b = remap[index[i + 1]], c = remap[index[i + 2]]
    if (a === b || b === c || a === c) continue
    triangles[used++] = a; triangles[used++] = b; triangles[used++] = c
  }
  const proxy = new BufferGeometry()
  proxy.setAttribute('position', new BufferAttribute(positions, 3))
  proxy.setIndex(new BufferAttribute(triangles.slice(0, used), 1))
  proxy.computeBoundingSphere()
  return proxy
}
