import { Vector3 } from 'three'
import { buildRibGeometry } from './axial-skeleton.js'
import { CLAVICLE_AC } from './clavicle.js'
import { fossaPoint } from './scapula.js'

// Interpolate between outer rib surfaces to get a continuous gliding surface.
// Each ray lies in a vertical plane through the thorax and crosses the left ribs.
const firstAngle = -80
const lastAngle = 50
const angleStep = 2
const angleCount = (lastAngle - firstAngle) / angleStep + 1
let ribProfiles

function sampleRib(number) {
  const geometry = buildRibGeometry(number)
  const positions = geometry.attributes.position.array
  const indices = geometry.index.array
  const profile = Array.from({ length: angleCount }, (_, i) => {
    const angle = (firstAngle + i * angleStep) * Math.PI / 180
    const cos = Math.cos(angle), sin = Math.sin(angle)
    const plane = [], radial = []
    for (let j = 0; j < positions.length; j += 3) {
      plane.push(positions[j + 2] * cos - positions[j] * sin)
      radial.push(positions[j] * cos + positions[j + 2] * sin)
    }
    let radius = -Infinity, height = 0
    for (let j = 0; j < indices.length; j += 3) {
      for (let edge = 0; edge < 3; edge++) {
        const a = indices[j + edge], b = indices[j + (edge + 1) % 3]
        if ((plane[a] < 0) === (plane[b] < 0)) continue
        const t = plane[a] / (plane[a] - plane[b])
        const r = radial[a] + t * (radial[b] - radial[a])
        if (r <= Math.max(0, radius)) continue
        radius = r
        height = positions[3 * a + 1] + t * (positions[3 * b + 1] - positions[3 * a + 1])
      }
    }
    return { radius, height }
  })
  geometry.dispose()
  return profile
}

function ensureRibProfiles() {
  ribProfiles ??= Array.from({ length: 10 }, (_, i) => sampleRib(i + 1))
  return ribProfiles
}

export function ribEnvelopeOffset({ x, y, z }) {
  const profiles = ensureRibProfiles()
  const angle = Math.atan2(z, x) * 180 / Math.PI
  const column = (Math.max(firstAngle, Math.min(lastAngle, angle)) - firstAngle) / angleStep
  const i = Math.min(Math.floor(column), angleCount - 2), t = column - i
  let upperRadius = 0, upperHeight = Infinity
  let lowerRadius = 0, lowerHeight = -Infinity
  for (const profile of profiles) {
    const a = profile[i], b = profile[i + 1]
    if (!Number.isFinite(a.radius) || !Number.isFinite(b.radius)) continue
    const radius = a.radius + t * (b.radius - a.radius)
    const height = a.height + t * (b.height - a.height)
    if (height >= y && height < upperHeight) { upperRadius = radius; upperHeight = height }
    if (height <= y && height > lowerHeight) { lowerRadius = radius; lowerHeight = height }
  }
  const hasUpper = Number.isFinite(upperHeight), hasLower = Number.isFinite(lowerHeight)
  if (!hasUpper && !hasLower) return Infinity
  if (!hasUpper) { upperRadius = lowerRadius; upperHeight = lowerHeight }
  if (!hasLower) { lowerRadius = upperRadius; lowerHeight = upperHeight }
  const fraction = upperHeight === lowerHeight ? 0 : (y - lowerHeight) / (upperHeight - lowerHeight)
  return Math.hypot(x, z) - (lowerRadius + fraction * (upperRadius - lowerRadius))
}

// Costal-face samples near the inferior angle and root of the scapular spine.
const acRest = new Vector3(...CLAVICLE_AC)
const inferior = new Vector3(...fossaPoint(-.082, -.117, true)).sub(acRest)
const medial = new Vector3(...fossaPoint(-.114, .008, true)).sub(acRest)
const _costalProbe = new Vector3()

export function scapulothoracicGaps(rotation, ac, out = []) {
  out[0] = ribEnvelopeOffset(_costalProbe.copy(inferior).applyQuaternion(rotation).add(ac))
  out[1] = ribEnvelopeOffset(_costalProbe.copy(medial).applyQuaternion(rotation).add(ac))
  return out
}
