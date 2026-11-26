import { BufferAttribute, BufferGeometry, CatmullRomCurve3, Color, FrontSide, Group,
  Matrix4, Mesh, MeshStandardMaterial, Vector3 } from 'three'
import { armBoneField } from './arm-bones.js'
import { cuffFibreAt, cuffInsertion } from './rotator-cuff.js'
import { fossaPoint, scapulaField } from './scapula.js'
import { SCAPULA_REST } from './scapula-frame.js'
import { humerusSdfTable, scapularBeds } from './scapular-beds.js'
import { LOFT_ROWS as rows, shoulderLoftTopology as topology } from './shoulder-loft.js'
import { buildCuffPositions, fibreCount } from './cuff-preview.hot.js'

export const cuffColours = { supra: 0xe1af59, infra: 0xbf6655, teres_minor: 0xb295c5, subscap: 0xcf926b, teres: 0x69a399 }

// Refined solid-belly anatomical footprints. Infraspinatus, teres minor and teres major
// tile the dorsal fossa and lateral scapular border without swallowing teres minor or
// leaving bare bone gaps; all five muscles include smooth exit guides past the fossa rim.
const solidRegions = {
  supra: {
    releaseRow: 14,
    fibres: [
      [[-.107, .016], [-.036, .021], [.184, 1.450, -.010]],
      [[-.110, .023], [-.034, .025], [.184, 1.451, -.005]],
      [[-.110, .029], [-.035, .028], [.184, 1.452, .001]],
    ],
    exit: [[.002, .025], [.002, .030]],
    crown: [.213, 1.455, -.011],
    thickness: .0032,
    fusiform: false,
  },
  infra: {
    releaseRow: 14,
    fibres: [
      [[-.098, -.084], [-.054, -.058], [.169, 1.408, -.054]],
      [[-.109, -.046], [-.042, -.030], [.175, 1.420, -.054]],
      [[-.112, -.008], [-.030, -.002], [.178, 1.432, -.053]],
    ],
    exit: [[-.020, -.040], [-.010, -.010]],
    crown: [.212, 1.424, -.034],
    thickness: .0115,
    fusiform: false,
  },
  teres_minor: {
    // Short lateral-border origin (releaseRow=7) feeds directly into a smooth fusiform
    // belly tiling against infraspinatus with no release-row bottleneck.
    releaseRow: 7,
    fibres: [
      [[-.062, -.104], [-.048, -.090], [.162, 1.388, -.058]],
      [[-.070, -.096], [-.056, -.081], [.166, 1.397, -.056]],
      [[-.078, -.087], [-.064, -.072], [.170, 1.406, -.054]],
    ],
    exit: [[-.030, -.074], [-.038, -.056]],
    crown: [.209, 1.409, -.033],
    thickness: .0098,
    fusiform: true,
  },
  subscap: {
    releaseRow: 14,
    fibres: [
      [[-.111, .028], [-.032, .022], [.168, 1.440, .014]],
      [[-.110, -.039], [-.026, -.028], [.166, 1.422, .012]],
      [[-.084, -.106], [-.055, -.078], [.163, 1.397, .009]],
    ],
    exit: [[-.010, .016], [-.014, -.055]],
    crown: [.194, 1.421, .029],
    thickness: .010,
    fusiform: false,
  },
  teres: {
    // Short inferior-angle origin (releaseRow=7) rises directly into a full rounded
    // fusiform belly with zero inferior-angle L-bend and smooth anterior shaft wrap.
    releaseRow: 7,
    fibres: [
      [[-.066, -.124], [-.054, -.112], [.154, 1.346, -.061]],
      [[-.074, -.116], [-.061, -.103], [.160, 1.361, -.056]],
      [[-.082, -.108], [-.068, -.094], [.166, 1.376, -.051]],
    ],
    exit: [[-.040, -.100], [-.048, -.082]],
    crown: [.183, 1.368, -.016],
    thickness: .0148,
    fusiform: true,
  },
}

const mix = (a, b, t) => a + (b - a) * t
const clamp = (x, lo = 0, hi = 1) => Math.max(lo, Math.min(hi, x))
const smooth = x => { const t = clamp(x); return t * t * (3 - 2 * t) }
const vectors = n => Array.from({ length: n }, () => new Vector3())

function footprint(id, u, v) {
  if (id === 'supra' || id === 'infra' || id === 'subscap') return new Vector3(...cuffInsertion(id, u, v))
  const minor = id === 'teres_minor'
  // Taper teres major cleanly onto the medial lip of the intertubercular sulcus (crest of lesser tubercle).
  const y = minor ? 1.400 + .015 * u : 1.360 + .016 * u
  const angle = minor ? mix(-1.16, -.64, v) : mix(2.18, 1.68, v)
  const start = new Vector3(minor ? .213 : .208, y, -.002)
  const ray = new Vector3(Math.cos(angle), 0, Math.sin(angle))
  const point = new Vector3()
  let lo = 0, hi = .045
  for (let i = 0; i < 20; i++) {
    const mid = (lo + hi) / 2
    point.copy(start).addScaledVector(ray, mid)
    if (armBoneField('humerus', point.x, y, point.z) < 0) lo = mid
    else hi = mid
  }
  return start.addScaledVector(ray, hi)
}

function prepareFibre(id, u, region, face) {
  const relRow = region.releaseRow
  const [medial, lateral, guide] = cuffFibreAt(region.fibres, u)
  const costal = id === 'subscap'
  const onBlade = t => new Vector3(...fossaPoint(mix(medial[0], lateral[0], t), mix(medial[1], lateral[1], t), costal))
  const path = vectors(rows + 1), normal = vectors(rows + 1)
  const entry = footprint(id, u, .15), end = footprint(id, u, .85), centreEnd = footprint(id, .5, .5)
  const lip = new Vector3(...fossaPoint(
    mix(region.exit[0][0], region.exit[1][0], u),
    mix(region.exit[0][1], region.exit[1][1], u),
    costal, costal ? .0035 : .0025,
  ))
  const crownScale = id === 'teres' ? .85 : id === 'teres_minor' ? .75 : .68
  const crown = new Vector3(...region.crown).addScaledVector(end.clone().sub(centreEnd), crownScale)
  const curve = new CatmullRomCurve3([onBlade(.75), onBlade(1), lip, new Vector3(...guide), crown, entry, end])
  const h = new Float64Array(rows + 1)
  for (let r = 0; r <= rows; r++) {
    const s = r / rows
    if (region.fusiform) {
      // Fusiform teres major & minor swell cleanly across the free belly and taper smoothly at both ends.
      const distalTaper = 1 - .62 * smooth((s - .72) / .26)
      h[r] = .0013 + region.thickness * Math.sin(Math.PI * s) ** .72 * distalTaper
    } else if (id === 'supra') {
      // Supraspinatus stays compact inside the fossa and tapers smoothly before entering
      // the subacromial tunnel so it never protrudes through the trapezius.
      const distalTaper = 1 - .58 * smooth((s - .42) / .38)
      h[r] = .0010 + region.thickness * Math.sin(Math.PI * s) ** .82 * distalTaper
    } else {
      const distalTaper = 1 - .64 * smooth((s - .56) / .36)
      h[r] = .0011 + region.thickness * Math.sin(Math.PI * s) ** .85 * distalTaper
    }
    if (r <= relRow) path[r].copy(onBlade(r / relRow))
    else curve.getPoint((1 / 6) + (5 / 6) * (r - relRow) / (rows - relRow), path[r])
    normal[r].copy(face)
    if (r >= rows - 4) {
      const p = path[r], e = .00015, field = (x, y, z) => armBoneField('humerus', x, y, z)
      normal[r].set(
        field(p.x + e, p.y, p.z) - field(p.x - e, p.y, p.z),
        field(p.x, p.y + e, p.z) - field(p.x, p.y - e, p.z),
        field(p.x, p.y, p.z + e) - field(p.x, p.y, p.z - e),
      ).normalize()
    }
    const exitFade = smooth((r - relRow) / (.22 * rows))
    const endLift = smooth((r - (rows - 5)) / 5)
    const lift = Math.max(1 - exitFade, endLift)
    path[r].addScaledVector(normal[r], lift * (h[r] + .0003))
  }
  // Smooth the rest path across relRow so there is no curvature break leaving the fossa,
  // while keeping the fossa bed strictly outside the scapula surface.
  const tmp = vectors(rows + 1)
  const smLo = Math.max(2, relRow - 3), smHi = Math.min(rows - 2, relRow + 4)
  for (let pass = 0; pass < 3; pass++) {
    for (let r = 0; r <= rows; r++) tmp[r].copy(path[r])
    for (let r = smLo; r <= smHi; r++) {
      tmp[r].copy(path[r]).multiplyScalar(.5)
        .addScaledVector(path[r - 1], .25).addScaledVector(path[r + 1], .25)
    }
    for (let r = smLo; r <= smHi; r++) {
      path[r].copy(tmp[r])
      const need = h[r] + .0004 - scapulaField(path[r].x, path[r].y, path[r].z)
      if (need > 0) path[r].addScaledVector(face, need)
    }
  }
  const chord = path[rows].clone().sub(path[relRow])
  const length = chord.length()
  chord.normalize()
  const across = vectors(rows + 1), along = new Float64Array(rows + 1)
  for (let r = relRow + 1; r < rows; r++) {
    const v = across[r].subVectors(path[r], path[relRow])
    along[r] = v.dot(chord) / length
    v.addScaledVector(chord, -along[r] * length)
  }
  return { path, live: vectors(rows + 1), h, along, across, length }
}

export function createCuffPreview(model) {
  const group = new Group(), bundles = []
  group.matrixAutoUpdate = false
  const bladeInverse = new Matrix4(), armWorld = new Matrix4(), relative = new Matrix4()
  const bind = (seg, pivot, out) => out.makeTranslation(-pivot.x, -pivot.y, -pivot.z).premultiply(seg.matrixWorld)
  const tables = { scapula: scapularBeds().sdf, humerus: humerusSdfTable() }
  const { indices, uv, totalVertexCount, tendon } = topology
  for (const [mid, tint] of Object.entries(cuffColours)) {
    const region = solidRegions[mid]
    const face = new Vector3(0, 0, mid === 'subscap' ? 1 : -1).applyQuaternion(SCAPULA_REST)
    const fibres = Array.from({ length: fibreCount }, (_, i) => prepareFibre(mid, i / (fibreCount - 1), region, face))
    const geo = new BufferGeometry()
    geo.setIndex(indices)
    geo.setAttribute('uv', new BufferAttribute(Float32Array.from(uv), 2))
    for (const attr of ['position', 'normal', 'color']) geo.setAttribute(attr, new BufferAttribute(new Float32Array(3 * totalVertexCount), 3))
    const color = new Color(), base = new Color(tint), white = new Color(0xe8d3b9)
    for (let i = 0; i < tendon.length; i++) color.copy(base).lerp(white, .82 * tendon[i]).toArray(geo.attributes.color.array, 3 * i)
    const mesh = new Mesh(geo, new MeshStandardMaterial({ side: FrontSide, vertexColors: true, roughness: .78 }))
    mesh.userData.mid = mid; mesh.name = mid; mesh.frustumCulled = false; group.add(mesh)
    bundles.push({
      mid, fibres, geo, mesh, face, fusiform: region.fusiform, releaseRow: region.releaseRow,
      restWidth: new Float64Array(rows + 1), restFreeLength: 0,
    })
  }
  function update(calibrate = false) {
    model.body.updateMatrixWorld(true)
    bind(model.seg.girdleL, model.piv.girdleL, group.matrix)
    group.matrixWorldNeedsUpdate = true
    bladeInverse.copy(group.matrix).invert()
    bind(model.seg.uarmL, model.piv.uarmL, armWorld)
    relative.multiplyMatrices(bladeInverse, armWorld)
    for (const d of bundles) buildCuffPositions(d, relative, tables, calibrate)
  }
  update(true)
  return { group, bundles, update }
}
