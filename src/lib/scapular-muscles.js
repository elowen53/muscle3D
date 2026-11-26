import { BufferAttribute, BufferGeometry, Color, FrontSide, Group, Matrix4, Mesh, MeshStandardMaterial, Quaternion, Vector3 } from 'three'
import { CLAVICLE_SC } from './clavicle.js'
import { SHOULDER, SCAPULA_REST } from './scapula-frame.js'
import { LOFT_ROWS, LOFT_TURNS, shoulderLoftTopology } from './shoulder-loft.js'
import { scapularDesigns } from './scapular-footprints.js'
import { createSoftBed, scapularBeds } from './scapular-beds.js'
import { fillScapularRibbon, smoothSoftBed, splatSoftBed } from './scapular-ribbon.hot.js'
import { createRibSections } from './scapular-ribs.js'
import { poseRibSections } from './scapular-ribs.hot.js'
import { smoothMuscleSeam, updateDeformedNormals } from './muscle-surface.js'

export const scapularColours = {
  trap: 0xcb8572, rhomboid: 0x9d586d, levator: 0xc58c56, pec_minor: 0xbd7955, serratus: 0xc67066,
}

export const scapularMuscleIds = Object.freeze(Object.keys(scapularColours))

function initBundleBuffers(d, totalVertexCount) {
  const count = LOFT_ROWS + 1
  d.path = new Float64Array(3 * count * 7)
  d.next = new Float64Array(3 * count)
  d.samples = new Float64Array(d.path.length)
  d.arc = new Float64Array(count * 7)
  d.restLength = new Float64Array(7)
  d.restChord = new Float64Array(7)
  d.restWidth = new Float64Array(count)
  d.out = new Float64Array(3 * totalVertexCount)
  d.computedVersion = -1
}

// Production scapular solid-loft engine integrated with anatomy-model / anatomy-skinning.
// Computes bundles lazily in thorax-canonical coordinates at most once per skinVersion,
// ensuring rhomboid/levator always populate the dorsal soft bed before trapezius regardless
// of mesh traversal or visibility order.
export function createScapularEngine({ body, seg, piv, scapula, clavicle, restState }) {
  body.updateMatrixWorld(true)
  const bundles = scapularDesigns({ body, scapula, clavicle })
  const byKey = new Map()
  const byMuscle = new Map(scapularMuscleIds.map(id => [id, []]))
  const identity = new Matrix4(), blade = new Matrix4(), clavMatrix = new Matrix4()
  const frames = new Map([['thorax', identity], ['blade', blade], ['clavicle', clavMatrix]])
  const axial = new Map(), groupMatrix = new Matrix4(), inverse = new Matrix4()
  const sc = new Vector3(...CLAVICLE_SC), v = new Vector3(), unit = new Vector3(1, 1, 1)
  const bind = new Matrix4().makeRotationFromQuaternion(SCAPULA_REST).setPosition(...SHOULDER.bladeOrigin)
  const beds = scapularBeds(), soft = createSoftBed(beds.wall)
  const local = {
    beds, soft, toBlade: new Matrix4(), bladeNormal: new Vector3(),
    toScapula: new Matrix4(), scapulaRotation: restState.rotation, invScapulaRotation: new Quaternion(),
  }
  local.ribs = createRibSections({ body }, (frame, mesh) => {
    const m = new Matrix4(); frames.set(frame, m); axial.set(mesh, m); return m
  })
  const { indices, uv, tendon, v: vAttr, sideVertexCount, totalVertexCount } = shoulderLoftTopology
  function bindFoot(f) {
    if (!frames.has(f.frame)) {
      const m = new Matrix4()
      frames.set(f.frame, m)
      axial.set(body.getObjectByName(f.frame), m)
    }
    f.matrix = frames.get(f.frame)
    if (f.next) bindFoot(f.next)
  }
  const deepBundles = []
  for (const d of bundles) {
    for (const f of [...d.O, ...d.I]) bindFoot(f)
    initBundleBuffers(d, totalVertexCount)
    byKey.set(d.key, d)
    byMuscle.get(d.mid).push(d)
    if (d.mid === 'rhomboid' || d.mid === 'levator') deepBundles.push(d)
  }

  let preparedVersion = -1, softVersion = -1
  function preparePose(k, version) {
    if (version === preparedVersion) return
    body.updateMatrixWorld(true)
    groupMatrix.makeTranslation(-piv.thorax.x, -piv.thorax.y, -piv.thorax.z).premultiply(seg.thorax.matrixWorld)
    inverse.copy(groupMatrix).invert()
    for (const [mesh, m] of axial) m.multiplyMatrices(inverse, mesh.matrixWorld)
    poseRibSections(local.ribs)
    blade.compose(k.translation, k.rotation, unit)
    local.toScapula.copy(blade).invert()
    local.scapulaRotation = k.rotation
    local.invScapulaRotation.copy(k.rotation).invert()
    v.copy(sc).applyQuaternion(k.clavicleRotation).negate().add(sc)
    clavMatrix.compose(v, k.clavicleRotation, unit)
    local.toBlade.multiplyMatrices(blade, bind)
    local.bladeNormal.set(0, 0, 1).transformDirection(local.toBlade)
    local.toBlade.invert()
    preparedVersion = version
  }
  function computeBundle(d, version, rest = false) {
    if (!rest && d.computedVersion === version) return
    fillScapularRibbon(d, local, d.out, rest)
    d.computedVersion = version
  }
  function ensureSoftBed(version, rest = false) {
    if (!rest && softVersion === version) return
    soft.raw.fill(0)
    for (let i = 0; i < deepBundles.length; i++) {
      const deep = deepBundles[i]
      computeBundle(deep, version, rest)
      splatSoftBed(deep.out, deep.out.length, soft)
    }
    smoothSoftBed(soft)
    softVersion = version
  }

  // Initialize neutral lengths, widths and rest-pose geometry once at REST_POSE.
  preparePose(restState, 0)
  ensureSoftBed(0, true)
  for (const d of bundles) computeBundle(d, 0, true)

  return {
    bundles,
    byMuscle,
    buildTopology(key) {
      const d = byKey.get(key)
      return {
        b: d.out.slice(),
        o: new Float64Array(3 * totalVertexCount),
        tend: tendon.slice(),
        v: vAttr.slice(),
        uv: uv.slice(),
        idx: indices.slice(),
        seam: LOFT_TURNS,
        seamCount: sideVertexCount,
        e0: d.O[3].point.toArray(),
        e1: d.I[3].point.toArray(),
      }
    },
    updateInto(key, k, version, outPositions, sign = 1) {
      preparePose(k, version)
      const d = byKey.get(key)
      if (d.mid === 'trap') ensureSoftBed(version, false)
      computeBundle(d, version, false)
      const src = d.out
      for (let j = 0; j < src.length; j += 3) {
        outPositions[j] = sign * src[j]
        outPositions[j + 1] = src[j + 1]
        outPositions[j + 2] = src[j + 2]
      }
    },
  }
}

// Standalone preview wrapper used by previews/scapular-muscles/index.html.
export function createScapularMuscles(model, state) {
  const group = new Group(), bundles = scapularDesigns(model)
  group.matrixAutoUpdate = false
  const identity = new Matrix4(), blade = new Matrix4(), clavicle = new Matrix4()
  const frames = new Map([['thorax', identity], ['blade', blade], ['clavicle', clavicle]])
  const axial = new Map(), inverse = new Matrix4(), sc = new Vector3(...CLAVICLE_SC), v = new Vector3()
  const unit = new Vector3(1, 1, 1), bind = new Matrix4().makeRotationFromQuaternion(SCAPULA_REST)
  bind.setPosition(...SHOULDER.bladeOrigin)
  const beds = scapularBeds()
  const soft = createSoftBed(beds.wall)
  const local = {
    beds, soft, toBlade: new Matrix4(), bladeNormal: new Vector3(),
    toScapula: new Matrix4(), scapulaRotation: state.rotation, invScapulaRotation: new Quaternion(),
  }
  const donors = model.parts.filter(p => p.s === 1 && ['lat', 'supra'].includes(p.m?.id))
  const donorPositions = new Float64Array(Math.max(...donors.map(p => p.pos.length)))
  local.ribs = createRibSections(model, (frame, mesh) => {
    const m = new Matrix4(); frames.set(frame, m); axial.set(mesh, m); return m
  })
  const { indices, uv, tendon, sideVertexCount, totalVertexCount } = shoulderLoftTopology, white = new Color(0xe8d3b9)
  function bindFoot(f) {
    if (!frames.has(f.frame)) {
      const m = new Matrix4()
      frames.set(f.frame, m)
      axial.set(model.body.getObjectByName(f.frame), m)
    }
    f.matrix = frames.get(f.frame)
    if (f.next) bindFoot(f.next)
  }
  for (const d of bundles) {
    for (const f of [...d.O, ...d.I]) bindFoot(f)
    const g = new BufferGeometry()
    g.setIndex(indices)
    g.setAttribute('uv', new BufferAttribute(Float32Array.from(uv), 2))
    for (const name of ['position', 'normal', 'color']) g.setAttribute(name, new BufferAttribute(new Float32Array(3 * totalVertexCount), 3))
    const color = new Color(), base = new Color(scapularColours[d.mid])
    for (let i = 0; i < tendon.length; i++) color.copy(base).lerp(white, .8 * tendon[i]).toArray(g.attributes.color.array, 3 * i)
    d.mesh = new Mesh(g, new MeshStandardMaterial({ vertexColors: true, side: FrontSide, roughness: .78 }))
    d.mesh.name = d.label; d.mesh.userData.mid = d.mid; d.mesh.frustumCulled = false; group.add(d.mesh)
    d.geo = g
    initBundleBuffers(d, totalVertexCount)
  }
  function commit(d) {
    d.geo.attributes.position.needsUpdate = true
    updateDeformedNormals(d.geo)
    smoothMuscleSeam(d.geo, LOFT_TURNS, sideVertexCount)
  }
  function update(k, rest = false) {
    model.body.updateMatrixWorld(true)
    group.matrix.makeTranslation(-model.piv.thorax.x, -model.piv.thorax.y, -model.piv.thorax.z).premultiply(model.seg.thorax.matrixWorld)
    group.matrixWorldNeedsUpdate = true
    inverse.copy(group.matrix).invert()
    for (const [mesh, m] of axial) m.multiplyMatrices(inverse, mesh.matrixWorld)
    poseRibSections(local.ribs)
    blade.compose(k.translation, k.rotation, unit)
    local.toScapula.copy(blade).invert()
    local.scapulaRotation = k.rotation
    local.invScapulaRotation.copy(k.rotation).invert()
    v.copy(sc).applyQuaternion(k.clavicleRotation).negate().add(sc)
    clavicle.compose(v, k.clavicleRotation, unit)
    local.toBlade.multiplyMatrices(blade, bind)
    local.bladeNormal.set(0, 0, 1).transformDirection(local.toBlade)
    local.toBlade.invert()
    soft.raw.fill(0)
    for (const p of donors) {
      const src = p.pos, len = src.length, e = inverse.elements
      const m0 = e[0], m1 = e[1], m2 = e[2], m4 = e[4], m5 = e[5], m6 = e[6]
      const m8 = e[8], m9 = e[9], m10 = e[10], m12 = e[12], m13 = e[13], m14 = e[14]
      for (let i = 0; i < len; i += 3) {
        const x = src[i], y = src[i + 1], z = src[i + 2]
        donorPositions[i] = m0 * x + m4 * y + m8 * z + m12
        donorPositions[i + 1] = m1 * x + m5 * y + m9 * z + m13
        donorPositions[i + 2] = m2 * x + m6 * y + m10 * z + m14
      }
      splatSoftBed(donorPositions, len, soft)
    }
    for (const d of bundles) if (d.mid !== 'trap') {
      fillScapularRibbon(d, local, d.geo.attributes.position.array, rest)
      commit(d)
      if (d.mid === 'rhomboid' || d.mid === 'levator') {
        const arr = d.geo.attributes.position.array
        splatSoftBed(arr, arr.length, soft)
      }
    }
    smoothSoftBed(soft)
    for (const d of bundles) if (d.mid === 'trap') {
      fillScapularRibbon(d, local, d.geo.attributes.position.array, rest)
      commit(d)
    }
  }
  update(state, true)
  return { group, bundles, update }
}
