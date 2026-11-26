import { CatmullRomCurve3, Matrix4, Quaternion, Vector3 } from 'three'
import { armBoneField } from './arm-bones.js'
import { claviclePoint } from './clavicle.js'
import { scapularPoint } from './scapula.js'
import { SHOULDER, armSwing } from './shoulder-kinematics.js'

const clamp = (x, lo = 0, hi = 1) => Math.max(lo, Math.min(hi, x))
const smooth = x => { const t = clamp(x); return t * t * (3 - 2 * t) }
const mix = (a, b, t) => a + (b - a) * t
const vec = p => new Vector3(...p)
const vertex = (x, y, z) => new Vector3(x, y, z)
const curve = points => new CatmullRomCurve3(points, false, 'centripetal')

export const LOFT_TURNS = 32
export const LOFT_ROWS = 34
export const LOFT_STRANDS = 13
const routeSamples = 48
const turns = LOFT_TURNS
const rows = LOFT_ROWS
const fibreCount = LOFT_STRANDS
const stride = turns + 1
const halfTurns = turns / 2

const head = vec(SHOULDER.head)
const radii = vertex(.0265, .0255, .0255)
const tubercle = vertex(.221, 1.423, -.003)
const tubeRadii = vertex(.0145, .0195, .0155)
const lesserTubercle = vertex(.211, 1.416, .014)
const lesserRadii = vertex(.0115, .0135, .0100)
const upperShaft = vertex(.209, 1.352, -.002)
const shaftRadii = vertex(.0140, .0540, .0135)

// Same torso superellipse profile used by anatomy-model.js, ensuring zero chest-wall poke-through.
const TP = [
  [.825, .02, .015, .02], [.845, .085, .05, .06], [.88, .135, .075, .085], [.93, .165, .09, .1], [.99, .16, .092, .092],
  [1.06, .14, .09, .08], [1.12, .135, .092, .078], [1.2, .148, .098, .09], [1.3, .165, .108, .105], [1.38, .172, .105, .108],
  [1.44, .165, .09, .1], [1.475, .13, .065, .085], [1.5, .08, .052, .068], [1.53, .056, .049, .058],
  [1.557, .051, .048, .058], [1.59, .048, .045, .061], [1.62, .049, .042, .065], [1.65, .043, .038, .059], [1.662, .038, .034, .054],
]
const TN = 2.4
const cr1 = (a, b, c, d, u) => .5 * (2 * b + (-a + c) * u + (2 * a - 5 * b + 4 * c - d) * u * u + (-a + 3 * b - 3 * c + d) * u * u * u)

function torsoRadii(y) {
  const n = TP.length
  y = clamp(y, TP[0][0], TP[n - 1][0])
  let i = 0
  while (i < n - 2 && y > TP[i + 1][0]) i++
  const u = (y - TP[i][0]) / (TP[i + 1][0] - TP[i][0])
  const p0 = TP[Math.max(0, i - 1)], p1 = TP[i], p2 = TP[i + 1], p3 = TP[Math.min(n - 1, i + 2)]
  return [
    Math.max(.005, cr1(p0[1], p1[1], p2[1], p3[1], u)),
    Math.max(.005, cr1(p0[2], p1[2], p2[2], p3[2], u)),
    Math.max(.005, cr1(p0[3], p1[3], p2[3], p3[3], u)),
  ]
}

function torsoSurfacePoint(thetaDeg, y, offset = 0) {
  const [a, bf, bb] = torsoRadii(y)
  const r = thetaDeg * Math.PI / 180, s = Math.sin(r), c = Math.cos(r), e = 2 / TN
  let x = a * Math.sign(s) * Math.abs(s) ** e
  let z = (c >= 0 ? bf : bb) * Math.sign(c) * Math.abs(c) ** e
  if (offset) {
    const l = Math.hypot(x, z) || 1
    x *= 1 + offset / l
    z *= 1 + offset / l
  }
  return vertex(x, y, z)
}

function torsoClearanceLift(px0, py0, pz0, dx, dy, dz, margin) {
  if (py0 < 1.05 || py0 > 1.56) return 0
  const [a, bf, bb] = torsoRadii(py0)
  const b = pz0 >= 0 ? bf : bb
  const ax = a + margin, bz = b + margin
  const f = (Math.abs(px0 / ax) ** TN + Math.abs(pz0 / bz) ** TN) ** (1 / TN)
  if (f >= 1) return 0
  let lo = 0, hi = .12
  for (let i = 0; i < 9; i++) {
    const mid = (lo + hi) * .5
    const px = px0 + dx * mid
    const py = clamp(py0 + dy * mid, TP[0][0], TP[TP.length - 1][0])
    const pz = pz0 + dz * mid
    const [ra, rbf, rbb] = torsoRadii(py)
    const rb = (pz >= 0 ? rbf : rbb) + margin
    const val = (Math.abs(px / (ra + margin)) ** TN + Math.abs(pz / rb) ** TN) ** (1 / TN)
    if (val >= 1) hi = mid
    else lo = mid
  }
  return hi
}

function clavicleAnchor(t, y, z) {
  const p = vec(claviclePoint(t))
  return p.add(vertex(0, y, z))
}

function boneAnchor(y, azimuth, margin = .0014) {
  const root = vertex(.207, y, -.002)
  const direction = vertex(Math.cos(azimuth), 0, Math.sin(azimuth))
  const p = root.clone()
  let lo = 0, hi = .045
  for (let i = 0; i < 16; i++) {
    const r = (lo + hi) / 2
    p.copy(root).addScaledVector(direction, r)
    if (armBoneField('humerus', p.x, p.y, p.z) > 0) hi = r
    else lo = r
  }
  return root.addScaledVector(direction, (lo + hi) / 2 + margin)
}

const acromionFront = vertex(.185, 1.477, .017)
const acromionBack = vertex(.191, 1.470, -.034)
const acromialEdge = curve([
  acromionFront,
  vertex(.214, 1.475, .005),
  vertex(.212, 1.472, -.019),
  acromionBack,
])
const spineEdge = curve([
  acromionBack,
  vertex(.175, 1.463, -.039),
  vec(scapularPoint(-.044, .011, -.024)),
  vec(scapularPoint(-.102, .005, -.010)),
])
const sternocostalEdge = curve([
  vertex(.028, 1.478, .074),
  vertex(.020, 1.463, .084),
  torsoSurfacePoint(4, 1.434, .002),
  torsoSurfacePoint(4, 1.384, .002),
  torsoSurfacePoint(6, 1.330, .002),
  torsoSurfacePoint(14, 1.288, .002),
  torsoSurfacePoint(24, 1.264, .002),
])

const clavipectoralSeam = vertex(.14, .08, .98).normalize()
const anteriorSeam = vertex(.80, .07, .60).normalize()
const posteriorSeam = vertex(.77, .05, -.64).normalize()

function profile(s) {
  const v = clamp((s - .08) / .81)
  return (4 * v * (1 - v)) ** 1.65
}

const designs = {
  pec_clav: {
    originBone: 'clavicle',
    origin: u => clavicleAnchor(mix(.50, .025, u), mix(-.002, -.005, u), mix(.006, .009, u)),
    tendon: u => boneAnchor(mix(1.394, 1.362, u), mix(.90, 1.03, u), .0042),
    guide: u => vertex(mix(.168, .108, u), mix(1.440, 1.406, u), mix(.074, .106, u)),
    seams: [null, clavipectoralSeam],
    exterior: vertex(.22, .04, .97).normalize(),
    depth: .0155,
    width: 1.15,
    minWidthRatio: .68,
    torsoWrap: true,
    materialMix: .94,
  },
  pec_stern: {
    originBone: 'thorax',
    origin: u => sternocostalEdge.getPointAt(u),
    tendon: u => boneAnchor(mix(1.392, 1.356, u), mix(.95, 1.06, u), .0014),
    guide: u => vertex(mix(.108, .134, u), mix(1.428, 1.320, u), mix(.105, .112, u)),
    seams: [clavipectoralSeam, null],
    exterior: vertex(.26, -.03, .96).normalize(),
    depth: .0175,
    width: 1.10,
    minWidthRatio: .48,
    torsoWrap: true,
    materialMix: .94,
  },
  delt_ant: {
    originBone: 'clavicle',
    origin: u => clavicleAnchor(mix(.67, .995, u), mix(-.001, .002, u), mix(.008, .005, u)),
    tendon: u => boneAnchor(mix(1.303, 1.280, u), mix(.92, .28, u), .0018),
    guide: u => vertex(mix(.202, .243, u), mix(1.408, 1.412, u), mix(.055, .023, u)),
    seams: [null, anteriorSeam],
    exterior: vertex(.52, .04, .85).normalize(),
    depth: .0140,
    width: 1.04,
    materialMix: .72,
  },
  delt_mid: {
    originBone: 'scapula',
    origin: u => acromialEdge.getPointAt(u),
    tendon: u => boneAnchor(1.277 + .003 * (2 * u - 1) ** 2, mix(.28, -.52, u), .0018),
    guide: u => vertex(.246 + .004 * Math.sin(Math.PI * u), 1.412, mix(.023, -.034, u)),
    seams: [anteriorSeam, posteriorSeam],
    exterior: vertex(1, .05, -.04).normalize(),
    depth: .0180,
    width: 1.04,
    materialMix: .72,
  },
  delt_post: {
    originBone: 'scapula',
    origin: u => spineEdge.getPointAt(u),
    tendon: u => boneAnchor(mix(1.280, 1.303, u), mix(-.52, -1.08, u), .0018),
    guide: u => vertex(mix(.243, .156, u), mix(1.412, 1.398, u), mix(-.034, -.062, u)),
    seams: [posteriorSeam, null],
    exterior: vertex(.39, -.03, -.92).normalize(),
    depth: .0145,
    width: 1.05,
    materialMix: .72,
  },
}

for (const design of Object.values(designs)) {
  design.anchors = Array.from({ length: fibreCount }, (_, i) => {
    const u = i / (fibreCount - 1)
    const origin = design.origin(u), end = design.tendon(u)
    const chord = end.clone().sub(origin)
    const chordLen = chord.length() || 1
    const chordDir = chord.clone().divideScalar(chordLen)
    const rawGuide = design.guide(u).sub(origin.clone().lerp(end, .5))
    const along = rawGuide.dot(chordDir)
    const transverse = rawGuide.clone().addScaledVector(chordDir, -along)
    const exterior = design.exterior.clone()
    if (design.seams?.[0]) exterior.lerp(design.seams[0], 1 - smooth(u * 2.5))
    if (design.seams?.[1]) exterior.lerp(design.seams[1], smooth((u - .6) * 2.5))
    exterior.normalize()
    const armRadial = end.clone().sub(head).setY(0).normalize()
    return { origin, end, armRadial, alongFraction: along / chordLen, transverse, restChord: chordLen, exterior, u }
  })
  const midOrigin = design.anchors[6].origin, midEnd = design.anchors[6].end
  const restAxis = midEnd.clone().sub(midOrigin).normalize()
  const restSpan = design.anchors.at(-1).origin.clone().lerp(design.anchors.at(-1).end, .5)
    .sub(design.anchors[0].origin.clone().lerp(design.anchors[0].end, .5))
  restSpan.addScaledVector(restAxis, -restSpan.dot(restAxis))
  design.restBellyWidth = Math.max(.024, restSpan.length())
  const t0Rest = midEnd.clone().sub(midOrigin).normalize()
  const b0Rest = design.anchors.at(-1).origin.clone().sub(design.anchors[0].origin)
  b0Rest.addScaledVector(t0Rest, -b0Rest.dot(t0Rest)).normalize()
  design.orientSign = b0Rest.clone().cross(t0Rest).dot(design.exterior) >= 0 ? 1 : -1
}

// Precompute circumferential angle tables and static topology (UV, tend, indices) once.
const cosTable = new Float64Array(stride)
const sinTable = new Float64Array(stride)
const acrossTable = new Float64Array(stride)
for (let a = 0; a <= turns; a++) {
  const angle = 2 * Math.PI * a / turns
  cosTable[a] = Math.cos(angle)
  sinTable[a] = Math.sin(angle)
  acrossTable[a] = (1 + cosTable[a]) * .5
}

const sideVertexCount = stride * (rows + 1)
const totalVertexCount = sideVertexCount + 2 * turns
const sharedIndices = []
for (let row = 0; row < rows; row++) {
  for (let a = 0; a < turns; a++) {
    const p = row * stride + a, q = p + stride
    sharedIndices.push(p, p + 1, q, p + 1, q + 1, q)
  }
}
for (const [capIdx, row] of [[0, 0], [1, rows]]) {
  const capStart = sideVertexCount + capIdx * turns
  const v = a => capStart + ((a % turns + turns) % turns)
  const emit = row === 0
    ? (a, b, c) => sharedIndices.push(v(a), v(c), v(b))
    : (a, b, c) => sharedIndices.push(v(a), v(b), v(c))
  emit(0, 1, turns - 1)
  for (let a = 1; a < halfTurns - 1; a++) {
    const opp = turns - a, nextOpp = turns - (a + 1)
    emit(a, a + 1, opp)
    emit(a + 1, nextOpp, opp)
  }
  emit(halfTurns - 1, halfTurns, halfTurns + 1)
}
const sharedUV = new Float64Array(2 * totalVertexCount)
const sharedTend = new Float64Array(totalVertexCount)
const sharedV = new Float64Array(totalVertexCount)
for (let row = 0; row <= rows; row++) {
  const s = row / rows
  const td = s < .10 ? 1 - smooth(s / .10) : smooth((s - .82) / .18)
  for (let a = 0; a <= turns; a++) {
    const idx = row * stride + a
    sharedUV[2 * idx] = a / turns
    sharedUV[2 * idx + 1] = s
    sharedTend[idx] = td
    sharedV[idx] = s
  }
}
for (const [capIdx, row] of [[0, 0], [1, rows]]) {
  const capStart = sideVertexCount + capIdx * turns
  const s = row / rows
  for (let a = 0; a < turns; a++) {
    const idx = capStart + a
    sharedUV[2 * idx] = a / turns
    sharedUV[2 * idx + 1] = s
    sharedTend[idx] = 1
    sharedV[idx] = s
  }
}

// Reusable scratch buffers to keep per-frame heap allocations near zero.
const strandBuf = Array.from({ length: fibreCount }, () => ({
  pts: new Float64Array(3 * (routeSamples + 1)),
  cum: new Float64Array(routeSamples + 1),
  length: 0,
}))
const dirXBuf = new Float64Array(routeSamples + 1)
const dirYBuf = new Float64Array(routeSamples + 1)
const dirZBuf = new Float64Array(routeSamples + 1)
const weightsBuf = new Float64Array(routeSamples + 1)
const spreadBuf = new Float64Array(routeSamples + 1)
const samplesBuf = new Float64Array(3 * (rows + 1) * fibreCount)
const ringBuf = new Float64Array(3 * fibreCount)
const knotBuf = new Float64Array(fibreCount)
const evalPt = new Vector3()
const _start = new Vector3(), _finish = new Vector3(), _chord = new Vector3()
const _transverse = new Vector3(), _alongShift = new Vector3(), _exterior = new Vector3(), _armOut = new Vector3()
const _obsLocal = new Vector3(), _obsDir = new Vector3()
const _t = new Vector3(), _rawSpan = new Vector3(), _transSpan = new Vector3()
const _binormal = new Vector3(), _normal = new Vector3(), _prevT = new Vector3()
const _seedN = new Vector3(), _targetB = new Vector3(), _blendedB = new Vector3(), _proxRef = new Vector3()
const _transport = new Quaternion(), _swing = new Quaternion(), _halfSwing = new Quaternion(), _localSwing = new Quaternion()
const _obsMatrices = [new Matrix4(), new Matrix4(), new Matrix4(), new Matrix4()]

function makeObstacle(matrix, center, semiAxes, rotation) {
  matrix.makeRotationFromQuaternion(rotation).setPosition(center).invert()
  return { toLocal: matrix, rx: semiAxes.x, ry: semiAxes.y, rz: semiAxes.z }
}

const _headPos = new Vector3(), _tubPos = new Vector3(), _lesserPos = new Vector3(), _shaftPos = new Vector3()
export function createWrapFrame(pose) {
  armSwing(pose.armRotation, _swing)
  _halfSwing.set(0, 0, 0, 1).slerp(_swing, .45)
  const elevationAngle = 2 * Math.acos(clamp(Math.abs(_swing.w), 0, 1))
  _headPos.copy(pose.armPoint(head))
  _tubPos.copy(pose.armPoint(tubercle))
  _lesserPos.copy(pose.armPoint(lesserTubercle))
  _shaftPos.copy(pose.armPoint(upperShaft))
  return {
    swing: _swing,
    halfSwing: _halfSwing,
    elevationAngle,
    obstacles: [
      makeObstacle(_obsMatrices[0], _headPos, radii, pose.armRotation),
      makeObstacle(_obsMatrices[1], _tubPos, tubeRadii, pose.armRotation),
      makeObstacle(_obsMatrices[2], _lesserPos, lesserRadii, pose.armRotation),
      makeObstacle(_obsMatrices[3], _shaftPos, shaftRadii, pose.armRotation),
    ],
  }
}

function clearanceLiftFast(px, py, pz, dx, dy, dz, obstacle, margin) {
  const rx = obstacle.rx + margin, ry = obstacle.ry + margin, rz = obstacle.rz + margin
  _obsLocal.set(px, py, pz).applyMatrix4(obstacle.toLocal)
  const lx = _obsLocal.x / rx, ly = _obsLocal.y / ry, lz = _obsLocal.z / rz
  const p2 = lx * lx + ly * ly + lz * lz
  if (p2 >= 1) return 0
  _obsDir.set(dx, dy, dz).transformDirection(obstacle.toLocal)
  const ux = _obsDir.x / rx, uy = _obsDir.y / ry, uz = _obsDir.z / rz
  const a = ux * ux + uy * uy + uz * uz
  if (a <= 1e-12) return 0
  const b = lx * ux + ly * uy + lz * uz
  const c = p2 - 1
  return (Math.sqrt(Math.max(0, b * b - a * c)) - b) / a
}

function routeStrandFast(anchor, design, pose, frame, outStrand) {
  const isPec = Boolean(design.torsoWrap)
  if (design.originBone === 'thorax') _start.copy(anchor.origin)
  else _start.copy(pose[design.originBone](anchor.origin))
  _finish.copy(pose.armPoint(anchor.end))
  _chord.copy(_finish).sub(_start)
  const chordLen = _chord.length() || 1e-6
  const chordRatio = clamp(chordLen / anchor.restChord, .35, 1.35)

  const elevationFade = isPec ? 1 : 1 - .78 * smooth((frame.elevationAngle - .25) / 1.15)
  const bowScale = isPec
    ? mix(.35, 1, smooth((chordRatio - .45) / .55))
    : smooth((chordRatio - .52) / .48) * elevationFade
  _transverse.copy(anchor.transverse)
  if (!isPec) _transverse.applyQuaternion(frame.halfSwing)
  _transverse.multiplyScalar(bowScale)
  _alongShift.copy(_chord).multiplyScalar(anchor.alongFraction * bowScale)

  _exterior.copy(anchor.exterior)
  if (!isPec) _exterior.applyQuaternion(frame.halfSwing)
  _exterior.normalize()
  const flareScale = !isPec ? .005 * bowScale : 0
  if (flareScale) _armOut.copy(anchor.armRadial).applyQuaternion(pose.armRotation)

  const pts = outStrand.pts, cum = outStrand.cum
  weightsBuf.fill(0)
  for (let j = 0; j <= routeSamples; j++) {
    const t = j / routeSamples, arch = 4 * t * (1 - t)
    let px = _start.x + _chord.x * t + _alongShift.x * arch + _transverse.x * arch
    let py = _start.y + _chord.y * t + _alongShift.y * arch + _transverse.y * arch
    let pz = _start.z + _chord.z * t + _alongShift.z * arch + _transverse.z * arch
    if (flareScale) {
      const fl = flareScale * Math.sin(Math.PI * t) * smooth((t - .35) / .45)
      px += _armOut.x * fl; py += _armOut.y * fl; pz += _armOut.z * fl
    }
    const k = 3 * j
    pts[k] = px; pts[k + 1] = py; pts[k + 2] = pz
    if (!isPec) {
      _localSwing.copy(frame.halfSwing).slerp(frame.swing, smooth(t / .24))
      _exterior.copy(anchor.exterior).applyQuaternion(_localSwing).normalize()
    }
    dirXBuf[j] = _exterior.x; dirYBuf[j] = _exterior.y; dirZBuf[j] = _exterior.z
    if (j === 0 || j === routeSamples) continue
    const endFade = smooth(t / .14) * smooth((1 - t) / .14)
    const deepHalf = mix(.0022, design.depth * (isPec ? .90 : 1.32), profile(t))
    const margin = (deepHalf + (isPec ? .0020 : .0032)) * endFade
    let w = 0
    for (let o = 0; o < 4; o++) {
      const lift = clearanceLiftFast(px, py, pz, _exterior.x, _exterior.y, _exterior.z, frame.obstacles[o], margin)
      if (lift > w) w = lift
    }
    if (isPec) {
      const tLift = torsoClearanceLift(px, py, pz, _exterior.x, _exterior.y, _exterior.z, (deepHalf + .0022) * endFade)
      if (tLift > w) w = tLift
    }
    weightsBuf[j] = w
  }

  for (let j = 1; j < routeSamples; j++) {
    let lift = weightsBuf[j]
    const lo = Math.max(1, j - 10), hi = Math.min(routeSamples - 1, j + 10)
    for (let k = lo; k <= hi; k++) {
      const delta = (k - j) / 11, q = 1 - delta * delta
      const cand = weightsBuf[k] * q * q
      if (cand > lift) lift = cand
    }
    spreadBuf[j] = lift
  }
  spreadBuf[0] = 0
  spreadBuf[routeSamples] = 0
  for (let j = 1; j < routeSamples; j++) {
    const lift = .10 * (spreadBuf[Math.max(0, j - 2)] + spreadBuf[Math.min(routeSamples, j + 2)])
      + .22 * (spreadBuf[j - 1] + spreadBuf[j + 1]) + .36 * spreadBuf[j]
    const amount = Math.max(weightsBuf[j], lift) * smooth(j / 4) * smooth((routeSamples - j) / 4)
    const k = 3 * j
    pts[k] += dirXBuf[j] * amount
    pts[k + 1] += dirYBuf[j] * amount
    pts[k + 2] += dirZBuf[j] * amount
  }

  cum[0] = 0
  for (let j = 1; j <= routeSamples; j++) {
    const k = 3 * j
    cum[j] = cum[j - 1] + Math.hypot(pts[k] - pts[k - 3], pts[k + 1] - pts[k - 2], pts[k + 2] - pts[k - 1])
  }
  outStrand.length = cum[routeSamples]
}

function sampleStrandAt(strand, s, out, offset) {
  const dist = clamp(s) * strand.length
  const cum = strand.cum, pts = strand.pts
  let lo = 0, hi = routeSamples
  while (hi - lo > 1) {
    const mid = (hi + lo) >> 1
    if (cum[mid] < dist) lo = mid
    else hi = mid
  }
  const f = (dist - cum[lo]) / (cum[hi] - cum[lo] || 1)
  const a = 3 * lo, b = 3 * hi
  out[offset] = pts[a] + (pts[b] - pts[a]) * f
  out[offset + 1] = pts[a + 1] + (pts[b + 1] - pts[a + 1]) * f
  out[offset + 2] = pts[a + 2] + (pts[b + 2] - pts[a + 2]) * f
}

// Fast zero-allocation centripetal Catmull-Rom evaluation on ringBuf (13 3D points).
function prepareCentripetalKnots() {
  knotBuf[0] = 0
  for (let i = 1; i < fibreCount; i++) {
    const a = 3 * (i - 1), b = 3 * i
    const d = Math.hypot(ringBuf[b] - ringBuf[a], ringBuf[b + 1] - ringBuf[a + 1], ringBuf[b + 2] - ringBuf[a + 2])
    knotBuf[i] = knotBuf[i - 1] + Math.max(1e-5, Math.sqrt(d))
  }
}

function evalCentripetal(u, out) {
  const total = knotBuf[fibreCount - 1]
  const target = clamp(u) * total
  let i = 0
  while (i < fibreCount - 2 && knotBuf[i + 1] < target) i++
  const t1 = knotBuf[i], t2 = knotBuf[i + 1]
  const t0 = i > 0 ? knotBuf[i - 1] : t1 - (t2 - t1)
  const t3 = i + 2 < fibreCount ? knotBuf[i + 2] : t2 + (t2 - t1)
  const p1 = 3 * i, p2 = 3 * (i + 1)
  const p0 = i > 0 ? 3 * (i - 1) : -1
  const p3 = i + 2 < fibreCount ? 3 * (i + 2) : -1
  const t = t1 + (target - t1)
  const dt01 = t1 - t0 || 1e-6, dt12 = t2 - t1 || 1e-6, dt23 = t3 - t2 || 1e-6
  const dt02 = t2 - t0 || 1e-6, dt13 = t3 - t1 || 1e-6
  for (let c = 0; c < 3; c++) {
    const v1 = ringBuf[p1 + c], v2 = ringBuf[p2 + c]
    const v0 = p0 >= 0 ? ringBuf[p0 + c] : 2 * v1 - v2
    const v3 = p3 >= 0 ? ringBuf[p3 + c] : 2 * v2 - v1
    const A1 = (t1 - t) / dt01 * v0 + (t - t0) / dt01 * v1
    const A2 = (t2 - t) / dt12 * v1 + (t - t1) / dt12 * v2
    const A3 = (t3 - t) / dt23 * v2 + (t - t2) / dt23 * v3
    const B1 = (t2 - t) / dt02 * A1 + (t - t0) / dt02 * A2
    const B2 = (t3 - t) / dt13 * A2 + (t - t1) / dt13 * A3
    out.setComponent(c, (t2 - t) / dt12 * B1 + (t - t1) / dt12 * B2)
  }
  return out
}

function rejectInPlace(vector, tangent) {
  vector.addScaledVector(tangent, -vector.dot(tangent))
  const len = vector.length()
  return len > 1e-8 ? vector.divideScalar(len) : vector
}

const maxStepSin = Math.sin(10 * Math.PI / 180)

export function fillShoulderLoft(id, design, pose, frame, neutralLengths, outPositions) {
  for (let i = 0; i < fibreCount; i++) {
    routeStrandFast(design.anchors[i], design, pose, frame, strandBuf[i])
  }
  const middle = (fibreCount - 1) / 2
  const L = strandBuf[middle].length
  const L0 = neutralLengths ? neutralLengths[middle] : L
  const radial = Math.sqrt(L0 / clamp(L, .62 * L0, 1.40 * L0))
  const matMix = design.materialMix ?? .75

  for (let row = 0; row <= rows; row++) {
    const s = row / rows
    for (let i = 0; i < fibreCount; i++) {
      const len = strandBuf[i].length || 1e-6
      const rest = neutralLengths ? neutralLengths[i] : len
      const originTendon = Math.min(.10 * rest, .26 * len)
      const insertionTendon = Math.min(.18 * rest, .38 * len)
      const distance = s < .10
        ? originTendon * s / .10
        : s > .82
          ? len - insertionTendon * (1 - s) / .18
          : originTendon + (len - originTendon - insertionTendon) * (s - .10) / .72
      sampleStrandAt(strandBuf[i], mix(s, distance / len, matMix), samplesBuf, 3 * (row * fibreCount + i))
    }
  }

  if (design.originBone === 'thorax') _proxRef.copy(design.exterior)
  else _proxRef.copy(pose[`${design.originBone}Normal`](design.exterior))

  const orientSign = design.orientSign
  const windingSign = -orientSign

  for (let row = 0; row <= rows; row++) {
    const s = row / rows, belly = profile(s)
    const rowBase = 3 * row * fibreCount
    const cOff = rowBase + 3 * middle
    const cx = samplesBuf[cOff], cy = samplesBuf[cOff + 1], cz = samplesBuf[cOff + 2]

    const prevOff = 3 * (Math.max(0, row - 1) * fibreCount + middle)
    const nextOff = 3 * (Math.min(rows, row + 1) * fibreCount + middle)
    _t.set(
      samplesBuf[nextOff] - samplesBuf[prevOff],
      samplesBuf[nextOff + 1] - samplesBuf[prevOff + 1],
      samplesBuf[nextOff + 2] - samplesBuf[prevOff + 2],
    ).normalize()

    const lastOff = rowBase + 3 * (fibreCount - 1)
    _rawSpan.set(
      samplesBuf[lastOff] - samplesBuf[rowBase],
      samplesBuf[lastOff + 1] - samplesBuf[rowBase + 1],
      samplesBuf[lastOff + 2] - samplesBuf[rowBase + 2],
    )
    _transSpan.copy(_rawSpan).addScaledVector(_t, -_rawSpan.dot(_t))
    const transLen = _transSpan.length()

    if (row === 0) {
      if (transLen > .008) {
        _binormal.copy(_transSpan).divideScalar(transLen)
      } else {
        _seedN.copy(_proxRef)
        rejectInPlace(_seedN, _t)
        _binormal.copy(_t).cross(_seedN).multiplyScalar(orientSign).normalize()
      }
      _normal.copy(_binormal).cross(_t).multiplyScalar(orientSign).normalize()
    } else {
      _transport.setFromUnitVectors(_prevT, _t)
      _binormal.applyQuaternion(_transport)
      rejectInPlace(_binormal, _t)
      if (transLen > .012) {
        _targetB.copy(_transSpan).divideScalar(transLen)
        if (_targetB.dot(_binormal) > .10) {
          _blendedB.copy(_binormal).lerp(_targetB, .42 * smooth((transLen - .012) / .024)).normalize()
          rejectInPlace(_blendedB, _t)
          const sinTurn = _binormal.x * (_blendedB.y * _t.z - _blendedB.z * _t.y)
            + _binormal.y * (_blendedB.z * _t.x - _blendedB.x * _t.z)
            + _binormal.z * (_blendedB.x * _t.y - _blendedB.y * _t.x)
          if (Math.abs(sinTurn) > maxStepSin) {
            _binormal.applyAxisAngle(_t, Math.sign(sinTurn) * Math.asin(maxStepSin))
          } else {
            _binormal.copy(_blendedB)
          }
        }
      }
      _normal.copy(_binormal).cross(_t).multiplyScalar(orientSign).normalize()
    }
    _prevT.copy(_t)

    const smoothWindow = smooth(s / .11) * smooth((1 - s) / .11)
    const bellyWindow = smooth(s / .22) * smooth((1 - s) / .22)
    const minSpan = (design.minWidthRatio ?? .42) * design.restBellyWidth * radial * bellyWindow
    const spanBoost = Math.max(0, minSpan - _rawSpan.dot(_binormal))
    const thickness = mix(.0022, design.depth * radial, belly)
    const blendAmt = mix(1, .34, smoothWindow)

    const r0x = samplesBuf[rowBase], r0y = samplesBuf[rowBase + 1], r0z = samplesBuf[rowBase + 2]
    const r1x = samplesBuf[lastOff], r1y = samplesBuf[lastOff + 1], r1z = samplesBuf[lastOff + 2]
    for (let i = 0; i < fibreCount; i++) {
      const u = i / (fibreCount - 1)
      let bx, by, bz
      if (u < .5) {
        const w = 2 * u
        bx = r0x + (cx - r0x) * w; by = r0y + (cy - r0y) * w; bz = r0z + (cz - r0z) * w
      } else {
        const w = 2 * u - 1
        bx = cx + (r1x - cx) * w; by = cy + (r1y - cy) * w; bz = cz + (r1z - cz) * w
      }
      const pOff = rowBase + 3 * i
      let px = bx + (samplesBuf[pOff] - bx) * blendAmt
      let py = by + (samplesBuf[pOff + 1] - by) * blendAmt
      let pz = bz + (samplesBuf[pOff + 2] - bz) * blendAmt
      if (spanBoost > 0) {
        const sb = (u - .5) * spanBoost
        px += _binormal.x * sb; py += _binormal.y * sb; pz += _binormal.z * sb
      }
      ringBuf[3 * i] = px; ringBuf[3 * i + 1] = py; ringBuf[3 * i + 2] = pz
    }
    prepareCentripetalKnots()

    // Evaluate each unique across station once (a = 0 .. halfTurns) and mirror to (turns - a).
    for (let a = 0; a <= halfTurns; a++) {
      const across = acrossTable[a]
      const edgeWeight = (design.seams?.[0] ? smooth(3 * across) : 1)
        * (design.seams?.[1] ? smooth(3 * (1 - across)) : 1)
      const wScale = mix(1, design.width * radial, belly * edgeWeight) - 1
      evalCentripetal(across, evalPt)
      const rx = evalPt.x - cx, ry = evalPt.y - cy, rz = evalPt.z - cz
      const dotT = rx * _t.x + ry * _t.y + rz * _t.z
      const tx = rx - _t.x * dotT, ty = ry - _t.y * dotT, tz = rz - _t.z * dotT
      const baseX = evalPt.x + tx * wScale
      const baseY = evalPt.y + ty * wScale
      const baseZ = evalPt.z + tz * wScale

      const ripple = id === 'delt_mid' ? 1 + .09 * belly * Math.cos(6 * Math.PI * across) : 1
      const offMag = windingSign * sinTable[a] * thickness * ripple
      const nx = _normal.x * offMag, ny = _normal.y * offMag, nz = _normal.z * offMag

      const idxA = 3 * (row * stride + a)
      outPositions[idxA] = baseX + nx
      outPositions[idxA + 1] = baseY + ny
      outPositions[idxA + 2] = baseZ + nz

      if (a > 0 && a < halfTurns) {
        const idxB = 3 * (row * stride + (turns - a))
        outPositions[idxB] = baseX - nx
        outPositions[idxB + 1] = baseY - ny
        outPositions[idxB + 2] = baseZ - nz
      } else if (a === 0) {
        const idxEnd = 3 * (row * stride + turns)
        outPositions[idxEnd] = baseX + nx
        outPositions[idxEnd + 1] = baseY + ny
        outPositions[idxEnd + 2] = baseZ + nz
      }
    }
  }

  for (const [capIdx, row] of [[0, 0], [1, rows]]) {
    const capStart = sideVertexCount + capIdx * turns
    for (let a = 0; a < turns; a++) {
      const src = 3 * (row * stride + a), dst = 3 * (capStart + a)
      outPositions[dst] = outPositions[src]
      outPositions[dst + 1] = outPositions[src + 1]
      outPositions[dst + 2] = outPositions[src + 2]
    }
  }

  return { L0, L, radial }
}

export const shoulderLoftIds = Object.keys(designs)

// Immutable topology shared by the shoulder and periscapular solid lofts.
export const shoulderLoftTopology = Object.freeze({
  indices: sharedIndices, uv: sharedUV, tendon: sharedTend, v: sharedV, sideVertexCount, totalVertexCount,
})

export function createShoulderLoftEngine(neutralPose) {
  const neutralFrame = createWrapFrame(neutralPose)
  const restLengths = {}
  for (const [id, design] of Object.entries(designs)) {
    restLengths[id] = design.anchors.map((anchor, i) => {
      routeStrandFast(anchor, design, neutralPose, neutralFrame, strandBuf[i])
      return strandBuf[i].length
    })
  }
  return {
    designs,
    restLengths,
    buildTopology(id, pose = neutralPose) {
      const b = new Float64Array(3 * totalVertexCount)
      const o = new Float64Array(3 * totalVertexCount)
      const frame = createWrapFrame(pose)
      fillShoulderLoft(id, designs[id], pose, frame, restLengths[id], b)
      const design = designs[id]
      return {
        b,
        o,
        tend: sharedTend.slice(),
        v: sharedV.slice(),
        uv: sharedUV.slice(),
        idx: sharedIndices.slice(),
        seam: turns,
        seamCount: sideVertexCount,
        e0: design.anchors[6].origin.toArray(),
        e1: design.anchors[6].end.toArray(),
      }
    },
    updateInto(id, pose, frame, outPositions) {
      return fillShoulderLoft(id, designs[id], pose, frame, restLengths[id], outPositions)
    },
  }
}

export function createShoulderLofts(neutral) {
  const engine = createShoulderLoftEngine(neutral)
  return pose => {
    const frame = createWrapFrame(pose)
    return Object.fromEntries(shoulderLoftIds.map(id => {
      const positions = new Float64Array(3 * totalVertexCount)
      const stats = engine.updateInto(id, pose, frame, positions)
      return [id, {
        positions,
        uv: sharedUV,
        tend: sharedTend,
        indices: sharedIndices,
        rows,
        turns,
        seamCount: sideVertexCount,
        ...stats,
      }]
    }))
  }
}
