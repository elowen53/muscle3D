import test from 'node:test'
import assert from 'node:assert/strict'
import { Vector3 } from 'three'
import { ACTIONS } from '../src/data/anatomy.js'
import { actionPose, createAnatomyModel, POSE_KEYS } from '../src/lib/anatomy-model.js'
import { PELVIS, femurField } from '../src/lib/pelvis.js'
import { tibiaField, fibulaField, patellaField } from '../src/lib/knee.js'
import { cuffIds } from '../src/lib/cuff-muscles.js'
import { armBoneField } from '../src/lib/arm-bones.js'

/*
 * Regression guard for "a joint ball pokes out through the muscles while an action plays".
 *
 * From the centre of each joint ball we look outwards in many directions. A direction is
 * "pierced" when a muscle surface lies underneath the bone surface but nothing covers the bone
 * beyond it: the bone has come out through that muscle. Open gaps between muscles (the armpit
 * when the arm is raised) are not piercings and are not asserted here.
 *
 * The elbow is deliberately not listed: its ball is the olecranon, which is exposed at rest too.
 */
const JOINT_BALLS = [['uarm', 0.033], ['hip', PELVIS.headRadius], ['knee', 0.044]]
const SIDES = ['L', 'R']
const DIRECTIONS = Array.from({ length: 96 }, (_, i) => {
  const y = 1 - 2 * (i + 0.5) / 96, angle = (i + 0.5) * Math.PI * (3 - Math.sqrt(5))
  const radius = Math.sqrt(1 - y * y)
  return [radius * Math.cos(angle), y, radius * Math.sin(angle)]
})

const model = createAnatomyModel()
// What the default view draws: superficial muscles (deep ones are hidden) and the torso underlayer.
const visibleParts = model.parts.filter((part) => !part.d.bone && !(part.m && part.m.deep))
const centre = new Vector3()
const cuffFootprints = new Set([...cuffIds,'pec_clav','pec_stern','delt_ant','delt_mid','delt_post'])

function setPose(pose, side) {
  model.applyPose(pose, side)
  model.skinAll()
}

/** Triangles near the ball, flattened as [ax,ay,az, e1x,e1y,e1z, e2x,e2y,e2z, isMuscle]. */
function nearbyTriangles(reach) {
  const out = []
  for (const part of visibleParts) {
    const p = part.pos, index = part.geo.index.array, muscle = cuffFootprints.has(part.m?.id) ? 2 : part.m ? 1 : 0
    for (let i = 0; i < index.length; i += 3) {
      const a = index[i] * 3, b = index[i + 1] * 3, c = index[i + 2] * 3
      const ax = p[a] - centre.x, ay = p[a + 1] - centre.y, az = p[a + 2] - centre.z
      if (ax * ax + ay * ay + az * az > reach * reach) continue
      out.push(ax, ay, az, p[b] - p[a], p[b + 1] - p[a + 1], p[b + 2] - p[a + 2],
        p[c] - p[a], p[c + 1] - p[a + 1], p[c + 2] - p[a + 2], muscle)
    }
  }
  return out
}

function piercedDirections(segment, radius) {
  model.seg[segment].getWorldPosition(centre)
  const toBone=model.seg[segment].matrixWorld.clone().invert(), hit=new Vector3()
  const side=segment.slice(-1), sign=side==='L'?1:-1
  const kneeBones=segment.startsWith('knee') && [
    ['hip',femurField],['knee',tibiaField],['knee',fibulaField],['patella',patellaField],
  ].map(([frame,field])=>{
    const name=frame+side, inverse=model.seg[name].matrixWorld.clone().invert()
    return world=>{
      hit.copy(world).applyMatrix4(inverse).add(model.piv[name])
      return field(sign*hit.x,hit.y,hit.z)<-.0008
    }
  })
  const world=new Vector3()
  const triangles = nearbyTriangles(0.3), pierced = []
  for (const [dx, dy, dz] of DIRECTIONS) {
    let below = false, above = false
    for (let i = 0; i < triangles.length && !above; i += 10) {
      const ax = triangles[i], ay = triangles[i + 1], az = triangles[i + 2]
      const e1x = triangles[i + 3], e1y = triangles[i + 4], e1z = triangles[i + 5]
      const e2x = triangles[i + 6], e2y = triangles[i + 7], e2z = triangles[i + 8]
      const px = dy * e2z - dz * e2y, py = dz * e2x - dx * e2z, pz = dx * e2y - dy * e2x
      const det = e1x * px + e1y * py + e1z * pz
      if (Math.abs(det) < 1e-14) continue
      const inv = 1 / det, u = -(ax * px + ay * py + az * pz) * inv
      if (u < 0 || u > 1) continue
      const qx = az * e1y - ay * e1z, qy = ax * e1z - az * e1x, qz = ay * e1x - ax * e1y
      const v = (dx * qx + dy * qy + dz * qz) * inv
      if (v < 0 || u + v > 1) continue
      const distance = (e2x * qx + e2y * qy + e2z * qz) * inv
      if (distance > radius) above = true
      else if (distance > 0 && triangles[i + 9]) {
        // The knee envelope contains open joint space. Count a muscle hit
        // only if it is actually inside one of the four moving bones.
        if(kneeBones){
          world.set(dx,dy,dz).multiplyScalar(distance).add(centre)
          if(!kneeBones.some(inside=>inside(world)))continue
        }
        // The cuff attaches inside the 33 mm soft-tissue envelope, directly
        // on the tubercles. Check its ray hit against the actual bone there.
        if(triangles[i+9]===2 && segment.startsWith('uarm')){
          hit.set(dx,dy,dz).multiplyScalar(distance).add(centre).applyMatrix4(toBone).add(model.piv[segment])
          if(armBoneField('humerus',segment.endsWith('L')?hit.x:-hit.x,hit.y,hit.z)>=-.0002)continue
        }
        below = true
      }
    }
    if (below && !above) pierced.push([dx, dy, dz].map((x) => x.toFixed(2)).join(','))
  }
  return pierced
}

function assertNoBonePokesThrough(label) {
  for (const part of model.parts) {
    for (let i = 0; i < part.pos.length; i++) {
      if (!Number.isFinite(part.pos[i])) assert.fail(`${label}: non-finite vertex in ${part.m ? part.m.id : part.d.t}`)
    }
  }
  for (const [name, radius] of JOINT_BALLS) {
    for (const side of SIDES) {
      const pierced = piercedDirections(name + side, radius)
      assert.equal(pierced.length, 0, `${label}: ${name}${side} joint ball pokes through a muscle towards ${pierced.join(' | ')}`)
    }
  }
}

test('reported bug: shoulder extension keeps the humeral head under the deltoid', () => {
  const action = ACTIONS.find((item) => item.id === 'sh_ext')
  for (const progress of [0.5, 0.75, 1]) {
    setPose(actionPose(action, progress), action.side)
    assertNoBonePokesThrough(`sh_ext ${progress * 100}%`)
  }
})

test('every action, whole range of motion: no joint ball pokes through a muscle', async (t) => {
  for (const action of ACTIONS) {
    await t.test(action.id, () => {
      for (let step = 0; step <= 20; step++) {
        setPose(actionPose(action, step / 20), action.side)
        assertNoBonePokesThrough(`${action.id} ${step * 5}%`)
      }
    })
  }
})

test('switching between actions: blended poses stay clean too', () => {
  for (let i = 0; i < ACTIONS.length; i++) {
    const previous = ACTIONS[(i + ACTIONS.length - 1) % ACTIONS.length], next = ACTIONS[i]
    const from = actionPose(previous, 1), to = actionPose(next, 0)
    for (const blend of [0.25, 0.5, 0.75]) {
      const pose = Object.fromEntries(POSE_KEYS.map((key) => [key, from[key] + (to[key] - from[key]) * blend]))
      setPose(pose, next.side || previous.side)
      assertNoBonePokesThrough(`${previous.id} -> ${next.id} ${blend * 100}%`)
    }
  }
})
