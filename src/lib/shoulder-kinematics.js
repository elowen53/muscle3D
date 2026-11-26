import { Euler, Quaternion, Vector3 } from 'three'
import { CLAVICLE_AC, CLAVICLE_SC } from './clavicle.js'
import { SHOULDER, SCAPULA_REST, scapulaOrientation } from './scapula-frame.js'
import { scapulothoracicGaps } from './scapulothoracic.js'

export { SHOULDER, SCAPULA_REST } from './scapula-frame.js'

const rad = x => x * Math.PI / 180
const clamp = (x, a = 0, b = 1) => Math.max(a, Math.min(b, x))
const smooth = x => { x = clamp(x); return x*x*(3-2*x) }
const inverseRest = SCAPULA_REST.clone().invert()
const sc = new Vector3(...CLAVICLE_SC)
const restAC = new Vector3(...CLAVICLE_AC)
const clavicleAxis = restAC.clone().sub(sc)
const span = clavicleAxis.length()
clavicleAxis.normalize()
const restArmAxis = new Vector3(0, -1, 0)
const fallbackSwingAxis = new Vector3(0, 0, 1)
const _armAxis = new Vector3()

/** Twist-free Donders swing of the humeral shaft axis (0,-1,0) under rotation q,
 * free of the 180-degree (0, q.y, 0, q.w) projection singularity. */
export function armSwing(q, out) {
  _armAxis.copy(restArmAxis).applyQuaternion(q)
  if (_armAxis.y > .999999) return out.setFromAxisAngle(fallbackSwingAxis, Math.PI)
  return out.setFromUnitVectors(restArmAxis, _armAxis.normalize())
}

// C1 monotone interpolation. These are an atlas calibration of the published
// trend, NOT digitized subject data or a universal 2:1 rule. See the anatomy note.
const stations = [[0,0],[30,5],[60,15],[90,26],[120,38],[150,50],[180,60]]
function upwardAt(elevation) {
  const i = Math.min(5, Math.floor(elevation/30)), a=stations[i], b=stations[i+1]
  const t=(elevation-a[0])/30
  const slope=j=>j===0?0:j===6?1/3:(stations[j+1][1]-stations[j-1][1])/60
  return (2*t**3-3*t*t+1)*a[1]+(t**3-2*t*t+t)*30*slope(i)
    +(-2*t**3+3*t*t)*b[1]+(t**3-t*t)*30*slope(i+1)
}

function bladeRotation(upward, posteriorTilt, internalDelta) {
  return scapulaOrientation(SHOULDER.internal + internalDelta,
    SHOULDER.upward + upward, SHOULDER.anteriorTilt - posteriorTilt).multiply(inverseRest)
}

// Neutral coronal abduction: elevation, upward rotation, posterior tilt and
// internal rotation. The terminal poses are fitted against the atlas bones
// and the existing cuff path, with the 150-degree pose as the entry point.
const terminalAbduction = [
  [150, 41.75, 21.753, 1.15625],
  [160, 43, 24, 6],
  [165, 45.5, 24.5, 11],
  [170, 49, 26, 16],
  [175, 51.5, 26, 21],
  [180, 55, 26, 24],
]

function terminalAbductionAngles(elevation) {
  const last = terminalAbduction.length - 1
  let i = 0
  while (i < last - 1 && elevation > terminalAbduction[i + 1][0]) i++
  const a = terminalAbduction[i], b = terminalAbduction[i + 1]
  const span = b[0] - a[0], t = clamp((elevation - a[0]) / span)
  return [1, 2, 3].map(column => {
    const secant = j => {
      const from = terminalAbduction[j], to = terminalAbduction[j + 1]
      return (to[column] - from[column]) / (to[0] - from[0])
    }
    const slope = j => {
      if (j === 0 || j === last) return secant(Math.min(j, last - 1))
      const left = secant(j - 1), right = secant(j)
      return left * right > 0 ? 2 * left * right / (left + right) : 0
    }
    return a[column] + (b[column] - a[column]) * smooth(t)
      + span * t * (1 - t) * ((1 - t) * slope(i) - t * slope(i + 1))
  })
}

// A bounded high-elevation fit preserves upward rotation while allowing the
// inferior blade to follow the rib envelope. Gaps are atlas calibration values.
const inwardRotationRatio = .625
const inferiorOffset = .0235
const medialOffset = .015

function slidingCorrection(elevation, planeWeight, ac, upward, posteriorTilt, internalDelta) {
  // Round off the transition to the high-elevation correction over 8 degrees.
  const start = clamp((elevation - 116) / 8)
  const planned = .275 * (4 * start * start + Math.max(0, elevation - 124))
  // Leave enough scapular rotation for the humerus to clear the acromion
  // and the glenoid rim through the last degrees of overhead reach.
  const capped = planned <= 8.25 ? planned : 8.25 - Math.expm1(8.25 - planned)
  const limit = capped * (1 - .85 * smooth((elevation - 150) / 27))
  if (!limit) return 0

  const [lower, medial] = scapulothoracicGaps(bladeRotation(upward, posteriorTilt, internalDelta), ac)
  const [lowerAtLimit, medialAtLimit] = scapulothoracicGaps(
    bladeRotation(upward - limit, posteriorTilt, internalDelta + limit * inwardRotationRatio), ac)
  // Fit the two costal points along the calibrated combination of rotations.
  // Forward elevation follows a slightly more anterior part of the chest wall.
  const lowerTarget = inferiorOffset + .006 * planeWeight
  const lowerGain = lower - lowerAtLimit
  const medialGain = medialAtLimit - medial
  let fraction = lowerGain > 0 ? clamp((lower - lowerTarget) / lowerGain) : 0
  if (medialGain > 0) fraction = Math.max(fraction, clamp((medialOffset - medial) / medialGain))
  // A small tolerance keeps the limit continuous when the rotation barely
  // changes the medial gap and the uncorrected pose is already below target.
  if (medialGain < 0) fraction = Math.min(fraction, clamp(Math.max(.001, medial - medialOffset) / -medialGain))
  return limit * fraction
}

/** One rigid scapula, a fixed-length clavicle and an exactly closed AC linkage.
 * Angles are deltas from the atlas rest geometry. Input angles are humerothoracic.
 * The glenohumeral orientation is solved by the caller as inverse(scapula)*arm.
 */
export function shoulderKinematics(p) {
  const humerus = new Quaternion().setFromEuler(new Euler(-rad(p.shFlex||0),-rad(p.shHoriz||0),rad(p.shAbd||0),'YZX'))
  const axis = new Vector3(0,-1,0).applyQuaternion(humerus)
  const elevation = Math.acos(clamp(-axis.y,-1,1))*180/Math.PI
  // Posterior reach has its own small upward rotation and biphasic tilt.
  const raising = p.shFlex<0 ? Math.abs(p.shAbd||0) : elevation
  const e=clamp(raising,0,180)
  const elevationFraction=smooth(e/150)
  const plane=Math.atan2(Math.max(0,axis.z),Math.max(0,axis.x))*180/Math.PI
  const flexion=smooth(plane/90)
  // A forward reach has more protraction than a lateral raise. The elevation
  // plane loses its meaning with the arm vertical, so its effect fades there.
  const planeWeight=flexion*Math.sin(rad(e))
  const horizontal=p.shHoriz||0
  const overreach=(Math.min(0,horizontal)+Math.max(0,horizontal-90))*smooth(e/60)
  const extension=clamp(-(p.shFlex||0),0,50)
  const reachBack=smooth(extension/50)
  const shrug=clamp(p.shrug||0,-1,1)
  // The elevation rhythm already includes overhead girdle motion. Couple
  // isolated shrug and arm-at-side axial rotation most strongly at low angles.
  const lowArm=1-smooth(e/90)
  const shrugExcursion=shrug*(.25+.75*lowArm)
  const axial=clamp(p.shRot||0,-70,90)*lowArm
  let upward=upwardAt(e)*(1-.06*planeWeight) + 6*reachBack + 12*shrugExcursion
  const extensionTilt=3*smooth(extension/30) - 5*smooth((extension-30)/20)
  let posteriorTilt=22*smooth(e/160) + extensionTilt - 2*shrugExcursion
  let internalDelta=-4*elevationFraction + 16*planeWeight + .18*overreach
    - 5*reachBack - .08*axial - 4*shrugExcursion
  // SC elevation, retraction and posterior axial rotation are separate DOFs.
  // Shrug raises the AC along the clavicle sphere, never by stretching the strut.
  const elevationSC=rad(10*elevationFraction + 16*shrugExcursion + 2*reachBack)
  const retractionSC=rad(21*smooth(e/130) - 13*planeWeight - .16*overreach
    + 4*reachBack + .06*axial + 5*shrugExcursion)
  const posteriorRoll=rad(31*smooth(e/120) + 5*shrugExcursion)
  const swing=new Quaternion().setFromEuler(new Euler(0,retractionSC,elevationSC,'YZX'))
  const ac=clavicleAxis.clone().multiplyScalar(span).applyQuaternion(swing).add(sc)
  // Pure twist-free swing from rest clavicleAxis to the displaced AC direction avoids
  // leaking sagittal elevationSC into parasitic axial roll along the retracted shaft.
  const pureClavicleSwing=new Quaternion().setFromUnitVectors(clavicleAxis,ac.clone().sub(sc).normalize())
  const clavicleRotation=pureClavicleSwing.multiply(new Quaternion().setFromAxisAngle(clavicleAxis,-posteriorRoll))
  const correction=slidingCorrection(e, planeWeight, ac, upward, posteriorTilt, internalDelta)
  upward-=correction
  internalDelta+=correction*inwardRotationRatio
  if(p.shAbd>150){
    // Fade continuously into the general solution as flexion, axial rotation
    // or shrug moves the pose away from the calibrated neutral abduction.
    const offPlane=Math.hypot((p.shFlex||0)/8,horizontal/8,(p.shRot||0)/12,shrug)
    const blend=smooth(p.shAbd-150)*(1-smooth(offPlane))
    if(blend>0){
      const [targetUpward,targetTilt,targetInternal]=terminalAbductionAngles(e)
      upward+=(targetUpward-upward)*blend
      posteriorTilt+=(targetTilt-posteriorTilt)*blend
      internalDelta+=(targetInternal-internalDelta)*blend
    }
  }
  const rotation=bladeRotation(upward,posteriorTilt,internalDelta)
  const translation=ac.clone().sub(restAC.clone().applyQuaternion(rotation))
  const point=p=>new Vector3(...p).applyQuaternion(rotation).add(translation).toArray()
  return {rotation,translation,clavicleRotation,point,elevation,plane,upward,posteriorTilt,internalDelta,ac:ac.toArray()}
}
