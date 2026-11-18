import { Euler, Quaternion, Vector3 } from 'three'
import { CLAVICLE_AC, CLAVICLE_SC } from './clavicle.js'

const rad = x => x * Math.PI / 180
const clamp = (x, a = 0, b = 1) => Math.max(a, Math.min(b, x))
const smooth = x => { x = clamp(x); return x*x*(3-2*x) }
export const SHOULDER = Object.freeze({
  head: Object.freeze([.200, 1.430, 0]), headRadius: .023,
  bladeOrigin: Object.freeze([.160, 1.440, -.030]),
  // Representative resting orientation, not a patient-specific measurement.
  internal: 35, upward: 5, anteriorTilt: 13,
})
const orientation = (internal, upward, anterior) => new Quaternion()
  .setFromEuler(new Euler(rad(anterior), -rad(internal), rad(upward), 'YZX'))
export const SCAPULA_REST = orientation(SHOULDER.internal, SHOULDER.upward, SHOULDER.anteriorTilt)
const inverseRest = SCAPULA_REST.clone().invert()
const sc = new Vector3(...CLAVICLE_SC)
const clavicleAxis = new Vector3(...CLAVICLE_AC).sub(sc)
const span = clavicleAxis.length()
clavicleAxis.normalize()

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
  const upward=upwardAt(e)*(1-.06*planeWeight) + 6*reachBack + 12*shrugExcursion
  const extensionTilt=3*smooth(extension/30) - 5*smooth((extension-30)/20)
  const posteriorTilt=22*smooth(e/160) + extensionTilt - 2*shrugExcursion
  const internalDelta=-4*elevationFraction + 16*planeWeight + .18*overreach
    - 5*reachBack - .08*axial - 4*shrugExcursion
  const rotation=orientation(SHOULDER.internal+internalDelta,SHOULDER.upward+upward,SHOULDER.anteriorTilt-posteriorTilt)
    .multiply(inverseRest)
  // SC elevation, retraction and posterior axial rotation are separate DOFs.
  // Shrug raises the AC along the clavicle sphere, never by stretching the strut.
  const elevationSC=rad(10*elevationFraction + 16*shrugExcursion + 2*reachBack)
  const retractionSC=rad(21*smooth(e/130) - 13*planeWeight - .16*overreach
    + 4*reachBack + .06*axial + 5*shrugExcursion)
  const posteriorRoll=rad(31*smooth(e/120) + 5*shrugExcursion)
  const swing=new Quaternion().setFromEuler(new Euler(0,retractionSC,elevationSC,'YZX'))
  const clavicleRotation=swing.clone().multiply(new Quaternion().setFromAxisAngle(clavicleAxis,-posteriorRoll))
  const ac=clavicleAxis.clone().multiplyScalar(span).applyQuaternion(swing).add(sc)
  const restAC=new Vector3(...CLAVICLE_AC)
  const translation=ac.clone().sub(restAC.clone().applyQuaternion(rotation))
  const point=p=>new Vector3(...p).applyQuaternion(rotation).add(translation).toArray()
  return {rotation,translation,clavicleRotation,point,elevation,plane,upward,posteriorTilt,internalDelta,ac:ac.toArray()}
}
