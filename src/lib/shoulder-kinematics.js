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
  // Extension does not masquerade as overhead elevation. Horizontal motion
  // contributes protraction/retraction without introducing a spurious upward arc.
  const raising = p.shFlex<0 ? Math.abs(p.shAbd||0) : elevation
  const e=clamp(raising,0,180), f=smooth(e/150)
  const plane=Math.atan2(Math.max(0,axis.z),Math.abs(axis.x)+1e-9)*180/Math.PI
  const flexion=smooth(plane/90)
  const upward=upwardAt(e)*(1-.06*flexion)
  const posteriorTilt=22*smooth(e/160)
  const internalDelta=5*flexion*Math.sin(Math.PI*e/180)+(16+2*flexion)*f-5*smooth((e-120)/60)
    +.12*(p.shHoriz||0)*smooth(e/60)
  const rotation=orientation(SHOULDER.internal+internalDelta,SHOULDER.upward+upward,SHOULDER.anteriorTilt-posteriorTilt)
    .multiply(inverseRest)
  // SC elevation, retraction and posterior axial rotation are separate DOFs.
  // Shrug raises the AC along the clavicle sphere, never by stretching the strut.
  const elevationSC=rad(11*f+16*clamp(p.shrug||0,-1,1))
  const retractionSC=rad((28-5*flexion)*f-.12*(p.shHoriz||0)*smooth(e/60))
  const swing=new Quaternion().setFromEuler(new Euler(0,retractionSC,elevationSC,'YZX'))
  const clavicleRotation=swing.clone().multiply(new Quaternion().setFromAxisAngle(clavicleAxis,rad(-31*smooth(e/120))))
  const ac=clavicleAxis.clone().multiplyScalar(span).applyQuaternion(swing).add(sc)
  const restAC=new Vector3(...CLAVICLE_AC)
  const translation=ac.clone().sub(restAC.clone().applyQuaternion(rotation))
  const point=p=>new Vector3(...p).applyQuaternion(rotation).add(translation).toArray()
  return {rotation,translation,clavicleRotation,point,elevation,plane,upward,posteriorTilt,internalDelta,ac:ac.toArray()}
}
