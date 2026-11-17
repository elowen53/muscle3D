import test from 'node:test'
import assert from 'node:assert/strict'
import { Vector3 } from 'three'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTIONS } from '../src/data/anatomy.js'

const model=createAnatomyModel()
const parts=model.parts.filter(p=>p.m?.id==='brachiorad')
model.parts.splice(0,model.parts.length,...parts)
const pose=p=>{model.applyPose(p);model.skinAll()}
function centre(p,ring) {
  const v=new Vector3()
  for(let i=0;i<24;i++)v.add(new Vector3().fromArray(p.pos,(ring*25+i)*3))
  return v.multiplyScalar(1/24)
}
function verify(label) {
  for(const p of parts) {
    assert.ok(p.pos.every(Number.isFinite),`${label}: invalid position`)
    const n=p.geo.attributes.normal,rings=p.n/25
    assert.ok(n.array.every(Number.isFinite),`${label}: invalid normal`)
    for(let u=1;u<rings-2;u++)for(let v=2;v<22;v++)for(const delta of [1,25]) {
      const a=u*25+v,b=a+delta
      const dot=n.getX(a)*n.getX(b)+n.getY(a)*n.getY(b)+n.getZ(a)*n.getZ(b)
      assert.ok(dot>0,`${label}: folded surface, side ${p.s}, ring ${u}, angle ${v}`)
    }
    const side=p.s>0?'L':'R'
    for(const [point,bone,ring] of [[p.d.P[0],'uarm',0],[p.d.P.at(-1),'elbow',rings-1]]) {
      const target=new Vector3(point[0]*p.s,point[1],point[2]).sub(model.piv[bone+side]).applyMatrix4(model.seg[bone+side].matrixWorld)
      assert.ok(centre(p,ring).distanceTo(target)<.002,`${label}: detached ${bone} end`)
    }
  }
}

test('brachioradialis does not fold throughout elbow flexion and extension',()=>{
  for(let elbow=0;elbow<=145;elbow+=5) {
    pose({...REST_POSE,elbow});verify(`elbow ${elbow}`)
  }
})

test('brachioradialis remains smooth and attached in shoulder and combined arm actions',()=>{
  for(const action of ACTIONS.filter(a=>a.g==='肩关节'||['el_flex','el_ext','ohp'].includes(a.id)))for(let i=0;i<=20;i++) {
    pose(actionPose(action,i/20));verify(`${action.id}/${i}`)
  }
})
