import test from 'node:test'
import assert from 'node:assert/strict'
import { Vector3 } from 'three'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTION_BY_ID } from '../src/data/anatomy.js'

const model=createAnatomyModel()
const mesh=name=>model.body.getObjectByName(name)
function pose(p,side){
  model.applyPose(p,side)
  model.body.updateMatrixWorld(true)
}

test('the distal rays have adult proportions and the correct digit counts on both sides',()=>{
  for(const side of ['L','R']){
    for(const [segment,digit,base] of [['wrist','finger','metacarpal'],['ankle','toe','metatarsal']]){
      for(let i=1;i<=5;i++){
        assert.equal(mesh(base+'-'+i+side).parent,model.seg[segment+side])
        const parent=digit==='toe'?model.seg['toe'+i+side]:model.seg[segment+side]
        for(const part of ['proximal','distal'])assert.equal(mesh(digit+'-'+i+'-'+part+side).parent,parent)
        assert.equal(Boolean(mesh(digit+'-'+i+'-middle'+side)),i!==1)
      }
    }
  }
  const hand=mesh('hand-surfaceL').geometry.boundingBox,foot=mesh('foot-surfaceL').geometry.boundingBox
  const h=hand.getSize(new Vector3()),f=foot.getSize(new Vector3())
  assert.ok(h.y>.18 && h.y<.215 && h.z<.055)
  assert.ok(f.z>.24 && f.z<.285 && f.x/f.z>.35 && f.x/f.z<.42)
  for(const [name,reverse] of [['thumb',false],['hallux',true]]){
    const digit=name==='thumb'?'finger':'toe'
    const x=i=>{
      const g=mesh(digit+'-'+i+'-distalL').geometry
      g.computeBoundingBox()
      return g.boundingBox.getCenter(new Vector3()).x
    }
    assert.equal(x(1)<x(5),reverse)
  }
})

test('soft surfaces and the underlying bones switch with the atlas layers',()=>{
  for(const [deep,skeleton] of [[false,false],[true,false],[false,true],[false,false]]){
    model.setDepthMode(deep,skeleton)
    for(const side of ['L','R']){
      for(const name of ['foot-surface','hand-surface'])assert.equal(mesh(name+side).visible,!deep&&!skeleton)
      for(const name of ['calcaneus','metacarpal-3','toe-1-distal'])assert.equal(mesh(name+side).visible,deep||skeleton)
    }
  }
})

test('heel raises lift the heel while the hallux stays planted and its sole clears the floor',()=>{
  pose(REST_POSE)
  const foot=mesh('foot-surfaceL'),p=foot.geometry.attributes.position,v=new Vector3()
  const toe=mesh('toe-1-distalL'),tip=toe.localToWorld(new Vector3(.053,.008,.180))
  for(let step=0;step<=10;step++){
    pose(actionPose(ACTION_BY_ID.an_pf,step/10))
    assert.ok(toe.localToWorld(new Vector3(.053,.008,.180)).distanceTo(tip)<1e-7)
    let lowest=1,heel=1
    for(let i=0;i<p.count;i++){
      foot.getVertexPosition(i,v).applyMatrix4(foot.matrixWorld)
      lowest=Math.min(lowest,v.y)
      if(p.getZ(i)<-.05)heel=Math.min(heel,v.y)
    }
    assert.ok(lowest>=-.0005 && lowest<.002,'foot support plane')
    if(step===10)assert.ok(heel>.09)
  }
  pose(actionPose(ACTION_BY_ID.an_df,0),'L')
  assert.equal(Math.abs(model.seg.toe1L.rotation.x),0)
  assert.equal(Math.abs(foot.morphTargetInfluences[0]),0)
})
