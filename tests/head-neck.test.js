import test from 'node:test'
import assert from 'node:assert/strict'
import { Mesh, Raycaster, Vector3 } from 'three'
import { createAnatomyModel, REST_POSE } from '../src/lib/anatomy-model.js'

const model=createAnatomyModel()
const mesh=name=>model.body.getObjectByName(name)
const head=mesh('head-surface'), skull=mesh('cranium')

function firstHeight(x) {
  const ray=new Raycaster(new Vector3(x,1.60,-.035),new Vector3(0,1,0))
  return ray.intersectObject(new Mesh(skull.geometry,skull.material))[0]?.point.y
}

test('head proportions, paired occipital condyles and open foramen match the cervical column',()=>{
  const {x:width,y:height,z:depth}=head.geometry.boundingBox.getSize(new Vector3())
  assert.ok(height>.21 && height<.24 && width/height>.67 && width/height<.84)
  assert.ok(depth>width && depth<height)
  const atlasTop=mesh('C1').geometry.boundingBox.max.y
  for(const side of [-1,1])assert.ok(Math.abs(firstHeight(side*.014)-atlasTop)<.003)
  assert.ok(firstHeight(0)>1.77)
  assert.ok(mesh('mandible').geometry.boundingBox.min.y<atlasTop)
})

test('the skull stays registered to C1 in trunk flexion and during a shrug',()=>{
  const contact=new Vector3(.014,1.624,-.035)
  for(const params of [{},{trunk:38},{shrug:1},{trunk:-18,shAbd:145}]){
    model.applyPose({...REST_POSE,...params})
    model.skinAll({visibleOnly:true})
    model.body.updateMatrixWorld(true)
    const a=skull.localToWorld(contact.clone()), b=mesh('C1').localToWorld(contact.clone())
    assert.ok(a.distanceTo(b)<.00001)
  }
})

test('skeleton view exposes the cranium and mandible and restores the face on exit',()=>{
  for(const skeleton of [false,true,false]){
    model.setDepthMode(false,skeleton)
    assert.equal(head.visible,!skeleton)
    assert.equal(skull.visible,skeleton)
    assert.equal(mesh('mandible').visible,skeleton)
  }
})
