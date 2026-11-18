import test from 'node:test'
import assert from 'node:assert/strict'
import { Matrix4, Vector3 } from 'three'
import { createAnatomyModel, REST_POSE } from '../src/lib/anatomy-model.js'
import { PATELLA, PATELLAR_APEX, TUBEROSITY, tibiaField, fibulaField } from '../src/lib/knee.js'
import { femurField } from '../src/lib/pelvis.js'
import { createAtlasStore } from '../src/lib/atlas-store.js'

const model=createAnatomyModel()
const mesh=name=>model.body.getObjectByName(name)
const pose=(flexion,side)=>{
  model.applyPose({...REST_POSE,knee:flexion},side)
  model.body.updateMatrixWorld(true)
}
const point=(name,p,side)=>mesh(name+side).localToWorld(new Vector3(side==='L'?p[0]:-p[0],p[1],p[2]))

test('mirrored shanks have separate shafts, plateau compartments and a lower lateral malleolus',()=>{
  for(const name of ['tibia','fibula','patella','medial-meniscus','lateral-meniscus','talus']){
    const left=mesh(name+'L').geometry, right=mesh(name+'R').geometry
    const p=left.attributes.position,q=right.attributes.position,indices=left.index.array
    const edges=new Map()
    for(let i=0;i<indices.length;i+=3){
      for(let j=0;j<3;j++){
        const a=indices[i+j],b=indices[i+(j+1)%3],key=Math.min(a,b)*p.count+Math.max(a,b)
        edges.set(key,(edges.get(key)||0)+1)
      }
    }
    assert.ok([...edges.values()].every(count=>count===2),name+' open boundary')
    for(let i=0;i<p.count;i+=19){
      assert.equal(p.getX(i),-q.getX(i));assert.equal(p.getY(i),q.getY(i));assert.equal(p.getZ(i),q.getZ(i))
    }
  }
  const tibia=mesh('tibiaL').geometry.boundingBox,fibula=mesh('fibulaL').geometry.boundingBox
  assert.ok(fibula.min.y<tibia.min.y-.005 && fibula.max.y<tibia.max.y-.008)
  assert.ok(tibiaField(.091,.27,0)<0 && fibulaField(.129,.27,-.009)<0)
  assert.ok(tibiaField(.115,.27,-.005)>0 && fibulaField(.115,.27,-.005)>0)
  assert.ok(tibiaField(.091,.473,-.002)<0 && tibiaField(.076,.473,0)>0 && tibiaField(.113,.473,0)>0)
  assert.ok(femurField(.095,.494,-.018)>0 && femurField(.076,.494,-.018)<0 && femurField(.114,.494,-.018)<0)
})

test('patellar tracking preserves ligament length and knee surfaces clear the femur through flexion',()=>{
  pose(0)
  const length=point('patella',PATELLAR_APEX,'L').distanceTo(point('tibia',TUBEROSITY,'L'))
  const rest=point('patella',PATELLA,'L'),support=point('patella',PATELLA,'R')
  const v=new Vector3()
  for(let angle=0;angle<=130;angle+=5){
    pose(angle,'L')
    assert.ok(Math.abs(point('patella',PATELLAR_APEX,'L').distanceTo(point('tibia',TUBEROSITY,'L'))-length)<1e-6)
    assert.ok(point('patella',PATELLA,'R').distanceTo(support)<1e-8)
    const femurInverse=mesh('femurL').matrixWorld.clone().invert()
    for(const name of ['patella','tibia','fibula','medial-meniscus','lateral-meniscus']){
      const obj=mesh(name+'L'),p=obj.geometry.attributes.position
      const relative=new Matrix4().multiplyMatrices(femurInverse,obj.matrixWorld)
      for(let i=0;i<p.count;i+=13){
        if(p.getY(i)<.415)continue
        v.fromBufferAttribute(p,i).applyMatrix4(relative)
        assert.ok(femurField(v.x,v.y,v.z)>-.0006,`${name} penetrates femur at ${angle}°`)
      }
    }
  }
  const flexed=point('patella',PATELLA,'L')
  assert.ok(flexed.y<rest.y-.04 && flexed.z<rest.z-.025)
})

test('knee close-up opens the skeleton and stays active during squat playback',()=>{
  const store=createAtlasStore()
  store.focusKnee();store.selectAction('squat');store.lookFrom(90)
  assert.equal(store.getSnapshot().skeleton,true)
  assert.equal(store.getSnapshot().view.focus,'knee')
  store.focusKnee();assert.equal(store.getSnapshot().view.focus,null)
})

test('the moving talus fits between the malleoli through dorsiflexion and plantarflexion',()=>{
  const talus=mesh('talusL'),positions=talus.geometry.attributes.position,v=new Vector3()
  for(let angle=-30;angle<=45;angle+=5){
    model.applyPose({...REST_POSE,ankle:angle},'L');model.body.updateMatrixWorld(true)
    const relative=mesh('tibiaL').matrixWorld.clone().invert().multiply(talus.matrixWorld)
    for(let i=0;i<positions.count;i+=17){
      v.fromBufferAttribute(positions,i).applyMatrix4(relative)
      assert.ok(tibiaField(v.x,v.y,v.z)>=0 && fibulaField(v.x,v.y,v.z)>=0,`ankle at ${angle}°`)
    }
  }
})
