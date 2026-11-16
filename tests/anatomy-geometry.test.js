import test from 'node:test'
import assert from 'node:assert/strict'
import { Raycaster, Vector3 } from 'three'
import { ACTIONS } from '../src/data/anatomy.js'
import { createAnatomyModel, sampleActionPose } from '../src/lib/anatomy-model.js'
import { boneDistance, BONE_CLEARANCE } from '../src/lib/bone-clearance.js'

const point = new Vector3()
const directions = Array.from({length:96},(_,i)=>{
  const y=1-2*(i+.5)/96,angle=(i+.5)*Math.PI*(3-Math.sqrt(5))
  return new Vector3(Math.sqrt(1-y*y)*Math.cos(angle),y,Math.sqrt(1-y*y)*Math.sin(angle))
})

function insideBounds(point, volume) {
  const b=volume.bounds
  return point.x>=b[0]&&point.y>=b[1]&&point.z>=b[2]&&point.x<=b[3]&&point.y<=b[4]&&point.z<=b[5]
}

function checkMuscles(model, label, triangles) {
  for(const part of model.parts){
    if(!part.muscleId)continue
    const positions=part.pos,volumes=part.boneVolumes
    for(let i=0;i<positions.length;i+=3){
      point.fromArray(positions,i)
      assert.ok(Number.isFinite(point.x+point.y+point.z),`${label}: ${part.muscleId} nonfinite vertex`)
      for(const volume of volumes){
        if(!insideBounds(point,volume))continue
        const distance=boneDistance(point,volume)
        assert.ok(distance>=BONE_CLEARANCE-1e-6,`${label}: ${part.muscleId} vertex penetrates ${volume.segment}: ${distance}`)
      }
    }
    // Closed joint covers are the exposed boundary of the enclosed bone head.
    // Attachment sheets/tube undersides can have buried internal interfaces.
    if(!triangles||part.d.t!=='joint-cover')continue
    const indices=part.geo.index.array
    for(let i=0;i<indices.length;i+=3){
      const a=indices[i]*3,b=indices[i+1]*3,c=indices[i+2]*3
      point.set((positions[a]+positions[b]+positions[c])/3,(positions[a+1]+positions[b+1]+positions[c+1])/3,(positions[a+2]+positions[b+2]+positions[c+2])/3)
      for(const volume of volumes){
        if(!insideBounds(point,volume))continue
        const distance=boneDistance(point,volume)
        assert.ok(distance>=-0.0001,`${label}: ${part.muscleId} triangle cuts ${volume.segment}: ${distance}`)
      }
    }
  }
}

function checkShoulderCoverage(model,label) {
  const ray=new Raycaster(),center=new Vector3()
  for(const side of ['L','R']){
    center.setFromMatrixPosition(model.segments[`uarm${side}`].matrixWorld)
    const bones=model.boneVolumes.filter(volume=>volume.segment===`uarm${side}`&&volume.shape.type==='sphere')
    const muscles=model.parts.filter(part=>part.d.t==='joint-cover'&&part.s===(side==='L'?1:-1)).map(part=>part.mesh)
    for(const direction of directions){
      ray.set(center,direction);ray.near=0;ray.far=.4
      const bone=ray.intersectObject(bones[0].mesh,false)[0]
      assert.ok(bone,`${label}: cannot locate ${side} shoulder head`)
      const covered=ray.intersectObjects(muscles,false).some(hit=>hit.distance>bone.distance+.001)
      assert.ok(covered,`${label}: exposed ${side} shoulder at ${direction.toArray()}`)
    }
  }
}

test('reported shoulder extension at 50 degrees keeps both humeral heads covered',()=>{
  const model=createAnatomyModel()
  try{
    const action=ACTIONS.find(action=>action.id==='sh_ext')
    model.setPose(sampleActionPose(action,1),action.side)
    checkMuscles(model,'sh_ext 100%',true)
    checkShoulderCoverage(model,'sh_ext 100%')
  }finally{model.dispose()}
})

test('all 24 actions: full range, both shoulders, all muscle vertices, and outer joint triangles',async(t)=>{
  const model=createAnatomyModel()
  try{
    for(const action of ACTIONS){
      await t.test(action.id,()=>{
        for(let step=0;step<=20;step++){
          const progress=step/20,label=`${action.id} ${step*5}%`
          model.setPose(sampleActionPose(action,progress),action.side)
          checkMuscles(model,label,step%5===0)
          checkShoulderCoverage(model,label)
        }
      })
    }
  }finally{model.dispose()}
})

test('switching between actions also preserves clearance during blended poses',()=>{
  const model=createAnatomyModel()
  try{
    for(let i=0;i<ACTIONS.length;i++){
      const previous=ACTIONS[(i+ACTIONS.length-1)%ACTIONS.length],next=ACTIONS[i]
      const from=sampleActionPose(previous,1),to=sampleActionPose(next,0)
      for(const progress of [0,.25,.5,.75,1]){
        const pose=Object.fromEntries(Object.keys(from).map(key=>[key,from[key]+(to[key]-from[key])*progress]))
        model.setPose(pose,next.side||previous.side)
        checkMuscles(model,`${previous.id} -> ${next.id} ${progress}`,false)
      }
    }
  }finally{model.dispose()}
})
