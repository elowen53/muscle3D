import test from 'node:test'
import assert from 'node:assert/strict'
import { Vector3, Matrix4, Raycaster } from 'three'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { PELVIS, FEMUR_LANDMARKS, PELVIC_LANDMARKS, ACETABULAR_AXIS, pelvisField, hipRotation } from '../src/lib/pelvis.js'
import { sacrumField } from '../src/lib/axial-skeleton.js'
import { ACTIONS, ACTION_BY_ID } from '../src/data/anatomy.js'
import { createAtlasStore } from '../src/lib/atlas-store.js'

const model=createAnatomyModel(),bone=name=>model.body.getObjectByName(name)
const pose=(p,side)=>{model.applyPose(p,side);model.skinAll();model.body.updateMatrixWorld(true)}
const at=(point,segment)=>new Vector3(...point).sub(model.piv[segment]).applyMatrix4(model.seg[segment].matrixWorld)
pose(REST_POSE)

test('adult pelvic dimensions, head/neck proportions and acetabular directions are explicit',()=>{
  const box=bone('os-coxaeL').geometry.boundingBox,extent=box.getSize(new Vector3())
  assert.ok(2*box.max.x>.29&&2*box.max.x<.33,'bi-iliac width 290–330 mm in this adult model')
  assert.ok(extent.y>.23&&extent.y<.26,'pelvic height 230–260 mm')
  assert.equal(PELVIS.headRadius*2,.048)
  assert.ok(Math.abs(PELVIS.socketRadius-PELVIS.headRadius-.003)<1e-12)
  const neck=new Vector3(...PELVIS.hip).sub(new Vector3(...FEMUR_LANDMARKS.neckBase)),shaft=new Vector3(.095,.5,0).sub(new Vector3(...FEMUR_LANDMARKS.neckBase))
  const angle=neck.angleTo(shaft)*180/Math.PI
  assert.ok(angle>120&&angle<140,`neck-shaft angle ${angle}`)
  assert.ok(Math.abs(Math.atan2(neck.z,-neck.x)*180/Math.PI-15)<1)
  assert.ok(ACETABULAR_AXIS[0]>0&&ACETABULAR_AXIS[1]<0&&ACETABULAR_AXIS[2]>0,'socket opens laterally, inferiorly and anteriorly')
  const geo=bone('os-coxaeL').geometry,index=geo.index.array,pos=geo.attributes.position
  const side=bone('os-coxaeR').geometry.attributes.position
  for(let i=0;i<pos.count;i+=37){assert.equal(pos.getX(i),-side.getX(i));assert.equal(pos.getY(i),side.getY(i));assert.equal(pos.getZ(i),side.getZ(i))}
  assert.ok(index.length>0)
})

test('each pelvic bone and cartilage is one closed connected surface, with outward orientation',()=>{
  for(const name of ['os-coxaeL','os-coxaeR','femurL','femurR','sacroiliac-cartilageL','sacroiliac-cartilageR','pubic-symphysis']) {
    const geo=bone(name).geometry,p=geo.attributes.position,n=p.count,idx=geo.index.array,edges=new Map(),parent=Int32Array.from({length:n},(_,i)=>i)
    const find=i=>{while(parent[i]!==i){parent[i]=parent[parent[i]];i=parent[i]}return i}
    let volume=0
    assert.ok(p.array.every(Number.isFinite));assert.ok(geo.attributes.normal.array.every(Number.isFinite))
    for(let i=0;i<idx.length;i+=3) {
      const [a,b,c]=[idx[i],idx[i+1],idx[i+2]];parent[find(b)]=find(a);parent[find(c)]=find(a)
      for(const [x,y] of [[a,b],[b,c],[c,a]]){const key=Math.min(x,y)*n+Math.max(x,y);edges.set(key,(edges.get(key)||0)+1)}
      const av=new Vector3().fromBufferAttribute(p,a),bv=new Vector3().fromBufferAttribute(p,b),cv=new Vector3().fromBufferAttribute(p,c)
      volume+=av.dot(bv.cross(cv))/6
    }
    assert.equal(new Set(Array.from({length:n},(_,i)=>find(i))).size,1,`${name}: detached fragments`)
    assert.ok([...edges.values()].every(count=>count===2),`${name}: open boundary`)
    assert.ok(volume>0,`${name}: inverted surface`)
  }
})

test('obturator foramina are open, sockets are concave and SI cartilage follows sacral surfaces',()=>{
  pose(REST_POSE)
  for(const s of [-1,1]) {
    const direction=new Vector3(s*.65,0,.76).normalize(),centre=new Vector3(s*.045,.889,.012)
    const ray=new Raycaster(centre.clone().addScaledVector(direction,-.15),direction,0,.3)
    assert.equal(ray.intersectObject(bone(`os-coxae${s>0?'L':'R'}`)).length,0,'obturator foramen must not be a painted depression')
  }
  assert.ok(pelvisField(...PELVIS.hip)>.020,'hip centre is in the socket void')
  const floor=new Vector3(...PELVIS.hip).addScaledVector(new Vector3(...ACETABULAR_AXIS),-.030)
  assert.ok(pelvisField(floor.x,floor.y,floor.z)<0,'medial acetabular floor is bone')
  const si=bone('sacroiliac-cartilageL').geometry.attributes.position,layer=si.count/2
  for(let i=0;i<layer;i++) {
    assert.ok(Math.abs(sacrumField(si.getX(i),si.getY(i),si.getZ(i)))<1e-5,'sacral contact')
    assert.ok(Math.abs(si.getX(i+layer)-si.getX(i)-.002)<1e-7,'2 mm SI interval')
    assert.ok(Math.abs(pelvisField(si.getX(i+layer),si.getY(i+layer),si.getZ(i+layer)))<.001,'iliac contact')
  }
  const pubic=bone('pubic-symphysis').geometry.boundingBox
  assert.ok(Math.abs(pubic.max.x-pubic.min.x-PELVIS.symphysisGap)<1e-5)
})

test('all actions keep the pelvic ring rigid and femoral heads centred without sampled bone penetration',()=>{
  const ringNames=['os-coxaeL','os-coxaeR','pubic-symphysis','sacroiliac-cartilageL','sacroiliac-cartilageR','sacrum','coccyx']
  const inverse=new Matrix4(),relative=new Matrix4(),point=new Vector3()
  for(const action of ACTIONS)for(let step=0;step<=20;step++) {
    const p=actionPose(action,step/20);pose(p,action.side);inverse.copy(model.seg.root.matrixWorld).invert()
    for(const name of ringNames) {
      const object=bone(name),position=object.geometry.attributes.position
      for(const i of [0,Math.floor(position.count/2),position.count-1]) {
        const local=new Vector3().fromBufferAttribute(position,i),world=local.clone().applyMatrix4(object.matrixWorld)
        assert.ok(world.distanceTo(at(local.toArray(),'root'))<3e-7,`${action.id}: ${name} leaves pelvic ring`)
      }
    }
    for(const s of [-1,1]) {
      const segment=`hip${s>0?'L':'R'}`,hip=[s*PELVIS.hip[0],PELVIS.hip[1],PELVIS.hip[2]]
      assert.ok(at(hip,segment).distanceTo(at(hip,'root'))<1e-8,`${action.id}: hip dislocation`)
      const femur=bone(`femur${s>0?'L':'R'}`),pos=femur.geometry.attributes.position
      relative.multiplyMatrices(inverse,femur.matrixWorld)
      // Existing motions are mirror-symmetric except their active side.
      for(let i=0;i<pos.count;i+=43) {
        if(pos.getY(i)<.84)continue
        point.fromBufferAttribute(pos,i).applyMatrix4(relative).add(model.piv.root)
        const clearance=pelvisField(s*point.x,point.y,point.z)
        assert.ok(clearance>=-.0006,`${action.id} ${step}/20: femur penetrates pelvis ${(-clearance*1000).toFixed(2)} mm`)
      }
    }
  }
})

test('pelvic tilts and closed-chain lifts preserve foot contact, and unilateral motion preserves the support leg',()=>{
  pose(REST_POSE)
  const feet=['L','R'].map(s=>at([s==='L'?.095:-.095,.022,.14],`ankle${s}`))
  for(const id of ['pelvis_ant','pelvis_post','squat','rdl'])for(let step=0;step<=20;step++) {
    const action=ACTION_BY_ID[id];pose(actionPose(action,step/20),action.side)
    for(const [i,s] of ['L','R'].entries())assert.ok(at([s==='L'?.095:-.095,.022,.14],`ankle${s}`).distanceTo(feet[i])<1e-7,`${id}: foot slides`)
    if(id.startsWith('pelvis_')) {
      for(const s of ['L','R'])assert.ok(model.seg[`hip${s}`].getWorldQuaternion(model.seg[`hip${s}`].quaternion.clone()).angleTo(model.seg[`knee${s}`].getWorldQuaternion(model.seg[`knee${s}`].quaternion.clone()))<1e-7)
      const asis=at(PELVIC_LANDMARKS.asis,'root'),base=new Vector3(...PELVIC_LANDMARKS.asis)
      if(step>0)assert.ok(id==='pelvis_ant'?asis.y<base.y:asis.y>base.y,'ASIS tilt direction')
    }
  }
  for(const side of ['L','R']) {
    pose({...REST_POSE,hipFlex:100,knee:90},side)
    const support=side==='L'?'R':'L',i=support==='L'?0:1
    assert.ok(at([support==='L'?.095:-.095,.022,.14],`ankle${support}`).distanceTo(feet[i])<1e-7)
  }
  assert.equal(hipRotation({...REST_POSE,hipFlex:200},1)[0],-110*Math.PI/180)
})

test('pelvis focus survives view changes and actions, while muscle selection restores full-body viewing',()=>{
  const store=createAtlasStore();store.focusPelvis();assert.equal(store.getSnapshot().view.focus,'pelvis');assert.equal(store.getSnapshot().skeleton,true)
  store.lookFrom(90);store.selectAction('pelvis_ant');assert.equal(store.getSnapshot().view.focus,'pelvis')
  store.selectMuscle('glute_max');assert.equal(store.getSnapshot().view.focus,null);assert.equal(store.getSnapshot().skeleton,false)
})
