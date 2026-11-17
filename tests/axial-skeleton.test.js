import test from 'node:test'
import assert from 'node:assert/strict'
import { Vector3, Raycaster } from 'three'
import { VERTEBRAE, vertebraField, ribLandmarks } from '../src/lib/axial-skeleton.js'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTIONS } from '../src/data/anatomy.js'
import { createAtlasStore } from '../src/lib/atlas-store.js'

const model=createAnatomyModel(),axial=model.axial
const pose=p=>{model.applyPose(p);model.skinAll();model.body.updateMatrixWorld(true)}
pose(REST_POSE)
const centreOfRing=(attribute,start,count=12)=>{
  const c=new Vector3()
  for(let i=0;i<count;i++)c.add(new Vector3().fromBufferAttribute(attribute,start+i))
  return c.divideScalar(count)
}

test('axial anatomy has 24 distinct vertebrae, 23 discs and 12 rib pairs',()=>{
  assert.deepEqual(['cervical','thoracic','lumbar'].map(region=>VERTEBRAE.filter(v=>v.region===region).length),[7,12,5])
  assert.equal(axial.soft.filter(p=>p.mesh.name.startsWith('disc-')).length,23)
  assert.ok(!axial.group.getObjectByName('disc-C1-C2'))
  assert.ok(axial.group.getObjectByName('disc-L5-S1'))
  for(const name of ['sacrum','coccyx','sternum-body','xiphoid'])assert.ok(axial.group.getObjectByName(name))
  for(let i=1;i<=12;i++)for(const side of ['L','R'])assert.ok(axial.group.getObjectByName(`rib-${i}${side}`))
  assert.ok(VERTEBRAE[3].center[2]>VERTEBRAE[6].center[2],'cervical lordosis')
  assert.ok(VERTEBRAE[12].center[2]<VERTEBRAE[7].center[2],'thoracic kyphosis')
  assert.ok(VERTEBRAE[21].center[2]>VERTEBRAE[19].center[2],'lumbar lordosis')
  assert.ok(VERTEBRAE[23].width>VERTEBRAE[7].width&&VERTEBRAE[7].width>VERTEBRAE[2].width)
})

test('vertebral canals are open in the actual mesh; atlas has no body and axis has a dens',()=>{
  pose(REST_POSE)
  for(const spec of VERTEBRAE) {
    const mesh=axial.vertebrae.get(spec.name),z=spec.center[2]-spec.depth-.012
    const ray=new Raycaster(new Vector3(0,spec.center[1]+.04,z),new Vector3(0,-1,0),0,.08)
    assert.equal(ray.intersectObject(mesh).length,0,`${spec.name}: blocked vertebral canal`)
  }
  assert.ok(vertebraField(VERTEBRAE[0],0,0,-.012)>0,'no atlas body')
  assert.ok(vertebraField(VERTEBRAE[1],0,.019,-.006)<0,'axis dens')
  for(const s of [-1,1])assert.ok(vertebraField(VERTEBRAE[3],s*.021,0,-.017)>0,'transverse foramen')
})

test('new meshes have finite outward normals and closed welded edges',()=>{
  pose(REST_POSE)
  for(const mesh of axial.group.children) {
    const geo=mesh.geometry,pos=geo.attributes.position,index=geo.index?.array??Array.from({length:pos.count},(_,i)=>i)
    assert.ok(pos.array.every(Number.isFinite),mesh.name)
    assert.ok(geo.attributes.normal.array.every(Number.isFinite),mesh.name)
    const keys=Array.from({length:pos.count},(_,i)=>[pos.getX(i),pos.getY(i),pos.getZ(i)].map(x=>x.toFixed(7)).join(',')),edges=new Map()
    for(let i=0;i<index.length;i+=3)for(let a=0;a<3;a++) {
      const p=keys[index[i+a]],q=keys[index[i+(a+1)%3]]
      if(p===q)continue
      const key=[p,q].sort().join('|');edges.set(key,(edges.get(key)||0)+1)
    }
    for(const count of edges.values())assert.equal(count,2,`${mesh.name}: open or non-manifold edge`)
  }
  const disc=axial.group.getObjectByName('disc-L3-L4').geometry
  assert.ok(disc.attributes.normal.getX(64)>.9,'disc lateral normal points outward')
})

test('all action poses preserve bone dimensions and disc/cartilage attachments',()=>{
  for(const action of ACTIONS)for(const t of [0,.5,1]) {
    pose(actionPose(action,t))
    for(const {mesh} of axial.rigid) {
      const p=mesh.geometry.attributes.position
      const a=new Vector3().fromBufferAttribute(p,0),b=new Vector3().fromBufferAttribute(p,Math.floor(p.count/2)),length=a.distanceTo(b)
      assert.ok(Math.abs(a.applyMatrix4(mesh.matrix).distanceTo(b.applyMatrix4(mesh.matrix))-length)<1e-7,`${action.id}: ${mesh.name} stretched`)
    }
    for(const {mesh,rest,weight} of axial.soft) {
      assert.ok(mesh.geometry.attributes.position.array.every(Number.isFinite),`${action.id}: ${mesh.name}`)
      if(!mesh.name.startsWith('disc-'))continue
      const [,upper,lower]=mesh.name.split('-'),top=axial.vertebrae.get(upper),bottom=lower==='S1'?axial.group.getObjectByName('sacrum'):axial.vertebrae.get(lower)
      for(let i=0;i<weight.length;i++)if(weight[i]===0||weight[i]===1) {
        const expected=new Vector3().fromArray(rest,i*3).applyMatrix4(weight[i]===0?top.matrix:bottom.matrix)
        assert.ok(expected.distanceTo(new Vector3().fromBufferAttribute(mesh.geometry.attributes.position,i))<2e-7,`${action.id}: ${mesh.name} detached`)
      }
    }
    for(let number=1;number<=12;number++)for(const s of [-1,1]) {
      const suffix=`${number}${s>0?'L':'R'}`,rib=axial.group.getObjectByName(`rib-${suffix}`),cartilage=axial.group.getObjectByName(`costal-cartilage-${suffix}`)
      const ribEnd=centreOfRing(rib.geometry.attributes.position,40*12).applyMatrix4(rib.matrix)
      const cartilageStart=centreOfRing(cartilage.geometry.attributes.position,0)
      assert.ok(ribEnd.distanceTo(cartilageStart)<2e-7,`${action.id}: costochondral junction ${suffix}`)
      if(number>=8&&number<=10) {
        const above=axial.group.getObjectByName(`rib-${number-1}${s>0?'L':'R'}`)
        const end=new Vector3(...ribLandmarks(number-1,s).at(-1)).applyMatrix4(above.matrix)
        assert.ok(end.distanceTo(centreOfRing(cartilage.geometry.attributes.position,16*12))<2e-7,'false rib joins the cartilage above')
      }
    }
  }
})

test('skeleton visibility removes both torso covers and selecting a muscle restores muscle mode',()=>{
  const store=createAtlasStore();store.toggleSkeleton();assert.equal(store.getSnapshot().skeleton,true)
  model.setDepthMode(false,true)
  assert.ok(model.parts.filter(p=>p.d.t==='torso').every(p=>!p.mesh.visible))
  model.setDepthMode(false,false)
  assert.ok(model.parts.filter(p=>p.d.t==='torso').every(p=>p.mesh.visible))
  store.selectAction(ACTIONS[0].id);assert.equal(store.getSnapshot().skeleton,true)
  store.selectMuscle('biceps');assert.equal(store.getSnapshot().skeleton,false)
})
