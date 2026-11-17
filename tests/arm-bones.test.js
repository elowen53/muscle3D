import test from 'node:test'
import assert from 'node:assert/strict'
import { Vector3 } from 'three'
import { buildArmBones, armBoneField, CARPALS, ARM_INSERTIONS } from '../src/lib/arm-bones.js'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTIONS } from '../src/data/anatomy.js'

const bones = buildArmBones()
const model = createAnatomyModel()
const muscles = model.parts.filter(p => ['biceps','brachialis','triceps'].includes(p.m?.id))
model.parts.splice(0,model.parts.length,...muscles)
const pose = p => { model.applyPose(p); model.skinAll() }
const mesh = (name,side='L') => model.pickables.find(m => m.name === name+side)

test('each arm bone is one closed solid with outward finite normals and no degenerate faces', () => {
  for(const {name,geometry:g} of bones) {
    const p=g.attributes.position, normal=g.attributes.normal, indices=g.index.array, edges=new Map()
    const parents=Array.from({length:p.count},(_,i)=>i)
    const root=i=>{while(parents[i]!==i){parents[i]=parents[parents[i]];i=parents[i]}return i}
    let volume=0
    for(let i=0;i<indices.length;i+=3) {
      const ids=Array.from(indices.slice(i,i+3))
      const [a,b,c]=ids.map(id=>new Vector3().fromBufferAttribute(p,id))
      volume+=a.dot(b.clone().cross(c))/6
      assert.ok(b.clone().sub(a).cross(c.clone().sub(a)).length()>1e-14,`${name}: degenerate triangle`)
      for(let j=0;j<3;j++) {
        const u=ids[j],v=ids[(j+1)%3],key=Math.min(u,v)*p.count+Math.max(u,v)
        edges.set(key,(edges.get(key)||0)+1);parents[root(u)]=root(v)
      }
    }
    assert.ok([...edges.values()].every(n=>n===2),`${name}: open or nonmanifold edge`)
    assert.equal(new Set(parents.map((_,i)=>root(i))).size,1,`${name}: disconnected fragment`)
    assert.equal(p.count-edges.size+indices.length/3,2,`${name}: unintended through-hole`)
    assert.ok(volume>0,`${name}: reversed winding`)
    assert.ok(normal.array.every(Number.isFinite))
    for(let i=0;i<p.count;i+=37) assert.ok(Math.abs(new Vector3().fromBufferAttribute(normal,i).length()-1)<1e-5)
  }
})

test('arm proportions distinguish the humeral shaft, radial bow and opposite forearm end widths', () => {
  function section(name,y,half=.004) {
    const p=bones.find(b=>b.name===name).geometry.attributes.position,x=[]
    for(let i=0;i<p.count;i++)if(Math.abs(p.getY(i)-y)<half)x.push(p.getX(i))
    return {min:Math.min(...x),max:Math.max(...x),width:Math.max(...x)-Math.min(...x)}
  }
  const shaft=section('humerus',1.25),head=section('humerus',1.43),distal=section('humerus',1.14)
  assert.ok(shaft.width>.018&&shaft.width<.027,'shaft must not be the old 54–60 mm cylinder')
  assert.ok(head.width>shaft.width*1.6&&distal.width>shaft.width*2)
  const radius=section('radius',.99),ulna=section('ulna',.99)
  assert.ok(radius.min>ulna.max+.015,'separate lateral radius and medial ulna with interosseous space')
  assert.ok(section('radius',.887).width>section('ulna',.887).width*1.7,'radius carries the broad wrist end')
  assert.ok(section('ulna',1.13).width>section('ulna',.99).width,'ulna has a substantial proximal end')
  assert.ok(armBoneField('ulna',.191,1.13,0)>0,'trochlear notch must remain open')
  assert.equal(CARPALS.length,8)
  assert.ok(mesh('radius').geometry.boundingBox.min.y<mesh('ulna').geometry.boundingBox.min.y,'radial styloid is more distal')
  assert.ok(CARPALS.find(p=>p[0]==='pisiform')[3]>CARPALS.find(p=>p[0]==='triquetrum')[3],'pisiform is palmar')
})

test('arm bones stay rigid, mirrored and attached to their correct segments throughout all actions', () => {
  for(const {name,segment} of bones)for(const side of ['L','R'])assert.equal(mesh(name,side).parent,model.seg[segment+side])
  for(const action of ACTIONS)for(const t of [0,.5,1]) {
    pose(actionPose(action,t))
    for(const {name} of bones) {
      const left=mesh(name),right=mesh(name,'R'),p=left.geometry.attributes.position,q=right.geometry.attributes.position
      const ids=[0,Math.floor(p.count/3),Math.floor(p.count*2/3),p.count-1]
      const world=ids.map(i=>new Vector3().fromBufferAttribute(p,i).applyMatrix4(left.matrixWorld))
      for(let i=0;i<ids.length;i++) {
        const r=new Vector3().fromBufferAttribute(q,ids[i]).applyMatrix4(right.matrixWorld)
        assert.ok(world[i].distanceTo(new Vector3(-r.x,r.y,r.z))<1e-6,`${action.id}: ${name} symmetry`)
        if(i) {
          const distance=new Vector3().fromBufferAttribute(p,ids[0]).distanceTo(new Vector3().fromBufferAttribute(p,ids[i]))
          assert.ok(Math.abs(world[0].distanceTo(world[i])-distance)<1e-6,`${name} stretched`)
        }
      }
    }
  }
})

test('elbow articular surfaces retain clearance from extension through 145 degrees of flexion', () => {
  const pivot=new Vector3(.2,1.13,0),axis=new Vector3(1,0,0)
  for(let angle=0;angle<=145;angle+=5)for(const {name,geometry} of bones.filter(b=>b.name!=='humerus')) {
    const p=geometry.attributes.position
    let closest=Infinity
    for(let i=0;i<p.count;i++) {
      const v=new Vector3().fromBufferAttribute(p,i)
      if(v.y<1.075)continue
      v.sub(pivot).applyAxisAngle(axis,-angle*Math.PI/180).add(pivot)
      const distance=armBoneField('humerus',v.x,v.y,v.z)
      assert.ok(distance>-.001,`${name} intersects humerus at ${angle} degrees`)
      closest=Math.min(closest,distance)
    }
    assert.ok(closest<.004,`${name} detached from elbow at ${angle} degrees`)
  }
})

test('biceps, brachialis and triceps tendon ends stay on the rebuilt bone landmarks', () => {
  for(const [id,p] of Object.entries(ARM_INSERTIONS))assert.ok(Math.abs(armBoneField(id==='biceps'?'radius':'ulna',...p))<.0015)
  for(const elbow of [0,45,90,130,145]) {
    pose({...REST_POSE,elbow})
    for(const p of muscles) {
      const side=p.s>0?'L':'R',v=ARM_INSERTIONS[p.m.id]
      const target=new Vector3(v[0]*p.s,v[1],v[2]).sub(model.piv['elbow'+side]).applyMatrix4(model.seg['elbow'+side].matrixWorld)
      const end=new Vector3()
      for(let i=p.n-25;i<p.n-1;i++)end.add(new Vector3().fromArray(p.pos,i*3))
      assert.ok(end.multiplyScalar(1/24).distanceTo(target)<.002,`${p.m.id}: tendon detached at ${elbow}`)
      assert.ok(p.pos.every(Number.isFinite))
    }
  }
})

test('updated elbow muscle attachments do not fold during shoulder, elbow and overhead actions', () => {
  for(const action of ACTIONS.filter(a=>a.g==='肩关节'||['el_flex','el_ext','ohp'].includes(a.id)))for(let step=0;step<=20;step++) {
    pose(actionPose(action,step/20))
    for(const p of muscles) {
      const n=p.geo.attributes.normal
      for(let u=1;u<p.n/25-2;u++)for(let v=2;v<22;v++)for(const delta of [1,25]) {
        const a=u*25+v,b=a+delta
        const dot=n.getX(a)*n.getX(b)+n.getY(a)*n.getY(b)+n.getZ(a)*n.getZ(b)
        assert.ok(dot>0,`${action.id}/${step}: ${p.m.id} side ${p.s} at ${u},${v}`)
      }
    }
  }
})
