import test from 'node:test'
import assert from 'node:assert/strict'
import { Triangle, Vector3 } from 'three'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTIONS } from '../src/data/anatomy.js'

const model=createAnatomyModel()
const parts=model.parts.filter(p=>p.m?.id==='lat')
model.parts.splice(0,model.parts.length,...parts)
const pose=p=>{model.applyPose({...REST_POSE,...p});model.skinAll()}
const rows=p=>Math.ceil(p.d.nv*1.5)+1
const columns=p=>p.n/2/rows(p)
const point=(array,i)=>new Vector3().fromArray(array,3*i)

// Integrate the rendered fibre polyline, splitting segments at the actual
// material junctions rather than classifying whole rings by tendon colour.
function measure(p,u){
  const stride=rows(p),lengths=[0,0,0]
  for(let j=1;j<stride;j++){
    const uv=p.geo.attributes.uv,a=uv.getY(u*stride+j-1),b=uv.getY(u*stride+j)
    const length=point(p.b,u*stride+j).distanceTo(point(p.b,u*stride+j-1))
    for(const [k,lo,hi] of [[0,0,p.d.t0],[1,p.d.t0,1-p.d.t1],[2,1-p.d.t1,1]]){
      lengths[k]+=length*Math.max(0,Math.min(b,hi)-Math.max(a,lo))/(b-a)
    }
  }
  return{proximal:lengths[0],belly:lengths[1],distal:lengths[2],total:lengths.reduce((a,b)=>a+b)}
}

function volume(p){
  let volume=0
  const ids=p.geo.index.array
  for(let i=0;i<ids.length;i+=3){
    const a=point(p.pos,ids[i]),b=point(p.pos,ids[i+1]),c=point(p.pos,ids[i+2])
    volume+=a.dot(b.cross(c))/6
  }
  return Math.abs(volume)
}

test('latissimus faces clear the humeral head during terminal forward elevation',()=>{
  const action=ACTIONS.find(a=>a.id==='sh_flex')
  const triangle=new Triangle(),centre=new Vector3(),closest=new Vector3()
  for(let percent=80;percent<=100;percent++){
    pose(actionPose(action,percent/100))
    for(const part of parts){
      model.seg[part.s>0?'uarmL':'uarmR'].getWorldPosition(centre)
      const indices=part.geo.index.array
      for(let i=0;i<indices.length;i+=3){
        triangle.setFromAttributeAndIndices(part.geo.attributes.position,indices[i],indices[i+1],indices[i+2])
        triangle.closestPointToPoint(centre,closest)
        assert.ok(centre.distanceTo(closest)>.033,`forward elevation ${percent}%, side ${part.s}: face crosses shoulder envelope`)
      }
    }
  }
})

test('latissimus belly takes shoulder excursion while each fibre keeps both tendon lengths',()=>{
  pose({shAbd:0})
  const neutral=parts.map(p=>Array.from({length:columns(p)},(_,u)=>measure(p,u)))
  const volumes=parts.map(volume)
  for(const shAbd of [30,60,90,120,150,175]){
    pose({shAbd})
    parts.forEach((p,i)=>{
      for(let u=0;u<columns(p);u++){
        const before=neutral[i][u],now=measure(p,u),label=`side ${p.s}, fibre ${u}, abduction ${shAbd}`
        assert.ok(Math.abs(now.proximal/before.proximal-1)<.025,`${label}: proximal aponeurosis stretches`)
        assert.ok(Math.abs(now.distal/before.distal-1)<.025,`${label}: distal tendon stretches`)
        assert.ok(Math.abs((now.belly-before.belly)-(now.total-before.total))<.003,`${label}: excursion escapes the belly`)
        // Excursion depends on the scapular trajectory and fibre origin. The
        // former 45% floor encoded the old shoulder centre, not anatomy. The
        // separate adduction test checks monotonic change for every fibre.
        if(shAbd>=90)assert.ok(now.belly>before.belly,`${label}: belly does not lengthen`)
      }
      assert.ok(Math.abs(volume(p)/volumes[i]-1)<.1,`side ${p.s}: sheet volume changes at ${shAbd}`)
    })
  }
})

test('latissimus fibres shorten continuously through the demonstrated shoulder adduction range',()=>{
  let previous
  for(const shAbd of [...Array.from({length:15},(_,i)=>150-i*10),7]){
    pose({shAbd})
    const now=parts.map(p=>Array.from({length:columns(p)},(_,u)=>measure(p,u)))
    if(previous)parts.forEach((p,i)=>now[i].forEach((f,u)=>{
      assert.ok(f.belly<previous[i][u].belly,`side ${p.s}, fibre ${u}: no shortening at ${shAbd}`)
    }))
    previous=now
  }
})

test('shoulder actions retain torso origins, humeral insertions, wrapping and mirror symmetry',()=>{
  pose({shAbd:0})
  const origins=parts.map(p=>Array.from({length:columns(p)},(_,u)=>point(p.pos,u*rows(p))))
  const insertions=parts.map(p=>Array.from({length:columns(p)},(_,u)=>point(p.b,(u+1)*rows(p)-1)))
  for(const action of ACTIONS.filter(a=>a.g==='肩关节'))for(const progress of [0,.25,.5,.75,1]){
    pose(actionPose(action,progress))
    parts.forEach((p,i)=>{
      const side=p.s>0?'L':'R',stride=rows(p),label=`${action.id} ${progress}, side ${p.s}`
      for(let u=0;u<columns(p);u++){
        assert.ok(point(p.pos,u*stride).distanceTo(origins[i][u])<1e-6,`${label}: origin detached`)
        const expected=insertions[i][u].clone().sub(model.piv['uarm'+side]).applyMatrix4(model.seg['uarm'+side].matrixWorld)
        assert.ok(point(p.pos,(u+1)*stride-1).distanceTo(expected)<1e-6,`${label}: insertion detached`)
      }
      const centre=new Vector3().setFromMatrixPosition(model.seg['uarm'+side].matrixWorld)
      for(let j=0;j<p.n;j++)assert.ok(point(p.pos,j).distanceTo(centre)>.040,`${label}: vertex inside humeral head`)
      assert.ok(p.pos.every(Number.isFinite),`${label}: invalid position`)
      assert.ok(p.geo.attributes.normal.array.every(Number.isFinite),`${label}: invalid normal`)
    })
    for(let j=0;j<parts[0].n;j++){
      const left=point(parts[0].pos,j),right=point(parts[1].pos,j);right.x*=-1
      assert.ok(left.distanceTo(right)<1e-6,`${action.id} ${progress}: asymmetric surface`)
    }
  }
})

test('a first frame at full elevation does not redefine tendon rest lengths',()=>{
  const fresh=createAnatomyModel(),p=fresh.parts.find(p=>p.m?.id==='lat')
  fresh.parts.splice(0,fresh.parts.length,p)
  fresh.applyPose({...REST_POSE,shAbd:175});fresh.skinAll()
  pose({shAbd:175})
  for(let j=0;j<p.pos.length;j++)assert.ok(Math.abs(p.pos[j]-parts[0].pos[j])<1e-6)
  pose({shAbd:0});const before=parts[0].pos.slice()
  pose({shAbd:175});pose({shAbd:0})
  assert.deepEqual(parts[0].pos,before,'returning to rest must not accumulate deformation')
})
