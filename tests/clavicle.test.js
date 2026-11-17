import test from 'node:test'
import assert from 'node:assert/strict'
import { Vector3 } from 'three'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTIONS } from '../src/data/anatomy.js'
import { buildClavicle, claviclePoint, CLAVICLE_SC, CLAVICLE_AC } from '../src/lib/clavicle.js'

const distance=(a,b)=>Math.hypot(...a.map((x,i)=>x-b[i]))
const model=createAnatomyModel()
const clavicles=model.parts.filter(p=>p.d.name==='clavicle')
const pose=p=>{model.applyPose(p);model.skinAll()}
const point=(p,i)=>Array.from(p.pos.slice(i*3,i*3+3))
const ringCentre=(p,j)=>Array.from({length:3},(_,axis)=>{
  let sum=0;for(let a=0;a<24;a++)sum+=p.pos[(j*25+a)*3+axis];return sum/24
})

test('adult clavicle: length, axial S curve and region-specific cross sections',()=>{
  let length=0
  for(let i=1;i<=256;i++)length+=distance(claviclePoint((i-1)/256),claviclePoint(i/256))
  assert.ok(length>.160&&length<.180,`centreline ${length} m`)
  assert.ok(distance(CLAVICLE_SC,CLAVICLE_AC)>.150&&distance(CLAVICLE_SC,CLAVICLE_AC)<.170)
  // Opposite signed departures from the SC–AC chord in the horizontal plane.
  const departure=t=>{const p=claviclePoint(t);return p[2]-(CLAVICLE_SC[2]+(CLAVICLE_AC[2]-CLAVICLE_SC[2])*(p[0]-CLAVICLE_SC[0])/(CLAVICLE_AC[0]-CLAVICLE_SC[0]))}
  assert.ok(departure(.25)>.012)
  assert.ok(departure(.85)<-.005)
  pose(REST_POSE)
  const p=clavicles[0],diameter=(j,a)=>distance(point(p,j*25+a),point(p,j*25+a+12))
  assert.ok(diameter(32,0)>.010&&diameter(32,0)<.014,'11–14 mm shaft height')
  assert.ok(diameter(0,0)>diameter(32,0)*1.4,'enlarged sternal end')
  assert.ok(diameter(58,6)>diameter(58,0)*2,'flattened lateral section')
})

test('bone mesh is closed, non-degenerate and has finite outward normals',()=>{
  const R=buildClavicle(),edges=new Map()
  const points=R.tend.map((_,i)=>R.b.slice(i*3,i*3+3).map((x,k)=>x+R.o[i*3+k]))
  const keys=points.map(p=>p.map(x=>x.toFixed(7)).join(','))
  for(let i=0;i<R.idx.length;i+=3){
    const ids=R.idx.slice(i,i+3),[a,b,c]=ids.map(j=>new Vector3(...points[j]))
    assert.ok(b.sub(a).cross(c.sub(a)).length()>1e-12,'nonzero triangle area')
    for(let j=0;j<3;j++){
      const edge=[keys[ids[j]],keys[ids[(j+1)%3]]].sort().join('|')
      edges.set(edge,(edges.get(edge)||0)+1)
    }
  }
  for(const count of edges.values())assert.equal(count,2,'each welded edge has two incident faces')
  for(const p of clavicles)assert.ok(p.geo.attributes.normal.array.every(Number.isFinite))
  const normal=clavicles[0].geo.attributes.normal
  assert.ok(normal.getY(32*25)>.9,'upper shaft normal points superiorly')
})

test('all actions preserve rigid bone dimensions, SC anchoring, AC contact and bilateral symmetry',()=>{
  pose(REST_POSE)
  const samples=[0,17,210,402,803,1207,1600]
  const lengths=samples.flatMap((a,i)=>samples.slice(i+1).map(b=>[a,b,distance(point(clavicles[0],a),point(clavicles[0],b))]))
  for(const action of ACTIONS)for(const t of [0,.5,1]){
    pose(actionPose(action,t))
    for(const p of clavicles){
      const side=p.s>0?'L':'R',label=`${action.id} ${t} ${side}`
      for(const [a,b,d] of lengths)assert.ok(Math.abs(distance(point(p,a),point(p,b))-d)<1e-6,`${label}: bone stretched`)
      const sc=new Vector3(p.s*CLAVICLE_SC[0],CLAVICLE_SC[1],CLAVICLE_SC[2]).sub(model.piv.thorax).applyMatrix4(model.seg.thorax.matrixWorld).toArray()
      assert.ok(distance(ringCentre(p,0),sc)<1e-6,`${label}: SC detached`)
      const acromion=model.parts.find(q=>q.d.name==='acromion'&&q.s===p.s)
      const end=acromion.n-1,ac=Array.from(acromion.b.slice(end*3,end*3+3))
      const contact=new Vector3(...ac).sub(model.piv.thorax).applyMatrix4(model.seg.thorax.matrixWorld).toArray()
      assert.ok(Math.abs(distance(ringCentre(p,64),contact)-.003)<1e-6,`${label}: AC separated`)
      assert.ok(p.geo.attributes.normal.array.every(Number.isFinite),`${label}: invalid normal`)
    }
    for(const i of samples){const a=point(clavicles[0],i),b=point(clavicles[1],i);assert.ok(distance(a,[-b[0],b[1],b[2]])<1e-6)}
  }
})
