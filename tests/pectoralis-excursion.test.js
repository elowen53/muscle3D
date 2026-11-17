import test from 'node:test'
import assert from 'node:assert/strict'
import { ACTIONS } from '../src/data/anatomy.js'
import { createAnatomyModel, actionPose, REST_POSE } from '../src/lib/anatomy-model.js'

const model=createAnatomyModel()
const chest=model.parts.filter(p=>['pec_clav','pec_stern'].includes(p.m?.id))
const heads=chest.filter(p=>p.m.id==='pec_clav')
model.parts.splice(0,model.parts.length,...chest)
const pose=p=>{model.applyPose(p);model.skinAll()}
const action=id=>ACTIONS.find(a=>a.id===id)
const distance=(p,q)=>Math.hypot(p[0]-q[0],p[1]-q[1],p[2]-q[2])

/** Fibre metrics on the sheet's centre surface (part.b), before shell thickness. */
function measure(part) {
  const stride=Math.ceil(part.d.nv*1.5)+1,columns=part.n/2/stride
  const at=(u,v)=>{const i=(u*stride+v)*3;return [part.b[i],part.b[i+1],part.b[i+2]]}
  const tendinous=(u,v)=>part.tend[u*stride+v]
  let belly=0,tendon=0,arc=0,chord=0,width=0
  for(let u=0;u<columns;u++) {
    for(let v=1;v<stride;v++) {
      const length=distance(at(u,v),at(u,v-1));arc+=length
      if(Math.max(tendinous(u,v),tendinous(u,v-1))<.5)belly+=length
      else if(Math.min(tendinous(u,v),tendinous(u,v-1))>.5)tendon+=length
    }
    chord+=distance(at(u,0),at(u,stride-1))
  }
  // Mid-belly spacing between neighbouring fibres, measured across the fibre direction.
  const mid=Math.floor(stride/2)
  for(let u=1;u<columns;u++) {
    const p=at(u,mid),q=at(u-1,mid),a=at(u,mid+1),b=at(u,mid-1),t=a.map((x,k)=>x-b[k]),d=p.map((x,k)=>x-q[k])
    const along=(d[0]*t[0]+d[1]*t[1]+d[2]*t[2])/Math.hypot(...t)
    width+=Math.sqrt(Math.max(0,d[0]*d[0]+d[1]*d[1]+d[2]*d[2]-along*along))
  }
  return {belly:belly/columns,tendon:tendon/columns,slack:arc/chord,width}
}

pose(REST_POSE)
const rest=heads.map(measure)
const chestRest=chest.map(measure)
// Poses at or below the horizontal with the arm beside or in front of the body, where the taut path is used on its own.
const POSES=[['sh_flex',.25],['sh_flex',.45],['sh_abd',.25],['sh_abd',.45],['sh_hadd',0],['sh_hadd',.5],['sh_hadd',1],['rdl',1]]

test('clavicular fibres keep their tendon length and stay taut instead of buckling',()=>{
  for(const [id,progress] of POSES) {
    pose(actionPose(action(id),progress))
    heads.forEach((part,i)=>{
      const now=measure(part),label=`${id} ${progress}, side ${part.s}`
      const tendon=now.tendon/rest[i].tendon-1
      assert.ok(Math.abs(tendon)<.05,`${label}: tendon length changes ${(tendon*100).toFixed(1)}%`)
      assert.ok(now.slack<rest[i].slack+.05,`${label}: fibres buckle (arc/chord ${now.slack.toFixed(2)}, rest ${rest[i].slack.toFixed(2)})`)
    })
  }
})

test('clavicular head keeps a belly width when its attachments line up with the fibres',()=>{
  // Near 80-90 degrees of flexion or abduction the clavicle and the humeral crest are almost collinear with the fibres.
  for(const [id,progress] of [['sh_flex',.45],['sh_abd',.45],['sh_hadd',0],['sh_hadd',1],['rdl',1]]) {
    pose(actionPose(action(id),progress))
    heads.forEach((part,i)=>{
      const width=measure(part).width/rest[i].width
      assert.ok(width>.8,`${id} ${progress}, side ${part.s}: mid-belly width falls to ${(width*100).toFixed(0)}% of rest`)
    })
  }
})

test('clavicular belly shortens continuously through horizontal adduction',()=>{
  let previous
  for(let step=0;step<=20;step++) {
    pose(actionPose(action('sh_hadd'),step/20))
    const now=heads.map(measure)
    if(previous)heads.forEach((part,i)=>assert.ok(now[i].belly<previous[i].belly,`side ${part.s}: belly does not shorten at step ${step}`))
    previous=now
  }
  heads.forEach((part,i)=>{
    const change=previous[i].belly/rest[i].belly-1
    assert.ok(change<-.3,`side ${part.s}: belly shortens only ${(change*100).toFixed(1)}% at full horizontal adduction`)
  })
})

test('both sides match and the rest shape does not depend on the pose history',()=>{
  for(const [id,progress] of POSES) {
    pose(actionPose(action(id),progress))
    const [left,right]=heads.map(measure)
    assert.ok(Math.abs(left.belly-right.belly)<1e-6&&Math.abs(left.width-right.width)<1e-6,`${id} ${progress}: sides differ`)
  }
  pose(actionPose(action('sh_flex'),1));pose(REST_POSE)
  heads.map(measure).forEach((now,i)=>assert.ok(Math.abs(now.belly-rest[i].belly)<1e-9&&Math.abs(now.slack-rest[i].slack)<1e-9,'rest shape changed after a full elevation'))
})

test('both chest heads keep their tendon length through the full shoulder extension',()=>{
  for(let step=0;step<=20;step++) {
    pose(actionPose(action('sh_ext'),step/20))
    chest.forEach((part,i)=>{
      const now=measure(part),reference=chestRest[i]
      assert.ok(Math.abs(now.tendon/reference.tendon-1)<.05,
        `${part.m.id}, side ${part.s}, step ${step}: extension stretches the tendon`)
      assert.ok(now.slack<reference.slack+.065,
        `${part.m.id}, side ${part.s}, step ${step}: extension buckles the belly`)
      assert.ok(now.width/reference.width>.7,
        `${part.m.id}, side ${part.s}, step ${step}: extension collapses the belly width`)
    })
  }
})
