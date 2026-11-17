import test from 'node:test'
import assert from 'node:assert/strict'
import { Vector3 } from 'three'
import { createAnatomyModel, REST_POSE } from '../src/lib/anatomy-model.js'

const model=createAnatomyModel()
const parts=model.parts.filter(p=>p.m?.id==='triceps')
model.parts.splice(0,model.parts.length,...parts)
const pose=p=>{model.applyPose(p);model.skinAll()}
const HEADS=['long','lateral','medial'],head=p=>HEADS[Math.floor(parts.indexOf(p)/2)]

/** Centreline lengths of the fleshy and tendinous rings, peak radius and belly volume. */
function measure(p) {
  const stride=p.seam+1,rings=p.n/stride,centres=[],radii=[]
  for(let ring=0;ring<rings;ring++) {
    const c=new Vector3()
    for(let a=0;a<p.seam;a++)c.add(new Vector3().fromArray(p.pos,(ring*stride+a)*3))
    c.multiplyScalar(1/p.seam)
    let radius=0
    for(let a=0;a<p.seam;a++)radius+=c.distanceTo(new Vector3().fromArray(p.pos,(ring*stride+a)*3))
    centres.push(c);radii.push(radius/p.seam)
  }
  let belly=0,tendon=0,volume=0
  for(let ring=1;ring<rings;ring++) {
    const length=centres[ring].distanceTo(centres[ring-1])
    if((p.tend[ring*stride]+p.tend[(ring-1)*stride])/2<.5) {
      belly+=length;volume+=length*(radii[ring]**2+radii[ring-1]**2)/2
    } else tendon+=length
  }
  return {belly,tendon,volume,radius:Math.max(...radii),centres}
}

test('triceps belly takes the elbow excursion while its tendons keep their length',()=>{
  pose({...REST_POSE,elbow:0});const extended=parts.map(measure)
  pose({...REST_POSE,elbow:140});const flexed=parts.map(measure)
  parts.forEach((p,i)=>{
    const name=`${head(p)} head, side ${p.s}`
    const belly=flexed[i].belly/extended[i].belly-1,radius=flexed[i].radius/extended[i].radius-1
    assert.ok(belly>.25,`${name}: belly lengthens only ${(belly*100).toFixed(1)}%`)
    assert.ok(radius<-.08,`${name}: belly thins only ${(radius*100).toFixed(1)}%`)
    if(head(p)==='medial')return // too few tendon rings on this short head for a length ratio
    const tendon=flexed[i].tendon/extended[i].tendon-1,volume=flexed[i].volume/extended[i].volume-1
    assert.ok(belly<.5,`${name}: belly strain ${(belly*100).toFixed(1)}% is not plausible`)
    assert.ok(Math.abs(tendon)<.04,`${name}: tendon length changes ${(tendon*100).toFixed(1)}%`)
    assert.ok(Math.abs(volume)<.1,`${name}: belly volume changes ${(volume*100).toFixed(1)}%`)
  })
})

test('triceps shortens and thickens continuously through elbow extension',()=>{
  let previous
  for(let elbow=140;elbow>=0;elbow-=10) {
    pose({...REST_POSE,elbow});const now=parts.map(measure)
    if(previous)parts.forEach((p,i)=>{
      const total=now[i].belly+now[i].tendon,before=previous[i].belly+previous[i].tendon
      assert.ok(total<before,`${head(p)} head does not shorten at ${elbow} degrees`)
      assert.ok(now[i].radius>=previous[i].radius-1e-6,`${head(p)} head does not thicken at ${elbow} degrees`)
    })
    previous=now
  }
})

test('triceps tendon stays outside the elbow hinge and both sides match',()=>{
  for(const elbow of [0,60,100,120,145]) {
    pose({...REST_POSE,elbow});const now=parts.map(measure)
    parts.forEach((p,i)=>{
      const side=p.s>0?'L':'R',inverse=model.seg['uarm'+side].matrixWorld.clone().invert(),pivot=model.piv['elbow'+side]
      for(const c of now[i].centres) {
        const local=c.clone().applyMatrix4(inverse).add(model.piv['uarm'+side])
        assert.ok(Math.hypot(local.y-pivot.y,local.z-pivot.z)>.019,`${head(p)} head crosses the hinge at ${elbow} degrees`)
      }
      if(i%2)assert.ok(Math.abs(now[i].belly-now[i-1].belly)<1e-5,`${head(p)} head differs between sides at ${elbow} degrees`)
    })
  }
})
