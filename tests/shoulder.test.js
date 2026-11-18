import test from 'node:test'
import assert from 'node:assert/strict'
import { Vector3, Quaternion, Euler } from 'three'
import { buildScapula, scapulaField, SCAPULAR_LANDMARKS, glenoidPoint } from '../src/lib/scapula.js'
import { SHOULDER, shoulderKinematics } from '../src/lib/shoulder-kinematics.js'
import { CLAVICLE_SC, CLAVICLE_AC, ACROMION_CONTACT } from '../src/lib/clavicle.js'
import { ribLandmarks } from '../src/lib/axial-skeleton.js'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTIONS } from '../src/data/anatomy.js'
import { createAtlasStore } from '../src/lib/atlas-store.js'

const distance=(a,b)=>Math.hypot(...a.map((v,i)=>v-b[i]))
const R=buildScapula(),model=createAnatomyModel()
const scapulae=model.parts.filter(p=>p.d.name==='scapula')
const pose=p=>{model.applyPose(p);model.skinAll()}
const point=(p,i)=>Array.from(p.pos.slice(3*i,3*i+3))

test('scapula is a connected, closed solid with a thin blade and a shallow socket',()=>{
  const n=R.b.length/3,edges=new Map(),parents=Array.from({length:n},(_,i)=>i)
  const root=i=>{while(parents[i]!==i){parents[i]=parents[parents[i]];i=parents[i]}return i}
  let volume=0
  for(let i=0;i<R.idx.length;i+=3){
    const ids=R.idx.slice(i,i+3),[a,b,c]=ids.map(j=>new Vector3(...R.b.slice(3*j,3*j+3)))
    assert.ok(b.clone().sub(a).cross(c.clone().sub(a)).length()>1e-14,'nondegenerate face')
    volume+=a.dot(b.clone().cross(c))/6
    for(let k=0;k<3;k++){const u=ids[k],v=ids[(k+1)%3],key=Math.min(u,v)*n+Math.max(u,v);edges.set(key,(edges.get(key)||0)+1);parents[root(u)]=root(v)}
  }
  assert.ok([...edges.values()].every(n=>n===2),'closed manifold')
  assert.equal(new Set(parents.map((_,i)=>root(i))).size,1,'no disconnected acromion, coracoid or socket')
  assert.ok(volume>0,'outward winding')
  assert.ok(scapulaField(...SHOULDER.head)>.02,'open socket, not a filled ball')
  assert.ok(distance(glenoidPoint(0),glenoidPoint(Math.PI))>.037,'38 mm glenoid height')
  assert.ok(distance(glenoidPoint(Math.PI/2),glenoidPoint(3*Math.PI/2))>.025,'26 mm glenoid width')
})

test('rest landmarks lie at ribs 2–7 and the medial border stays lateral to the spine',()=>{
  const L=SCAPULAR_LANDMARKS
  assert.ok(L.medial[0]>.05&&L.medial[0]<.075,'medial border about 5–7.5 cm from midline')
  assert.ok(Math.abs(L.superior[1]-ribLandmarks(2)[0][1])<.015,'superior angle at rib 2')
  assert.ok(Math.abs(L.inferior[1]-ribLandmarks(7)[2][1])<.025,'inferior angle at rib 7')
  assert.ok(L.superior[1]-L.inferior[1]>.14&&L.superior[1]-L.inferior[1]<.18,'adult blade height')
  assert.ok(L.coracoid[2]>L.glenoid[2]&&L.acromion[1]>SHOULDER.head[1]+SHOULDER.headRadius)
})

test('the whole motion arc is smooth and plane dependent, without a frozen setting phase or fixed 2:1 ratio',()=>{
  let previous=0
  for(let e=0;e<=180;e+=.25){
    const k=shoulderKinematics({shAbd:e})
    assert.ok(k.upward>=previous-1e-9&&k.upward-previous<.2)
    previous=k.upward
  }
  const at=e=>shoulderKinematics({shAbd:e})
  assert.ok(at(15).upward>0&&at(15).upward<3)
  assert.ok(at(90).upward>=25&&at(90).upward<=30)
  assert.ok(at(180).upward>=55&&at(180).upward<=65)
  assert.ok(at(150).posteriorTilt>20)
  assert.notEqual(at(90).upward,shoulderKinematics({shFlex:90}).upward)
  assert.equal(shoulderKinematics({shFlex:-50}).upward,0,'extension is not overhead elevation')
  for(const e of [30,60,90,120,150]){
    const eps=.001,left=(at(e).upward-at(e-eps).upward)/eps,right=(at(e+eps).upward-at(e).upward)/eps
    assert.ok(Math.abs(left-right)<.001,'C1 join')
  }
})

test('all actions retain rigid scapulae, mirrored meshes, closed SC/AC/GH links and the requested arm orientation',()=>{
  pose(REST_POSE)
  const samples=[0,500,2000,Math.floor(scapulae[0].n/2),scapulae[0].n-1]
  const lengths=samples.slice(1).map(i=>[i,distance(point(scapulae[0],0),point(scapulae[0],i))])
  for(const action of ACTIONS)for(const t of [0,.25,.5,.75,1]){
    const p=actionPose(action,t),k=shoulderKinematics(p);pose(p)
    const span=distance(CLAVICLE_SC,CLAVICLE_AC)
    assert.ok(Math.abs(distance(CLAVICLE_SC,k.ac)-span)<1e-10,'clavicle does not stretch')
    assert.ok(distance(k.point(CLAVICLE_AC),k.ac)<1e-10,'AC linkage closed')
    assert.ok(Math.abs(distance(k.point(ACROMION_CONTACT),k.ac)-.003)<1e-10)
    for(const P of scapulae){
      const side=P.s>0?'L':'R',label=`${action.id}/${t}/${side}`
      for(const [i,d] of lengths)assert.ok(Math.abs(distance(point(P,0),point(P,i))-d)<1e-6,`${label}: stretched scapula`)
      const H=k.point(SHOULDER.head),centre=new Vector3(P.s*H[0],H[1],H[2]).sub(model.piv.thorax).applyMatrix4(model.seg.thorax.matrixWorld)
      assert.ok(centre.distanceTo(model.seg['uarm'+side].getWorldPosition(new Vector3()))<1e-7,`${label}: head detached from socket`)
      const expected=new Quaternion().setFromEuler(new Euler(-p.shFlex*Math.PI/180,-P.s*p.shHoriz*Math.PI/180,P.s*p.shAbd*Math.PI/180,'YZX'))
      const actual=model.seg['girdle'+side].quaternion.clone().multiply(model.seg['shoulder'+side].quaternion)
      assert.ok(actual.angleTo(expected)<1e-7,`${label}: double-counted shoulder elevation`)
      for(const i of samples){const b=R.b.slice(3*i,3*i+3),target=k.point(b),world=new Vector3(P.s*target[0],target[1],target[2]).sub(model.piv.thorax).applyMatrix4(model.seg.thorax.matrixWorld)
        assert.ok(world.distanceTo(new Vector3(...point(P,i)))<1e-6,`${label}: mesh not on the same frame as attachments`)}
      assert.ok(P.geo.attributes.normal.array.every(Number.isFinite))
    }
    for(const i of samples){const a=point(scapulae[0],i),b=point(scapulae[1],i);assert.ok(distance(a,[-b[0],b[1],b[2]])<1e-6)}
  }
})

test('rib surfaces remain clear of the moving blade in flexion and abduction',()=>{
  const points=[]
  for(let rib=2;rib<=8;rib++){
    const vertices=model.axial.group.getObjectByName(`rib-${rib}L`).geometry.attributes.position
    for(let i=0;i<vertices.count;i++)points.push(new Vector3().fromBufferAttribute(vertices,i))
  }
  // Use the rendered flattened rib surface, not a 5 mm sphere around its
  // centreline (that sphere overestimates rib thickness in several directions).
  for(const key of ['shAbd','shFlex'])for(let e=0;e<=175;e++){
    const k=shoulderKinematics({[key]:e}),inv=k.rotation.clone().invert()
    for(const p of points){const v=p.clone().sub(k.translation).applyQuaternion(inv)
      assert.ok(scapulaField(v.x,v.y,v.z)>.0001,`${key}/${e}: rib enters scapula`)}
  }
})

test('shoulder focus survives action and view switches and returns to the full body',()=>{
  const store=createAtlasStore();store.focusShoulder()
  assert.equal(store.getSnapshot().skeleton,true)
  store.selectAction('sh_abd');store.lookFrom(180)
  assert.equal(store.getSnapshot().view.focus,'shoulder')
  store.focusShoulder();assert.equal(store.getSnapshot().view.focus,null)
})

test('the actual proximal humerus clears the socket, coracoid and acromion across every action',()=>{
  const humerus=model.pickables.find(m=>m.name==='humerusL'),vertices=humerus.geometry.attributes.position
  const samples=[]
  for(let i=0;i<vertices.count;i+=3){const p=new Vector3().fromBufferAttribute(vertices,i);if(p.y>1.395)samples.push(p)}
  for(const action of ACTIONS)for(let t=0;t<=10;t++){
    pose(actionPose(action,t/10))
    const inverse=model.seg.girdleL.matrixWorld.clone().invert()
    for(const p of samples){
      const rest=p.clone().applyMatrix4(humerus.matrixWorld).applyMatrix4(inverse).add(model.piv.girdleL)
      assert.ok(scapulaField(rest.x,rest.y,rest.z)>-.00015,`${action.id}/${t}: proximal humerus intersects scapula`)
    }
  }
})
