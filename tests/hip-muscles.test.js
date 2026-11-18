import test from 'node:test'
import assert from 'node:assert/strict'
import { Raycaster, Vector3 } from 'three'
import { createAnatomyModel, REST_POSE, actionPose } from '../src/lib/anatomy-model.js'
import { ACTIONS, MUSCLE_BY_ID } from '../src/data/anatomy.js'
import { createAtlasStore } from '../src/lib/atlas-store.js'
import { FEMUR_LANDMARKS, pelvisField } from '../src/lib/pelvis.js'
import { tibiaField } from '../src/lib/knee.js'

const model = createAnatomyModel()
const hips = model.parts.filter(p => ['glute_max', 'glute_med', 'iliopsoas', 'tfl'].includes(p.m?.id))
const pose = (p, side) => { model.applyPose(p, side); model.skinAll(); model.body.updateMatrixWorld(true) }
const ringCentre = (p, last = false) => {
  const centre = new Vector3()
  const offset = last ? p.n - 25 : 0
  for (let i = 0; i < 24; i++) centre.add(new Vector3().fromArray(p.pos, 3 * (offset + i)))
  return centre.multiplyScalar(1 / 24)
}

test('posterior maximus covers medius, whose broad iliac fan narrows at the greater trochanter', () => {
  pose(REST_POSE)
  const meshes = model.pickables.filter(m => ['glute_max', 'glute_med'].includes(m.userData.mid))
  for (const side of [-1, 1]) {
    // The medius origin now follows the reconstructed lateral iliac blade.
    for (const [x, y] of [[.14, 1], [.15, .94]]) {
      const hits = new Raycaster(new Vector3(side * x, y, -.4), new Vector3(0, 0, 1)).intersectObjects(meshes)
      assert.equal(hits[0]?.object.userData.mid, 'glute_max')
      assert.ok(hits.some(h => h.object.userData.mid === 'glute_med'))
    }
    const med = hips.find(p => p.m.id === 'glute_med' && p.s === side)
    const rows = Math.ceil(med.d.nv * 1.5) + 1, columns = med.n / 2 / rows
    const span = v => new Vector3().fromArray(med.pos, v * 3).distanceTo(
      new Vector3().fromArray(med.pos, ((columns - 1) * rows + v) * 3))
    assert.ok(span(0) > 1.5 * span(rows - 1), 'iliac origin must be broader than the tendon footprint')
  }
})

test('iliopsoas selection opens the deep cutaway, which restores on return to superficial mode', () => {
  const store = createAtlasStore()
  store.selectMuscle('iliopsoas')
  assert.equal(store.getSnapshot().deep, true)
  assert.equal(MUSCLE_BY_ID.rectus.cover, true)
  model.setDepthMode(true)
  const wall = model.pickables.find(m => m.name === 'abdominal-underlayer')
  assert.equal(wall.visible, false)
  store.selectMuscle('glute_max')
  model.setDepthMode(store.getSnapshot().deep)
  assert.equal(wall.visible, true)
})

test('TFL joins a thin continuous fascial sheet from the proximal thigh to Gerdy’s tubercle', () => {
  const parts=hips.filter(p=>p.m.id==='tfl')
  const point=(p,i,j)=>new Vector3().fromArray(p.pos,3*(i*(Math.ceil(p.d.nv*1.5)+1)+j))
  pose(REST_POSE)
  const anchors=new Map()
  for(const p of parts){
    const belly=p.d.name==='tensor-fasciae-latae',last=Math.ceil(p.d.nv*1.5)
    assert.equal(p.mesh.userData.mid,'tfl')
    const i=Math.ceil(p.d.nu*1.5)/2,j=Math.floor(last/2),a=point(p,i,j)
    const back=new Vector3().fromArray(p.pos,3*(p.n/2+i*(last+1)+j))
    if(belly){
      assert.ok(a.distanceTo(back)>.012 && p.tend[i*(last+1)+j]<.05)
    }else{
      assert.ok(a.distanceTo(back)<.002 && p.tend.every(t=>t===1))
      const side=p.s>0?'L':'R', vastus=model.body.getObjectByName('vastus-lateralis'+side)
      const ray=new Raycaster(new Vector3(.35*p.s,.79,.038),new Vector3(-p.s,0,0))
      const hits=ray.intersectObjects([p.mesh,vastus])
      assert.equal(hits[0]?.object,p.mesh,'IT band is superficial to vastus lateralis')
      assert.ok(hits.some(hit=>hit.object===vastus))
    }
    anchors.set(p,[])
    for(let u=0;u<=Math.ceil(p.d.nu*1.5);u++){
      const end=point(p,u,belly?0:last)
      const field=belly?pelvisField:tibiaField
      assert.ok(Math.abs(field(p.s*end.x,end.y,end.z))<.001, p.d.name+' footprint')
      anchors.get(p).push(end)
    }
  }
  for(const id of ['hip_flex','hip_ext','hip_abd','hip_add','kn_flex','kn_ext','squat']){
    const action=ACTIONS.find(a=>a.id===id)
    for(let step=0;step<=10;step++){
      pose(actionPose(action,step/10),action.side)
      for(const s of [1,-1]){
        const [belly,band]=parts.filter(p=>p.s===s)
        for(let u=0;u<=Math.ceil(belly.d.nu*1.5);u++){
          const end=point(belly,u,Math.ceil(belly.d.nv*1.5))
          assert.ok(end.distanceTo(point(band,u,0))<1e-6, id+' myofascial junction')
          for(const [part,frame,j] of [[belly,'root',0],[band,'knee'+(s===1?'L':'R'),Math.ceil(band.d.nv*1.5)]]){
            const target=anchors.get(part)[u].clone().sub(model.piv[frame]).applyMatrix4(model.seg[frame].matrixWorld)
            assert.ok(point(part,u,j).distanceTo(target)<1e-6, id+' attachment')
          }
        }
      }
    }
  }
})

test('hip and lumbar motion preserves smooth surfaces and the common iliopsoas tendon attachments', () => {
  for (const id of ['hip_flex', 'hip_ext', 'hip_abd', 'hip_add', 'squat', 'rdl', 'tr_flex', 'tr_ext']) {
    const action = ACTIONS.find(a => a.id === id)
    for (let step = 0; step <= 20; step++) {
      pose(actionPose(action, step / 20), action.side)
      for (const p of hips) {
        assert.ok(p.pos.every(Number.isFinite))
        const n = p.geo.attributes.normal
        assert.ok(n.array.every(Number.isFinite))
        const rows = p.d.t === 's' ? Math.ceil(p.d.nv * 1.5) + 1 : 25
        const columns = p.n / rows / (p.d.t === 's' ? 2 : 1)
        // Ignore collapsed perimeter and tube seam; include the distal tendon interior.
        for (let u = 1; u < columns - 2; u++) for (let v = 2; v < rows - 3; v++) {
          const a = u * rows + v
          for (const delta of [1, rows]) {
            const b = a + delta
            const dot = n.getX(a) * n.getX(b) + n.getY(a) * n.getY(b) + n.getZ(a) * n.getZ(b)
            assert.ok(dot > 0, `${id} ${step}: ${p.d.name} side ${p.s} folds at ${u},${v}`)
          }
        }
      }
      for (const side of [-1, 1]) {
        const psoas = hips.find(p => p.s === side && p.d.name === 'psoas-major')
        const tendon = hips.find(p => p.s === side && p.d.name === 'iliopsoas-tendon')
        assert.ok(ringCentre(psoas, true).distanceTo(ringCentre(tendon)) < .002, 'proximal tendon must remain joined to psoas')
        const hip = side > 0 ? 'hipL' : 'hipR'
        const distal = new Vector3(...FEMUR_LANDMARKS.lesserTrochanter);distal.x*=side;distal.sub(model.piv[hip]).applyMatrix4(model.seg[hip].matrixWorld)
        assert.ok(ringCentre(tendon, true).distanceTo(distal) < .002, 'lesser-trochanter attachment must follow the femur')
      }
    }
  }
})
