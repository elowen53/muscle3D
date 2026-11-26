import { Triangle, Vector3 } from 'three'
import { fossaPoint, scapularPoint } from './scapula.js'
import { claviclePoint } from './clavicle.js'
import { VERTEBRAE } from './axial-skeleton.js'

// All footprints are selected once on atlas bind geometries. Axial endpoints
// retain their own vertebra/rib frame, including when the thorax flexes.
const vec = p => new Vector3(...p)
const mix = (a,b,t) => a+(b-a)*t
const fibres = 7
const tri = new Triangle(), nearest = new Vector3()

function surfacePoint(positions, indices, target, exterior) {
  const best = new Vector3()
  let min = Infinity
  for (let i=0;i<indices.length;i+=3) {
    tri.a.fromArray(positions,3*indices[i])
    tri.b.fromArray(positions,3*indices[i+1])
    tri.c.fromArray(positions,3*indices[i+2])
    tri.closestPointToPoint(target,nearest)
    const d = target.distanceToSquared(nearest)
    if (d < min) { min=d; best.copy(nearest) }
  }
  return best.addScaledVector(exterior,.00075)
}

export function scapularDesigns(model) {
  const scapula = model.scapula || model.parts.find(p=>p.s===1 && p.d.name==='scapula').d.geometry
  const clavicle = model.clavicle || model.parts.find(p=>p.s===1 && p.d.name==='clavicle').d.geometry
  const clavPos = clavicle.b.map((x,i)=>x+clavicle.o[i])
  const anterior=vec([0,0,1]), posterior=vec([0,0,-1]), postLat=vec([.45,0,-.89]).normalize()
  const superior=vec([0,1,0])
  const foot=(frame,point)=>({frame,point})
  const onBlade=(p,n)=>foot('blade',surfacePoint(scapula.b,scapula.idx,p,n))
  const bladeBand=(a,b,costal)=>u=>{
    const x=mix(a[0],b[0],u), y=mix(a[1],b[1],u)
    return onBlade(vec(fossaPoint(x,y,costal)),costal?anterior:posterior)
  }
  const onMesh=(name,target,n)=>{
    const mesh=model.body.getObjectByName(name),g=mesh.geometry
    return foot(name,surfacePoint(g.attributes.position.array,g.index.array,target,n))
  }
  const vertebra=(name,t,transverse=false)=>{
    const v=VERTEBRAE.find(item=>item.name===name), target=vec(v.center)
    target.x=transverse?.028:.002+t*.001
    target.y-=v.region==='thoracic'?.012:0
    target.z-=transverse?.036:.11
    return onMesh(name,target,transverse?postLat:posterior)
  }
  const vertebralBand=(start,end,transverse=false)=>u=>{
    const station=mix(start,end,u), i=Math.floor(station), w=station-i
    const first=vertebra(VERTEBRAE[i].name,0,transverse)
    if(w>0){first.next=vertebra(VERTEBRAE[i+1].name,0,transverse);first.w=w}
    return first
  }
  const spine=(start,end,lift=0)=>u=>{
    const f=vertebralBand(start,end)(u)
    if(lift){
      f.point.z-=lift
      if(f.next)f.next.point.z-=lift
    }
    return f
  }
  const rib=(number,row)=>{
    const frame='rib-'+number+'L', g=model.body.getObjectByName(frame).geometry
    const pos=g.attributes.position, a=Math.floor(row), t=row-a
    let best, radius=-Infinity
    for(let i=0;i<12;i++){
      const p=new Vector3().fromBufferAttribute(pos,12*a+i)
        .lerp(new Vector3().fromBufferAttribute(pos,12*(a+1)+i),t)
      const r=Math.hypot(p.x,p.z)
      if(r>radius){best=p;radius=r}
    }
    best.x+=.0014*best.x/radius; best.z+=.0014*best.z/radius
    return foot(frame,best)
  }
  const crest=(a,b)=>u=>{
    const x=mix(a,b,u), p=vec(scapularPoint(x,.010+(x+.116)*.09,-.040))
    return onBlade(p,posterior)
  }
  const occiput=onMesh('cranium',vec([.014,1.646,-.095]),posterior)
  const c7=vertebra('C7',0)
  const nuchal=u=>{
    if(u<.001)return occiput
    if(u>.999)return c7
    const p=new Vector3().lerpVectors(occiput.point,c7.point,u)
    p.x=c7.point.x+(occiput.point.x-c7.point.x)*(1-u)**2.5
    p.z+=.005*Math.sin(Math.PI*u)
    return foot('thorax',p)
  }
  const designs=[]
  function add(key,mid,label,route,origin,insertion,halfThickness,layer) {
    const O=Array.from({length:fibres},(_,i)=>origin(i/(fibres-1)))
    const I=Array.from({length:fibres},(_,i)=>insertion(i/(fibres-1)))
    const axis=new Vector3().subVectors(I[3].point,O[3].point).normalize()
    const span=p=>new Vector3().subVectors(p.at(-1).point,p[0].point).cross(axis)
    if(span(O).dot(span(I))<0) I.reverse()
    designs.push({key,mid,label,route,O,I,halfThickness,layer})
  }
  add('trap-clav','trap','上斜方肌 · 锁骨束','neck',u=>nuchal(.70*u),u=>{
    const t=mix(.66,.99,u),p=vec(claviclePoint(t))
    p.z-=.014;p.y+=.002
    return foot('clavicle',surfacePoint(clavPos,clavicle.idx,p,posterior))
  },.0085,.010)
  add('trap-ac','trap','上斜方肌 · 肩峰束','neck',u=>nuchal(mix(.70,1,u)),u=>
    onBlade(vec([mix(.180,.202,u),mix(1.481,1.472,u),mix(.016,-.021,u)]),superior),.0075,.010)
  add('trap-mid','trap','中斜方肌','back',spine(6,9.5,.0022),u=>u<.32?
    onBlade(vec([mix(.203,.180,u/.32),1.471,mix(-.022,-.038,u/.32)]),posterior):
    crest(-.024,-.116)((u-.32)/.68),.008,.013)
  add('trap-low','trap','下斜方肌','back',spine(9.5,18,.0022),crest(-.116,-.082),.0065,.012)
  add('rhom-min','rhomboid','小菱形肌','back',spine(6,7.5),bladeBand([-.113,.021],[-.116,.006],false),.0045,.003)
  add('rhom-maj','rhomboid','大菱形肌','back',spine(7.5,11.2),bladeBand([-.116,.006],[-.088,-.112],false),.0055,.003)
  add('lev','levator','肩胛提肌','levator',vertebralBand(.4,3,true),
    bladeBand([-.110,.035],[-.116,.017],false),.006,.002)
  for(let n=3;n<=5;n++) {
    add('pec-r'+n,'pec_minor','胸小肌 · 第 '+n+' 肋','chest',u=>rib(n,mix(34,38,u)),u=>
      onBlade(vec([.160,1.468-(n-3)*.002+.001*u,mix(.024,.030,u)]),vec([-.8,.6,0])),.0045,0)
  }
  // Rib 2 sends separate superior and middle slips; the middle slips span the
  // medial border continuously into the six lower slips at the inferior angle.
  const slips=[
    [1,'上',.033,.025],[2,'上',.025,.016],
    [2,'中',.016,-.016],[3,'中',-.016,-.056],
    [4,'下',-.056,-.074],[5,'下',-.072,-.084],[6,'下',-.082,-.093],
    [7,'下',-.091,-.102],[8,'下',-.100,-.110],[9,'下',-.108,-.119],
  ]
  for(const [n,region,y0,y1] of slips) {
    const medialX=y=>y>-.055?-.114:-.113+.030*(-.055-y)/.070
    const row=n===2&&region==='上'?26:30
    add('serr-'+region+n,'serratus','前锯肌'+region+'部 · 第 '+n+' 肋','costal',
      u=>rib(n,row+mix(-2,2,u)),bladeBand([medialX(y0),y0],[medialX(y1),y1],true),.0036,.001)
  }
  return designs
}
