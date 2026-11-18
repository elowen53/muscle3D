import * as THREE from 'three'
import { surface } from './arm-bones.js'

// Metres; +Y superior, +Z anterior. Subject proportions, not a patient scan.
// Anatomical references and limitations: docs/axial-skeleton.md.
const clamp = x => Math.max(0, Math.min(1, x))
const mix = (a,b,t) => a+(b-a)*t
const V = p => new THREE.Vector3(...p)
const ell = (x,y,z,a,b,c,rx,ry,rz) => (Math.hypot((x-a)/rx,(y-b)/ry,(z-c)/rz)-1)*Math.min(rx,ry,rz)
function capsule(x,y,z,a,b,r) {
  const dx=b[0]-a[0],dy=b[1]-a[1],dz=b[2]-a[2],px=x-a[0],py=y-a[1],pz=z-a[2]
  const t=clamp((px*dx+py*dy+pz*dz)/(dx*dx+dy*dy+dz*dz))
  return Math.hypot(px-dx*t,py-dy*t,pz-dz*t)-r
}

export const VERTEBRAE = [
  ...Array.from({length:7},(_,i)=>({name:`C${i+1}`,region:'cervical',center:[0,1.614-i*.018,-.012+.014*Math.sin(i/6*Math.PI)],width:.014+i*.0006,depth:.011,height:i===0?.009:.012})),
  ...Array.from({length:12},(_,i)=>({name:`T${i+1}`,region:'thoracic',center:[0,1.484-i*.024,-.014-.030*Math.sin(i/11*Math.PI)],width:.018+i*.00055,depth:.014+i*.0002,height:.017+i*.0004})),
  ...Array.from({length:5},(_,i)=>({name:`L${i+1}`,region:'lumbar',center:[0,1.188-i*.033,.002+.015*Math.sin(i/4*Math.PI)],width:.026+i*.001,depth:.019+i*.0004,height:.024+i*.0005})),
]
const SACRUM = {name:'sacrum',center:[0,1.018,-.012],width:.030,depth:.021,height:.016}

/** A continuous vertebra with an open canal and region-specific processes. */
export function vertebraField(spec,x,y,z) {
  const {name,region,width:w,depth:d,height:h}=spec
  const cervical=region==='cervical', lumbar=region==='lumbar', atlas=name==='C1'
  const canalZ=-d-.012, canalX=cervical?.010:.011, canalD=.009
  let f=atlas?Infinity:Math.max((Math.hypot(x/w,z/d)-1)*d,Math.abs(y)-h/2)
  // Pedicles and laminae surround the foramen; they never fill it with a sphere.
  const archZ=canalZ-.014
  for(const s of [-1,1]) {
    f=Math.min(f,capsule(x,y,z,[s*w*.64,0,-d*.55],[s*(canalX+.005),0,canalZ],.005))
    f=Math.min(f,capsule(x,y,z,[s*(canalX+.005),0,canalZ],[0,0,archZ],.0045))
    const tx=atlas?.032:lumbar?.043:cervical?.025:.037
    f=Math.min(f,capsule(x,y,z,[s*(canalX+.004),0,canalZ],[s*tx,0,canalZ+(cervical?.005:-.004)],cervical?.004:.0045))
    for(const sign of [-1,1])f=Math.min(f,ell(x,y,z,s*(canalX+.004),sign*(h/2+.001),canalZ,.005,.0045,.006))
    if(cervical)f=Math.min(f,capsule(x,y,z,[s*w*.7,0,-d*.2],[s*tx,0,canalZ+.005],.004))
  }
  if(atlas) {
    f=Math.min(f,capsule(x,y,z,[-.015,0,-.009],[0,0,.001],.004),capsule(x,y,z,[0,0,.001],[.015,0,-.009],.004))
  } else {
    const length=lumbar?.018:cervical?(name==='C7'?.024:.011):.026
    const drop=region==='thoracic'?.012:0
    f=Math.min(f,capsule(x,y,z,[0,0,archZ],[0,-drop,archZ-length],lumbar?.006:.0035))
    if(cervical&&name!=='C7')for(const s of [-1,1])f=Math.min(f,capsule(x,y,z,[0,0,archZ-length+.005],[s*.004,0,archZ-length-.001],.0025))
  }
  // Canal and paired transverse foramina are actual negative space.
  f=Math.max(f,(1-Math.hypot(x/canalX,(z-canalZ)/canalD))*canalD)
  if(cervical)for(const s of [-1,1])f=Math.max(f,.0028-Math.hypot(x-s*.021,z-(canalZ+.006)))
  if(name==='C2')f=Math.min(f,capsule(x,y,z,[0,h/2,-.006],[0,.023,-.006],.0045))
  return f
}

export function sacrumField(x,y,z) {
  const t=clamp((1.023-y)/.115), width=mix(.046,.009,t), cz=-.012-.044*Math.sin(t*Math.PI*.65)
  let f=Math.max((Math.hypot(x/width,(z-cz)/mix(.022,.008,t))-1)*.012,.903-y,y-1.026)
  for(const s of [-1,1])f=Math.min(f,ell(x,y,z,s*.035,1.005,-.019,.020,.019,.016))
  // Four paired sacral foramina, with a narrowing sacral canal behind the body.
  for(let i=0;i<4;i++)for(const s of [-1,1])f=Math.max(f,(1-Math.hypot((x-s*(.022-i*.0035))/.004,(y-(.987-i*.021))/.005))*.004)
  f=Math.max(f,(1-Math.hypot(x/.006,(z-(cz-.012))/.005))*.005)
  return f
}

// Closed elliptical sweep. Rings use a smooth frame, with planar end caps.
function sweep(points,width,depth,steps=40) {
  const curve=new THREE.CatmullRomCurve3(points.map(V)), frames=curve.computeFrenetFrames(steps,false)
  const positions=[],indices=[],sides=12
  for(let j=0;j<=steps;j++) {
    const c=curve.getPointAt(j/steps), n=frames.normals[j], b=frames.binormals[j]
    for(let a=0;a<sides;a++) {
      const angle=2*Math.PI*a/sides
      positions.push(...c.clone().addScaledVector(n,width*Math.cos(angle)).addScaledVector(b,depth*Math.sin(angle)).toArray())
    }
  }
  for(let j=0;j<steps;j++)for(let a=0;a<sides;a++) {
    const p=j*sides+a,q=j*sides+(a+1)%sides,r=p+sides,t=q+sides
    indices.push(p,q,r,q,t,r)
  }
  for(const j of [0,steps]) {
    const c=positions.length/3;positions.push(...curve.getPointAt(j/steps).toArray())
    for(let a=0;a<sides;a++) {
      const p=j*sides+a,q=j*sides+(a+1)%sides
      indices.push(...(j===0?[c,q,p]:[c,p,q]))
    }
  }
  const geometry=new THREE.BufferGeometry()
  geometry.setAttribute('position',new THREE.Float32BufferAttribute(positions,3));geometry.setIndex(indices)
  geometry.computeVertexNormals();geometry.computeBoundingSphere()
  return geometry
}

export function ribLandmarks(number,side=1) {
  const v=VERTEBRAE[number+6], [,,z]=v.center,y=v.center[1]
  const width=[.080,.108,.130,.145,.155,.159,.155,.148,.139,.128,.110,.084][number-1]
  const endY=[1.467,1.433,1.405,1.377,1.35,1.325,1.302,1.278,1.255,1.233,1.215,1.192][number-1]
  const endX=number<8?.055:mix(.065,.105,(number-8)/4)
  const endZ=number>10?.015:.080
  return [[v.width*.86,y,z-.004],[.037,y,z-v.depth-.016],[width*.65,y-.012,-.083],[width,y-.033,-.014],[endX,endY,endZ]].map(([x,y,z])=>[x*side,y,z])
}

export function buildRibGeometry(number, side=1) {
  return sweep(ribLandmarks(number, side), number===1?.004:.003, number===1?.006:.005)
}

let templates
function getTemplates() {
  if(!templates) {
    // Six regional prototypes avoid 24 expensive implicit-surface extractions
    // on first render. C1, C2 and C7 retain their special morphology; ordinary
    // cervical, thoracic and lumbar vertebrae scale to their own body dimensions.
    const prototypes=new Map()
    templates=VERTEBRAE.map(spec=>{
      const key=['C1','C2','C7'].includes(spec.name)?spec.name:spec.region
      if(!prototypes.has(key))prototypes.set(key,{spec,geometry:surface((...p)=>vertebraField(spec,...p),[-.051,-.026,-.094],[.051,.032,.029],.0018)})
      const base=prototypes.get(key)
      return {spec,geometry:base.geometry.clone().scale(spec.width/base.spec.width,spec.height/base.spec.height,spec.depth/base.spec.depth)}
    })
    for(const {geometry} of prototypes.values())geometry.dispose()
  }
  return templates
}

/** Rigid bones; only discs and costal cartilages interpolate attachment frames. */
export function createAxialSkeleton(boneMaterial) {
  const group=new THREE.Group();group.name='axial-skeleton'
  const cartilageMaterial=new THREE.MeshStandardMaterial({color:0x94b7bd,roughness:.8})
  const rigid=[],soft=[],vertebrae=new Map(),frames=new Map()
  const add=(name,geometry,material=boneMaterial)=>{
    const mesh=new THREE.Mesh(geometry,material);mesh.name=name;mesh.userData.bone=name;mesh.userData.axial=true
    mesh.castShadow=true;mesh.receiveShadow=true;group.add(mesh);return mesh
  }
  for(const {spec,geometry} of getTemplates()) {
    const geo=geometry.clone().translate(...spec.center),mesh=add(spec.name,geo)
    rigid.push({mesh,anchor:spec.center});vertebrae.set(spec.name,mesh)
  }
  rigid.push({mesh:add('sacrum',surface(sacrumField,[-.060,.898,-.080],[.060,1.030,.016],.002)),anchor:[0,.98,0]})
  const coccyx=sweep([[0,.906,-.054],[0,.894,-.050],[0,.882,-.043],[0,.873,-.035]],.0045,.006,16)
  rigid.push({mesh:add('coccyx',coccyx),anchor:[0,.98,0]})
  const deform=(mesh,anchorA,anchorB,weight)=>soft.push({mesh,anchorA,anchorB,rest:mesh.geometry.attributes.position.array.slice(),weight})
  const discSpecs=[...VERTEBRAE,SACRUM]
  for(let i=1;i<24;i++) {
    const upper=discSpecs[i],lower=discSpecs[i+1],positions=[],indices=[],weights=[]
    const top=upper.center[1]-upper.height/2,bottom=lower.center[1]+lower.height/2,na=32,nv=4
    for(let j=0;j<=nv;j++)for(let a=0;a<na;a++) {
      const t=j/nv,angle=a/na*2*Math.PI,bulge=1+.035*Math.sin(Math.PI*t)
      positions.push(Math.cos(angle)*mix(upper.width,lower.width,t)*bulge,mix(top,bottom,t),mix(upper.center[2],lower.center[2],t)+Math.sin(angle)*mix(upper.depth,lower.depth,t)*bulge);weights.push(t)
    }
    for(let j=0;j<nv;j++)for(let a=0;a<na;a++) {
      const p=j*na+a,q=j*na+(a+1)%na;indices.push(p,q,p+na,q,q+na,p+na)
    }
    for(const j of [0,nv]) {
      const c=positions.length/3;positions.push(0,j===0?top:bottom,j===0?upper.center[2]:lower.center[2]);weights.push(j/nv)
      for(let a=0;a<na;a++){const p=j*na+a,q=j*na+(a+1)%na;indices.push(...(j===0?[c,q,p]:[c,p,q]))}
    }
    const geo=new THREE.BufferGeometry();geo.setAttribute('position',new THREE.Float32BufferAttribute(positions,3));geo.setIndex(indices);geo.computeVertexNormals()
    deform(add(`disc-${upper.name}-${lower.name==='sacrum'?'S1':lower.name}`,geo,cartilageMaterial),upper.center,lower===SACRUM?[0,.98,0]:lower.center,weights)
  }
  // Sternum body meets the existing manubrium at the sternal angle.
  const shape=new THREE.Shape();shape.moveTo(-.014,1.432);shape.lineTo(.014,1.432);shape.lineTo(.016,1.33);shape.lineTo(.011,1.304);shape.lineTo(-.011,1.304);shape.lineTo(-.016,1.33);shape.closePath()
  const sternum=new THREE.ExtrudeGeometry(shape,{depth:.009,bevelEnabled:true,bevelSize:.0015,bevelThickness:.0015,bevelSegments:2,steps:1})
  const pos=sternum.attributes.position
  for(let i=0;i<pos.count;i++)pos.setZ(i,pos.getZ(i)+.083+(1.432-pos.getY(i))*.025)
  sternum.computeVertexNormals()
  const thorax=[0,1.40,0]
  rigid.push({mesh:add('sternum-body',sternum),anchor:thorax})
  rigid.push({mesh:add('xiphoid',sweep([[0,1.305,.088],[0,1.290,.085],[0,1.279,.078]],.004,.003,12)),anchor:thorax})
  for(let number=1;number<=12;number++)for(const s of [-1,1]) {
    const side=s>0?'L':'R',points=ribLandmarks(number,s),anchor=VERTEBRAE[number+6].center
    const mesh=add(`rib-${number}${side}`,buildRibGeometry(number,s))
    rigid.push({mesh,anchor})
    const start=points.at(-1)
    const end=number<=7?[s*(number===1?.019:.014),start[1],number===1?.072:.088]:number<=10?ribLandmarks(number-1,s).at(-1):[start[0]+s*.006,start[1]-.004,start[2]+.006]
    const target=number<=7?thorax:number<=10?VERTEBRAE[number+5].center:anchor
    const middle=start.map((v,k)=>mix(v,end[k],.5)+(k===1&&number>7?.003:0))
    const cartilage=add(`costal-cartilage-${number}${side}`,sweep([start,middle,end],.003,.004,16),cartilageMaterial)
    const weights=Array.from({length:17*12+2},(_,i)=>i<17*12?Math.floor(i/12)/16:i===17*12?0:1)
    deform(cartilage,anchor,target,weights)
  }
  const p=new THREE.Vector3(),q=new THREE.Vector3()
  function update(frameAt) {
    frames.clear()
    const frame=anchor=>{
      const key=anchor.join(',');if(!frames.has(key))frames.set(key,frameAt(anchor));return frames.get(key)
    }
    for(const item of rigid) {
      item.mesh.matrixAutoUpdate=false;item.mesh.matrix.copy(frame(item.anchor));item.mesh.matrixWorldNeedsUpdate=true
    }
    for(const {mesh,anchorA,anchorB,rest,weight} of soft) {
      const a=frame(anchorA),b=frame(anchorB),attribute=mesh.geometry.attributes.position
      for(let i=0;i<attribute.count;i++) {
        p.fromArray(rest,i*3);q.copy(p).applyMatrix4(b);p.applyMatrix4(a).lerp(q,weight[i]);attribute.setXYZ(i,p.x,p.y,p.z)
      }
      attribute.needsUpdate=true;mesh.geometry.computeVertexNormals();mesh.geometry.computeBoundingSphere()
    }
  }
  return {group,rigid,soft,vertebrae,update}
}
