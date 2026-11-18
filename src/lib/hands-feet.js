import { Float32BufferAttribute, LatheGeometry, Quaternion, SphereGeometry, Vector2, Vector3 } from 'three'
import { surface } from './arm-bones.js'

// Model-space metres for the left side. Rays run from thumb/hallux to digit V.
// Each row gives the metacarpal/metatarsal base, knuckle and digit joints.
const hand=[
  [[.227,.833,.005],[.247,.805,.017],[.258,.782,.022],[.266,.761,.024]],
  [[.214,.831,0],[.227,.766,.001],[.230,.732,.004],[.231,.710,.007],[.232,.691,.011]],
  [[.201,.826,-.001],[.205,.762,-.002],[.204,.723,.002],[.203,.698,.006],[.202,.678,.010]],
  [[.191,.829,0],[.185,.766,0],[.182,.730,.005],[.180,.707,.010],[.179,.689,.014]],
  [[.179,.830,.002],[.167,.777,.005],[.162,.749,.010],[.159,.732,.015],[.158,.717,.019]],
]
const foot=[
  [[.064,.034,.083],[.056,.013,.130],[.054,.012,.156],[.053,.008,.180]],
  [[.081,.041,.080],[.082,.015,.130],[.080,.014,.152],[.080,.011,.166],[.080,.009,.178]],
  [[.098,.037,.077],[.102,.014,.126],[.101,.013,.147],[.101,.010,.159],[.101,.008,.169]],
  [[.113,.031,.071],[.120,.013,.119],[.121,.012,.139],[.122,.009,.150],[.123,.008,.158]],
  [[.135,.027,.077],[.137,.012,.111],[.140,.011,.129],[.141,.009,.139],[.142,.008,.147]],
]
export const TOE_JOINTS=foot.map(row=>row[1])
export const FOREFOOT_SUPPORT=TOE_JOINTS[0]

// Cross sections of the palm and foot pad. Longitudinal position, centre
// across the limb, half width, lower and upper surfaces in the other axis.
const palm=[
  [-.874,.200,.022,-.010,.013],[-.852,.201,.030,-.013,.017],
  [-.830,.201,.035,-.014,.021],[-.806,.201,.039,-.015,.024],
  [-.783,.198,.043,-.014,.019],[-.770,.198,.040,-.013,.017],
  [-.760,.200,.035,-.009,.015],[-.753,.203,.021,-.003,.010],
  [-.750,.204,.004,.003,.006],
]
const sole=[
  [-.082,.096,.005,.014,.025],[-.075,.096,.022,.002,.043],
  [-.055,.096,.030,.0005,.061],[-.029,.096,.033,.001,.077],
  [-.006,.096,.034,.002,.082],[.021,.095,.035,.004,.075],
  [.052,.094,.039,.004,.063],[.078,.095,.046,.003,.051],
  [.103,.096,.051,.001,.039],[.122,.092,.049,.001,.032],
  [.133,.083,.037,.003,.028],[.141,.074,.023,.006,.022],
  [.145,.071,.009,.010,.017],
]
const clamp=t=>Math.max(0,Math.min(1,t))
const blend=(a,b,k)=>Math.min(a,b)-Math.max(0,k-Math.abs(a-b))**2/(4*k)

// Shape-preserving slopes round the transitions between reference sections.
// A zero slope at a local extremum keeps the sole above its contact plane.
function slopes(rows){
  return rows.map((row,i)=>row.map((_,k)=>{
    const a=rows[Math.max(0,i-1)],b=rows[Math.min(rows.length-1,i+1)]
    const left=(row[k]-a[k])/(row[0]-a[0]),right=(b[k]-row[k])/(b[0]-row[0])
    if(i===0)return right
    if(i===rows.length-1)return left
    return left*right>0?2*left*right/(left+right):0
  }))
}
const palmSlopes=slopes(palm),soleSlopes=slopes(sole)
function pad(rows,q,x,depth,isFoot){
  let i=0
  while(i<rows.length-2 && q>rows[i+1][0])i++
  const a=rows[i],b=rows[i+1],t=clamp((q-a[0])/(b[0]-a[0]))
  const tangent=isFoot?soleSlopes:palmSlopes,h=b[0]-a[0],s=t*t*(3-2*t)
  const at=k=>a[k]+s*(b[k]-a[k])+h*t*(1-t)*((1-t)*tangent[i][k]-t*tangent[i+1][k])
  const width=at(2),u=(x-at(1))/width
  let low=at(3),high=at(4)
  if(isFoot){
    // Medial longitudinal arch, with the lateral border closer to the floor.
    low+=.020*Math.exp(-((q-.045)**2)/.00135)*clamp(.46-.70*u)
  }else{
    // Thenar / hypothenar pads leave the centre of the palm slightly cupped.
    high+=.006*Math.exp(-((q+.811)**2)/.00065)*(1-Math.exp(-4*u*u))
  }
  const half=(high-low)/2,v=(depth-(high+low)/2)/half
  const cross=(Math.pow(Math.abs(u)**3+Math.abs(v)**3,1/3)-1)*Math.min(width,half)
  return Math.max(cross,rows[0][0]-q,q-rows.at(-1)[0])
}

// Rounded tapered fingers/toes. The ellipsoidal metric flattens their pads.
function digitSegments(rays,radii,footPad){
  const depthScale=footPad?1.28:1.10
  return rays.flatMap((row,ray)=>{
    const start=ray===0&&!footPad?0:1
    return row.slice(start,-1).map((p,i)=>{
      const q=row[start+i+1],taper=i/(row.length-start-1)
      const x=p[0],y=p[1],z=p[2],dx=q[0]-x,dy=(q[1]-y)*(footPad?depthScale:1),dz=(q[2]-z)*(footPad?1:depthScale)
      return {x,y,z,dx,dy,dz,len2:dx*dx+dy*dy+dz*dz,
        r:radii[ray]*(1-.27*taper),dr:-.27*radii[ray]/(row.length-start-1)}
    })
  })
}
function envelope(isFoot){
  const digits=digitSegments(isFoot?foot:hand,isFoot?[.013,.0095,.0090,.0082,.0078]:[.0105,.0094,.0097,.0091,.0080],isFoot)
  const field=(x,y,z)=>{
    let f=isFoot?pad(sole,z,x,y,true):pad(palm,-y,x,z,false)
    if(isFoot && z<.050){
      const ankle=(Math.hypot((x-.095)/.028,(y-.072)/.027,(z+.003)/.034)-1)*.027
      f=blend(f,ankle,.009)
    }else if(!isFoot && y>.775 && x>.203){
      const thenar=(Math.hypot((x-.225+.23*(y-.811))/.020,(y-.811)/.036,(z-.012)/.016)-1)*.016
      f=blend(f,thenar,.007)
    }
    if(isFoot?z<.095:y>.846)return f
    for(const s of digits){
      const px=x-s.x,py=(y-s.y)*(isFoot?1.28:1),pz=(z-s.z)*(isFoot?1:1.10)
      const t=clamp((px*s.dx+py*s.dy+pz*s.dz)/s.len2)
      const d=Math.hypot(px-t*s.dx,py-t*s.dy,pz-t*s.dz)-s.r-t*s.dr
      f=blend(f,d,.0035)
    }
    return f
  }
  const geometry=surface(field,isFoot?[.035,-.005,-.087]:[.143,.665,-.022],isFoot?[.158,.104,.194]:[.282,.882,.037],isFoot?.004:.0032)
  // Shade the actual envelope, including the webs, on the coarse display mesh.
  const p=geometry.attributes.position,n=geometry.attributes.normal,e=.0008,v=new Vector3()
  for(let i=0;i<p.count;i++){
    const x=p.getX(i),y=p.getY(i),z=p.getZ(i)
    v.set(field(x+e,y,z)-field(x-e,y,z),field(x,y+e,z)-field(x,y-e,z),field(x,y,z+e)-field(x,y,z-e)).normalize()
    n.setXYZ(i,v.x,v.y,v.z)
  }
  return geometry
}

function rayBone(start,end,radius){
  const a=new Vector3(...start),b=new Vector3(...end),axis=b.sub(a),length=axis.length()
  // Rounded head and base with a narrower shaft; leave a small joint space.
  const profile=[[0,0],[.014,.68],[.055,1],[.14,.94],[.30,.72],[.64,.68],[.83,.95],[.90,1],[.96,.81],[.988,.43],[1,0]]
  const geometry=new LatheGeometry(profile.map(([t,r])=>new Vector2(r*radius,.0005+t*(length-.001))),10)
  geometry.applyQuaternion(new Quaternion().setFromUnitVectors(new Vector3(0,1,0),axis.normalize()))
  return geometry.translate(a.x,a.y,a.z)
}

// Static morph directions express an exact sagittal rotation (sine and
// one-minus-cosine). The sole blends into the toe hinges across the ball.
function addToeBend(geometry){
  const pos=geometry.attributes.position,normal=geometry.attributes.normal
  const sine=[],cosine=[],normalSine=[],normalCosine=[]
  for(let i=0;i<pos.count;i++){
    const x=pos.getX(i),z=pos.getZ(i)
    let ray=0
    while(ray<3 && x>TOE_JOINTS[ray+1][0])ray++
    const a=TOE_JOINTS[ray],b=TOE_JOINTS[ray+1],u=clamp((x-a[0])/(b[0]-a[0]))
    const dy=pos.getY(i)-(a[1]+u*(b[1]-a[1])),dz=z-(a[2]+u*(b[2]-a[2]))
    const t=clamp((dz+.012)/.024),w=t*t*(3-2*t)
    sine.push(0,-w*dz,w*dy);cosine.push(0,-w*dy,-w*dz)
    const ny=normal.getY(i),nz=normal.getZ(i)
    normalSine.push(0,-w*nz,w*ny);normalCosine.push(0,-w*ny,-w*nz)
  }
  geometry.morphTargetsRelative=true
  geometry.morphAttributes.position=[sine,cosine].map(data=>new Float32BufferAttribute(data,3))
  geometry.morphAttributes.normal=[normalSine,normalCosine].map(data=>new Float32BufferAttribute(data,3))
  return geometry
}

let templates
export function buildHandsAndFeet(){
  if(!templates){
    templates=[
      {name:'hand-surface',segment:'wrist',cover:true,geometry:envelope(false)},
      {name:'foot-surface',segment:'ankle',cover:true,geometry:addToeBend(envelope(true))},
    ]
    for(const [rays,isFoot] of [[hand,false],[foot,true]]){
      rays.forEach((row,i)=>{
        row.slice(0,-1).forEach((p,j)=>{
          const base=isFoot?'metatarsal':'metacarpal',digit=isFoot?'toe':'finger'
          const phalanx=j===1?'proximal':j===row.length-2?'distal':'middle'
          const radius=isFoot?[.0075,.0054,.005,.0045,.0041][i]:[.006,.006,.0062,.0057,.005][i]
          templates.push({name:j===0?`${base}-${i+1}`:`${digit}-${i+1}-${phalanx}`,
            segment:isFoot?(j===0?'ankle':'toe'+(i+1)):'wrist',geometry:rayBone(p,row[j+1],radius*(j===0?1.14:1-.12*(j-1)))})
        })
      })
    }
    // Complete the two tarsal rows around the existing talus.
    for(const [name,x,y,z,rx,ry,rz,tilt] of [
      ['calcaneus',.096,.034,-.030,.025,.025,.048,.12],
      ['navicular',.083,.049,.038,.022,.013,.014,-.10],
      ['cuboid',.121,.029,.051,.016,.015,.025,0],
      ['medial-cuneiform',.065,.037,.062,.011,.014,.019,-.12],
      ['intermediate-cuneiform',.083,.041,.064,.009,.012,.015,-.12],
      ['lateral-cuneiform',.100,.038,.062,.010,.012,.015,-.12],
    ]){
      const geometry=new SphereGeometry(1,16,10),p=geometry.attributes.position
      const rounded=v=>Math.sign(v)*Math.abs(v)**(name==='calcaneus'?.85:.68)
      for(let i=0;i<p.count;i++)p.setXYZ(i,rounded(p.getX(i)),rounded(p.getY(i)),rounded(p.getZ(i)))
      geometry.computeVertexNormals()
      geometry.scale(rx,ry,rz).rotateX(tilt).translate(x,y,z)
      templates.push({name,segment:'ankle',geometry})
    }
  }
  return templates.map(spec=>({...spec,geometry:spec.geometry.clone()}))
}
