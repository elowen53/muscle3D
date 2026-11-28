import { Vector3 } from 'three'
import { armBoneField } from './arm-bones.js'
import { scapulaField } from './scapula.js'
import { LOFT_ROWS as rows } from './shoulder-loft.js'

// Probe the actual rounded section on and between guide fibres. All movement
// is applied to the fibre lattice; caps remain attached to their original bones.
const fibres = 7, stride = rows+1
const shift = new Float64Array(fibres*stride*3)
const depth = new Float64Array(fibres*stride)
const normal = new Vector3(), tangent = new Vector3(), probe = new Vector3(), direction = new Vector3()
const falloff = Float64Array.from({ length: 6 }, (_, i) => Math.exp(-.17*i*i))
const humerus = (x,y,z) => armBoneField('humerus',x,y,z)

export function sampleSdf(sdf, x, y, z) {
  const fx = (x-sdf.x0)/sdf.step, fy = (y-sdf.y0)/sdf.step, fz = (z-sdf.z0)/sdf.step
  const ix=Math.floor(fx), iy=Math.floor(fy), iz=Math.floor(fz)
  if(ix<0 || iy<0 || iz<0 || ix>=sdf.nx-1 || iy>=sdf.ny-1 || iz>=sdf.nz-1) return .06
  const tx=fx-ix, ty=fy-iy, tz=fz-iz, sy=sdf.nx, sz=sy*sdf.ny, b=iz*sz+iy*sy+ix, a=sdf.data
  const v00=a[b]+tx*(a[b+1]-a[b]), v10=a[b+sy]+tx*(a[b+sy+1]-a[b+sy])
  const v01=a[b+sz]+tx*(a[b+sz+1]-a[b+sz]), v11=a[b+sz+sy]+tx*(a[b+sz+sy+1]-a[b+sz+sy])
  const lo=v00+ty*(v10-v00)
  return lo+tz*(v01+ty*(v11-v01)-lo)
}

function contact(d, r, u, h, table, arm, inverse, relative) {
  const f=Math.min(fibres-2,Math.floor(u)), frac=u-f
  probe.lerpVectors(d.fibres[f].live[r],d.fibres[f+1].live[r],frac).addScaledVector(normal,h)
  if(arm) probe.applyMatrix4(inverse)
  const x=probe.x,y=probe.y,z=probe.z
  if(sampleSdf(table,x,y,z)>.0035)return
  const field=arm?humerus:scapulaField
  const sdf=field(x,y,z)
  if(sdf>.00012)return
  const e=.00018
  direction.set(field(x+e,y,z)-field(x-e,y,z),field(x,y+e,z)-field(x,y-e,z),
    field(x,y,z+e)-field(x,y,z-e)).normalize()
  if(arm) direction.transformDirection(relative)
  const along=direction.dot(tangent)
  direction.addScaledVector(tangent,-along)
  const length=direction.length()
  if(length<.1)return
  direction.multiplyScalar(1/length)
  const distance=Math.min(.006,(.00032-sdf)/Math.max(.35,length))
  // A contact between fibres is shared by both ends of that transverse segment.
  for(let i=f;i<=Math.ceil(u);i++){
    const k=i*stride+r
    if(distance<=depth[k])continue
    depth[k]=distance
    shift[3*k]=direction.x;shift[3*k+1]=direction.y;shift[3*k+2]=direction.z
  }
}

export function clearRoundedCuff(d, normals, thickness, tables, inverse, relative) {
  for(let pass=0;pass<4;pass++){
    depth.fill(0)
    for(let r=1;r<rows;r++){
      normal.set(normals[3*r],normals[3*r+1],normals[3*r+2])
      tangent.subVectors(d.fibres[3].live[r+1],d.fibres[3].live[r-1]).normalize()
      for(let j=0;j<=2*(fibres-1);j++){
        const u=j*.5, fraction=u/(fibres-1), h=2*thickness[r]*Math.sqrt(fraction*(1-fraction))
        for(let lip=-1;lip<=1;lip+=2){
          contact(d,r,u,lip*h,tables.scapula,false,inverse,relative)
          contact(d,r,u,lip*h,tables.humerus,true,inverse,relative)
          if(h===0)break
        }
      }
    }
    let any=false
    for(let f=0;f<fibres;f++)for(let r=1;r<rows;r++){
      let max=0,dx=0,dy=0,dz=0
      for(let i=Math.max(0,f-3);i<=Math.min(fibres-1,f+3);i++)for(let j=Math.max(1,r-5);j<=Math.min(rows-1,r+5);j++){
        const k=i*stride+j, amount=depth[k]*falloff[Math.abs(r-j)]*falloff[Math.abs(f-i)]
        if(amount<=0)continue
        max=Math.max(max,amount)
        dx+=amount*shift[3*k];dy+=amount*shift[3*k+1];dz+=amount*shift[3*k+2]
      }
      const n=Math.hypot(dx,dy,dz)
      if(n===0)continue
      any=true
      const p=d.fibres[f].live[r], scale=max/n
      p.x+=dx*scale;p.y+=dy*scale;p.z+=dz*scale
    }
    if(!any)return
  }
}
