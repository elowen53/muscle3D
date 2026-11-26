import { Vector3 } from 'three'

// The rendered sweep has twelve lip vertices at each station, with its two
// ellipse axes at columns zero and three. Carry those axes with the rib.
export function createRibSections(model,frames) {
  const ribs=[],p=new Vector3(),a=new Vector3(),b=new Vector3()
  for(let n=1;n<=10;n++){
    const frame='rib-'+n+'L',mesh=model.body.getObjectByName(frame),pos=mesh.geometry.attributes.position
    const count=(pos.count-2)/12,rest=new Float64Array(9*count)
    for(let j=0;j<count;j++){
      p.set(0,0,0)
      for(let i=0;i<12;i++)p.add(a.fromBufferAttribute(pos,12*j+i))
      p.multiplyScalar(1/12)
      a.fromBufferAttribute(pos,12*j).sub(p)
      b.fromBufferAttribute(pos,12*j+3).sub(p)
      p.toArray(rest,9*j);a.add(p).toArray(rest,9*j+3);b.add(p).toArray(rest,9*j+6)
    }
    ribs.push({mesh,matrix:frames(frame,mesh),rest,posed:new Float64Array(rest.length),box:new Float64Array(6)})
  }
  return ribs
}
