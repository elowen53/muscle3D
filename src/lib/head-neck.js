import { BufferGeometry, Float32BufferAttribute } from 'three'
import { surface } from './arm-bones.js'

// Local dimensions in millimetres above a 1.60 m datum. +Z faces anteriorly.
const datum = 1.6
const world = ([x,y,z]) => [x/1000, datum+y/1000, z/1000]
const mastoid = [57,55,-23]
export const MASTOID_TIP = world([mastoid[0],mastoid[1]-11,mastoid[2]])

// Each horizontal section gives height, half-width, occipital and facial extent.
// The first sections lie forward of the throat and define the underside of the chin.
const sections = [
  [-17,0,57,57],[-15,16,44,71],[-9,30,25,79],[0,42,4,82],
  [12,52,-13,84],[27,59,-30,84],[43,66,-60,83],[59,70,-83,83],
  [76,73,-95,82],[96,75,-101,81],[115,76,-101,82],[137,74,-96,82],
  [160,68,-85,75],[180,56,-70,62],[194,38,-51,43],[201,21,-33,24],[204,0,-5,-5],
]
const bump = (x,y) => Math.exp(-x*x-y*y)

function headSurface() {
  const vertices = [], indices = [], around = 100, rows = (sections.length-1)*6
  for (let j=0;j<=rows;j++) {
    const i=Math.min(sections.length-2,Math.floor(j/6)), u=j/6-i
    const section=sections[i].map((b,k)=>{
      const a=sections[Math.max(0,i-1)][k], c=sections[i+1][k], d=sections[Math.min(i+2,sections.length-1)][k]
      return b+.5*u*(c-a+u*(2*a-5*b+4*c-d+u*(3*b-a-3*c+d)))
    })
    const [y,width,back,front]=section
    if (j===0 || j===rows) { vertices.push(...world([0,y,front])); continue }
    for (let k=0;k<around;k++) {
      const theta=2*Math.PI*k/around, side=Math.sin(theta), face=Math.cos(theta)
      let x=width*side, z=(front+back)/2+(front-back)*face/2
      if (face>0) {
        const a=Math.abs(x), eye=(a-31)/15, lid=88.5+2.5*(1-eye*eye)
        const orbit=-7*bump(eye,(y-92)/11)+5*bump((a-30)/22,(y-105)/7)
        const eyelid=7*bump(eye,(y-92)/5.5)-4*bump(eye,(y-lid)/2.3)
        const nose=13*bump(x/10,(y-80)/24)+17*bump(x/11,(y-62)/9)+8*bump((a-10)/6,(y-60)/5)
        const cheek=8*bump((a-47)/17,(y-69)/14)
        const mouth=4*bump(x/21,(y-35)/3.5)+5*bump(x/18,(y-28)/4)-2*bump(x/21,(y-32)/2)
        z+=face*(orbit+eyelid+nose+cheek+mouth+3*bump(x/24,(y-1)/8))
      }
      // A shallow bowl inside a raised rim gives the pinna its silhouette.
      const earY=(y-80)/26, earZ=(z+13+4*earY)/13, earRadius=Math.hypot(earY,earZ)
      x+=side**5*(8*Math.exp(-1.9*earRadius**2)+8*Math.exp(-((earRadius-.75)**2)/.055))
      vertices.push(...world([x,y,z]))
    }
  }
  const ring=(row,k)=>1+(row-1)*around+(k%around)
  const top=vertices.length/3-1
  for (let k=0;k<around;k++) {
    indices.push(0,ring(1,k+1),ring(1,k),ring(rows-1,k),ring(rows-1,k+1),top)
    for (let j=1;j<rows-1;j++) {
      const a=ring(j,k), b=ring(j,k+1), c=ring(j+1,k), d=ring(j+1,k+1)
      indices.push(a,b,c,b,d,c)
    }
  }
  const geo=new BufferGeometry()
  geo.setAttribute('position',new Float32BufferAttribute(vertices,3))
  geo.setIndex(indices); geo.computeVertexNormals(); geo.computeBoundingBox(); geo.computeBoundingSphere()
  return geo
}

const oval=(x,y,z,cx,cy,cz,rx,ry,rz)=>(Math.hypot((x-cx)/rx,(y-cy)/ry,(z-cz)/rz)-1)*Math.min(rx,ry,rz)
function blend(a,b,r) {
  const h=Math.max(0,r-Math.abs(a-b))/r
  return Math.min(a,b)-r*h*h/4
}

// Two continuous dental arcades suggest the bite without modelling each tooth.
function dentalArch(x,y,z,upper) {
  const w=upper?42:40, d=upper?55:53
  const t=Math.min(Math.PI/2,Math.atan2(x/w,(z-16)/d))
  const level=(upper?28:16)+3*Math.sin(t)**2
  return oval(x,y,z,w*Math.sin(t),level,16+d*Math.cos(t),5.5,upper?7:4.5,6)
}

function cranium(x,y,z) {
  x=Math.abs(x)
  const vault=oval(x,y,z,0,111,-9,70,85,88)
  const maxilla=oval(x,y,z,0,69,48,50,41,29)
  let bone=blend(vault,maxilla,9)
  bone=blend(bone,oval(x,y,z,46,71,48,16,15,22),5)
  // Palate and alveolar process join the upper arcade to the midface.
  bone=blend(bone,oval(x,y,z,0,40,44,46,11,31),5)
  bone=blend(bone,dentalArch(x,y,z,true),4)
  bone=blend(bone,oval(x,y,z,58,72,16,7,6,40),4) // zygomatic arch
  bone=blend(bone,oval(x,y,z,...mastoid,8,13,10),5)
  bone=blend(bone,oval(x,y,z,0,85,74,9,17,12),3)
  const orbit=oval(x,y,z,30,91,71,20,17,24)
  const nose=oval(x,y,z,0,61,76,10,15,18)
  const mandibularFossa=oval(x,y,z,55,64,-14,9,6,7)
  bone=Math.max(bone,-orbit,-nose,-mandibularFossa)
  // The foramen enters the cranial cavity between the paired occipital condyles.
  bone=blend(bone,oval(x,y,z,14,32,-35,9,9,14),5)
  const canal=(Math.hypot(x/10,(z+35)/14)-1)*10
  const cavity=Math.max(oval(x,y,z,0,112,-10,60,74,77),3.5-orbit)
  return Math.max(bone,-cavity,-Math.max(canal,y-80))
}

// The body curves around the floor of the mouth. Each ramus ascends behind it.
function mandible(x,y,z) {
  x=Math.abs(x)
  const angle=Math.atan2(x/49,(z+4)/76)
  const t=Math.min(Math.PI/2,angle)
  const body=oval(x,y,z,49*Math.sin(t),5+14*Math.sin(t)**2,-4+76*Math.cos(t),7.5,13,8)
  const ramus=oval(x,y,z,49+(y-20)*.12,40,-4-(y-20)*.12,6,27,13)
  let bone=blend(body,ramus,5)
  bone=blend(bone,oval(x,y,z,55,64,-14,8,5,6),3)
  bone=blend(bone,oval(x,y,z,52,55,7,5,11,5),3)
  return blend(bone,dentalArch(x,y,z,false),4)
}

let templates
export function buildHead() {
  const bone=(field,min,max)=>surface((x,y,z)=>field(x*1000,(y-datum)*1000,z*1000)/1000,world(min),world(max),.0036)
  templates??=[
    {name:'head-surface',cover:true,geometry:headSurface()},
    {name:'cranium',geometry:bone(cranium,[-78,18,-102],[78,201,92])},
    {name:'mandible',geometry:bone(mandible,[-67,-13,-24],[67,74,86])},
  ]
  return templates.map(part=>({...part,geometry:part.geometry.clone()}))
}
