import { iliacPoint } from './pelvis.js'

// Each transverse row runs posterior to anterior. Both sheets use the
// same oblique myofascial junction and the same femoral frame there.
export function tensorFasciaeLatae(curve) {
  const origin=[
    iliacPoint(1.065,.051,.006), iliacPoint(1.053,.058,.006),
    iliacPoint(1.038,.064,.006), iliacPoint(1.014,.069,.006),
  ]
  const junction=[[.193,.870,.006],[.195,.850,.023],[.198,.825,.041]]
  const gerdy=[[.1343,.461,.010],[.1312,.459,.017],[.125,.457,.024]]

  function sheet(name,rows,thickness,options) {
    const columns=new Map()
    return {
      t:'s',name,O:rows[0],I:rows.at(-1),T:thickness,nu:12,
      ax:[.095,0],wrap:false,oriented:true,...options,
      path(u,v){
        if(!columns.has(u))columns.set(u,rows.map(row=>curve(row,u)))
        return curve(columns.get(u),v)
      },
    }
  }
  return [
    // Spread the rotation along the short belly so the anterior fibres
    // can shorten smoothly when the thigh approaches the pelvis.
    sheet('tensor-fasciae-latae',[
      origin,
      [[.169,1.016,.040],[.166,.998,.055],[.151,.981,.066]],
      [[.183,.970,.026],[.178,.955,.048],[.162,.941,.064]],
      [[.188,.917,.011],[.185,.900,.036],[.171,.885,.055]],
      junction,
    ],.0112,{nv:24,t0:.08,t1:.26,stops:[[0,'root',.4],[1,'hip']]}),
    sheet('iliotibial-tract',[
      junction,
      [[.185,.835,-.008],[.205,.810,.014],[.209,.787,.040]],
      [[.180,.760,-.007],[.207,.750,.018],[.212,.742,.039]],
      [[.168,.687,-.005],[.194,.682,.021],[.203,.677,.040]],
      [[.151,.606,-.005],[.164,.604,.016],[.170,.602,.038]],
      [[.139,.538,-.008],[.147,.538,.008],[.148,.538,.025]],
      [[.135,.503,-.009],[.139,.503,.005],[.136,.503,.018]],
      [[.135,.480,.003],[.139,.480,.012],[.132,.480,.022]],
      gerdy,
    ],.0024,{
      nv:40,t0:.02,t1:.02,mod:()=>({h:1,t:1}),
      // The distal femoral tether holds the band above the joint line.
      stops:[[0,'hip'],[.75,'hip'],[1,'knee']],
    }),
  ]
}
