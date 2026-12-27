'use strict';
// Millimetres. Plate underside Y=0. +Z points away from the USB ports. X is the jaw axis.
const T=THREE, V=(...args)=>new T.Vector3(...args), rad=Math.PI/180;
const optics=[
 {id:'261443062945',fx:604.57666,fy:603.76514,cx:324.49603,cy:256.94839},
 {id:'261143060065',fx:607.06641,fy:606.63599,cx:324.80930,cy:242.53925}
];
const presets=[
 [[78,46,-10,36],[104,80,-34,25]],
 [[100,65,0,33],[100,65,0,33]],
 [[78,47,0,47],[85,50,16,43]]
]
function initial(n=0){
 return {version:1,thick:4,hole:6,pcd:50,bore:31,adapter:16.5,grip:130,jaw:15,reach:16,hubDepth:49,hubTop:12,post:150,postTop:142,gap:15,swap:false,
  cams:presets[n].map(([radius,drop,yaw,pitch],i)=>({radius,drop,yaw,pitch,lock:true,shift:32.5,usb:i?14:26,elbow:!!i}))}
}
const ink=0x28343d, rubber=0x19222a, alu=0xd2d8db, white=0xf4f6f7, steel=0x909ca6,
      cyan=0x169b92, warm=0xed873e, navy=0x355165, red=0xc93940, pink=0xff365b;
const materials=new Map();
function mat(c){
 if(!materials.has(c))materials.set(c,new T.MeshStandardMaterial({
  color:c,roughness:.60,metalness:[alu,steel].includes(c)?.45:.09,side:T.DoubleSide}));
 return materials.get(c)
}
function place(parent,obj,x=0,y=0,z=0){parent.add(obj);obj.position.set(x,y,z);return obj}
function group(parent,...xyz){return place(parent,new T.Group(),...xyz)}
function mesh(parent,g,c,...xyz){return place(parent,new T.Mesh(g,mat(c)),...xyz)}
function box(p,c,x,y,z,w,h,d){return mesh(p,new T.BoxGeometry(w,h,d),c,x,y,z)}
function cyl(p,c,x,y,z,r,h,axis='y',n=48){
 let o=mesh(p,new T.CylinderGeometry(r,r,h,n),c,x,y,z);
 if(axis==='x')o.rotation.z=-Math.PI/2;if(axis==='z')o.rotation.x=Math.PI/2;return o
}
function round(p,c,x,y,z,w,h,d,r,holes=[]){
 let s=new T.Shape(),u=w/2,v=h/2;
 s.moveTo(-u+r,-v);s.lineTo(u-r,-v);s.absarc(u-r,-v+r,r,-Math.PI/2,0);
 s.lineTo(u,v-r);s.absarc(u-r,v-r,r,0,Math.PI/2);s.lineTo(-u+r,v);
 s.absarc(-u+r,v-r,r,Math.PI/2,Math.PI);s.lineTo(-u,-v+r);
 s.absarc(-u+r,-v+r,r,Math.PI,Math.PI*1.5);
 for(const [hx,hy,hr,hh] of holes){
  const hole=new T.Path()
  if(hh){
   hole.moveTo(hx-hr,hy-hh);hole.lineTo(hx-hr,hy+hh);hole.lineTo(hx+hr,hy+hh)
   hole.lineTo(hx+hr,hy-hh);hole.closePath()
  }else hole.absarc(hx,hy,hr,0,-2*Math.PI,true)
  s.holes.push(hole)
 }
 return mesh(p,new T.ExtrudeGeometry(s,{depth:d,bevelEnabled:false,curveSegments:10}),c,x,y,z-d/2)
}
function beam(p,c,a,b,w,d){
 const dir=b.clone().sub(a),m=a.clone().lerp(b,.5)
 const o=box(p,c,m.x,m.y,m.z,w,dir.length()+.6,d)
 o.quaternion.setFromUnitVectors(V(0,1,0),dir.normalize());return o
}
function cable(p,c,r,points){
 return mesh(p,new T.TubeGeometry(new T.CatmullRomCurve3(points.map(a=>V(...a))),30,r,10,false),c)
}
const decodeArray=(t,A)=>new A(Uint8Array.from(atob(t),c=>c.charCodeAt(0)).buffer)
function cad(data){
 return data.map(([i,positions,normals,indices])=>{
  const g=new T.BufferGeometry()
  g.setAttribute('position',new T.BufferAttribute(Float32Array.from(decodeArray(positions,Int16Array),v=>v/100),3))
  g.setAttribute('normal',new T.BufferAttribute(decodeArray(normals,Int8Array),3,true))
  g.setIndex(new T.BufferAttribute(decodeArray(indices,Uint16Array),1))
  g.userData.fixed=true;return [i,g]
 })
}
const wrist=cad(parts.fr),gripper=cad(parts.ep)
function lights(scene){
 scene.add(new T.HemisphereLight(0xfcfdff,0xc7d0da,1.65))
 for(const [x,y,z,p] of [[-130,230,130,2],[120,40,-40,1],[30,90,-150,.5]]){
  place(scene,new T.DirectionalLight(0xfffcf4,p),x,y,z)
 }
}
function projection(cam,k){
 const near=2,far=2000
 cam.projectionMatrix.makePerspective(-near*k.cx/k.fx,near*(640-k.cx)/k.fx,near*k.cy/k.fy,-near*(480-k.cy)/k.fy,near,far)
 cam.projectionMatrixInverse.copy(cam.projectionMatrix).invert()
}
function project(cam,point){
 const q=point.clone().project(cam)
 return {x:(1+q.x)*320,y:(1-q.y)*240,inside:Math.abs(q.x)<=1&&Math.abs(q.y)<=1&&Math.abs(q.z)<=1}
}
function center(p,cam,k){
 const dy=p.grip-cam.drop
 if(cam.lock){
  // A is rolled 180° about its optical axis, so its vertical principal-point correction reverses.
  const off=(cam===p.cams[0]?-1:1)*Math.atan((k.cy-240)/k.fy)
  cam.pitch=Math.atan2(dy,cam.radius)/rad+off/rad
  cam.shift=32.5+(k.cx-320)*Math.hypot(dy,cam.radius)*Math.cos(off)/k.fx
 }
}
function makeScene(p){
 const scene=new T.Scene(), structure=group(scene), fixed=group(scene), rack=group(scene), wires=group(scene), guides=group(scene)
 const collision=[],obstacles=[],tests=[[],[],[]],camData=[],marker=V(0,-p.grip,0)
 const hit=(o,name)=>{collision.push({o,name});return o}
 const obstacle=(o,name)=>{obstacles.push({o,name});return o}
 lights(scene)
 // End casting (last two links from the FR5 STEP), load cell and metal adapter.
 const motor=group(fixed,0,p.thick+42,0);motor.rotation.x=Math.PI/2
 for(const [i,g] of wrist)mesh(motor,g,i===36?alu:i===32?white:i===31?red:steel)
 const stack=(bottom,h,r,c)=>cyl(fixed,c,0,bottom+h/2,0,r,h)
 stack(p.thick,8,31.5,steel);stack(p.thick+8,11,40,alu);stack(p.thick+19,2,39,ink)
 stack(p.thick+21,12,40,alu);stack(p.thick+33,9,31.5,steel)
 stack(-p.adapter,p.adapter*.38,40,alu);stack(-p.adapter*.62,.8,39.5,rubber)
 stack(-p.adapter*.62+.8,p.adapter*.62-.8,40,alu)
 for(let i=0;i<8;i++){
  const a=i*Math.PI/4
  cyl(fixed,steel,35.5*Math.sin(a),-p.adapter-.6,35.5*Math.cos(a),2.7,1.2)
 }
 // Interface. The 8-hole PCD belongs to the old plate, not the bare FR5.
 const holes=[[0,0,p.bore/2]]
 for(let i=0;i<8;i++){
  const a=i*Math.PI/4
  holes.push([p.pcd/2*Math.sin(a),p.pcd/2*Math.cos(a),p.hole/2])
 }
 const edge=Math.min(31.5-(p.pcd+p.hole)/2,(p.pcd-p.hole-p.bore)/2)
 round(structure,navy,0,p.thick/2,0,63,104,p.thick,8,edge>0?holes:holes.slice(0,1)).rotation.x=-Math.PI/2
 // Matched 87 mm gripper model. The finger extensions and plug are proxies.
 const ep=group(fixed,0,-p.adapter-72,0);ep.rotation.x=Math.PI
 for(const [i,g] of gripper)mesh(ep,g,i===3?0x40474a:i===4?0x50c5fa:i===10?steel:i<3?ink:0x333a42)
 const y=-p.grip, top=-p.adapter-87
 for(const s of [-1,1]){
  const x=s*(p.jaw/2+2.5)
  const jaw=group(fixed,x,y,0)
  box(jaw,0x343d42,0,(top-y-4)/2,0,5,top-y+4,9)
  box(jaw,rubber,0,1,0,5.3,10,9.5)
  box(jaw,ink,s*2,top-y-2.6,-s*4.5,10,5.6,19)
  cyl(jaw,steel,s*5,top-y-2.6,-s*9,1.9,5.5)
  for(const h of [0,5,10])for(const dx of [-1.4,1.4])tests[0].push(side=>V(x+dx,y+h,side*(h===10?4.6:4.85)))
 }
 cable(wires,rubber,2.75,[[35,-p.adapter-29,0],[58,-p.adapter-28,0],[76,-16,1],[89,27,0],[80,86,-1]])
 // Mid-grip on the red overmould. Both pads and the red body end 4 mm below the grip.
 const plug=group(fixed,0,y,0), neck=p.reach-10
 round(plug,pink,0,0,0,p.jaw,8,2*neck,1.2)
 round(plug,steel,0,0,-p.reach+5,12,4.5,10,.45)
 round(plug,0x626d78,0,0,-p.reach-.04,10.8,3.6,.1,.4)
 box(plug,0x276694,0,-.7,-p.reach-.16,10,1.4,.22)
 for(let i of [-1,1])box(plug,ink,i*3,2.28,-p.reach+5,1.8,.08,2.6)
 cyl(plug,0xdb345b,0,0,neck+2,3,4,'z')
 cable(plug,white,1.65,[[0,0,neck+4],[0,0,neck+13],[1,-1,neck+21],[2,-3,neck+31]])
 for(const dx of [-4,0,4])for(const z of [-neck+.8,-neck/2,0,neck-.8])tests[1].push(()=>V(dx,y+4.1,z))
 for(const dx of [-4,0,4])for(const z of [-p.reach+1,-p.reach+8])tests[1].push(()=>V(dx,y+2.4,z))
 // Hub front plane, target port at X=0. The other ports are visual proxies.
 const face=-p.reach-p.gap, depth=p.hubDepth, h=p.hubTop
 rack.position.set(0,y,face)
 const hub=group(rack)
 round(hub,alu,16,0,-(depth+12)/2,156,2*h,depth-12,2.3)
 const portHole=[[-16,0,7.5,3.1]]
 round(hub,alu,16,0,-6.2,156,2*h,11.6,2.3,portHole)
 round(hub,0xe5eaec,16,0,-.2,155,2*h-1,.4,2,portHole)
 box(hub,0x152330,0,0,-11.8,15,6.2,.3)
 box(hub,0x0c638f,0,-2.7,-6.2,12.3,.6,11.2)
 for(const x of [-32,32,65]){
  const w=x===-32?10:15,b=x===-32?4:6
  round(hub,ink,x,0,.46,w,b,.55,x===-32?1.8:.6)
  if(x!==-32)box(hub,0x136eaa,x,-1,.76,12.4,1.8,.3)
 }
 for(const dx of [-9,-5,0,5,9])for(const dy of [-4.3,4.3])tests[2].push(()=>V(dx,y+dy,face+.06))
 for(const dx of [-9,9])for(const dy of [-2,0,2])tests[2].push(()=>V(dx,y+dy,face+.06))
 obstacle(hub,'分线器')
 obstacle(box(rack,red,0,-h-22,-depth+6,420,44,17),'横梁')
 obstacle(box(rack,0xb6323d,0,-h-46.5,-depth-36,420,5,110),'托盘')
 for(const s of [-1,1]){
  const x=s*p.post,topOfPost=p.postTop-47
  obstacle(cyl(rack,red,x,(topOfPost-85)/2,-depth,8,topOfPost+85),'立柱')
  obstacle(cyl(rack,red,x,(topOfPost-85)/2,-depth-78,8,topOfPost+85),'立柱')
  const tube=mesh(rack,new T.TorusGeometry(39,8,10,32,Math.PI),red,x,topOfPost,-depth-39)
  tube.rotation.y=Math.PI/2;obstacle(tube,'弯管')
 }
 const grid=new T.GridHelper(560,28,0x9aabaf,0xb9c8cc)
 grid.position.y=y-89;grid.material.transparent=true;grid.material.opacity=.47;guides.add(grid)
 for(let i=0;i<2;i++){
  const c=p.cams[i], k=optics[p.swap?1-i:i], s=i?1:-1, color=i?warm:cyan, name=i?'B':'A'
  center(p,c,k)
  const arm=group(structure);arm.rotation.y=(i?0:Math.PI)+c.yaw*rad
  // shift is measured in the camera's own right direction. Keep the arm upright.
  const shift=s*c.shift
  const mount=group(arm,shift,-c.drop,c.radius)
  mount.rotation.set(-c.pitch*rad,0,i?0:Math.PI)
  const body=hit(group(mount),name+' 机身')
  round(body,alu,0,0,12.5,90,25,25,12.4)
  round(body,0x101820,0,0,-.05,88,23,.6,11.4)
  for(const [x,r] of [[-32.5,4.2],[-17.5,6.5],[11.5,6.1],[32.5,6.4]]){
   cyl(body,0x364650,x,0,-.48,r,.4,'z')
   cyl(body,0x111b28,x,0,-.8,r*.75,.4,'z')
   cyl(body,x===-32.5?color:0x466983,x,0,-1.1,r*.43,.4,'z')
   cyl(body,0xa9dbef,x-1,1,-1.33,.6,.15,'z',14)
  }
  for(const y0 of [-12.5,12.5])for(let j=-9;j<=9;j++)box(body,ink,3.1*j,y0,13,1.55,.35,9)
  const back=hit(group(mount),name+' 背座')
  round(back,color,0,0,27.5,58,15,5,3,[[-22.5,0,1.7],[22.5,0,1.7]])
  for(const dx of [-22.5,22.5]){
   cyl(back,steel,dx,0,31.3,3,2.6,'z')
   cyl(back,ink,dx,0,32.68,1.45,.2,'z',6)
  }
  // Two narrow webs behind the back face leave the top grille and side port open.
  const e=c.pitch*rad, bz=c.radius+25*Math.cos(e)+12.5*Math.abs(Math.sin(e))+11, by=-c.drop+29*Math.sin(e)
  const connector=hit(group(mount),name+' USB')
  box(connector,rubber,45+c.usb/2,0,13,c.usb,12,13)
  if(c.elbow)cyl(connector,ink,45+c.usb-4,0,23,5,18,'z')
  const cx=45+c.usb, backZ=c.elbow?30:13
  const lead=group(wires);lead.rotation.copy(arm.rotation)
  const w=group(lead,shift,-c.drop,c.radius);w.rotation.x=mount.rotation.x
  const leadTube=cable(w,rubber,2.6,[[s*(cx-(c.elbow?4:0)),0,backZ],[s*(cx+(c.elbow?-4:16)),1,backZ+(c.elbow?16:1)],[s*(cx+18),15,49],[s*(cx+15),45,66],[s*30,68,82]])
  leadTube.userData.usb=name
  const base=group(arm)
  const upper=p.thick/2
  const ribs=[]
  for(const dx of [-12,12]){
   const x=shift+dx
   const root=V(dx,upper,47).applyAxisAngle(V(0,1,0),-c.yaw*rad)
   const end=V(x,upper,bz)
   ribs.push([root,end])
   const mid=root.clone().lerp(end,.5)
   const rail=hit(box(base,color,mid.x,upper,mid.z,11,10,root.distanceTo(end)+2),name+' 梁')
   rail.rotation.y=Math.atan2(x-root.x,bz-root.z)
   hit(box(base,color,x,(upper+by)/2,bz,9,Math.abs(by-upper)+8,10),name+' 立筋')
   const z0=c.radius+28*Math.cos(e)
   hit(box(base,color,x,by,(z0+bz)/2,9,6,bz-z0+1),name+' 座筋')
   const length=Math.min(16,(upper-by)*.48)
   hit(beam(base,color,end.clone().lerp(root,length/root.distanceTo(end)),V(x,upper-length,bz),7,6),name+' 角撑')
  }
  const r0=ribs[0][0].clone().lerp(ribs[0][1],.47),r1=ribs[1][0].clone().lerp(ribs[1][1],.47)
  hit(box(base,color,(r0.x+r1.x)/2,upper,(r0.z+r1.z)/2,25,8,6),name+' 腹板')
  hit(box(base,color,shift,upper,bz,34,10,10),name+' 连接梁')
  hit(box(base,color,shift,by,bz,32,7,10),name+' 下梁')
  const cam=place(mount,new T.PerspectiveCamera(),-32.5,0,0)
  projection(cam,k)
  const anchor=place(arm,new T.Object3D(),shift,9,bz)
  camData.push({cam,anchor,k,color,name,s,mount,body})
 }
 scene.updateMatrixWorld(true)
 // Skip the nominal glass in front of the pinhole in both the projection and ray tests.
 const ray=new T.Raycaster();ray.near=2
 for(const d of camData){
  const {cam,k,color,s}=d,origin=cam.getWorldPosition(V())
  cam.updateMatrixWorld()
  const corners=[[-1,-1],[-1,1],[1,1],[1,-1]].map(([x,y])=>V(x,y,.1).unproject(cam).sub(origin).normalize().multiplyScalar(origin.distanceTo(marker)*1.08).add(origin))
  const seg=[]
  corners.forEach((q,i)=>seg.push(origin,q,q,corners[(i+1)%4]))
  const frustum=new T.LineSegments(new T.BufferGeometry().setFromPoints(seg),new T.LineBasicMaterial({color,transparent:true,opacity:.56}))
  frustum.name='frustum';guides.add(frustum)
  const pos=project(cam,marker)
  d.pixel=pos
  d.offset=Math.hypot(pos.x-320,pos.y-240)
  const probe=point=>{
   if(!project(cam,point).inside)return 0
   const dir=point.clone().sub(origin)
   ray.far=dir.length()-.05
   ray.set(origin,dir.normalize())
   return Number(!ray.intersectObjects([structure,fixed,rack,wires],true).length)
  }
  d.points=tests.map(arr=>arr.map(makePoint=>{
   const point=makePoint(s)
   return {...project(cam,point),visible:probe(point)}
  }))
  d.scores=d.points.map(arr=>Math.round(arr.filter(o=>o.visible).length/arr.length*100))
 }
 const fixture=obstacles.map(({o,name})=>{
  const b=new T.Box3().setFromObject(o)
  b.min.z+=p.gap-40;b.max.z+=p.gap+9
  return {b,name}
 })
 let min=Infinity,pair='',lowest=0,nearest=null
 const bounds=new T.Box3()
 const assess=(b,name)=>{

  for(const f of fixture){
   const other=f.b
   const gap=Math.hypot(...['x','y','z'].map(k=>Math.max(other.min[k]-b.max[k],b.min[k]-other.max[k],0)))
   if(gap<min){min=gap;pair=name+' / '+f.name;nearest=b}
  }
 }
 for(const {o,name} of collision){
  const b=new T.Box3().setFromObject(o)
  bounds.union(b);lowest=Math.min(lowest,b.min.y)
  assess(b,name)
 }
 // A chain of boxes approximates the short USB pigtail instead of one box across the full bend.
 wires.traverse(o=>{
  if(!o.userData.usb)return
  const curve=o.geometry.parameters.path
  const pts=curve.getPoints(30).map(pt=>pt.applyMatrix4(o.matrixWorld))
  for(let i=1;i<pts.length;i++){
   assess(new T.Box3().setFromPoints([pts[i-1],pts[i]]).expandByScalar(2.6),o.userData.usb+' 线段')
  }
 })
 for(const f of fixture){const helper=new T.Box3Helper(f.b,0xdf424f);helper.name='clearance';guides.add(helper)}
 const nearBox=new T.Box3Helper(nearest,0x066e89);nearBox.name='clearance';guides.add(nearBox)
 const height=p.grip+lowest-p.hubTop
 return {scene,structure,fixed,rack,wires,guides,camData,min,pair,edge,height,span:bounds.max.z-bounds.min.z,bounds}
}
