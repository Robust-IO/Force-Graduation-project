// Run offline with Node.js. The web app itself requires only the local assets.
const fs=require('node:fs'), vm=require('node:vm'), assert=require('node:assert/strict')
process.chdir(__dirname)
const THREE=require('./assets/three.min.js')
const context=vm.createContext({THREE,atob,Int16Array,Uint8Array,Uint16Array,Int8Array,Float32Array})
const {initial,makeScene}=vm.runInContext(['assets/parts.js','model.js'].map(f=>fs.readFileSync(f,'utf8')).join('\n')+'\n;({initial,makeScene})',context)
const result=['preset,gap_mm,side,radius_mm,drop_mm,yaw_deg,pitch_deg,body_shift_mm,center_error_px,finger_visible_pct,plug_visible_pct,port_rim_visible_pct,sweep_clearance_mm,above_hub_mm,span_mm']
for(let i=0;i<3;i++){
 for(const gap of [40,15,0,-9]){
  const q=initial(i);q.gap=gap
  const m=makeScene(q)
  assert.equal(m.camData.length,2)
  for(const [j,d] of m.camData.entries()){
   assert(d.offset < 1e-4)
   const socket=d.mount.localToWorld(new THREE.Vector3(45,0,13))
   const middle=d.mount.localToWorld(new THREE.Vector3(0,0,13))
   let wire
   m.wires.traverse(o=>{if(o.userData.usb===d.name)wire=o})
   const start=wire.localToWorld(wire.geometry.parameters.path.getPoint(0))
   assert(socket.x>middle.x && start.x>middle.x && d.mount.worldToLocal(start).x>45, d.name+' must connect from the right')
   assert(d.scores.every(x=>x>=0&&x<=100))
   const c=q.cams[j]
   result.push([i+1,gap,d.name,c.radius,c.drop,c.yaw,c.pitch.toFixed(2),c.shift.toFixed(2),d.offset.toFixed(2),...d.scores,m.min.toFixed(1),m.height.toFixed(1),m.span.toFixed(1)].join(','))
  }
  if(i===0&&gap===0)assert(m.camData[0].scores[1]>0&&m.camData[1].scores[2]>0)
 }
}
const swapped=initial(2)
swapped.swap=true
assert(makeScene(swapped).camData.every(d=>d.offset<1e-4))
const q=initial(),m=makeScene(q)
assert.equal(m.edge,3.5);assert(m.min>0)
q.cams[0].lock=false;q.cams[0].shift=0
assert(makeScene(q).camData[0].offset>100)
q.cams[0].drop=120;q.cams[0].radius=80;q.cams[0].yaw=8;q.post=101
assert.equal(makeScene(q).min,0)
console.log(result.join('\n'))
