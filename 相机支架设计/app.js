'use strict';
const $=id=>document.getElementById(id)
const names=['前侧 · 架内','后侧 · 入口']
let p=initial(),side=0,model,angle=-1.08,elevation=.36,zoom=1,dirty=true
const target=V(0,-37,0)
function message(msg){$('notice').querySelector('p').textContent=msg;$('notice').showModal()}
function renderer(id){
 const r=new T.WebGLRenderer({antialias:true,alpha:true,preserveDrawingBuffer:true})
 $(id).appendChild(r.domElement)
 r.setPixelRatio(Math.min(window.devicePixelRatio||1,1.65))
 return r
}
window.addEventListener('error',e=>message('无法显示仿真。请使用支持 WebGL 的桌面浏览器打开完整目录。'+e.message))
const main=renderer('world'),camera=new T.OrthographicCamera(-1,1,1,-1,1,4000)
const feeds=names.map((name,i)=>{
 const n=i?'B':'A',k=n.toLowerCase(),el=document.createElement('section')
 el.className='card feed'
 el.innerHTML=`<div class="bar"><h2><span class="badge ${k}">${n}</span>${name}</h2><small id="sn${i}"></small></div>
 <div class="rgb" id="rgb${i}"><div class="cross"></div><div class="points" id="points${i}"></div><div class="dot" id="dot${i}"></div><span class="caption" id="info${i}"></span></div>
 <div class="stats">${['指尖','插头','插口'].map((a,j)=>`<div>${a}<b id="s${i}${j}"></b><div class="meter"><i class="${k}" id="m${i}${j}"></i></div></div>`).join('')}</div>
 <p><span>夹持中心偏移 <b id="off${i}"></b></span><span>可见采样点占比</span></p>`
 $('feeds').appendChild(el)
 const r=renderer('rgb'+i);r.setPixelRatio(1);r.setSize(640,480,false)
 const tag=document.createElement('span');tag.className='tag '+k;tag.id='tag'+i;$('tags').appendChild(tag)
 return r
})
const settings={
 arm:[['radius','水平半径 R · mm',68,160,1],['drop','镜头下伸 H · mm',40,120,1],['pitch','俯角 θ · °',-5,69,.1],['yaw','绕腕方位角 · °',-36,36,1],['shift','机身横移 · mm',-10,45,.1],['usb','插头突出量 · mm',8,40,1]],
 plate:[['bore','中心孔径 · mm',28,38,.1],['thick','旧板厚 · mm',3,13,.1],['hole','8 孔直径 · mm',3,12,.1],['pcd','孔中心节圆 · mm',46,61,.1],['adapter','金属盘厚 · mm',16,26,.5]],
 scene:[['grip','板底至夹持点 · mm',120,175,1],['reach','夹持点至插头尖 · mm',15,27,.5],['jaw','指间开度 · mm',10,23,1],['hubDepth','分线器进深 · mm',30,75,1],['hubTop','插口至顶面 · mm',7,22,.5],['post','立柱横向半距 · mm',95,215,1],['postTop','插口至弯管顶 · mm',72,208,1]]
}
function current(k){return k==='arm'?p.cams[side]:p}
function custom(){ $('preset').value=3;rebuild() }
for(const [section,opts] of Object.entries(settings)){
 for(const [key,label,lo,hi,step] of opts){
  const row=document.createElement('div')
  row.innerHTML=`<div class="label"><label for="n-${key}">${label}</label><input id="n-${key}" type="number" min="${lo}" max="${hi}" step="${step}"></div>
   <input type="range" id="r-${key}" aria-label="${label}" min="${lo}" max="${hi}" step="${step}">`
  $(section).appendChild(row)
  const change=e=>{
   let v=e.target.valueAsNumber
   if(!Number.isFinite(v))return sync()
   current(section)[key]=Math.min(hi,Math.max(lo,v));custom()
  }
  $('n-'+key).onchange=change;$('r-'+key).oninput=change
 }
}
function sync(){
 const cam=p.cams[side]
 document.documentElement.style.setProperty('--tone',side?'var(--b)':'var(--a)')
 $('A').classList.toggle('chosen',!side);$('B').classList.toggle('chosen',!!side)
 for(const [section,opts] of Object.entries(settings)){
  for(const [k,label,lo,hi,step] of opts)for(const pre of ['n-','r-']){
   const el=$(pre+k);el.value=+current(section)[k].toFixed(step<1?1:0)
   el.disabled=cam.lock&&(k==='pitch'||k==='shift')
  }
 }
 $('auto').checked=cam.lock; $('elbow').checked=cam.elbow
 $('hint').textContent='R 从腕轴量至 RGB 前窗，H 从板下表面向下量。'+(cam.lock?'俯角和横移按图像中心联动。':'横移 0 为机壳居中，约 33 为镜头居中。')+(cam.elbow?' 假设弯头向后。':' 假设直头侧出。')
 $('gap').value=p.gap;$('gapVal').textContent=p.gap<0?'插入 '+(-p.gap)+' mm':'间隙 '+p.gap+' mm'
 $('intri').innerHTML=optics.map((k,i)=>`<p><b>${p.swap?['B','A'][i]:['A','B'][i]} / ${k.id}</b><br>640 × 480 · fx ${k.fx.toFixed(2)} · fy ${k.fy.toFixed(2)}<br>cx ${k.cx.toFixed(2)} · cy ${k.cy.toFixed(2)}</p>`).join('')
}
function drawPanel(){
 sync()
 const m=model
 $('span').textContent=m.span.toFixed(0)+' mm'
 $('height').textContent=m.height.toFixed(1)+' mm'
 $('clear').textContent=m.min.toFixed(1)+' mm'
 const bad=m.min<10||m.height<10
 $('risk').classList.toggle('alert',bad)
 $('risk').textContent=(m.min===0?'包围盒重叠':bad?'余量较小':'最近包围盒')+' · '+m.pair+'　|　从接近 40 到插入 9 mm'
 $('height').title='相机、支架和插头最低点相对分线器顶面的高度差；负值不等于发生碰撞。'
 $('span').title='支架、相机和线头在插接方向的总投影，未计柔性线段。'
 const edge=m.edge
 $('warning').textContent=edge<1.5?'接口待复核 · 最窄孔边余量 '+edge.toFixed(2)+' mm':'当前节圆 Ø'+p.pcd+' · 金属盘 '+p.adapter+' mm  · 分线器及架体为估算'
 $('edge').textContent='8 × 通孔 / 外缘 Ø63 · 最窄余量 '+edge.toFixed(2)+' mm'+(edge<=0?'，孔相交，3D 暂隐小孔':'')
 $('section').innerHTML='<circle r="31.5" fill="#3a5263"/><circle r="'+p.bore/2+'" fill="white"/><circle r="'+p.pcd/2+'" stroke="#bbcacd" stroke-width=".3" fill="none" stroke-dasharray="1 1"/>'+Array.from({length:8},(_,i)=>`<circle cx="${Math.sin(i*Math.PI/4)*p.pcd/2}" cy="${Math.cos(i*Math.PI/4)*p.pcd/2}" r="${p.hole/2}" fill="${edge<1.5?'#ffb688':'white'}"/>`).join('')
 m.guides.visible=false
 m.scene.background=new T.Color(0x9cbcb0)
 for(const [i,d] of m.camData.entries()){
  const c=p.cams[i]
  feeds[i].render(m.scene,d.cam)
  $('points'+i).innerHTML=d.points.map((set,j)=>set.filter(q=>q.visible).map(q=>`<i style="left:${q.x/6.4}%;top:${q.y/4.8}%;background:${['#55fff4','#ffe57a','#f898ff'][j]}"></i>`).join('')).join('')
  $('sn'+i).textContent=d.k.id
  $('dot'+i).style.cssText='left:'+d.pixel.x/6.4+'%;top:'+d.pixel.y/4.8+'%'
  $('info'+i).textContent='R '+c.radius.toFixed(0)+'   H '+c.drop.toFixed(0)+'   θ '+c.pitch.toFixed(1)+'°'
  $('off'+i).textContent=d.pixel.inside?d.offset.toFixed(1)+' px':'画幅外'
  d.scores.forEach((v,j)=>{$('s'+i+j).textContent=v+'%';$('m'+i+j).style.width=v+'%'})
 }
 m.scene.background=null;m.guides.visible=true
}
let scale=1
function render(){
 const m=model,w=$('world').clientWidth,h=$('world').clientHeight
 scale=Math.min(h/417,w/460)*zoom
 camera.left=-w/2/scale;camera.right=-camera.left;camera.top=h/2/scale;camera.bottom=-camera.top
 const ce=Math.cos(elevation)
 camera.position.copy(target).add(V(Math.sin(angle)*ce,Math.sin(elevation),Math.cos(angle)*ce).multiplyScalar(1050))
 camera.lookAt(target);camera.updateProjectionMatrix()
 m.fixed.visible=m.rack.visible=!$('alone').checked
 m.wires.visible=$('cables').checked&&!$('alone').checked
 m.guides.children.forEach(o=>{if(o.name==='frustum')o.visible=$('rays').checked;if(o.name==='clearance')o.visible=$('boxes').checked})
 main.setSize(w,h,false);main.render(m.scene,camera)
 m.camData.forEach((d,i)=>{
  const point=d.anchor.getWorldPosition(V()).add(V(0,16,0)).project(camera)
  const tag=$('tag'+i)
  tag.textContent=d.name
  tag.style.left=(point.x+1)*50+'%';tag.style.top=(1-point.y)*50+'%'
 })
 $('scale').textContent='50 mm';$('scale').style.width=50*scale+'px'
}
function dispose(){
 if(!model)return
 model.scene.traverse(o=>{
  if(o.geometry&&!o.geometry.userData.fixed)o.geometry.dispose()
  if(o.material&&!o.isMesh)o.material.dispose()
 })
}
let queued=false
function schedule(){
 if(queued)return
 queued=true
 requestAnimationFrame(()=>{
  queued=false
  if(dirty){dirty=false;dispose();model=makeScene(p);drawPanel()}
  render()
 })
}
function rebuild(){dirty=true;schedule()}
$('A').onclick=()=>{side=0;sync()};$('B').onclick=()=>{side=1;sync()}
$('elbow').onchange=e=>{p.cams[side].elbow=e.target.checked;p.cams[side].usb=e.target.checked?14:26;custom()}
$('auto').onchange=e=>{p.cams[side].lock=e.target.checked;custom()}
$('copy').onclick=()=>{
 const {usb,elbow}=p.cams[1-side]
 p.cams[1-side]={...p.cams[side],usb,elbow};custom()
}
$('swap').onclick=()=>{p.swap=!p.swap;custom()}
$('preset').onchange=e=>{p.cams=initial(+e.target.value).cams;rebuild()}
$('reset').onclick=()=>{$('spots').checked=false;document.body.classList.remove('spots');p=initial();side=0;$('preset').value=0;for(const key of ['alone','boxes','rays','cables'])$(key).checked=['rays','cables'].includes(key);view('iso');rebuild()}
$('gap').oninput=e=>{p.gap=+e.target.value;rebuild()}
document.querySelectorAll('[data-gap]').forEach(b=>b.onclick=()=>{p.gap=+b.dataset.gap;rebuild()})
$('spots').onchange=e=>document.body.classList.toggle('spots',e.target.checked)
for(const k of ['rays','alone','boxes','cables'])$(k).onchange=schedule
function view(mode){
 angle=mode==='side'?-Math.PI/2:mode==='top'?-Math.PI/2:-1.08
 elevation=mode==='side'?0:mode==='top'?Math.PI/2-.001:.36
 target.set(0,-37,0);zoom=1
 document.querySelectorAll('[data-v]').forEach(b=>b.classList.toggle('active',mode===b.dataset.v))
 schedule()
}
document.querySelectorAll('[data-v]').forEach(b=>b.onclick=()=>view(b.dataset.v))
const el=main.domElement
let drag
el.oncontextmenu=e=>e.preventDefault()
el.onpointerdown=e=>{el.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY,e.button===2||e.shiftKey]}
el.onpointermove=e=>{
 if(!drag)return
 const x=e.clientX-drag[0],y=e.clientY-drag[1]
 drag[0]=e.clientX;drag[1]=e.clientY
 if(drag[2]){
  target.addScaledVector(V().setFromMatrixColumn(camera.matrixWorld,0),-x/scale)
  target.addScaledVector(V().setFromMatrixColumn(camera.matrixWorld,1),y/scale)
 }else{angle-=x*.009;elevation=Math.max(-1.51,Math.min(1.55,elevation+y*.009))}
 schedule()
}
el.onlostpointercapture=el.onpointerup=()=>drag=null
el.onwheel=e=>{e.preventDefault();zoom=Math.max(.42,Math.min(3,zoom*Math.exp(-e.deltaY*.001)));schedule()}
$('save').onclick=()=>{
 for(let i=0;i<2;i++)center(p,p.cams[i],optics[p.swap?1-i:i])
 const url=URL.createObjectURL(new Blob([JSON.stringify(p,null,2)],{type:'application/json'}))
 const a=document.createElement('a');a.href=url;a.download='FR5-wrist-'+Date.now()+'.json';a.click()
 setTimeout(()=>URL.revokeObjectURL(url),1200)
}
function validate(q){
 if(q.version!==1||!Array.isArray(q.cams)||q.cams.length!==2||typeof q.swap!=='boolean'||!Number.isFinite(q.gap)||q.gap>40||q.gap< -9)throw Error()
 for(const c of q.cams)if(typeof c.lock!=='boolean'||typeof c.elbow!=='boolean')throw Error()
 for(const [section,opts] of Object.entries(settings))for(const obj of section==='arm'?q.cams:[q]){
  for(const [k,label,lo,hi] of opts)if(!Number.isFinite(obj[k])||obj[k]<lo||obj[k]>hi)throw Error()
 }
 return q
}
$('open').onclick=()=>$('file').click()
$('file').onchange=async e=>{
 try{const file=e.target.files[0];if(!file)return;if(file.size>20000)throw Error()
  p=validate(JSON.parse(await file.text()));custom()
 }catch{message('无法载入，请选择本仿真器导出的参数 JSON。')}finally{e.target.value=''}
}
new ResizeObserver(schedule).observe($('stage'))
view('iso')
