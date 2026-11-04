'use strict';
const canvas = document.querySelector('#map');
const ctx = canvas.getContext('2d');
const el = id => document.getElementById(id);
let edges = [], vehicle = null, center = {x:0,y:0}, scale = 3, pointer = null;
let bounds = null;
const follow = el('follow');
function resize() {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  canvas.width = Math.round(w*dpr);canvas.height = Math.round(h*dpr);
  ctx.setTransform(dpr,0,0,dpr,0,0);draw();
}
function toScreen(p) {return {x:canvas.clientWidth/2+(p.x-center.x)*scale,y:canvas.clientHeight/2+(p.y-center.y)*scale};}
function fromScreen(x,y) {return {x:center.x+(x-canvas.clientWidth/2)/scale,y:center.y+(y-canvas.clientHeight/2)/scale};}
function draw() {
  const w=canvas.clientWidth,h=canvas.clientHeight;
  ctx.clearRect(0,0,w,h);
  ctx.fillStyle='#101823';ctx.fillRect(0,0,w,h);
  ctx.lineJoin='round';ctx.lineCap='round';ctx.lineWidth=2;
  // Draw connections first; lane centerlines on top for visual clarity.
  for (const type of ['connection', 'lane']) {
    ctx.strokeStyle=type==='lane' ? '#688bab' : '#e5a85e';
    ctx.setLineDash(type==='connection' ? [5, 5] : []);
    for(const e of edges){
      if(e.type!==type || !Array.isArray(e.points) || e.points.length<2)continue;
      ctx.beginPath();const a=toScreen(e.points[0]);ctx.moveTo(a.x,a.y);
      for(let i=1;i<e.points.length;i++){const p=toScreen(e.points[i]);ctx.lineTo(p.x,p.y);}
      ctx.stroke();
    }
  }
  ctx.setLineDash([]);
  if(vehicle?.position){
    const p=toScreen(vehicle.position);
    // CARLA yaw: +X at 0°, positive angle turns toward +Y, screen Y is also downward.
    const yaw=(vehicle.rotation?.yaw??0)*Math.PI/180;
    ctx.save();ctx.translate(p.x,p.y);ctx.rotate(yaw);
    ctx.fillStyle='#ffb54e';ctx.strokeStyle='#121923';ctx.lineWidth=2;
    ctx.beginPath();ctx.moveTo(15,0);ctx.lineTo(-10,-8);ctx.lineTo(-7,0);ctx.lineTo(-10,8);ctx.closePath();ctx.fill();ctx.stroke();ctx.restore();
  }
}
function fitMap(){
  if(!bounds)return;
  center={x:(bounds.minX+bounds.maxX)/2,y:(bounds.minY+bounds.maxY)/2};
  const dx=Math.max(bounds.maxX-bounds.minX,1),dy=Math.max(bounds.maxY-bounds.minY,1);
  scale=Math.max(.02,Math.min(50,Math.min((canvas.clientWidth-80)/dx,(canvas.clientHeight-80)/dy)));
  draw();
}
async function fetchJSON(path){
  const res=await fetch(path,{cache:'no-store'});
  if(!res.ok)throw new Error(`${path}: HTTP ${res.status} ${await res.text()}`);
  return res.json();
}
function deviation(point, a, b) {
  const dx=b.x-a.x, dy=b.y-a.y;
  const len=Math.hypot(dx,dy);
  if (len<1e-9) return Math.hypot(point.x-a.x,point.y-a.y);
  return Math.abs(dx*(a.y-point.y)-(a.x-point.x)*dy)/len;
}
async function loadMap(refresh=false){
  try{
    const map=await fetchJSON('/api/map/topology'+(refresh?'?refresh=1':''));
    if(!Array.isArray(map.edges)||!Array.isArray(map.nodes))throw Error('Ожидались массивы nodes и edges');
    edges=map.edges;
    bounds=null;
    let totalPoints=0, curvedEdges=0, maxDeviation=0, laneCount=0, connectionCount=0;
    for(const edge of edges){
      if(!Array.isArray(edge.points)||edge.points.length<2)throw Error(`Ребро ${edge.id}: отсутствует points`);
      if(edge.type==='lane')laneCount++;
      if(edge.type==='connection')connectionCount++;
      totalPoints+=edge.points.length;
      const a=edge.points[0], b=edge.points[edge.points.length-1];
      const d=Math.max(0,...edge.points.slice(1,-1).map(p=>deviation(p,a,b)));
      if(d>0.15) curvedEdges++;
      maxDeviation=Math.max(maxDeviation,d);
      for(const p of edge.points){
        if(!Number.isFinite(p.x)||!Number.isFinite(p.y))continue;
        if(!bounds)bounds={minX:p.x,maxX:p.x,minY:p.y,maxY:p.y};
        else {bounds.minX=Math.min(bounds.minX,p.x);bounds.maxX=Math.max(bounds.maxX,p.x);bounds.minY=Math.min(bounds.minY,p.y);bounds.maxY=Math.max(bounds.maxY,p.y);}
      }
    }
    el('nodeCount').textContent=String(map.nodes.length);
    el('edgeCount').textContent=String(edges.length);
    el('laneCount').textContent=String(laneCount);
    el('connectionCount').textContent=String(connectionCount);
    el('pointCount').textContent=String(totalPoints);
    el('curvedCount').textContent=String(curvedEdges);
    el('avgPoints').textContent=edges.length?(totalPoints/edges.length).toFixed(1):'—';
    el('maxDeviation').textContent=maxDeviation.toFixed(2)+' м';
    el('mapWarning').textContent=totalPoints<=edges.length*2 ? 'Внимание: в топологии почти нет промежуточных точек. Проверь ответ адаптера.' : curvedEdges===0 ? 'Промежуточные точки есть, но все рёбра почти прямые. Проверь расчёт geometry в адаптере.' : ''; 
    console.info('Dispatch map diagnostics:',{nodes:map.nodes.length,edges:edges.length,laneCount,connectionCount,totalPoints,curvedEdges,maxDeviation,resolution_m:map.resolution_m});
    el('resolution').textContent=Number.isFinite(map.resolution_m)?`${map.resolution_m} м`:'—';
    el('error').textContent='';fitMap();
  }catch(e){el('error').textContent=`Карта: ${e.message}`;}
}
async function updateVehicle(){
  try{
    const state=await fetchJSON('/api/vehicle/state');
    vehicle=state;
    el('connection').textContent='Подключено';
    el('actor').textContent=state.actor_id??'—';
    const p=state.position;
    el('position').textContent=p?`x=${p.x.toFixed(2)}, y=${p.y.toFixed(2)} м`:'—';
    el('yaw').textContent=state.rotation?.yaw==null?'—':`${state.rotation.yaw.toFixed(1)}°`;
    el('speed').textContent=state.speed_mps==null?'—':`${(state.speed_mps*3.6).toFixed(1)} км/ч`;
    el('watchdog').textContent=state.watchdog_engaged?'Включён':'Выключен';
    if(follow.checked && p){center={x:p.x,y:p.y};}
    draw();
  }catch(e){el('connection').textContent='Нет связи';el('error').textContent=`ТС: ${e.message}`;}
  finally{setTimeout(updateVehicle,200);}
}
canvas.addEventListener('pointerdown',ev=>{pointer={x:ev.clientX,y:ev.clientY};canvas.setPointerCapture(ev.pointerId);canvas.classList.add('dragging');follow.checked=false;});
canvas.addEventListener('pointermove',ev=>{if(!pointer)return;center.x-=(ev.clientX-pointer.x)/scale;center.y-=(ev.clientY-pointer.y)/scale;pointer={x:ev.clientX,y:ev.clientY};draw();});
function stopDrag(){pointer=null;canvas.classList.remove('dragging');}
canvas.addEventListener('pointerup',stopDrag);canvas.addEventListener('pointercancel',stopDrag);
canvas.addEventListener('wheel',ev=>{
  ev.preventDefault();const rect=canvas.getBoundingClientRect();const x=ev.clientX-rect.left,y=ev.clientY-rect.top;
  const before=fromScreen(x,y);scale=Math.min(80,Math.max(.02,scale*Math.exp(-ev.deltaY*.0015)));
  const after=fromScreen(x,y);center.x+=before.x-after.x;center.y+=before.y-after.y;
  follow.checked=false;draw();
},{passive:false});
el('fit').addEventListener('click',()=>{follow.checked=false;fitMap();});
el('reload').addEventListener('click',()=>loadMap(true));
follow.addEventListener('change',()=>{if(follow.checked&&vehicle?.position){center={...vehicle.position};draw();}});
window.addEventListener('resize',resize);
resize();loadMap();updateVehicle();
