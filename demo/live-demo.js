import * as THREE from 'three';
import {OrbitControls} from '../assets/vendor/three/OrbitControls.js';

const $=s=>document.querySelector(s);
const host=$('#sim-canvas'), start=$('#sim-start'), reset=$('#sim-reset'), status=$('#sim-status');
let worker, renderer, scene, camera, orbit, robot=[], terrainObjects=[], renderBatches=[], terrainEdges, beliefMesh, latest, pendingFrame;
let staticPosesReady=false, edgeSources=[];
let ready=false, playing=false, loading=false, visible=true, dirty=true, speed=Number($('#sim-speed').value);
let lastTelemetry=-1, visualData, visualIndex;
const lastTarget=new THREE.Vector3(0,0,.8), target=new THREE.Vector3(), shift=new THREE.Vector3();
const confidenceHistory=[], keys=new Set(), keyNames=['KeyW','KeyS','KeyA','KeyD','KeyQ','KeyR'];
const dummy=new THREE.Object3D(), color=new THREE.Color(), poseMatrix=new THREE.Matrix4();
const stats={frames:0,triangles:0,drawCalls:0,inferenceMs:0,physicsMs:0,renderMs:0,frameDelayMs:0,resolutionScale:1};
const quality={since:0,frames:0,delay:0,samples:0,changedAt:0};
const ui={map:$('#live-belief'),instant:$('#live-instantaneous'),profile:$('#live-terrain-profile'),
  plot:$('#live-confidence-plot'),confidence:$('#live-confidence'),
  meter:$('#live-confidence-meter'),time:$('#sim-time'),command:$('#live-command'),speed:$('#sim-speed'),
  speedValue:$('#sim-speed-value'),belief:$('#sim-belief-visible'),follow:$('#sim-follow')};
const buttons=[...document.querySelectorAll('[data-key]')];

async function loadVisuals(){
  const [meta,bytes]=await Promise.all([
    fetch(new URL('../assets/models/g1-visual.json',import.meta.url)).then(r=>{if(!r.ok)throw Error('Robot visual metadata failed to load.');return r.json();}),
    fetch(new URL('../assets/models/g1-visual.bin',import.meta.url)).then(r=>{if(!r.ok)throw Error('Robot visual mesh failed to load.');return r.arrayBuffer();})
  ]);
  visualIndex=meta.meshes;visualData=bytes;
}

function createScene(){
  scene=new THREE.Scene();scene.background=new THREE.Color('#edf3f6');scene.fog=new THREE.Fog('#edf3f6',18,45);
  camera=new THREE.PerspectiveCamera(45,host.clientWidth/host.clientHeight,.03,80);
  camera.up.set(0,0,1);camera.position.set(-2.4,-3.2,2.0);
  renderer=new THREE.WebGLRenderer({antialias:false,alpha:false,powerPreference:'high-performance'});
  renderer.setPixelRatio(1);renderer.setSize(host.clientWidth,host.clientHeight);
  renderer.outputColorSpace=THREE.SRGBColorSpace;
  renderer.domElement.tabIndex=0;
  renderer.domElement.setAttribute('aria-label','G1 policy. Tap W or S to increase or decrease speed by 0.1 metres per second. Hold A D to move sideways, Q R to turn. Space stops.');
  host.replaceChildren(renderer.domElement);
  orbit=new OrbitControls(camera,renderer.domElement);orbit.target.copy(lastTarget);
  orbit.enableDamping=true;orbit.maxDistance=12;orbit.minDistance=1.3;orbit.maxPolarAngle=Math.PI*.48;
  orbit.addEventListener('change',()=>{dirty=true;});
  scene.add(new THREE.HemisphereLight(0xf3faff,0x8b9aa3,2));
  const sun=new THREE.DirectionalLight(0xffffff,2);sun.position.set(2,-5,10);scene.add(sun);
  const grid=new THREE.GridHelper(80,80,0xb3c3cc,0xd5dfe4);grid.rotation.x=Math.PI/2;grid.position.z=.002;scene.add(grid);
  beliefMesh=new THREE.InstancedMesh(new THREE.PlaneGeometry(.09,.09),
    new THREE.MeshBasicMaterial({transparent:true,opacity:.7,depthWrite:false,toneMapped:false,side:THREE.DoubleSide}),187);
  beliefMesh.frustumCulled=false;beliefMesh.visible=false;scene.add(beliefMesh);
  new ResizeObserver(()=>{
    renderer.setSize(host.clientWidth,host.clientHeight);camera.aspect=host.clientWidth/host.clientHeight;camera.updateProjectionMatrix();dirty=true;
  }).observe(host);
  new IntersectionObserver(([entry])=>{visible=entry.isIntersecting;if(visible)dirty=true;}).observe(host);
  // Draw fresh poses on the display clock. A separate 30-Hz gate aliases with
  // the 50-Hz controller and the display refresh, producing uneven frame gaps.
  // Coalesce worker messages instead of queuing old poses when a device is slow.
  renderer.setAnimationLoop(now=>{
    if(document.hidden||!visible)return;
    adaptResolution(now);
    orbit.update();
    if(pendingFrame){drawFrame(pendingFrame);pendingFrame=null;dirty=true;}
    if(!dirty)return;
    const begun=performance.now();renderer.render(scene,camera);stats.renderMs=performance.now()-begun;
    stats.frames++;stats.triangles=renderer.info.render.triangles;stats.drawCalls=renderer.info.render.calls;
    dirty=false;
  });
}

function adaptResolution(now){
  if(!playing){quality.since=0;return;}
  if(!quality.since){quality.since=now;quality.frames=0;quality.delay=0;quality.samples=0;}
  quality.frames++;
  const elapsed=now-quality.since;
  if(elapsed<1500)return;
  const fps=quality.frames*1000/elapsed, delay=quality.delay/Math.max(1,quality.samples);
  let scale=stats.resolutionScale;
  // Reduce only 3D pixel work when the main thread falls behind. UI text,
  // estimator maps, policy frequency and physics are unaffected.
  if(fps<45&&delay>18)scale=Math.max(.65,Math.round((scale-.1)*100)/100);
  else if(fps>57&&delay<12&&now-quality.changedAt>6000)scale=Math.min(1,Math.round((scale+.05)*100)/100);
  if(scale!==stats.resolutionScale){renderer.setPixelRatio(scale);stats.resolutionScale=scale;quality.changedAt=now;dirty=true;}
  quality.since=now;quality.frames=0;quality.delay=0;quality.samples=0;
}

function buildGeometry(g){
  for(const batch of renderBatches){scene.remove(batch);batch.dispose();batch.material.dispose();}
  if(terrainEdges){scene.remove(terrainEdges);terrainEdges.geometry.dispose();terrainEdges.material.dispose();terrainEdges=null;}
  robot=[];terrainObjects=[];renderBatches=[];edgeSources=[];staticPosesReady=false;
  const dynamic=[],fixed=[];
  for(let i=0;i<g.ngeom;i++){
    const type=g.geom_type[i],body=g.geom_bodyid[i],sz=g.geom_size.slice(i*3,i*3+3);
    if(body!==0&&g.geom_group[i]!==1)continue;
    let geometry;
    if(type===7){
      const m=visualIndex[g.geom_dataid[i]];
      if(!m)throw Error('Missing robot visual mesh.');
      geometry=new THREE.BufferGeometry();
      geometry.setAttribute('position',new THREE.BufferAttribute(new Float32Array(visualData,m.vertex_offset,m.vertex_count*3),3));
      geometry.setIndex(new THREE.BufferAttribute(new Uint32Array(visualData,m.index_offset,m.index_count),1));
      geometry.computeVertexNormals();geometry.computeBoundingSphere();
    }else if(type===6)geometry=new THREE.BoxGeometry(...sz.map(x=>2*x));
    else if(type===0)geometry=new THREE.PlaneGeometry(100,100);
    else if(type===2)geometry=new THREE.SphereGeometry(sz[0],12,8);
    else continue;
    const rgba=g.geom_rgba.slice(i*4,i*4+4);
    const tint=type===0?new THREE.Color(0xe2e9ed):new THREE.Color(...rgba.slice(0,3));
    if(body===0&&type===6){
      const edges=new THREE.EdgesGeometry(geometry);
      edgeSources.push({id:i,positions:edges.attributes.position.array.slice()});edges.dispose();
    }
    (body===0?fixed:dynamic).push({id:i,geometry,tint});
  }
  // All robot parts share a material and submit together. Terrain uses its own
  // vertex-lit batch; its poses and edge lines upload only when the course changes.
  for(const [items,material,destination] of [
    [dynamic,new THREE.MeshPhongMaterial({shininess:25,specular:0x242424}),robot],
    [fixed,new THREE.MeshLambertMaterial(),terrainObjects]
  ]){
    if(!items.length){material.dispose();continue;}
    const vertices=items.reduce((n,item)=>n+item.geometry.attributes.position.count,0);
    const indices=items.reduce((n,item)=>n+item.geometry.index.count,0);
    const batch=new THREE.BatchedMesh(items.length,vertices,indices,material);
    batch.frustumCulled=false;batch.perObjectFrustumCulled=false;batch.sortObjects=false;
    for(const item of items){
      // Use the common position/normal layout; none of these visuals has a texture.
      item.geometry.deleteAttribute('uv');
      const instance=batch.addInstance(batch.addGeometry(item.geometry));
      batch.setColorAt(instance,item.tint);destination.push({id:item.id,batch,instance});
      item.geometry.dispose();
    }
    scene.add(batch);renderBatches.push(batch);
  }
  if(edgeSources.length){
    const geometry=new THREE.BufferGeometry();
    geometry.setAttribute('position',new THREE.BufferAttribute(new Float32Array(edgeSources.reduce((n,e)=>n+e.positions.length,0)),3));
    terrainEdges=new THREE.LineSegments(geometry,new THREE.LineBasicMaterial({color:0x728795,transparent:true,opacity:.65}));
    terrainEdges.frustumCulled=false;scene.add(terrainEdges);
  }
  window.pbfDemo.course=g.course;dirty=true;
}

function terrainColor(relativeHeight){
  const v=Math.max(0,Math.min(1,.5+relativeHeight/1.2));
  return color.setRGB(.12+.8*v,.43+.16*v,.78-.65*v);
}

function paintTerrain(canvas,values,origin){
  const ctx=canvas.getContext('2d'),cw=canvas.width/11,ch=canvas.height/17;
  for(let y=0;y<11;y++)for(let x=0;x<17;x++){
    ctx.fillStyle='#'+terrainColor(origin-values[y*17+x]).getHexString();
    ctx.fillRect((10-y)*cw,(16-x)*ch,Math.ceil(cw),Math.ceil(ch));
  }
}

function paintProfile(frame){
  const canvas=ui.profile,ctx=canvas.getContext('2d'),w=canvas.width,h=canvas.height;
  const origin=frame.belief[93],curves=[frame.instantaneous,frame.belief]
    .map(values=>Array.from(values.slice(85,102),v=>origin-v));
  const limit=Math.max(.15,Math.ceil(Math.max(...curves.flat().map(Math.abs))/.05)*.05);
  const left=47,right=w-10,top=12,bottom=h-40;
  const x=i=>left+i/16*(right-left),y=v=>top+(limit-v)/(2*limit)*(bottom-top);
  ctx.clearRect(0,0,w,h);ctx.font='14px sans-serif';ctx.lineWidth=1;
  for(const v of [-limit,0,limit]){
    ctx.strokeStyle='#dbe5ea';ctx.beginPath();ctx.moveTo(left,y(v));ctx.lineTo(right,y(v));ctx.stroke();
    ctx.fillStyle='#71808b';ctx.textAlign='right';ctx.fillText(v.toFixed(2),left-6,y(v)+5);
  }
  curves.forEach((values,index)=>{
    ctx.strokeStyle=index?'#087d80':'#c45e82';ctx.lineWidth=index?3:2;ctx.setLineDash(index?[]:[7,5]);ctx.beginPath();
    values.forEach((v,i)=>i?ctx.lineTo(x(i),y(v)):ctx.moveTo(x(i),y(v)));ctx.stroke();
  });
  ctx.setLineDash([]);ctx.textAlign='center';ctx.fillStyle='#71808b';
  for(const i of [0,8,16])ctx.fillText((-.8+i*.1).toFixed(1),x(i),bottom+18);
  ctx.fillText('Forward distance (m)',(left+right)/2,h-3);
  ctx.textAlign='left';ctx.fillText('m',4,12);
}

function paintTelemetry(frame){
  // Both maps use the persistent center cell as the same vertical origin.
  // No independent normalization, smoothing, snapping or ground truth.
  paintTerrain(ui.map,frame.belief,frame.belief[93]);
  paintTerrain(ui.instant,frame.instantaneous,frame.belief[93]);paintProfile(frame);
  ui.confidence.textContent=frame.confidence.toFixed(3);ui.meter.value=frame.confidence;
  ui.time.textContent=frame.time.toFixed(1)+' s';
  ui.command.textContent=frame.command.map(v=>v.toFixed(2)).join(' / ');
  confidenceHistory.push({t:frame.time,c:frame.confidence});
  while(confidenceHistory.length>1&&confidenceHistory[0].t<frame.time-20)confidenceHistory.shift();
  const pc=ui.plot.getContext('2d'),w=ui.plot.width,h=ui.plot.height;
  pc.clearRect(0,0,w,h);pc.strokeStyle='#dbe5ea';pc.lineWidth=1;
  for(const f of [0,.5,1]){const y=10+(1-f)*(h-25);pc.beginPath();pc.moveTo(25,y);pc.lineTo(w,y);pc.stroke();pc.fillStyle='#71808b';pc.font='12px sans-serif';pc.fillText(String(f),2,y+4);}
  pc.strokeStyle='#1f7a8c';pc.lineWidth=2;pc.beginPath();const origin=Math.max(0,frame.time-20);
  confidenceHistory.forEach((v,i)=>{const x=25+(v.t-origin)/20*(w-26),y=10+(1-v.c)*(h-25);i?pc.lineTo(x,y):pc.moveTo(x,y);});pc.stroke();
}

function readPose(frame,id){
  const p=id*3,r=id*9,a=frame.geomPos,b=frame.geomMat;
  return poseMatrix.set(b[r],b[r+1],b[r+2],a[p],b[r+3],b[r+4],b[r+5],a[p+1],b[r+6],b[r+7],b[r+8],a[p+2],0,0,0,1);
}

function drawFrame(frame){
  for(const {id,batch,instance} of robot)batch.setMatrixAt(instance,readPose(frame,id));
  if(!staticPosesReady){
    for(const {id,batch,instance} of terrainObjects)batch.setMatrixAt(instance,readPose(frame,id));
    if(terrainEdges){
      const output=terrainEdges.geometry.attributes.position;let offset=0;
      for(const edge of edgeSources){
        const a=edge.positions,m=readPose(frame,edge.id).elements;
        for(let i=0;i<a.length;i+=3){
          const x=a[i],y=a[i+1],z=a[i+2];
          output.array[offset++]=m[0]*x+m[4]*y+m[8]*z+m[12];
          output.array[offset++]=m[1]*x+m[5]*y+m[9]*z+m[13];
          output.array[offset++]=m[2]*x+m[6]*y+m[10]*z+m[14];
        }
      }
      output.needsUpdate=true;
    }
    staticPosesReady=true;
  }
  target.set(frame.base[0],frame.base[1],frame.base[2]+.05);
  if(ui.follow.checked){shift.subVectors(target,lastTarget);camera.position.add(shift);orbit.target.copy(target);}
  lastTarget.copy(target);
  beliefMesh.visible=ui.belief.checked;
  if(beliefMesh.visible){
    const [w,x,y,z]=frame.torsoQuat,heading=Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)),cos=Math.cos(heading),sin=Math.sin(heading);
    const p=frame.torsoPos;
    for(let row=0;row<11;row++)for(let col=0;col<17;col++){
      const i=row*17+col,gx=-.8+col*.1,gy=-.5+row*.1;
      dummy.position.set(p[0]+cos*gx-sin*gy,p[1]+sin*gx+cos*gy,p[2]-.5-frame.belief[i]+.015);
      dummy.rotation.set(0,0,heading);dummy.updateMatrix();beliefMesh.setMatrixAt(i,dummy.matrix);
      beliefMesh.setColorAt(i,terrainColor(frame.belief[93]-frame.belief[i]));
    }
    beliefMesh.instanceMatrix.needsUpdate=true;beliefMesh.instanceColor.needsUpdate=true;
  }
  // Canvas/DOM diagnostics need only 10 Hz, independent of the 50-Hz controller.
  if(frame.time===0||frame.time-lastTelemetry>=.099){paintTelemetry(frame);lastTelemetry=frame.time;}
}

function setPlaying(value){playing=value;start.textContent=value?'Pause':'Resume';$('#sim-live-tag').textContent=value?'LIVE POLICY':'PAUSED';}
function showSpeed(){ui.speed.value=String(speed);ui.speedValue.textContent=(speed>0?'+':'')+speed.toFixed(1)+' m/s';}
function stopMotion(){keys.clear();speed=0;showSpeed();sendCommand();}
function clearHeldKeys(){keys.clear();sendCommand();}
function adjustSpeed(delta){speed=Math.round(Math.max(-.5,Math.min(.9,speed+delta))*10)/10;showSpeed();}
function pressKey(key){if(keys.has(key))return;keys.add(key);if(key==='KeyW')adjustSpeed(.1);if(key==='KeyS')adjustSpeed(-.1);sendCommand();}
function releaseKey(key){keys.delete(key);sendCommand();}
function sendCommand(){
  const value=[speed,(keys.has('KeyA')?.3:0)-(keys.has('KeyD')?.3:0),(keys.has('KeyQ')?.5:0)-(keys.has('KeyR')?.5:0)];
  if(worker&&ready)worker.postMessage({type:'command',value});
  for(const b of buttons)b.classList.toggle('pressed',keys.has(b.dataset.key));
}

start.addEventListener('click',async()=>{
  if(loading)return;
  if(!worker){
    loading=true;start.disabled=true;start.textContent='Loading…';
    try{
      await loadVisuals();createScene();worker=new Worker(new URL('./sim-worker.js?v=tread30-20261113',import.meta.url),{type:'module'});
      window.pbfDemo={worker,get latest(){return latest;},get playing(){return playing;},get requestedSpeed(){return speed;},performance:stats};
      worker.onmessage=({data:m})=>{
        if(m.type==='status')status.textContent=m.text;
        if(m.type==='policy')window.pbfDemo.policy=m.metadata;
        if(m.type==='geometry')buildGeometry(m.geometry);
        if(m.type==='frame'){
          latest=m;pendingFrame=m;stats.inferenceMs=m.inferenceMs;stats.physicsMs=m.physicsMs;
          stats.frameDelayMs=Number.isFinite(m.sentAt)?Math.max(0,performance.timeOrigin+performance.now()-m.sentAt):0;
          quality.delay+=stats.frameDelayMs;quality.samples++;
        }
        if(m.type==='ready'){
          const first=loading;loading=false;ready=true;start.disabled=false;reset.disabled=false;$('#sim-terrain').disabled=false;
          confidenceHistory.length=0;lastTelemetry=-1;
          status.textContent='Select speed before Start, or tap W/S while walking: ±0.1 m/s. Hold A/D to move sideways, Q/R to turn. Space stops.';
          showSpeed();sendCommand();
          setPlaying(first);if(first)worker.postMessage({type:'play'});renderer.domElement.focus({preventScroll:true});
        }
        if(m.type==='paused')setPlaying(false);
        if(m.type==='fell'){setPlaying(false);stopMotion();status.textContent='Robot fell. Press Reset to start again.';}
        if(m.type==='error'){setPlaying(false);loading=false;start.disabled=true;status.textContent='Simulation error: '+m.text;console.error(m.text);}
        if(m.type==='validation')window.pbfDemo.validation=m.errors;
        if(m.type==='sequence-validation')window.pbfDemo.sequenceValidation=m;
      };
      worker.onerror=e=>{status.textContent='Unable to start simulation: '+e.message;loading=false;console.error(e);};
      worker.postMessage({type:'init',terrain:Number($('#sim-terrain').value)});
    }catch(e){status.textContent='Could not start 3D simulation: '+e.message;loading=false;start.disabled=false;}
  }else if(ready){setPlaying(!playing);clearHeldKeys();worker.postMessage({type:playing?'play':'pause'});renderer.domElement.focus({preventScroll:true});}
});

function doReset(){if(!ready)return;clearHeldKeys();setPlaying(false);ready=false;reset.disabled=true;start.disabled=true;$('#sim-terrain').disabled=true;status.textContent='Resetting…';worker.postMessage({type:'reset',terrain:Number($('#sim-terrain').value)});}
reset.addEventListener('click',doReset);$('#sim-terrain').addEventListener('change',doReset);
ui.speed.addEventListener('input',()=>{speed=Number(ui.speed.value);showSpeed();sendCommand();});
ui.belief.addEventListener('change',()=>{if(latest)pendingFrame=latest;dirty=true;});
document.addEventListener('keydown',e=>{
  if(!ready||!playing||!document.activeElement?.closest('#live-demo')||e.target.matches('input,select,textarea'))return;
  if(e.code==='Space'){e.preventDefault();stopMotion();return;}
  if(keyNames.includes(e.code)){e.preventDefault();if(!e.repeat)pressKey(e.code);}
});
document.addEventListener('keyup',e=>{if(keyNames.includes(e.code))releaseKey(e.code);});
window.addEventListener('blur',stopMotion);
document.addEventListener('visibilitychange',()=>{if(document.hidden&&playing){stopMotion();worker.postMessage({type:'pause'});}});
for(const button of buttons){
  button.addEventListener('pointerdown',e=>{if(!playing)return;e.preventDefault();button.setPointerCapture(e.pointerId);pressKey(button.dataset.key);});
  const release=()=>releaseKey(button.dataset.key);
  button.addEventListener('pointerup',release);button.addEventListener('pointercancel',release);button.addEventListener('lostpointercapture',release);
}
$('#sim-stop').addEventListener('click',stopMotion);
