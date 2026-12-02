import loadMujoco from '../assets/vendor/mujoco/mujoco.js';
import * as ort from '../assets/vendor/ort/ort.wasm.min.mjs';

let mj, model, data, session, config, course, policyMeta, xml, torso, gyro;
let history, state, instantaneous, previous, count = 0, headingTarget = 0;
let running = false, busy = false, timer, initialized = false;
let desired = [0, 0, 0], command = [0, 0, 0], turning = false, terrain = 0;
let fullGeometry = false, inferenceMs = 0, physicsMs = 0;
const root = new URL('../', import.meta.url);
const status = text => postMessage({type:'status', text});
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const yaw = q => Math.atan2(2*(q[3]*q[6]+q[4]*q[5]), 1-2*(q[5]**2+q[6]**2));
const angle = x => Math.atan2(Math.sin(x), Math.cos(x));
const tensor = (v, shape) => new ort.Tensor('float32', v, shape);
async function checkedAsset(relative, expectedHash) {
  const response=await fetch(new URL(relative+'?v='+expectedHash,root),{cache:'no-cache'});
  if(!response.ok)throw Error('Could not load '+relative);
  const bytes=await response.arrayBuffer();
  const hash=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',bytes)),v=>v.toString(16).padStart(2,'0')).join('');
  if(hash!==expectedHash)throw Error('Policy bundle mismatch: '+relative+'. Reload the page.');
  return bytes;
}

async function initialize() {
  status('Loading the physics engine and policy…');
  ort.env.wasm.numThreads = 1;
  ort.env.wasm.wasmPaths = new URL('../assets/vendor/ort/', import.meta.url).href;
  ort.env.wasm.proxy = false;
  const metadata = fetch(new URL('assets/policies/pbf-temporal.json',root), {cache:'no-cache'})
    .then(r=>{if(!r.ok)throw Error('Policy metadata could not load.');return r.json();});
  [mj, session, config, xml, course, policyMeta] = await Promise.all([
    loadMujoco({locateFile: f => new URL('../assets/vendor/mujoco/'+f,import.meta.url).href}),
    metadata.then(async meta=>ort.InferenceSession.create(
      await checkedAsset('assets/policies/pbf-temporal.onnx',meta.onnx_sha256),
      {executionProviders:['wasm'], graphOptimizationLevel:'all'})),
    metadata.then(async meta=>JSON.parse(new TextDecoder().decode(await checkedAsset('demo/control.json',meta.control_sha256)))),
    metadata.then(async meta=>new TextDecoder().decode(await checkedAsset('reproduce/assets/g1.xml',meta.model_sha256))),
    fetch(new URL('demo/course.json',root),{cache:'no-cache'}).then(r=>r.json()),
    metadata
  ]);
  if(session.inputNames.join(',')!==policyMeta.inputs.join(',')||
     session.outputNames.join(',')!==policyMeta.outputs.join(','))
    throw Error('Policy inputs and recurrent-state metadata do not match.');
  postMessage({type:'policy',metadata:policyMeta});
  status('Loading the G1 model…');
  mj.FS.mkdir('/meshes');
  const files = [...xml.matchAll(/file="([^"]+\.STL)"/g)].map(m=>m[1]);
  await Promise.all([...new Set(files)].map(async name=>{
    const response=await fetch(new URL('reproduce/assets/meshes/'+name,root));
    if(!response.ok) throw new Error('Could not load robot mesh '+name);
    mj.FS.writeFile('/meshes/'+name,new Uint8Array(await response.arrayBuffer()));
  }));
  xml=xml.replace('meshdir="meshes"','meshdir="/meshes" usethread="false"');
  initialized=true;
  rebuild();
}

function rebuild() {
  running=false; clearTimeout(timer);
  if(data) data.delete(); if(model) model.delete();
  let stairs='';
  if(terrain>0) {
    const depth=course.tread_depth_m, half=course.half_width_m, n=course.steps;
    for(let i=1;i<=n;i++) stairs+=`<geom name="step${i}" type="box" pos="${course.first_tread_center_m+(i-1)*depth} 0 ${i*terrain/2}" size="${depth/2} ${half} ${i*terrain/2}" rgba=".64 .69 .72 1" friction="1 .005 .0001"/>`;
    const end=course.first_tread_center_m-depth/2+n*depth, length=course.landing_length_m;
    stairs+=`<geom name="landing" type="box" pos="${end+length/2} 0 ${n*terrain/2}" size="${length/2} ${half} ${n*terrain/2}" rgba=".64 .69 .72 1" friction="1 .005 .0001"/>`;
  }
  model=mj.MjModel.from_xml_string(xml.replace('<worldbody>','<worldbody>'+stairs));
  model.opt.timestep=config.physics_dt;
  if(model.nq!==36||model.nv!==35||model.nu!==29||Math.abs(model.opt.timestep-.005)>1e-12)
    throw new Error('Robot model or physics timestep does not match the policy.');
  data=new mj.MjData(model);
  torso=mj.mj_name2id(model,1,'torso_link');
  const sensor=mj.mj_name2id(model,20,'imu-pelvis-angular-velocity');
  gyro=model.sensor_adr[sensor];
  const fields=['geom_type','geom_bodyid','geom_group','geom_dataid','geom_size','geom_rgba'];
  if(fullGeometry)fields.push('mesh_vert','mesh_vertadr','mesh_vertnum','mesh_face','mesh_faceadr','mesh_facenum');
  const geometry={ngeom:model.ngeom,course:{...course,riser_m:terrain}};
  for(const field of fields) geometry[field]=Array.from(model[field]);
  postMessage({type:'geometry',geometry});
  reset();
}

function reset() {
  running=false;clearTimeout(timer);
  mj.mj_resetData(model,data);
  data.qpos.fill(0);data.qvel.fill(0);data.ctrl.fill(0);
  data.qpos[2]=.8;data.qpos[3]=1;
  data.qpos.set(config.default_q,7);
  mj.mj_forward(model,data);
  history=null;previous=new Float32Array(29);count=0;headingTarget=0;
  desired=[0,0,0];command=[0,0,0];turning=false;
  state=freshState();instantaneous=new Float32Array(187);
  publish(0);postMessage({type:'ready'});
}

function freshState() {
  return {mean:tensor(new Float32Array(187),[1,1,11,17]),
    variance:tensor(new Float32Array(187).fill(policyMeta.initial_variance),[1,1,11,17]),
    validity:tensor(new Float32Array(187),[1,1,11,17]),
    confidence:tensor(new Float32Array(187),[1,1,11,17]),
    memory:tensor(new Float32Array(policyMeta.memory_shape.reduce((a,b)=>a*b,1)),policyMeta.memory_shape)};
}

function nextState(outputs) {
  return {mean:outputs.next_mean,variance:outputs.next_variance,validity:outputs.next_validity,
    confidence:outputs.next_confidence,memory:outputs.next_memory};
}

function observation() {
  const q=data.qpos,v=data.qvel,[w,x,y,z]=q.slice(3,7),obs=new Float32Array(100);
  // Same sensor, feature order, units and gait phase as the native runner.
  obs.set(data.sensordata.slice(gyro,gyro+3),0);
  obs.set([2*(-z*x+w*y),-2*(z*y+w*x),1-2*(w*w+z*z)],3);
  for(let i=0;i<2;i++) command[i]+=clamp(desired[i]-command[i],-.02,.02);
  if(Math.abs(desired[2])>1e-6) {command[2]=desired[2];headingTarget=yaw(q);turning=true;}
  else {if(turning)headingTarget=yaw(q);turning=false;command[2]=clamp(.5*angle(headingTarget-yaw(q)),-1.57,1.57);}
  obs.set(command,6);
  for(let j=0;j<29;j++) {
    const i=config.mj_to_lab[j];obs[9+j]=q[7+i]-config.default_q[i];obs[38+j]=v[6+i];
  }
  obs.set(previous,67);
  const left=(count*.02 % .8)/.8,right=(left+.5)%1;
  obs.set([Math.sin(2*Math.PI*left),Math.sin(2*Math.PI*right),Math.cos(2*Math.PI*left),Math.cos(2*Math.PI*right)],96);
  for(let i=0;i<100;i++)obs[i]=clamp(obs[i],-100,100);
  return obs;
}

async function step() {
  const obs=observation();
  if(!history) {history=new Float32Array(500);for(let i=0;i<5;i++)history.set(obs,i*100);}
  else {history.copyWithin(0,100);history.set(obs,400);}
  const inferenceStart=performance.now();
  const outputs=await session.run({obs:tensor(obs,[1,100]),history:tensor(history,[1,500]),...state});
  inferenceMs=performance.now()-inferenceStart;
  state=nextState(outputs);instantaneous=outputs.instantaneous.data;
  const action=outputs.actions.data;
  if(!Array.from(action).every(Number.isFinite))throw new Error('Non-finite policy output. Reset the simulation.');
  previous=Float32Array.from(action,v=>clamp(v,-100,100));
  // The estimate and its rendering pose refer to the same control instant.
  // Publish each 50-Hz control instant; the UI coalesces frames on its display
  // clock. This avoids an additional 40-ms wait between visible robot poses.
  publish(outputs.actor_confidence.data[0]);
  const physicsStart=performance.now(), qpos=data.qpos, qvel=data.qvel, ctrl=data.ctrl;
  for(let sub=0;sub<4;sub++) {
    for(let j=0;j<29;j++) {
      const target=config.default_q[j]+.25*previous[config.lab_to_mj[j]];
      ctrl[j]=clamp(config.kp[j]*(target-qpos[j+7])-config.kd[j]*qvel[j+6],-config.effort[j],config.effort[j]);
    }
    mj.mj_step(model,data);
  }
  physicsMs=performance.now()-physicsStart;
  count++;
  const q=data.qpos,up=2*(q[3]**2+q[6]**2)-1;
  if(!Array.from(q).every(Number.isFinite)||up<.5||q[2]<.45) {
    running=false;postMessage({type:'fell'});
  }
}

function publish(confidence) {
  const belief=Float32Array.from(state.mean.data), cellConfidence=Float32Array.from(state.confidence.data);
  const instant=Float32Array.from(instantaneous);
  const geomPos=Float32Array.from(data.geom_xpos), geomMat=Float32Array.from(data.geom_xmat);
  postMessage({type:'frame',sentAt:performance.timeOrigin+performance.now(),time:count*.02,physicsTime:data.time,confidence,inferenceMs,physicsMs,
    belief,instantaneous:instant,cellConfidence,geomPos,geomMat,
    torsoPos:Array.from(data.xpos.slice(torso*3,torso*3+3)),
    torsoQuat:Array.from(data.xquat.slice(torso*4,torso*4+4)),
    base:Array.from(data.qpos.slice(0,7)),command:command.slice(),requestedCommand:desired.slice()},
    [belief.buffer,instant.buffer,cellConfidence.buffer,geomPos.buffer,geomMat.buffer]);
}

async function loop() {
  if(!running||busy)return;
  busy=true;const started=performance.now();
  try {await step();}catch(e){running=false;postMessage({type:'error',text:String(e.message||e)});}
  busy=false;
  if(running)timer=setTimeout(loop,Math.max(0,20-(performance.now()-started)));
}

async function idle() {running=false;clearTimeout(timer);while(busy)await new Promise(r=>setTimeout(r,2));}

self.onmessage=async ({data:msg})=>{
  try {
    if(msg.type==='init') {terrain=Number(msg.terrain)||0;fullGeometry=Boolean(msg.fullGeometry);await initialize();}
    else if(msg.type==='command') {desired=msg.value.map((v,i)=>clamp(Number(v)||0,i===0?-.5:-.6,i===0?.9:.6));}
    else if(msg.type==='play'&&initialized&&!running) {
      // A new episode starts at the speed selected before Start, as in native
      // constant-command evaluation. Later keyboard changes keep the ramp.
      if(count===0)command=desired.slice();
      running=true;loop();
    }
    else if(msg.type==='pause') {await idle();desired=[0,0,0];postMessage({type:'paused'});}
    else if(msg.type==='reset') {
      await idle();const nextTerrain=Number(msg.terrain)||0;
      if(nextTerrain===terrain)reset();else {terrain=nextTerrain;rebuild();}
    }
    else if(msg.type==='validate') {
      await idle();const f=await fetch(new URL(policyMeta.inference_reference,root)).then(r=>r.json());
      const feeds=Object.fromEntries(Object.entries(f.inputs).map(([k,v])=>[k,tensor(Float32Array.from(v.data),v.shape)]));
      const out=await session.run(feeds), errors={};
      for(const [key,expected] of Object.entries(f.outputs)) errors[key]=Math.max(...expected.map((v,i)=>Math.abs(v-out[key].data[i])));
      postMessage({type:'validation',errors});
    } else if(msg.type==='validate-sequence') {
      await idle();
      const samples=await fetch(new URL(policyMeta.inference_sequence,root)).then(r=>r.json());
      let testState=freshState(), testHistory=null;
      const errors={actions:0,belief:0,confidence:0,instantaneous:0};
      for(const sample of samples) {
        const obs=Float32Array.from(sample.obs);
        if(!testHistory){testHistory=new Float32Array(500);for(let i=0;i<5;i++)testHistory.set(obs,i*100);}
        else {testHistory.copyWithin(0,100);testHistory.set(obs,400);}
        const out=await session.run({obs:tensor(obs,[1,100]),history:tensor(testHistory,[1,500]),...testState});
        testState=nextState(out);
        for(const [key,actual] of Object.entries({actions:out.actions.data,belief:out.next_mean.data,
          confidence:out.actor_confidence.data,instantaneous:out.instantaneous.data})) {
          const expected=key==='confidence'?[sample.confidence]:sample[key];
          for(let i=0;i<expected.length;i++) {
            if(!Number.isFinite(actual[i]))throw Error('Non-finite sequential validation output.');
            errors[key]=Math.max(errors[key],Math.abs(actual[i]-expected[i]));
          }
        }
      }
      postMessage({type:'sequence-validation',steps:samples.length,errors});
    }
  }catch(e){running=false;postMessage({type:'error',text:String(e.message||e)});}
};
