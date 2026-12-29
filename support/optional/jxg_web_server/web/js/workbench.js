import {floorIndex,movieInferences,slicePanel,bindScrub,markInferences,imageCursor} from './replay-slice.js?v=cursor1';
import {renderField} from './field-monitor.js?v=recovery1';
import {setupPreview, showPlan, host, instruments, phaseName, cell} from './station.js?v=recovery1';
import {bindEdge,renderEdge,edgeOffline,modelStatus} from './edge-panel.js?v=recovery1';
let switchScope;
const el = id => document.getElementById('wb-'+id);
const all = query => document.querySelectorAll(query);
const endpoint = 'http://'+location.hostname+':18773';
const text = (id, value) => {
  if (el(id).textContent !== value) el(id).textContent = value;
};
const pretty = obj => JSON.stringify(obj,null,2);
const fixed = n => Number.isFinite(n) ? n.toFixed(2) : '—';
const labels = {dispatch:'请求决策',resolved:'调度决策',request:'请求模型',decision:'模型决策',receipt:'执行回执',finish:'任务结果'};
const canvas = document.createElement('canvas');
let mode, state, lastGood = 0, movie, recording, timer, toast, play, queued, frameBusy;
let historyRun, trail=[], pollSeq=0, plans={}, preview, connected=false, loadingPlans=false;
let library=[], replayRequest=0, opening=false, replaySamples=[];
const gzWorld = () => document.getElementById('gz-world').value;
const gzView = () => document.getElementById('gz-view');
const mountPending = () => document.getElementById('gz-payload').dataset.pending==='true';
const gzPending = () => gzView().getAttribute('aria-busy')==='true';
const selectedGazebo = () => gazebo.managed ? gazebo.source : gazebo.id ? '' : gzWorld();
function gazeboSample() {
  const f=gazebo.flight;
  if (!f?.running || !f.sample) {
    const field=Number(/^0\/nuedc_(\d{4})\.world$/.exec(gazebo.source)?.[1]);
    return f?.pose&&field?{...f.pose,field}:f?.pose;
  }
  if (!f.pose || !Number.isFinite(f.sample.ground_z)) return f.sample;
  // Keep timestamped mission context while using the more frequent observation.
  return {...f.sample,...f.pose,cell:cell(f.pose.x,f.pose.y),h:f.pose.z-f.sample.ground_z};
}
const selectedPlan = () => plans[selectedGazebo()]?.tasks.find(item=>item.id===el('gz-task').value);
const matchedWorld = () => !!gazebo.managed && gazebo.source===gzWorld();
const sampleOf = row => row.telemetry?.pose || (row.sample?.run ? row.sample : row.telemetry || row);
let cursor=0,frameStamp=0,modelIndex=[],readout,showFrame,manualRequest,lastDisplay;
const strip=document.createElement('canvas');
const playSpeed = () => Number(el('speed').value);
let index = 0, inControl = false, analyzing = false;
const running = name => state?.jobs?.[name] === null;
const selectedScene = () => el('world').selectedOptions[0].textContent;
const timestamp = t => new Date(t).toLocaleString('zh-CN',{hour12:false});

async function api(path, body, timeout=10000) {
  const res = await fetch(endpoint+'/'+path, {
    ...(body ? {method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)} : {}),
    cache:'no-store', signal:AbortSignal.timeout(timeout)
  });
  const data = await res.json();
  if (!res.ok) throw Error(data.error || '工作台请求失败');
  return data;
}
function notice(err) {
  text('toast',err.message || String(err));
  el('toast').hidden = false;
  clearTimeout(toast);
  toast = setTimeout(()=>el('toast').hidden=true,6000);
}
function fold(value) {
  document.body.classList.toggle('folded',value);
  el('fold').setAttribute('aria-expanded',String(!value));
  el('fold').title = value ? '展开左侧面板' : '收起左侧面板';
  window.dispatchEvent(new Event('resize'));
}
function renderEvents(events=[], result, analysis) {
  text('answer',analysis?.answer ? [timestamp(analysis.at*1000)+' · '+analysis.source+' · '+({local:'本机', '8b':'AGX 8B','30b':'AGX 30B'}[analysis.target]||'')+' · '+analysis.seconds+' s',analysis.prompt,analysis.answer].join('\n') : '');
  const key = JSON.stringify([events,result]);
  if (el('events').dataset.key === key) return;
  el('events').dataset.key = key;
  el('events').replaceChildren();
  if (!events.length && !result) el('events').textContent='暂无任务记录';
  const items = [...events];
  if (result && !items.some(e=>e[1]==='finish')) items.push([null,'finish',result]);
  items.reverse().forEach(([ms,kind,value],i)=>{
    const box=document.createElement('details'), title=document.createElement('summary'), detail=document.createElement('div');
    title.textContent=(ms==null?'':fixed(ms/1000)+' s · ')+(labels[kind]||kind)+' '+(value?.tool||value?.code||'');
    detail.textContent=pretty(value);
    box.open = i===0;
    box.append(title,detail);
    el('events').append(box);
  });
}
function metrics(d) {
  if (!d) return '';
  if (d.world) return d.world+'   ·   '+fixed(d.stats?.time)+' s   ·   '+(d.hud||'');
  if (d.vehicle==='Observer') return 'Observer   ·   静态观测';
  return [d.phase&&phaseName(d.phase),d.step,d.cell,'X '+fixed(d.x)+' m','Y '+fixed(d.y)+' m',
    d.h==null?'NED Z '+fixed(d.z_ned)+' m':'高度 '+fixed(d.h)+' m',
    '垂速 '+fixed(d.vz)+' m/s',
    Number.isFinite(d.roll) ? 'Roll '+fixed(d.roll*180/Math.PI)+'°' : '',
    Number.isFinite(d.pitch) ? 'Pitch '+fixed(d.pitch*180/Math.PI)+'°' : '',d.collision?'接触':d.landed?'已落地':''].filter(Boolean).join('   ·   ');
}
function plot(rows) {
  const map=el('track');
  const last=rows.at(-1);
  map.hidden=!Number.isFinite(last?.x)||!Number.isFinite(last?.y);
  if (map.hidden) return;
  const ctx=map.getContext('2d');
  ctx.clearRect(0,0,360,288);
  ctx.font='15px system-ui';
  ctx.textAlign='center';
  ctx.lineWidth=1;
  for(let x=1;x<=9;x++) for(let y=1;y<=7;y++) {
    const cx=x*36, cy=288-y*36;
    ctx.strokeStyle='#456076';
    ctx.strokeRect(cx-18,cy-18,36,36);
    if(y===3&&x>=3&&x<=5) {
      ctx.fillStyle='#aa625e';
      ctx.fillRect(cx-17,cy-17,34,34);
    }
    ctx.fillStyle='#b4cadf';
    if(y===7) ctx.fillText('A'+x,cx,15);
    if(x===1) ctx.fillText(y,9,cy+5);
  }
  ctx.strokeStyle='#62e5ca';
  ctx.lineWidth=4;
  ctx.beginPath();
  for(const d of rows) if(Number.isFinite(d.x)&&Number.isFinite(d.y)) ctx.lineTo(d.x*72,288-d.y*72);
  ctx.stroke();
  ctx.fillStyle='#ffdb82';
  ctx.beginPath();
  ctx.arc(last.x*72,288-last.y*72,7,0,2*Math.PI);
  ctx.fill();
}
let gazebo = {};
let launchingGazebo = false;
let mapSession;


async function readPlans() {
  if (loadingPlans) return;
  loadingPlans=true;
  el('gz-run').disabled=true;
  try {
    const res=await fetch('/api/gazebo/plans',{cache:'no-store',signal:AbortSignal.timeout(5000)});
    if (!res.ok) throw Error('无法读取任务目录，请刷新文件');
    plans=await res.json();
    mapSession=undefined;
  } catch(err) { plans={};mapSession=undefined;notice(err); }
  finally {loadingPlans=false;render();}
}

function renderGazebo() {
  const flight=gazebo.flight;
  // A pending world selection must never dispatch the active world's mission.
  const source=selectedGazebo(), entry=plans[source];
  const options=entry?.tasks||[];
  const picker=el('gz-task');
  if (mapSession!==source) {
    const prev=picker.value;
    mapSession=source;
    picker.replaceChildren(...options.map(task=>new Option(task.name,task.id)));
    const initial=options.find(t=>t.id===prev)||options.find(t=>t.mode==='static'&&!t.error)||options[0];
    if (initial) picker.value=initial.id;
  }
  if (flight?.running) {
    const selected=options.find(t=>t.id===flight.task);
    if (selected) picker.value=selected.id;
  }
  const plan=selectedPlan(), agent=['agent','field'].includes(plan?.mode);
  const same=matchedWorld(), pending=gzPending()||launchingGazebo;
  const busy=running('mission')||state.edge.job.running||state.profile==='bench'||state.busy||inControl||analyzing;
  const checks=[
    ['场景',same&&!gazebo.error&&!gazebo.stats?.paused],
    ['飞控与相机',!!flight?.ready],
    ...(agent?[['模型',!!state.online]]:[])
  ];
  let message='';
  if (!connected) message='控制服务离线';
  else if (launchingGazebo) message='正在校验并提交任务…';
  else if (gzPending()) message='场景切换中…';
  else if (gazebo.error) message=gazebo.error;
  else if (flight?.running) message='执行中';
  else if (same&&flight?.run&&!flight.retry&&plan?.mode==='field') message='请重置世界后执行下一次任务';
  else if (gazebo.managed && !same) message='地图选择已变化，请先加载新世界';
  else if (!entry && source.startsWith('0/nuedc_')) message='未找到任务目录，请刷新文件';
  else if (!options.length) message=gazebo.id&&!gazebo.managed?'外部世界只读':'此地图仅供场景观测';
  else if (plan?.error) message=plan.error;
  else if (!gazebo.id) message='加载世界后即可检查飞行条件';
  else if (!flight) message='此会话未启用飞控';
  else if (mountPending()) message='请先在「挂载」应用或撤销安装修改';
  else if (!plan) message='请选择任务';
  else if (gazebo.stats?.paused) message='请先运行仿真';
  else if (!flight.ready) message=flight.reason || '等待 PX4 和机载相机就绪';
  else if (busy) message='等待当前任务或推理结束';
  else if (agent&&!state.online) message='请在左侧「大脑」启动模型并等待就绪';
  const compose=!!plan?.compose;
  el('compose').hidden=!compose;
  text('field-label',compose?'自然语言任务':'技能匹配 · 可选');
  text('field-help',compose?'按顺序写出货位和整秒时长。仅规划不会起飞。':'留空使用默认描述。只执行与所选任务一致的技能。');
  picker.disabled=pending||!!flight?.running;
  el('field-prompt').hidden=plan?.mode!=='field';
  const input=el('field-intent');
  input.disabled=picker.disabled;
  if (input.dataset.plan!==plan?.id) {
    input.dataset.plan=plan?.id||'';
    input.value='';
    el('compose-source').value='search';
  }
  input.rows=compose?3:2;
  input.placeholder=compose?'输入本次飞行要求':'用自己的话描述所选任务';
  if(compose&&!message&&!input.value.trim())message='请输入任务要求或填入示例';
  el('gz-run').disabled=pending||!!message||loadingPlans||!plan?.digest;
  el('compose-plan').disabled=el('gz-run').disabled;
  el('compose-source').disabled=picker.disabled;
  el('compose-example').disabled=picker.disabled;
  const proof=flight?.derivation;
  const method=el('compose-source').value;
  const visible=!!(compose&&same&&flight?.task===plan.id&&proof?.steps?.length&&
    (flight.intent===input.value.replace(/[\r\n\t]+/g,' ').trim()&&method===proof.method||!flight.retry));
  el('compose-proof').hidden=!visible;
  if(visible){
    const label=proof.method==='reuse'?'教师示范 · '+proof.teacher:'自动组合 · 搜索 '+proof.expanded+' 个状态';
    const b=proof.binding;
    const params=[b.start_s?'起点 '+b.start_s+' s':'',b.slots?.join(' → '),b.follow_s?'伴飞 '+b.follow_s+' s':'',b.finish_s?'终点 '+b.finish_s+' s':''];
    text('compose-proof',[label,proof.steps.map(s=>phaseName(s.tool)).join(' → '),params.filter(Boolean).join(' · ')].join('\n'));
  }
  for (const id of ['gz-task','checks','gz-run','gz-summary']) el(id).hidden=!options.length;
  const inputSource=flight?.optics?.source==='enhanced'?'增强相机':'原生相机';
  text('gz-type',options.length?'PX4 SITL · Iris'+(same&&flight?' · '+inputSource:''):'');
  text('gz-map',entry?.name||gazebo.label||'请选择地图');
  const sample=same&&flight?.run&&flight.task===plan?.id?flight.sample:null;
  showPlan(plan,sample);
  renderField(plan,sample);
  const flags=JSON.stringify(checks);
  if (el('checks').dataset.flags!==flags) {
    el('checks').dataset.flags=flags;
    el('checks').replaceChildren(...checks.map(([name,ok])=>{
      const span=document.createElement('span');
      span.classList.toggle('online',ok);
      span.textContent=name;
      span.title=ok?'已就绪':'尚未就绪';
      return span;
    }));
  }
  text('gz-status',message||'飞行条件已就绪');
  el('gz-flight').hidden=!flight?.run;
  if (flight?.run) {
    const status=flight.running?'执行中':flight.result?.status==='planned'?'规划完成 · 未起飞':flight.code===0?'任务完成':'任务失败';
    text('gz-flight',[status,flight.sample?.phase?phaseName(flight.sample.phase):'',flight.sample?.cell,
      flight.sample?.step?phaseName(flight.sample.step):'',flight.result?.results?.message||flight.error].filter(Boolean).join('  ·  '));
  }
  if (mode==='gazebo') {
    const year=/^0\/nuedc_(\d{4})\.world$/.exec(source)?.[1];
    preview(mode,year,entry,plan);
    gzView().classList.toggle('idle',!gazebo.id);
  }
}

async function runGazeboTask(preview=false) {
  if (!connected || launchingGazebo || gzPending() || !matchedWorld() || el('gz-run').disabled) return;
  const expected=selectedPlan()?.digest;
  if (!expected) return;
  const target=state.target;
  const id = gazebo.id;
  const task = el('gz-task').value;
  const intent=selectedPlan()?.mode==='field'?el('field-intent').value.replace(/[\r\n\t]+/g,' ').trim():'';
  const reuse=!!selectedPlan()?.compose&&el('compose-source').value==='reuse';
  launchingGazebo = true;
  renderGazebo();
  try {
    // Load and validate the selected file, then execute exactly that version.
    let digest;
    for (const action of ['load_task','mission']) {
      const response = await fetch('/api/gazebo/control', {
        method:'POST', headers:{'Content-Type':'application/json'},
        body:JSON.stringify({id, action, task, digest, target, intent, reuse, preview})
      });
      const result = await response.json();
      if (!response.ok) throw Error(result.error);
      if (id !== gazebo.id) return;
      if (action==='load_task') {
        if (expected!==result.digest) {
          await readPlans();
          throw Error('任务文件已修改，预览已更新，请核对后再执行');
        }
        if (!connected || running('mission') || inControl || analyzing || !matchedWorld() || gzPending() || mountPending() || task!==el('gz-task').value) return;
        digest=result.digest;
      }
      else gazebo = result;
    }
  } catch (err) { notice(err); }
  finally {
    launchingGazebo = false;
    await poll();
  }
}

function render() {
  if (!state) return;
  renderGazebo();
  const {jobs,camera,logs,slot,sample,online,busy,scene,task}=state;
  const gzBusy = launchingGazebo || gazebo.flight?.running;
  const ready=!!camera.time, ue=running('ue'), flying=running('mission'), model=running('model');
  if (ue) el('world').value=scene;
  const flight=el('world').value==='flight';
  if (flying && task) el('task').value=task;
  const monitor=state.profile==='bench', remote=state.profile!=='local', rig=mode==='h25';
  const job=state.edge.job;
  const modelState=remote?modelStatus(state.edge):online ? (busy||slot.is_processing?'推理中':'就绪') : model?'加载中':jobs.model?'启动失败':'未启动';
  const engine=ready?'画面已连接':ue?'引擎启动或相机连接中':jobs.ue?'引擎已退出，请查看日志':'未启动';
  const taskState=flying?'执行中':jobs.mission===0?'已完成':jobs.mission?'执行失败，请查看日志':'未执行';
  const gz=!!gazebo.id&&!gazebo.error;
  const gzState=gazebo.error?'已断开':gz?(gazebo.stats?.paused?'暂停':'运行中'):'未启动';
  const sourceName=remote?'AGX '+(state.edge.model?.toUpperCase()||''):'本机 8B';
  const active=monitor?'只读监测':job.running&&job.action==='sitl'?'H25 联调中':rig?'H25 联调':mode==='gazebo'?'Gazebo '+gzState:mode==='airsim'?'AirSim '+engine:'本地回放';
  text('chip',connected?active+'　·　'+sourceName+' '+modelState:'控制服务未连接');
  text('slot',[modelState,slot.is_processing&&slot.decoded!=null?'已生成 '+slot.decoded+' tokens':'',
    slot.is_processing&&slot.n_prompt_tokens!=null?'输入 '+slot.n_prompt_tokens+' tokens':''].filter(Boolean).join('　·　'));
  const linkedFlight=job.running&&job.action==='sitl';
  const simServices=linkedFlight?[
    ['Gazebo · H25','独立会话',true],
    ['PX4 SITL',state.edge.ground?.frame?(state.edge.ground.frame.armed?'已解锁 · 仿真':'未解锁 · 仿真'):'等待遥测',!!state.edge.ground?.frame],
    ['机载任务','AGX 执行中',true]
  ]:[['Gazebo Classic',gzState,gz],['PX4 SITL',gazebo.flight?.ready?'已就绪':gazebo.flight?'未就绪':'未启动',gazebo.flight?.ready],
    ['UE5 + AirSim',engine,ready],['本机 · 8B',state.localOnline?'就绪':model?'加载中':'未启动',state.localOnline],
    ['模拟任务',gzBusy?'Gazebo 执行中':flying?'AirSim 执行中':'空闲',gzBusy||flying]];
  const peer=state.edge;
  const peerServices=[['AGX · SSH',peer.connected?'在线':'未连接',peer.connected],
    ['AGX · '+(peer.model?.toUpperCase()||'模型'),modelStatus(peer),peer.ready],
    ['Point-LIO 进程',!peer.connected?'未知':peer.processes.includes('pointlio_mapping')?'运行中':'未启动',peer.processes?.includes('pointlio_mapping')]];
  host(state,monitor?peerServices:remote||peer.wanted?[...peerServices,...simServices]:simServices);
  if (!connected && mode!=='replay') instruments(null,'连接中断');
  else if (monitor||rig) {
    const d=peer.ground?.frame, pos=d?.lio;
    const telemetry=rig&&peer.connected&&pos?{x:pos.xyz[0],y:pos.xyz[1],h:pos.xyz[2],roll:pos.rpy[0],
      pitch:pos.rpy[1],yaw:pos.rpy[2],vz:pos.vel[2],speed:Math.hypot(...pos.vel.slice(0,2))}:null;
    instruments(telemetry,telemetry?'Point-LIO · 仿真':'无实时位姿');
  } else if (mode!=='replay') {
    const fromGz=mode==='gazebo', current=fromGz?gazebo.flight?.sample:sample;
    const source=mode+':'+(current?.run||'');
    if (source!==historyRun) {historyRun=source;trail=[];}
    if (current?.run && current.i!==trail.at(-1)?.i) trail.push(current);
    const liveData=fromGz?gazebo.flight?.pose:ready&&flight?camera:null;
    const activeRun=fromGz?gazebo.flight?.running:flying;
    const d=fromGz?gazeboSample():activeRun&&current?.run?{...liveData,...current}:liveData;
    instruments(d,activeRun?phaseName(current?.phase):d?'实时位姿':'等待场景',activeRun?trail:[]);
    if (fromGz && trail.length && activeRun) {
      if (el('track').parentElement.id!=='gz-stage') document.getElementById('gz-stage').append(el('track'));
      plot(trail);
    } else if (fromGz) el('track').hidden=true;
  } else if (!movie) instruments(null,'等待回放');
  const log=Object.entries(logs).map(([name,v])=>'[ '+name+' ]\n'+v).join('\n');
  text('log',log||'暂无进程日志');
  text('ue-log',log);
  text('ue-status',engine+'。'+(ue?'':'首次启动可能需要编译着色器。'));
  text('task-state',(task==='agent'?'Agent':task?'静态 JSON':'模拟任务')+' · '+taskState+' '+(sample.step||''));
  const agent=el('task').value==='agent';
  text('task-info',agent?(online?'模型已就绪':'请先在左侧「大脑」启动模型'):'按预设航点执行，无需启动模型');
  el('world').disabled=ue||flying;
  el('task').disabled=flying;
  el('tasks').hidden=el('cameras').hidden=!flight;
  const unavailable={launch:ue||flying,model:model,'stop-ue':!ue||flying||busy||!!recording,
    'stop-model':gzBusy||!model||busy||flying,mission:gzBusy||!ready||!camera.landed||scene!=='flight'||busy||flying||(agent&&!online)};
  all('[data-op]').forEach(b=>b.disabled=!connected||inControl||monitor||!!job.running||unavailable[b.dataset.op]);
  all('[data-view]').forEach(b=>{b.disabled=!ue;b.classList.toggle('active',b.dataset.view===camera.camera);});
  el('infer').disabled=!connected||monitor||rig||job.running||(mode==='gazebo'&&(!gz||gzPending()))||gzBusy||analyzing||busy||!online||flying||mode==='replay'||(mode==='airsim'&&!ready);
  text('infer',busy||analyzing?'正在分析…':'分析当前帧');
  el('record').disabled=opening||!!recording?.stopping||!recording&&(!connected||mode==='replay'||(mode==='gazebo'&&(!gz||gzPending()))||(mode==='airsim'&&!ready));
  const data=ready?metrics(flying&&sample.run?sample:camera):'等待相机帧';
  text('air-data',data);
  if (mode==='airsim') {
    const year=flight?'2025':el('world').value;
    const info=plans['0/nuedc_'+year+'.world'];
    const plan=flight?info?.tasks.find(t=>t.id===el('task').value):null;
    showPlan(plan,task===plan?.mode?sample:null,el('air-summary'));
    preview(mode,!ready&&!ue?year:null,info,plan);
    plot(ready&&flight?(flying&&sample.run?trail:[camera]):[]);
    text('caption',selectedScene()+'　·　'+({down:'机载下视',follow:'跟随',survey:'俯视'}[camera.camera]||engine));
    text('hud',data);
    if (!ready) {
      el('image').hidden=true;
      el('blank').hidden=false;
      el('blank').querySelector('span').textContent=ue?engine:'在右侧选择场景并启动引擎';
    }
  }
  renderEdge(state,mode,!!(inControl||!connected||gzBusy||busy||flying||analyzing||opening||recording),endpoint);
  if (rig||monitor) {
    const pending=job.running&&['static','sitl'].includes(job.action)&&peer.run?.id!==job.id;
    const r=rig&&!pending?peer.run:null;
    text('events-label',monitor?'实机监测 · 无控制输出':'AGX 任务决策与回执');
    text('trace-note',r?timestamp(r.at*1000)+' · '+r.id:'');
    const events=r?.scheduling ? r.events.map(([ms,kind,v])=>
      [ms,({request:'dispatch',decision:'resolved'})[kind]||kind,v]) : r?.events;
    renderEvents(events,r?.result,null);
  } else if (mode==='gazebo') {
    const flight = gazebo.flight;
    text('events-label',flight?.run?'Gazebo · '+flight.run:'Gazebo 任务决策与回执');
    text('trace-note',flight?.running ? metrics(flight.sample) : '');
    renderEvents(flight?.events,flight?.result,state.analysis?.source==='gazebo'?state.analysis:null);
  } else if (mode!=='replay') {
    text('trace-note',sample.run?'对应 AirSim 任务的决策记录':'');
    text('events-label',sample.run?'本次任务 · '+sample.run:'任务决策与回执');
    renderEvents(state.events,state.result,state.analysis?.source==='airsim'?state.analysis:null);
  }
}
async function poll() {
  const seq=++pollSeq;
  clearTimeout(timer);
  try {
    const [data,session] = await Promise.all([
      api('status',null,4000),
      fetch('/api/gazebo/status',{cache:'no-store',signal:AbortSignal.timeout(3500)})
        .then(response=>response.json()).catch(()=>({}))
    ]);
    if (seq!==pollSeq) return;
    if (session.id===gazebo.id && gazebo.flight?.pose?.sim>session.flight?.pose?.sim) session.flight.pose=gazebo.flight.pose;
    gazebo=session;
    const changed=state?.profile!==data.profile;
    state=data;
    connected=true;
    if (changed) switchScope(state.profile);
    el('chip').classList.toggle('offline',state.profile!=='local'&&!state.edge.connected);
    lastGood=Date.now();
    render();
  } catch (err) {
    if (seq!==pollSeq) return;
    connected=false;
    el('chip').classList.add('offline');
    edgeOffline();
    console.warn('Workbench poll',err);
    text('chip','控制服务未连接');
    text('services','状态未知');
    text('resources','等待工作站重新连接');
    text('disk','');
    if (mode!=='replay') renderEvents();
    el('gz-run').disabled=true;
    text('gz-status','连接中断，已暂停提交');
    if (mode!=='replay') { instruments(null,'连接中断'); el('track').hidden=true; }
    all('[data-op],#wb-infer,#wb-record').forEach(b=>b.disabled=true);
    if (Date.now()-lastGood>4000 && mode==='airsim') {
      el('image').hidden=true;
      el('blank').hidden=false;
      el('blank').querySelector('span').textContent='连接中断，请重新打开桌面工作台';
    }
  } finally {if (seq===pollSeq) timer=setTimeout(poll,900);}
}
async function live() {
  if (mode!=='airsim'||!state?.camera.time||frameBusy||document.hidden||Date.now()-lastGood>4000) return;
  frameBusy=true;
  try {
    const image=new Image();
    image.crossOrigin='anonymous';
    image.src=endpoint+'/live.jpg?t='+Date.now();
    await image.decode();
    if (mode==='airsim' && state.camera.time && connected) {
      const old=el('image');
      image.id=old.id;
      image.alt='AirSim 实时画面';
      old.replaceWith(image);
      el('blank').hidden=true;
    }
  } catch { /* Status polling detects stale frames. */ }
  finally {frameBusy=false;}
}
async function capture(recordFrame=false) {
  let telemetry;
  if (mode==='gazebo') {
    const gz=await import('../brain/js/gazebo-view.js?v=atmo2');
    telemetry=gz.snapshot(canvas);
    if (gazebo.flight) {
      telemetry.pose=gazeboSample();
      telemetry.mid360=gazebo.flight.mid360;
      telemetry.optics=gazebo.flight.optics;
    }
  } else {
    const image=el('image');
    if (mode!=='airsim'||image.hidden||!image.naturalWidth||!state.camera.time) throw Error('等待有效的实时画面');
    canvas.width=image.naturalWidth;
    canvas.height=image.naturalHeight;
    canvas.getContext('2d').drawImage(image,0,0);
    telemetry={...state.camera,scene:state.scene};
  }
  // Archive in-flight requests alongside the JPEG, including calls that never returned.
  if(manualRequest)telemetry.inference=manualRequest;
  if(recordFrame&&recording){
    if(recording.failedInference){
      telemetry.inferenceEvents=[recording.failedInference];
      delete recording.failedInference;
    }
    const ev=mode==='gazebo'?gazebo.flight?.events:state.events;
    const run=mode==='gazebo'?gazebo.flight?.run:state.sample?.run;
    if(run&&ev?.length&&(recording.run===run||(mode==='gazebo'?gazebo.flight?.running:running('mission')))){
      const offset=recording.run===run?recording.eventCount||0:0;
      const changes=ev.slice(offset).filter(e=>['request','decision','dispatch','resolved'].includes(e[1]));
      const batch=changes.map(([,topic,data])=>({topic,data}));
      if(batch.length&&JSON.stringify(batch).length<15000)
        telemetry.inferenceEvents=[...(telemetry.inferenceEvents||[]),...batch];
      recording.run=run;recording.eventCount=ev.length;
    }
  }
  return {source:mode,telemetry,jpeg:canvas.toDataURL('image/jpeg',.85).split(',')[1]};
}
async function postEdge(action,value) {
  if (!connected||inControl) return;
  inControl=true;
  const {target,profile}=state;
  const policy=el('schedule').value, expected=state.edge.recommendation?.model;
  render();
  try { await api('edge',{action,value,target,profile,policy,expected}); }
  catch(err) {notice(err);}
  finally {inControl=false;await poll();}
}
async function control(action, extra={}) {
  if (!connected||inControl) return;
  inControl=true;
  render();
  try {
    await api('control',{action,target:state.target,profile:state.profile,scene:el('world').value,task:el('task').value,...extra});
  } catch (err) {notice(err);}
  finally {inControl=false;await poll();}
}
async function infer() {
  manualRequest={id:Date.now(),target:state.target,prompt:el('prompt').value};
  analyzing=true;
  render();
  try {await api('infer',{target:state.target,...await capture(),prompt:el('prompt').value},115000);}
  catch(err){
    if(recording)recording.failedInference={topic:'analysis',data:{...manualRequest,status:'failed',message:String(err.message||err).slice(0,500)}};
    notice(err);
  }
  finally {manualRequest=null;analyzing=false;await poll();}
}

async function finish() {
  const rec=recording;
  if (!rec||rec.stopping) return;
  rec.stopping=true;
  clearTimeout(queued);
  try {
    await rec.pending?.catch(()=>{});
    const result=await api('record',{action:'stop',token:rec.token});
    notice('已保存 '+result.count+' 帧，可在「记录」中回放');
  } catch(err){notice(err);}
  recording=null;
  text('record','● 录制');
  el('record').classList.remove('recording');
  refresh().catch(notice);
  render();
}
async function record() {
  if (recording) return finish();
  if (opening||!connected) return;
  opening=true;
  el('record').disabled=true;
  let first;
  try {
    first=await capture();
    recording=await api('record',{action:'start',source:first.source});
  } finally {opening=false;}
  if (document.hidden) return finish();
  const rec=recording;
  el('record').classList.add('recording');
  el('record').disabled=false;
  async function tick() {
    if (rec.stopping) return;
    const start=performance.now();
    try {
      const data=first||await capture(true);
      first=null;
      rec.pending=api('record',{action:'frame',token:rec.token,...data});
      const res=await rec.pending;
      if (rec.stopping) return;
      text('record','■ 停止 '+Math.floor(res.t)+' s');
      queued=setTimeout(tick,Math.max(0,250-(performance.now()-start)));
    } catch(err){await finish();notice(err);}
  }
  tick();
}
function pause() {
  cancelAnimationFrame(play);
  play=null;
  text('play','播放');
  el('play').setAttribute('aria-pressed','false');
}
function prepareStrip(){
  const c=el('strip'),g=strip.getContext('2d'),w=c.width,h=c.height;
  strip.width=w;strip.height=h;
  const duration=Math.max(.001,movie.duration),X=t=>w*t/duration;
  let lo=0,hi=.1,count=0;
  for(const d of replaySamples)if(Number.isFinite(d.h)){lo=Math.min(lo,d.h);hi=Math.max(hi,d.h);count++;}
  text('axis-label',count?'高度 · 峰值 '+fixed(hi)+' m':'帧时间线');
  g.fillStyle='#25374e';
  for(let i=0;i<=10;i++)g.fillRect(w*i/10,0,2,h);
  for(let i=0;i<3;i++)g.fillRect(0,10+i*35,w,2);
  g.beginPath();g.lineWidth=4;g.strokeStyle='#59ddc4';
  let start=true;
  for(const [i,d] of replaySamples.entries()){
    if(d.gap){
      const previous=replaySamples[i-1];
      g.fillStyle='#ffb65b36';g.fillRect(X(previous.t+1),0,X(d.t-previous.t-1),h);
    }
    if(!count){g.fillStyle='#87bbff';g.fillRect(X(d.t),36,2,26);continue;}
    if(!Number.isFinite(d.h)){start=true;continue;}
    g[start||d.gap?'moveTo':'lineTo'](X(d.t),h-10-(h-22)*(d.h-lo)/(hi-lo));
    start=false;
  }
  g.stroke();markInferences(g,modelIndex,duration,w);
}
function frameAt(t,force=false){
  if(!movie||mode!=='replay')return;
  cursor=Math.min(movie.duration,Math.max(0,t));
  const i=floorIndex(movie.rows,cursor),d=movie.rows[i],data=replaySamples[i];
  const changed=force||i!==index;
  index=i;
  const range=el('seek'),progress=cursor/Math.max(.001,movie.duration);
  range.value=cursor;
  range.setAttribute('aria-valuetext',fixed(cursor)+' 秒');
  range.style.setProperty('--played',(100*progress)+'%');
  const c=el('strip'),ctx=c.getContext('2d');
  ctx.clearRect(0,0,c.width,c.height);ctx.drawImage(strip,0,0);
  ctx.fillStyle='#ebf5ff';ctx.fillRect(Math.min(c.width-3,c.width*progress),0,3,c.height);
  text('time',fixed(cursor)+' / '+fixed(movie.duration)+' s');
  const known=d&&cursor-d.t<=1;
  const sample=known?data:null;
  readout(replaySamples,cursor,sample,modelIndex);
  const when=fixed(d?.t)+' s',number=(i+1)+' / '+movie.rows.length+' 帧';
  el('blank').hidden=true;
  el('camera-time').hidden=false;
  el('camera-time').classList.toggle('stale',!!d&&!known);
  const source=movie.id.startsWith('record/')?'录制画面':'记录帧';
  showFrame(d?endpoint+'/'+movie.id+'/'+d.i+'.jpg':null,
    (known?source:'缺帧，保留上一帧')+' · '+when,'等待首帧');
  text('sample-time',known?number+' · '+when:'无同步帧');
  text('frame-index',number);
  el('back').disabled=i<0||i===0&&cursor<=d.t;
  el('next').disabled=i>=movie.rows.length-1;
  const events=movie.events.filter(([ms])=>Number.isFinite(ms)&&ms<=cursor*1000+1e-6);
  const end=cursor>=movie.duration;
  const eventKey=[i,events.length,known,end].join('/');
  if(!changed&&lastDisplay===eventKey)return;
  lastDisplay=eventKey;
  instruments(sample,known?'回放 · '+(data.phase?phaseName(data.phase):'录制'):'等待定位',replaySamples,i);
  let current;
  for(const b of el('chapters').children){
    b.classList.remove('active');
    if(Number(b.dataset.frame)<=i)current=b;
  }
  current?.classList.add('active');
  const cold=d?.phase==='ready'&&d.landed&&d.i===0;
  text('hud',known?(cold?'起飞前首帧 · 下视可能全黑　':'')+metrics(data):'此时刻没有同步遥测');
  const analysis=movie.analyses.find(x=>x.t<=cursor)?.analysis;
  text('trace-note',end?'已到达记录末尾':'决策随画面时间更新');
  renderEvents(events,end?movie.result:null,analysis);
  text('row',pretty({frame:known?d:null,decision:events.at(-1),analysis,result:end?movie.result:null}));
}
function advance(stamp){
  const dt=Math.max(0,stamp-frameStamp)/1000;
  frameStamp=stamp;
  frameAt(cursor+dt*playSpeed());
  if(cursor>=movie.duration)return pause();
  play=requestAnimationFrame(advance);
}
function jumpTo(time){
  if(!movie||mode!=='replay')return;
  pause();frameAt(time,true);
}
function seek(i){
  if(movie)jumpTo(movie.rows[Math.max(0,Math.min(movie.rows.length-1,i))].t);
}
function stepReplay(dir){
  if(!movie)return;
  seek(dir>0?index+1:floorIndex(movie.rows,cursor-.000001));
}
function chapters() {
  const list=el('chapters');
  list.replaceChildren();
  let last;
  replaySamples.forEach((d,i)=>{
    const key=JSON.stringify([d.phase,d.step]);
    if (!d.phase || key===last) return;
    last=key;
    const b=document.createElement('button');
    b.dataset.frame=i;
    b.textContent=fixed(d.t)+' s　'+phaseName(d.phase)+(d.cell?' · '+d.cell:'');
    b.title=d.step||'';
    b.onclick=()=>seek(i);
    list.append(b);
  });
}
async function openReplay(item) {
  const token=++replayRequest;
  pause();
  const data=await api(item.id);
  if (token!==replayRequest || mode!=='replay') return;
  if (!data.rows.length) throw Error('尚未收到第一帧');
  const rows=data.rows.filter(row=>Number.isFinite(row.t)&&row.t>=0).sort((a,b)=>a.t-b.t);
  if(!rows.length)throw Error('此记录没有有效时间戳');
  const events=(data.events||[]).filter(e=>Number.isFinite(e[0])).sort((a,b)=>a[0]-b[0]);
  movie={...item,...data,rows,events,analyses:rows.filter(x=>x.analysis).reverse(),
    duration:Math.max(rows.at(-1).t,(events.at(-1)?.[0]||0)/1000)};
  modelIndex=movieInferences(rows,events);
  replaySamples=rows.map((row,i)=>{
    const d=sampleOf(row);
    return {...d,t:row.t,h:d.h??d.z??-d.z_ned,gap:i>0&&row.t-rows[i-1].t>1};
  });
  prepareStrip();
  el('seek').max=movie.duration;
  el('details').hidden=el('player').hidden=el('cuts').hidden=false;
  text('caption',timestamp(item.time)+'　'+item.name);
  text('events-label','回放 · '+timestamp(item.time));
  chapters();
  frameAt(rows[0].t,true);
  showLibrary();
  el('controls').scrollTop=0;
}
function showLibrary() {
  const filter=el('filter').value;
  const list=el('library');
  list.replaceChildren();
  for (const item of library) {
    if (filter&&!item.name.startsWith(filter)&&!item.id.startsWith(filter)) continue;
    const btn=document.createElement('button');
    const title=document.createElement('b'), time=document.createElement('small');
    title.textContent=item.name;
    time.textContent=timestamp(item.time);
    btn.append(title,time);
    if (item.outcome) {
      const badge=document.createElement('span');
      badge.textContent=item.outcome==='succeeded'?'完成':'未完成';
      badge.className=item.outcome==='succeeded'?'ok':'fail';
      btn.append(badge);
    }
    btn.classList.toggle('active',item.id===movie?.id);
    btn.onclick=()=>openReplay(item).catch(notice);
    list.append(btn);
  }
  if (!list.children.length) list.textContent='没有匹配的记录';
}
async function refresh() {
  library=await api('library');
  showLibrary();
}
export async function initWorkbench(setTab, showVisual, required) {
  if (!required) {
    try {await api('status',null,1800);} catch {return;}
  }
  document.body.classList.add('workbench');
  document.title='Quadcopter · 飞行工作台';
  el('bar').hidden=false;
  all('[data-op],#wb-infer,#wb-record').forEach(b=>b.disabled=true);
  const panels = {};
  for (const name of ['gazebo', 'air', 'library']) {
    const panel = document.querySelector('[data-brain-panel="' + name + '"]');
    panel.removeAttribute('data-brain-panel');
    panel.removeAttribute('role');
    el('controls').append(panel);
    panels[name] = panel;
  }
  panels.edge=el('edge-panel');
  el('controls').append(panels.edge);
  el('controls').hidden = false;
  bindEdge(postEdge,render);
  preview=setupPreview();
  gzView().addEventListener('aircraft',({detail})=>{
    if (!connected||mode!=='gazebo'||detail.id!==gazebo.id||!gazebo.flight) return;
    const flight=gazebo.flight;
    flight.pose=detail.pose;
    instruments(gazeboSample(),flight.running?phaseName(flight.sample?.phase):'实时位姿',flight.running?trail:[]);
  });
  document.getElementById('gz-world').addEventListener('worldchoice',render);
  document.getElementById('gz-world').addEventListener('sessionchange',poll);
  document.getElementById('gz-scan').addEventListener('click',readPlans);
  const tabPane=name=>{
    el('controls').scrollTop=0;
    all('[data-pane]').forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.pane===name)));
    all('#gazebo-controls [data-tool]').forEach(s=>s.classList.toggle('pane-out',s.dataset.tool!==name));
  };
  all('[data-pane]').forEach(b=>b.onclick=()=>tabPane(b.dataset.pane));
  document.getElementById('gz-payload-open').onclick=()=>tabPane('payload');
  tabPane('mission');
  el('tools').onclick=()=>{
    const on=document.body.classList.toggle('show-tools');
    el('tools').setAttribute('aria-expanded',String(on));
    if (!on) setTab(document.querySelector('[data-tab-group="brain"].active')?'brain-inference':'brain-host');
  };
  const right=hide=>{
    document.body.classList.toggle('hide-controls',hide);
    el('right').setAttribute('aria-expanded',String(!hide));
    window.dispatchEvent(new Event('resize'));
  };
  el('right').onclick=()=>right(!document.body.classList.contains('hide-controls'));
  setTab('brain-host');
  function switchEngine(target) {
    if ((recording||opening) && target!==mode) return notice('切换视图前请先停止录制');
    replayRequest++;
    pause();
    mode=document.body.dataset.engine=target;
    const gz=mode==='gazebo', replay=mode==='replay';
    document.body.classList.toggle('gazebo-active',gz);
    showVisual(gz?'gazebo':'workbench');
    el('stage').hidden=gz;
    const special=['bench','h25'].includes(mode);
    const panel = special ? panels.edge : gz ? panels.gazebo : replay ? panels.library : panels.air;
    Object.values(panels).forEach(item => {item.hidden = item !== panel;});
    el('controls').scrollTop = 0;
    el('screen').append(el('track'));
    el('track').hidden=true;
    if (replay||special) preview('replay');
    el('toast').hidden=true;
    el('player').hidden=el('cuts').hidden=!replay||!movie;
    if(!replay){showFrame(null,'');el('camera-time').hidden=true;}
    el('image').hidden=true;
    el('blank').hidden=false;
    el('blank').firstElementChild.textContent=replay?'录制回放':'UE5 + AirSim';
    el('blank').querySelector('span').textContent=replay?'选择右侧的一次记录':'选择右侧场景并启动引擎';
    text('caption',replay?'录制与任务历史':'UE5 + AirSim');
    text('hud','');
    if (special) {
      el('blank').hidden=true;
      text('caption',mode==='bench'?'实机监测 · 只读':'2025 地面站 · 独立仿真');
    }
    if (replay) {
      if (movie) {
        text('caption',timestamp(movie.time)+'　'+movie.name);
        text('events-label','回放 · '+timestamp(movie.time));
        frameAt(cursor,true);
      }
      else {
        text('events-label','回放 · 请先选择记录');
        text('trace-note','');
        renderEvents();
      }
      refresh().catch(notice);
    }
    all('button[data-engine]').forEach(b=>b.classList.toggle('active',b.dataset.engine===target));
    render();
  }
  switchScope=profile=>{
    const bench=profile==='bench';
    document.body.dataset.profile=profile;
    el('bar').querySelector('.wb-switch').hidden=bench;
    document.querySelector('button[data-engine="h25"]').hidden=profile!=='edge';
    if (bench) {
      document.body.classList.remove('show-tools');
      el('tools').setAttribute('aria-expanded','false');
      setTab('brain-host');
    }
    if (bench||mode==='bench'||(mode==='h25'&&profile!=='edge')) switchEngine(bench?'bench':'gazebo');
    else if (profile==='edge'&&state.edge.job.running&&['static','sitl'].includes(state.edge.job.action)) switchEngine('h25');
  };
  all('button[data-engine]').forEach(b=>b.onclick=()=>switchEngine(b.dataset.engine));
  all('[data-op]').forEach(b=>b.onclick=()=>control(b.dataset.op));
  all('[data-view]').forEach(b=>b.onclick=()=>control('view',{view:b.dataset.view}));
  el('fold').onclick=()=>fold(!document.body.classList.contains('folded'));
  el('gz-run').onclick=()=>runGazeboTask();
  el('compose-plan').onclick=()=>runGazeboTask(true);
  el('compose-source').onchange=renderGazebo;
  el('field-intent').oninput=renderGazebo;
  el('compose-example').onclick=()=>{
    el('field-intent').value=selectedPlan()?.id==='warehouse'?
      '起飞后先悬停2秒，依次抽查 A2、C5，在黑圆上方悬停3秒再降落。':
      '车动后起飞，伴飞4秒，全程不接触车顶，返回H上空悬停2秒，降落并等待完圈。';
    renderGazebo();
  };
  el('gz-task').onchange=render;
  el('world').onchange=el('task').onchange=render;
  el('infer').onclick=infer;
  el('record').onclick=()=>record().catch(err=>{notice(err);render();});
  el('refresh').onclick=()=>refresh().catch(notice);
  el('filter').onchange=showLibrary;
  showFrame=imageCursor(el('replay-image'),el('camera-time'));
  readout=slicePanel(el('slice'),el('inference'),()=>frameAt(cursor,true));
  bindScrub(el('seek'),el('strip'),pause,jumpTo);
  el('back').onclick=()=>stepReplay(-1);
  el('next').onclick=()=>stepReplay(1);
  document.addEventListener('keydown',e=>{
    if(mode!=='replay'||!movie||e.altKey||e.metaKey||e.ctrlKey||e.target.closest('input:not([type=range]),select,textarea,[contenteditable]'))return;
    if(e.code==='Space'&&!e.target.closest('button,a,summary')){
      e.preventDefault();if(!e.repeat)el('play').click();return;
    }
    if(e.key==='ArrowRight'||e.key==='ArrowLeft'){
      e.preventDefault();stepReplay(e.key==='ArrowRight'?1:-1);
    }
  });
  el('play').onclick=()=>{
    if(play)return pause();
    if(!movie?.duration)return;
    if(cursor>=movie.duration)frameAt(0,true);
    text('play','暂停');el('play').setAttribute('aria-pressed','true');
    frameStamp=performance.now();play=requestAnimationFrame(advance);
  };
  document.addEventListener('visibilitychange',()=>{if(document.hidden&&play)pause();});
  el('export').onclick=()=>{
    const link=document.createElement('a');
    link.href=URL.createObjectURL(new Blob([pretty(movie)],{type:'application/json'}));
    link.download=movie.id.replace('/','-')+'.json';
    link.click();
    setTimeout(()=>URL.revokeObjectURL(link.href),5000);
  };
  window.addEventListener('beforeunload',e=>{if(recording){e.preventDefault();e.returnValue='';}});
  document.addEventListener('visibilitychange',()=>{if(document.hidden&&recording) finish();});
  switchEngine('gazebo');
  readPlans();
  poll();
  setInterval(live,140);
}
