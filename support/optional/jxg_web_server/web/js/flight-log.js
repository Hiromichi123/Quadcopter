import {floorIndex,inferenceIndex,slicePanel,bindScrub,markInferences,imageCursor} from './replay-slice.js?v=cursor1';
import * as THREE from 'three';
import {GazeboScene} from '../brain/js/gazebo-scene.js?v=log1';

const el=id=>document.getElementById(id);
const text=(id,v)=>{if (el(id).textContent!==v) el(id).textContent=v;};
const sourceName={demo:'模拟',import:'导入',stream:'接收流'};
const fields={2024:'货架盘点',2025:'野生动物巡查',2026:'空地协同'};
const resultName={complete:'完整结束',recording:'录制中',interrupted:'中断保留',no_pose:'无定位'};
const originLabel=m=>sourceName[m.source]+(m.simulated&&m.source!=='demo'?' · 模拟':'');
const fixed=(x,n=2)=>Number.isFinite(x)?x.toFixed(n):'—';
const clock=t=>new Date(t).toLocaleString('zh-CN',{month:'2-digit',day:'2-digit',hour:'2-digit',minute:'2-digit',second:'2-digit'});
const endpoint=id=>'/api/flights/'+id+'/';
const qOf=({roll,pitch,yaw})=>new THREE.Quaternion().setFromEuler(new THREE.Euler(roll,pitch,yaw,'ZYX'));
const pos=([x,y,z])=>({x,y,z});
const lighting={azimuth:104,elevation:48,temperature:5150,sun:1.25,sky:1.1,clouds:38,haze:2,occlusion:1.1,
  bounce:.8,softness:2,ev:-.05,glare:.09,vignette:.07,resolution:1024,reflections:.72,pendants:105,lamp:0,lampX:0,lampY:-1,lampZ:3};
let run=null,viewer,aircraft,track,target,marker,active,loading=0,playing=false,follow=false,live=false,now=0;
let lastFrame=0,prevPosition=null,warningTimer,shownEvent,rawToken=0,lastQuery=0,starting=false;
let entries=[],autoOpen=true,failures=0,rendered=0;

const drawSlice=slicePanel(el('slice'),el('inference'),()=>seek(now));
const showCamera=imageCursor(el('image'),el('imeta'));

async function api(path,body) {
  const response=await fetch(path,{cache:'no-store',...(body?{method:'POST',body:body instanceof File?body:JSON.stringify(body),
    headers:{'Content-Type':body instanceof File?'application/x-ndjson':'application/json'}}:{})});
  const result=await response.json();
  if (!response.ok) throw Error(result.error||'日志服务暂不可用');
  return result;
}
function warning(err) {
  el('error').hidden=false;
  text('error',err.message||String(err));
  clearTimeout(warningTimer);
  warningTimer=setTimeout(()=>el('error').hidden=true,5500);
}
function element(tag,value) {
  const node=document.createElement(tag);
  node.textContent=value;
  return node;
}

// Convert the field snapshot to the same GazeboScene primitives used in live simulation.
// The marked nose of static_quadcopter is +Y and the contact plane is at Z=0.
function sceneData(field) {
  const model=field.models.map(m=>{
    const drone=m.name==='static_quadcopter';
    const link={name:m.name,visual:m.parts.filter(p=>p.color||p.image).map((p,i)=>{
      const rgb=new THREE.Color('#'+p.color);
      const q=qOf({roll:p.rpy[0],pitch:p.rpy[1],yaw:p.rpy[2]});
      const geometry=p.shape==='box'?{box:{size:pos(p.size)}}:p.shape==='plane'?
        {plane:{size:pos(p.size),normal:{x:0,y:0,z:1}}}:{cylinder:{radius:p.size[0],length:p.size[1]}};
      const position=pos(p.pos);
      if (drone) position.z-=.08;
      return {name:'part_'+i,pose:{position,orientation:q},geometry,castShadows:!m.name.startsWith('hall_'),
        material:{diffuse:{r:rgb.r,g:rgb.g,b:rgb.b},...(p.image?{script:{name:'NUEDC/'+p.image}}:{})}};
    })};
    if (drone) link.pose={orientation:qOf({roll:0,pitch:0,yaw:-Math.PI/2})};
    return {name:m.name,pose:{position:pos(m.origin)},link:[link]};
  });
  if (field.year===2025) {
    const floor=model.find(m=>m.name==='floor'), visual=floor.link[0].visual;
    for (let i=0;i<9;i++) for (let j=0;j<7;j++) for(let k=0;k<5;k++) for(const vertical of [true,false]) {
      const x=.25+.5*i-floor.pose.position.x, y=.25+.5*j-floor.pose.position.y, d=.05+.1*k;
      visual.push({name:'survey_dash_'+visual.length,geometry:{box:{size:pos(vertical?[.012,.07,.001]:[.07,.012,.001])}},
                   pose:{position:pos([x+(vertical?0:d),y+(vertical?d:0),.001])}});
    }
  }
  return {model};
}

function buildTrail(){
  if(!aircraft)return;
  if(track) {
    track.removeFromParent();
    track.geometry.dispose();
    track.material.dispose();
  }
  const vertices=[];
  for(let i=1;i<run.poses.length;i++){
    const a=run.poses[i-1],b=run.poses[i];
    if(!b.gap)vertices.push(a.x,a.y,a.z,b.x,b.y,b.z);
    b.segments=vertices.length/3;
  }
  const g=new THREE.BufferGeometry();
  g.setAttribute('position',new THREE.Float32BufferAttribute(vertices,3));
  track=new THREE.LineSegments(g,new THREE.LineBasicMaterial({color:0x00ffc3,depthTest:false}));
  track.renderOrder=5;
  viewer.root.add(track);
}

async function world(session) {
  try {
    if(!viewer) {
      viewer=new GazeboScene(el('world'),()=>{});
      viewer.lighting.apply(lighting);
      viewer.resize();
    }
    const field=await api(session.url+'scene.json');
    if(run!==session)return;
    const result=await viewer.load(sceneData(field),'',{visuals:true,grid:false,collisions:false,
      netMode:1,printRoot:session.url+'prints/'});
    if(run!==session||!result)return;
    if(result.errors.length)throw Error('场景资产缺失 '+result.errors[0]);
    aircraft=viewer.models.get('static_quadcopter');
    viewer.pointer.visible=false;
    target=new THREE.Mesh(new THREE.OctahedronGeometry(.085),
      new THREE.MeshBasicMaterial({color:0xffa04a,wireframe:true,depthTest:false}));
    target.renderOrder=6;
    marker=new THREE.Group();
    const ring=new THREE.Mesh(new THREE.RingGeometry(.244,.257,56),
      new THREE.MeshBasicMaterial({color:0x17ffcc,side:THREE.DoubleSide,depthTest:false}));
    ring.renderOrder=8;
    const nose=new THREE.Mesh(new THREE.ConeGeometry(.047,.112,12),
      new THREE.MeshBasicMaterial({color:0xffb54f,depthTest:false}));
    nose.rotation.z=-Math.PI/2;nose.position.x=.32;nose.renderOrder=9;
    marker.add(ring,nose);viewer.root.add(target,marker);
    viewer.fit();
    buildTrail();
    el('empty').hidden=true;
    seek(now);
  } catch(e) {
    if(run!==session)return;
    aircraft=null;
    text('empty','三维渲染不可用，仍可查阅记录和相机帧。');
    el('empty').hidden=false;
    warning(e);
  }
}

function poseAt(t){
  const poses=run.poses,i=floorIndex(poses,t),a=poses[i],b=poses[i+1];
  if(!a || (b?.gap && t>a.t) || (!b && t-a.t>.35))return null;
  const p={...a},q=qOf(a);
  if(b && !b.gap && b.t>a.t) {
    const f=(t-a.t)/(b.t-a.t);
    for(const key of ['x','y','z','h','speed','vz'])p[key]+=f*(b[key]-p[key]);
    q.slerp(qOf(b),f);
    const angles=new THREE.Euler().setFromQuaternion(q,'ZYX');
    Object.assign(p,{roll:angles.x,pitch:angles.y,yaw:angles.z});
  }
  p.rotation=q;
  return p;
}

const statFields=[['相对高度','h','m'],['水平速度','speed','m/s'],['电压','voltage','V'],
  ['X','x','m'],['Y','y','m'],['Z','z','m'],['横滚','roll','°'],['俯仰','pitch','°'],['偏航','yaw','°']];
const numbers=statFields.map(([label,,unit])=>{
  const box=element('div',''),value=element('b','—');
  box.append(element('small',label),value,element('span',unit));el('stats').append(box);return value;
});

// Cache the height profile. Only the cursor moves between incoming batches.
const profile=document.createElement('canvas');
let graphKey='';
function graph(){
  const c=el('height'),ctx=c.getContext('2d');
  const {meta,poses}=run;
  const w=c.width,h=c.height,X=t=>t*w/Math.max(meta.duration,.01);
  const key=[run.id,meta.duration,poses.length,meta.gaps.length,run.inferences.length].join('/');
  if(graphKey!==key){
    graphKey=key;
    profile.width=w;profile.height=h;
    const g=profile.getContext('2d');
    let min=0,max=.1;
    for(const p of poses){min=Math.min(min,p.h);max=Math.max(max,p.h);}
    const Y=z=>h-9-(h-19)*(z-min)/(max-min);
    g.lineWidth=1.5;g.strokeStyle='#293a50';g.beginPath();
    for(let i=0;i<=8;i++){g.moveTo(i*w/8,0);g.lineTo(i*w/8,h);}
    for(let i=0;i<=2;i++){g.moveTo(0,10+i*(h-19)/2);g.lineTo(w,10+i*(h-19)/2);}
    g.stroke();
    for(const [a,b] of meta.gaps){
      g.fillStyle='#fba14e40';g.fillRect(X(a),0,X(b-a),h);
      g.fillStyle='#ffb85e';g.fillRect(X(a),0,2,h);g.fillRect(X(b),0,2,h);
    }
    const fill=g.createLinearGradient(0,0,0,h);
    fill.addColorStop(0,'#52ebc64d');fill.addColorStop(1,'#38d9b005');
    g.strokeStyle='#60e6c3';g.fillStyle=fill;g.lineWidth=3.8;g.lineJoin='round';
    let start;
    poses.forEach((p,i)=>{
      if(!i||p.gap){start=X(p.t);g.beginPath();g.moveTo(start,Y(p.h));}
      else g.lineTo(X(p.t),Y(p.h));
      if(!poses[i+1]||poses[i+1].gap){
        g.stroke();g.lineTo(X(p.t),h);g.lineTo(start,h);g.closePath();g.fill();
      }
    });
    markInferences(g,run.inferences,meta.duration,w);
    text('peak',Number.isFinite(meta.peak)?'最高 '+fixed(meta.peak)+' m':'');
    el('gap-key').hidden=!meta.gaps.length;
  }
  ctx.clearRect(0,0,w,h);ctx.drawImage(profile,0,0);
  ctx.fillStyle='#eef6ff';ctx.fillRect(Math.min(w-3,X(now)),0,3,h);
  el('seek').style.setProperty('--played',(100*now/Math.max(.01,meta.duration))+'%');
}

function seek(t){
  if(!run?.meta)return;
  const m=run.meta;
  now=Math.max(0,Math.min(m.duration,t));
  el('seek').value=now;
  text('time',fixed(now)+' / '+fixed(m.duration)+' s');
  const p=poseAt(now);
  const first=drawSlice(run.poses,now,p,run.inferences);
  el('seek').setAttribute('aria-valuetext',fixed(now)+' 秒');
  el('gapnote').hidden=!!p;
  text('gapnote',!run.poses.length?'无有效位姿记录':'定位中断 · 未插值');
  if(aircraft) {
    marker.visible=aircraft.visible=!!p;
    const prev=run.poses[floorIndex(run.poses,now)];
    const start=run.poses[first]?.segments||0;
    track.geometry.setDrawRange(start,Math.max(0,(prev?.segments||0)-start));
    target.visible=!!p?.setpoint && now-p.setpoint.t<1;
    if(target.visible) target.position.copy(p.setpoint);
    const cart=viewer.models.get('cart_A');
    if(cart) {
      cart.visible=!!p?.platform && now-p.platform.t<.5;
      if(cart.visible){
        cart.position.copy(p.platform);
        cart.rotation.z=p.platform.yaw;
      }
    }
    if(p) {
      aircraft.position.copy(p);
      aircraft.quaternion.copy(p.rotation);
      marker.position.copy(p);marker.rotation.z=p.yaw;
      if(prevPosition&&follow) {
        const delta=aircraft.position.clone().sub(prevPosition);
        viewer.controls.target.add(delta);viewer.camera.position.add(delta);
      }
      prevPosition=aircraft.position.clone();
    }else prevPosition=null;
    viewer.lighting.setTime(now);
    viewer.viewDirty=true;
  }
  numbers.forEach((b,i)=>{
    const v=p?.[statFields[i][1]];
    b.textContent=i===2&&now-p?.powerTime>2?'—':i<6?fixed(v):fixed(v*180/Math.PI,1);
  });
  const frame=run.images[floorIndex(run.images,now)];
  const fresh=frame&&now-frame.t<=1;
  el('video').hidden=!run.images.length;
  showCamera(fresh?run.url+'camera/'+frame.id:null,
    fresh?(m.simulated?'模拟相机':'记录帧')+' · '+fixed(frame.t)+' s':'',
    frame?'相机断流':'等待相机帧');
  text('phase',p?.phase||'—');
  const k=floorIndex(run.events,now);
  if(shownEvent!==k) {
    const previous=el('events').querySelector('.active');
    previous?.classList.remove('active');
    previous?.removeAttribute('aria-current');
    const event=el('events').children[k];
    event?.classList.add('active');
    event?.setAttribute('aria-current','time');
    shownEvent=k;
    // Scroll the event list alone, without moving the page or the camera.
    const box=el('events');
    if(event&&!box.matches(':hover,:focus-within')){
      const top=event.offsetTop;
      if(top<box.scrollTop||top+event.offsetHeight>box.scrollTop+box.clientHeight)
        box.scrollTop=Math.max(0,top-box.clientHeight/2);
    }
  }
  graph();
  scheduleMessage();
}

let pendingQuery;
function scheduleMessage(){
  clearTimeout(pendingQuery);
  if(playing||live){
    if(performance.now()-lastQuery>250)readMessage();
  }else{
    rawToken++;
    pendingQuery=setTimeout(readMessage,45);
  }
}
async function readMessage(){
  clearTimeout(pendingQuery);
  const channel=el('channel').value;
  if(!run?.meta||!channel)return;
  const token=++rawToken;
  lastQuery=performance.now();
  try{
    const result=await api(run.url+'sample?topic='+encodeURIComponent(channel)+'&t='+now);
    if(token!==rawToken)return;
    text('raw',result.id?JSON.stringify(result.message||result,null,2).slice(0,16384):'此时刻前暂无该通道记录');
  }catch(e){if(token===rawToken)warning(e);}
}

function pause(){
  playing=false;live=false;text('play','播放');el('play').setAttribute('aria-pressed','false');
  if(run) el('live').hidden=run.id!==active;
}
function jump(t){pause();seek(t);}
function renderLoop(t) {
  requestAnimationFrame(renderLoop);
  if(document.hidden)return;
  if(playing&&run?.meta){
    const next=now+Math.max(0,t-lastFrame)/1000*parseFloat(el('speed').value);
    if(next>=run.meta.duration)pause();
    seek(next);
  }
  lastFrame=t;
  if(viewer?.viewDirty&&aircraft) viewer.draw(false);
}

function describe(){
  const m=run.meta;
  text('title',m.field+' · '+fields[m.field]+(m.scenario?' / '+m.scenario:''));
  text('badge',originLabel(m)+'  /  '+resultName[m.status]+'  ·  '+fixed(m.distance,1)+' m');
  el('badge').hidden=false;
  text('summary',m.frames+' 个位姿 · '+m.images+' 帧影像 · '+m.gaps.length+' 段定位中断');
  text('total',m.count+' 条');
  text('events-n',run.events.length+' 条');
  el('seek').max=m.duration;
  const channel=el('channel').value;
  const list=Object.entries(m.channels).map(([topic,n])=>new Option(topic+' · '+n,topic));
  if(document.activeElement!==el('channel') || !channel)el('channel').replaceChildren(...list);
  el('channel').value=Object.hasOwn(m.channels,channel)?channel:Object.hasOwn(m.channels,'pose')?'pose':list[0]?.value;
  el('downloads').hidden=m.status==='recording';
  el('bundle').href=run.url+'archive.zip';el('json').href=run.url+'messages.jsonl';
  el('live').hidden=!active||active!==run.id||live;
  for(const e of run.events.slice(rendered)) {
    const b=element('button','');
    b.append(element('time',fixed(e.t)+' s'),element('span',e.text));
    b.dataset.topic=e.topic;
    b.title=e.topic;
    if(e.topic==='fault')b.classList.add('warning');
    b.onclick=()=>{el('channel').value=e.topic;jump(e.t);};
    el('events').append(b);
    rendered++;
  }
}

async function append(session){
  if(session.fetching)return;
  session.fetching=true;
  try {
    let more;
    do {
      const data=await api(session.url+'timeline?after='+session.after);
      if(run!==session)return;
      session.meta=data.meta;
      session.poses.push(...data.poses);
      session.events.push(...data.events);
      session.images.push(...data.images);
      session.modelMessages.push(...(data.inferences||[]));
      session.after=data.next;
      more=data.more;
    }while(more);
    if(session.modelMessages.length!==session.indexed){
      session.inferences=inferenceIndex(session.modelMessages);
      session.indexed=session.modelMessages.length;
    }
    describe();buildTrail();
    seek(live?session.meta.duration:now);
  }finally{session.fetching=false;}
}
async function open(id,current=false){
  const token=++loading;
  pause();live=current;
  prevPosition=null;aircraft=null;track=null;target=null;
  el('video').hidden=el('gapnote').hidden=true;
  showCamera(null,'');
  el('video').classList.remove('large');
  el('video').setAttribute('aria-pressed','false');
  drawSlice([],0,null,[]);
  text('raw','读取中…');
  el('empty').hidden=false;text('empty','正在载入架次…');
  el('events').replaceChildren();shownEvent=-1;rendered=0;
  el('channel').replaceChildren();el('downloads').hidden=true;
  el('badge').hidden=true;
  rawToken++;now=0;
  const selected=run={id,url:endpoint(id),poses:[],events:[],images:[],modelMessages:[],inferences:[],indexed:0,after:0};
  await append(selected);
  if(token!==loading)return;
  showLibrary();
  await world(selected);
}
function showLibrary(){
  const list=el('list');
  list.replaceChildren();
  for(const m of entries){
    const b=element('button','');
    const title=element('b',m.field+' · '+fields[m.field]);
    const detail=element('small',clock(m.created)+'  /  '+fixed(m.duration,1)+' s');
    const status=element('span',originLabel(m)+' · '+resultName[m.status]);
    const note=element('small',m.gaps.length?m.gaps.length+' 段断流':m.count.toLocaleString('zh-CN')+' 条');
    status.className='record-status';
    note.className=m.gaps.length?'warning':'record-count';
    b.dataset.status=m.status;
    b.append(title,detail,status,note);
    b.title=[m.scenario,m.count+' 条消息',m.images+' 帧影像'].filter(Boolean).join(' · ');
    b.classList.toggle('active',m.id===run?.id);
    b.setAttribute('aria-pressed',String(m.id===run?.id));
    b.onclick=()=>{autoOpen=false;open(m.id,m.id===active).catch(warning);};
    list.append(b);
  }
  if(!entries.length)text('list','暂无记录');
}
async function refresh(){
  entries=await api('/api/flights');
  showLibrary();
}
async function status(){
  try{
    const state=await api('/api/status');
    const changed=active!==state.run;
    active=state.run;
    el('stop').hidden=!['demo','stream'].includes(state.source);
    for(const key of ['field','twice','gap','start','import'])el(key).disabled=starting||!!state.source;
    text('state',state.source==='demo'?'模拟录制':state.source==='import'?'导入中':state.source==='stream'?'接收中':'空闲');
    text('progress',state.error||(state.source?state.count+' 条消息 · 后台保存中':'每架 12 秒，仅在本机生成数据。'));
    text('link',state.age>1?'接收已中断':'本机记录服务 · 在线');
    el('link').classList.toggle('offline',state.age>1);
    el('state').classList.toggle('recording',!!state.source);
    if(changed||(!run&&!entries.length)||(state.last&&!entries.some(e=>e.id===state.last)))await refresh();
    if(autoOpen&&active!==run?.id&&active)await open(active,true);
    else if(!run&&entries.length)await open(entries[0].id);
    else if(run?.meta?.status==='recording') {
      await append(run);
      if(run.meta.status!=='recording') {
        live=false;await refresh();
      }
    }
    failures=0;
  }catch(e){if(!failures++)warning(e);text('link','记录服务离线');el('link').classList.add('offline');}
  setTimeout(status,active?260:1200);
}

el('play').onclick=()=>{
  if(!run?.meta||!run.meta.duration)return;
  if(playing){pause();readMessage();return;}
  pause();if(now>=run.meta.duration)seek(0);
  lastFrame=performance.now();playing=true;text('play','暂停');el('play').setAttribute('aria-pressed','true');
};
function step(dir) {
  if(!run?.poses.length)return;
  const idx=floorIndex(run.poses,now+(dir<0?-.00001:0))+(dir>0?1:0);
  jump(run.poses[Math.min(run.poses.length-1,Math.max(0,idx))].t);
}
el('next').onclick=()=>step(1);el('back').onclick=()=>step(-1);
bindScrub(el('seek'),el('height'),pause,jump);
el('channel').onchange=readMessage;
el('live').onclick=()=>{pause();live=true;el('live').hidden=true;seek(run.meta.duration);};
el('video').onclick=()=>el('video').setAttribute('aria-pressed',String(el('video').classList.toggle('large')));
el('video').onkeydown=e=>{
  if(e.key==='Enter'||e.key===' '){e.preventDefault();el('video').click();}
};
el('home').onclick=()=>viewer?.fit();
el('top').onclick=()=>viewer?.fit(false,true);
el('follow').onclick=()=>{
  follow=!follow;el('follow').setAttribute('aria-pressed',String(follow));
  if(follow&&aircraft?.visible) {
    const delta=aircraft.position.clone().sub(viewer.controls.target);
    viewer.camera.position.add(delta);
    viewer.controls.target.copy(aircraft.position);
    viewer.viewDirty=true;
  }
};
el('refresh').onclick=()=>refresh().catch(warning);
el('start').onclick=async()=>{
  starting=true;el('start').disabled=true;autoOpen=true;
  try{await api('/api/demo',{field:+el('field').value,gap:el('gap').checked,count:el('twice').checked?2:1});}
  catch(e){warning(e);}finally{starting=false;}
};
el('stop').onclick=()=>api('/api/stop',{}).catch(warning);
el('import').onclick=()=>el('file').click();
el('file').onchange=async()=>{
  const file=el('file').files[0];if(!file)return;
  starting=true;el('import').disabled=true;
  try{
    const item=await api('/api/import',file);
    await refresh();await open(item.id);
  }catch(e){warning(e);}finally{el('file').value='';starting=false;}
};
document.body.classList.toggle('embedded',parent!==window);
el('leave').onclick=()=>parent.postMessage('close-flight-journal','*');
document.addEventListener('keydown',e=>{
  if(e.altKey||e.ctrlKey||e.metaKey||e.target.closest('select,textarea,[contenteditable],input:not([type=range])'))return;
  if(e.code==='Space'&&!e.target.closest('button,a,[role=button]')){
    e.preventDefault();if(!e.repeat)el('play').click();return;
  }
  if(e.key==='ArrowLeft'||e.key==='ArrowRight'){e.preventDefault();step(e.key==='ArrowLeft'?-1:1);}
});
document.addEventListener('visibilitychange',()=>{lastFrame=performance.now();});
status();requestAnimationFrame(renderLoop);
