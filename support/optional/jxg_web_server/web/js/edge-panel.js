import {meter} from './station.js?v=recovery1';
const el=id=>document.getElementById('wb-'+id);
const put=(id,value)=>{if(el(id).textContent!==value) el(id).textContent=value;};
const time=t=>t?new Date(t*1000).toLocaleString('zh-CN',{hour12:false}):'—';
const unit=(n,u='',dec=1)=>Number.isFinite(n)?n.toFixed(dec)+u:'—';
const card=(title,value,note='')=>{
  const box=document.createElement('div');
  for (const [tag,v] of [['small',title],['b',value],['span',note]]) {
    const x=document.createElement(tag); x.textContent=v; box.append(x);
  }
  return box;
};
const jobNames={static:'静态测试',sitl:'H25 联调',model:'模型操作',doctor:'设备检查'};
const names={'8b':'8B','30b':'30B-A3B'};
const animals={tiger:'虎',elephant:'象',monkey:'猴',wolf:'狼',peacock:'孔雀'};
const issueNames={'MID-360 neighbor not confirmed':'未确认 MID-360 网络连接',
  'base to IMU lever arm unmeasured':'缺少机体到雷达 IMU 的实测偏移',
  'set fcu_by_id to a verified device in /dev/serial/by-id':'尚未指定飞控串口',
  'set camera_by_id to a verified device in /dev/v4l/by-id':'尚未指定下视相机'};
let gridAt=0, lastGrid;
export function modelStatus(e) {
  if (!e.connected) return '未连接';
  if (e.conflict) return '端口冲突';
  if (e.job.running&&e.job.action==='model') return e.job.model==='stop'?'关闭中':'切换中';
  if (e.ready) return e.slot.is_processing?'推理中':'就绪';
  if (e.model) return '加载中';
  return Object.values(e.units).includes('failed')?'启动失败':'未启动';
}
export function bindEdge(post,render) {
  el('scope').onchange=()=>post('profile',el('scope').value);
  el('connect').onclick=()=>post(el('connect').dataset.action);
  el('apply').onclick=()=>post('model',el('model-size').value);
  el('stop').onclick=()=>post('model','stop');
  el('model-size').onchange=el('schedule').onchange=render;
  for (const id of ['doctor','static','sitl']) el(id).onclick=()=>post(id);
}
export function edgeOffline() {
  for(const id of ['scope','connect','apply','stop','static','sitl','doctor','model-size','schedule']) el(id).disabled=true;
  el('node-data').hidden=el('edge-screen').hidden=true;
  el('peer').className='';
  el('dispatch').hidden=el('brain-work').hidden=true;
  put('advice','');put('peer','数据中断');put('link','控制服务离线');put('slot','数据已失效');
  put('brain-stats','');put('model-host','等待工作台恢复连接');
  put('check-time','数据已失效');put('processes','');
  for(const id of ['issues','reports','result','activity','sitl-state','model-job','llama','bench-json','edge-result']) put(id,'');
}
function system(e) {
  const {connected:on,wanted,stats:s}=e;
  put('peer',on?'已连接':wanted?(e.error?'重连中':'连接中'):'未连接');
  el('peer').className=on?'online':wanted?'waiting':'';
  put('link',e.paired?(e.address||'quad-agx')+(on?' · '+unit(e.age,' s')+' 前':''):'尚未配对');
  el('connect').dataset.action=wanted?'disconnect':'connect';
  put('connect',on?'断开':wanted?'取消':'连接');
  put('link-error',e.error||'');
  el('node-data').hidden=!on;
  if (!on) return;
  const total=(s.used+s.available)/1024;
  el('node-meters').replaceChildren(
    meter('统一内存',unit(s.used/1024)+' / '+unit(total)+' GiB',s.used/1024/total),
    meter('GPU',s.gpu>=0?unit(s.gpu,'%',0):'—',s.gpu/100));
  el('node-values').replaceChildren(card('CPU',unit(s.cpu,'%',0)),card('温度',unit(s.hot,' °C')),
    card('功耗',unit(s.watts,' W')),card('可用内存',unit(s.available/1024,' GiB')),
    card('交换',unit(s.swap,' MiB',0)),card('剩余磁盘',unit(s.disk,' GiB',0)));
  put('processes',e.host+' · '+(e.processes.length?e.processes.join(' / '):'未检测到定位或任务进程'));
}
function bench(e) {
  el('edge-grid').hidden=el('edge-map').hidden=true;
  const cfg=e.board||{}, reports=cfg.reports||{}, doctor=reports.doctor;
  const status=dev=>!e.connected?'未知':!dev?.name?'未配置':dev.present?'节点存在':'节点缺失';
  const node=(name,dev)=>card(name,status(dev),dev?.name||'未确认设备身份');
  put('edge-type','AGX ORIN　/　硬件监测');
  put('edge-title',e.connected?'机载设备概览':'等待连接 AGX');
  put('edge-sub','只读模式 · 仿真遥测已隔离，未启用实机控制');
  el('edge-cards').replaceChildren(node('PX4 飞控',cfg.fcu),node('下视相机',cfg.camera),
    card('MID-360',!doctor?.network?'未检查':doctor.network.seen?'上次网络可达':'上次未确认',cfg.lidar||'—'));
  put('edge-foot',e.connected?'机体 → IMU 偏移　'+(cfg.offset?cfg.offset.join(' / ')+' m':'未测量')+'　·　设备节点存在不代表可用':'未收到当前设备数据');
  const hw=el('hardware');
  hw.hidden=!e.connected;
  const network=doctor?.network;
  hw.replaceChildren(
    meter('设备',e.device?.replace('NVIDIA Jetson ','')||'—'),
    meter('管理连接','SSH · '+(e.address||e.host||'—')),
    meter('雷达网络 · 上次检查',network?network.device+' · '+network.host:'未检查'),
    meter('最近设备检查',doctor?(doctor.status==='PASS'?'配置通过':('待检查 '+doctor.issues.length+' 项')):'无记录'),
    meter('飞控指令','已禁用')
  );
  const issues=doctor?.issues||[];
  put('check-time',doctor?'上次检查 · '+time(doctor.time):'暂无检查记录');
  el('issues').replaceChildren(...issues.map(msg=>card('待检查',issueNames[msg]||msg)));
  if (doctor&&!issues.length) put('issues',doctor.status==='PASS'?'配置检查通过，未验证实飞条件':'检查未完成');
  el('reports').replaceChildren(...Object.entries({fcu:'飞控心跳',camera:'相机',lidar:'实物定位',selftest:'合成定位自测'}).map(([k,label])=>{
    const r=reports[k],hz=r?.streams?.odom?.hz;
    return card(label,(r?.status||'无记录')+(hz?' · '+hz+' Hz':''),r?time(r.time):'');
  }));
  put('bench-json',e.board?JSON.stringify(e.board,null,2):'');
}
const policies={adaptive:'按需复核',agent:'原始 Agent'};
const stages={start:'启动',rule:'规则',scan:'巡查',planner:'请求模型',planner_done:'模型返回',
  review:'视觉复核',accepted:'采纳',recheck:'复拍',complete:'结束'};
const reasons={shortest:'选用较短路线',verified_count:'计数证据一致',legacy:'多目标',multiple:'多类目标',
  match:'类别与数量一致',duplicate:'同类多目标',disagree:'类别或数量不符',border:'接近格线',
  weak:'低置信度',unavailable:'复核失败',budget:'预算不足',rows:'按行覆盖',cols:'按列覆盖',
  static:'静态测试',sitl:'动力学仿真',executor:'任务决策',COMPLETED:'任务完成'};
function dispatch(info,current,latency) {
  const m=info?.result?.scheduling||info?.scheduling;
  el('dispatch').hidden=el('brain-work').hidden=!m;
  if(!m) return;
  const policy=policies[m.policy]||m.policy;
  const title=[current?'本次':'最近',names[info.model],policy].filter(Boolean).join(' · ');
  put('policy-name',title);
  put('brain-work',title+'　规则 '+m.rules+' / 规划 '+m.planner_calls+' / 视觉 '+m.reviews);
  const budget=el('budget');
  const key=JSON.stringify([m,info.id,info.recent,current,latency]);
  if(budget.dataset.key===key) return;
  budget.dataset.key=key;
  budget.replaceChildren(card('规则决策',m.rules+' 次'),card('模型规划',m.planner_calls+' 次',unit(m.planner_ms/1000,' s')),
    card('视觉复核',m.reviews+' / '+m.max_reviews,unit(m.review_ms/1000,' s')));
  el('review-time').max=m.limit_ms||1;
  el('review-time').value=m.review_ms;
  const notes=['复核 '+unit(m.review_ms/1000,' s')+' / '+unit(m.limit_ms/1000,' s',0),'复拍 '+m.repeats];
  if(m.skipped) notes.push('跳过 '+m.skipped);
  if(m.errors) notes.push('异常 '+m.errors);
  if(m.unresolved?.length) notes.push('待核实 '+m.unresolved.join('、'));
  put('review-note',notes.join(' · '));
  el('review-note').classList.toggle('warn',!!(m.errors||m.unresolved?.length));
  const aiming=info.mode==='sitl'&&m.policy==='adaptive'&&m.aim_settled!=null;
  put('aim-note',aiming?'瞄准稳定 '+m.aim_settled+' · 微调 '+m.aim_adjusted+' · 超时 '+m.aim_expired:'');
  el('aim-note').classList.toggle('warn',!!m.aim_expired);
  put('latency',latency?'控制 P99 '+unit(latency.p99_ms,' ms',2)+' · 超过 40 ms 共 '+latency.over_40_ms+' 次'+
    (latency.frames?'\n含图回合中位数 '+unit(latency.image_p50_ms,' ms',2)+' · '+latency.frames+' 帧':''):'');
  el('trace').replaceChildren(...(info.recent||[]).slice().reverse().map(t=>{
    const row=document.createElement('li'), tag=document.createElement('span');
    tag.textContent=t.stage==='recheck'&&info.mode==='static'?'待核实':stages[t.stage]||t.stage;
    row.append(tag,[t.cell,reasons[t.reason]||t.reason].filter(Boolean).join(' · '));
    return row;
  }));
}
function modelSelection(e,blocked) {
  const choice=e.recommendation||{}, size=el('model-size');
  const auto=size.value==='auto', key=auto?(choice.model||e.model):size.value;
  const current=key===e.model&&!!key, loading=e.model&&!e.ready;
  const elapsed=e.loading?.seconds;
  const timing=elapsed!=null?' · '+elapsed+' s'+(e.loading?.io_wait?' · 等待 I/O':elapsed>=180?' · 加载较慢，请查看模型日志':''):'';
  const hints={offline:'连接 AGX 后可查看模型建议',busy:'任务或推理占用中',resident:'复用已加载的 '+names[key]+'，省去冷启动',
    loading:'正在加载 '+names[key]+timing,capacity:'可用内存达到 '+(choice.threshold_mib/1024)+' GiB，建议 '+names[key],
    memory:'可用内存低于已安装模型的建议值',missing:'未找到完整模型与视觉投影文件'};
  size.disabled=blocked||!!loading;
  const missing=!!key&&e.available_models&&!e.available_models.includes(key);
  el('apply').disabled=size.disabled||!key||current||!!missing;
  el('stop').disabled=blocked||!e.model;
  put('advice',loading?'正在加载 '+names[e.model]+timing:auto?(hints[choice.reason]||'等待 AGX 状态'):missing?'模型文件不完整':current?'当前模型已选中':
    e.model?'切换时会先卸载当前模型':'手动选择 · 不使用内存推荐');
  put('apply',loading?'加载中':current?'运行中':choice.reason==='busy'?'任务占用':!key?'等待推荐':(e.model?'切换至 ':'启动 ')+names[key]);
}
function survey(e,endpoint) {
  const run=e.run, job=e.job;
  const pending=job.running&&['sitl','static'].includes(job.action)&&job.id!==run?.id;
  const info=pending?null:run;
  const result=info?.result, obs=info?.events?.find(r=>r[1]==='receipt')?.[2];
  const current=job.running&&job.id===info?.id;
  dispatch(info,current,e.timing);
  const dynamic=info?.mode==='sitl'||info?.id?.startsWith('wb-sitl-');
  const liveGrid=e.grid&&e.gridRun===info?.id&&e.connected;
  const frame=e.connected?e.ground?.frame:null;
  put('edge-type','NUEDC 2025　/　AGX + PX4 SITL');
  put('edge-title',!e.connected?'等待 AGX 连接':pending?'正在准备任务':info?
    (current?'运行中':'最近记录')+' · '+(dynamic?'动力学仿真':'静态测试'):'等待选择任务');
  put('edge-sub',info?info.id+'　·　'+time(info.at):'工作站负责仿真与采集，AGX 运行任务和定位');
  el('edge-cards').replaceChildren(card('覆盖地块',info?(liveGrid?e.coverage??info.cells:info.cells)+' / 60':'—'),
    card('提交总数',result?.results?.total?.value??'—'),
    card('任务状态',current||pending?'执行中':result?.status==='succeeded'?'已完成':(result||job.error&&job.id===info?.id)?'未完成':'—'));
  el('edge-grid').hidden=!liveGrid;
  el('edge-map').hidden=liveGrid||!info;
  if (liveGrid&&(lastGrid!==info.id||current&&Date.now()-gridAt>850)) {
    gridAt=Date.now(); lastGrid=info.id;
    el('edge-grid').src=endpoint+'/edge/grid.png?t='+gridAt;
  }
  const key=JSON.stringify([info?.id,obs?.by_cell]);
  if (!liveGrid&&info&&el('edge-map').dataset.key!==key) {
    const map=el('edge-map');map.dataset.key=key;map.replaceChildren();
    for(let y=7;y>=1;y--) for(let x=1;x<=9;x++) {
      const id='A'+x+'B'+y, blocked=y===3&&x>=3&&x<=5;
      const items=obs?.by_cell?.[id]?.map(a=>animals[a]||a).join(' ');
      const c=card(id,blocked?'禁飞':items||'');
      c.className=blocked?'blocked':items?'hit':'';
      map.append(c);
    }
  }
  put('edge-foot',frame?'Point-LIO　'+frame.phase+'　'+(frame.label||'')+'　·　'+unit(frame.t,' s')+'　·　回传 '+unit(frame.ms,' ms'):
    current&&job.action==='sitl'?'等待实时位姿':obs?.by_species?Object.entries(obs.by_species).map(([k,v])=>(animals[k]||k)+' '+v).join('　 /　 '):'');
  put('result',info?info.id+'\n'+(result?.code||'等待回执')+'　'+unit(result?.elapsed_ms/1000,' s'):'暂无任务数据');
  put('edge-result',info?JSON.stringify(info,null,2):'');
  put('edge-log',e.simulation||'暂无联调日志');
}
export function renderEdge(s,mode,busy,endpoint) {
  const e=s.edge, peer=s.profile!=='local', monitor=s.profile==='bench', h25=mode==='h25', job=e.job;
  const remoteBusy=busy||job.running||!!e.slot?.is_processing;
  const blocked=remoteBusy||!e.connected||!!e.processes?.length||e.conflict;
  el('scope').value=s.profile;
  el('scope').disabled=remoteBusy;
  el('connect').disabled=remoteBusy||!e.paired;
  el('sim-data').hidden=monitor;
  el('model-logs').hidden=!peer;
  el('local-tools').hidden=peer;
  el('remote-tools').hidden=!peer||monitor;
  el('analyze').hidden=monitor||h25;
  el('record').hidden=monitor||h25;
  el('edge-screen').hidden=!monitor&&!h25;
  el('hardware').hidden=!monitor;
  el('rig').hidden=monitor;
  el('bench').hidden=!monitor;
  el('doctor').disabled=!monitor||blocked;
  el('static').disabled=el('sitl').disabled=blocked||!e.ready||s.profile!=='edge';
  const schedule=el('schedule');
  schedule.disabled=blocked||s.profile!=='edge';
  if(job.running&&job.policy) schedule.value=job.policy;
  put('policy-hint',schedule.value==='adaptive'?'规则选路并核对计数，疑难地块由视觉模型复核。':'模型选路和提交，仿真最多复核两个多目标格。');
  if(!h25) el('brain-work').hidden=true;
  const done=job.action==='model'&&e.ready&&job.model===e.model;
  const progress=job.action?(jobNames[job.action]+(job.running?'进行中 · '+unit(Date.now()/1000-job.at,' s',0):
    job.error&&!done?'失败 · '+job.error:'已结束')):'';
  el('activity').classList.toggle('ok',!job.running&&!job.error);
  put('activity',(monitor?job.action==='doctor':['static','sitl'].includes(job.action))?progress:'');
  put('sitl-state',!e.connected?'请在系统中连接 AGX':e.model&&!e.ready?'模型加载中，等待就绪':!e.ready?'请在大脑中启动 AGX 模型':
    blocked?'等待当前操作结束':'仅运行虚拟飞机，联调约需 4 分钟');
  system(e);
  modelSelection(e,blocked);
  put('model-job',job.action==='model'&&(job.running||job.error&&!done)?progress:'');
  put('model-name',!peer?'Qwen3-VL · 8B':e.model?'Qwen3-VL · '+names[e.model]:'Qwen3-VL');
  put('spec',!peer?'Q8 · 16K':e.model?(e.model==='30b'?'Q4_K_M':'Q8')+' · 8K':'');
  put('model-host',!peer?'本机 · Vulkan':('AGX Orin · CUDA　'+(monitor?'只读':e.connected?'已连接':'未连接')));
  put('brain-stats',peer&&e.connected?'剩余 '+unit(e.stats.available/1024,' GiB')+'　·　GPU '+unit(e.stats.gpu,'%',0)+'　·　'+unit(e.stats.hot,' °C'):'');
  put('llama',e.log||'暂无日志');
  if (monitor) bench(e);
  if (h25) survey(e,endpoint);
}
