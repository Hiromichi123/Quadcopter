// The preview uses the same ENU coordinates as the 2025 world and mission JSON.
const el = id => document.getElementById('wb-'+id);
const finite = Number.isFinite;
const number = (v,n=2) => finite(v) ? v.toFixed(n) : '—';
function node(tag, value, cls) {
  const out=document.createElement(tag);
  if (value!=null) out.textContent=value;
  if (cls) out.className=cls;
  return out;
}
function put(id,value) {
  if (el(id).textContent!==value) el(id).textContent=value;
}
export const phases = {
  plan_slots:'规划抽查',follow:'连续伴飞',hold_finish:'终点悬停',lookup:'查表',read_ticket:'读取抽签码',plan_one:'规划复查',plan_all:'规划盘点',scan:'扫码',launch:'起飞',start_platform:'等待启动',hover:'定点悬停',intercept:'伴飞对准',dock:'动态降落',ride:'停桨搭乘',
  wait_straight:'等待直道',relaunch:'二次起飞',return:'返航',await_lap:'等待完圈',deliver:'核验投递',indicate:'货位指示',transit:'航线飞行',
  ready:'准备',takeoff:'起飞',go_to_target:'前往航点',hold_position:'悬停',
  track_velocity:'速度跟踪',vision:'视觉检测',inspect:'视觉复核',decision_hold:'悬停等待模型',rescan:'侧移复扫',link_hold:'等待有效广播',reacquire:'重新截获',decision:'等待决策',
  land:'降落',done:'已落地',recovery:'恢复降落'};
export const phaseName = phase => phases[phase] || phase || '等待数据';
export function cell(x,y) {
  if (!finite(x)||!finite(y)||x<.25||x>4.75||y<.25||y>3.75) return '';
  return 'A'+Math.min(9,Math.round(x*2))+'B'+Math.min(7,Math.round(y*2));
}

function fieldGrid(svg) {
  const draw=(tag,attrs,text)=>{
    const item=document.createElementNS(svg.namespaceURI,tag);
    for (const [k,v] of Object.entries(attrs)) item.setAttribute(k,v);
    if (text) item.textContent=text;
    svg.append(item);
    return item;
  };
  const cells=draw('g',{});
  for (let i=1;i<=9;i++) cells.append(draw('text',{x:i*100,y:36},'A'+i));
  for (let i=1;i<=7;i++) cells.append(draw('text',{x:25,y:810-i*100},'B'+i));
  let lines='';
  for (let i=50;i<=950;i+=100) lines+='M'+i+' 50v700';
  for (let i=50;i<=750;i+=100) lines+='M50 '+i+'h900';
  cells.append(draw('path',{d:lines,stroke:'#101d29','stroke-width':4,'stroke-dasharray':'13 7',opacity:.82}));
  cells.append(draw('path',{d:lines,stroke:'white','stroke-width':1.7,'stroke-dasharray':'13 7',opacity:.85}));
  draw('rect',{x:250,y:450,width:300,height:100,fill:'#712026c9',stroke:'#ff928b','stroke-width':3});
  draw('text',{x:400,y:510},'禁飞区');
  const route=draw('g',{});
  const start=draw('g',{transform:'translate(900 700)'});
  start.append(draw('circle',{r:33,fill:'#091e29',stroke:'#fff','stroke-width':4}));
  start.append(draw('text',{x:0,y:11},'H'));
  const target=draw('rect',{width:100,height:100,fill:'#6cffe43b',stroke:'#8affed','stroke-width':4,visibility:'hidden'});
  function inspect(event) {
    const rect=svg.getBoundingClientRect();
    const x=(event.clientX-rect.left)/rect.width*5, y=4-(event.clientY-rect.top)/rect.height*4;
    const grid=cell(x,y);
    if (!grid) return clear();
    const a=Math.min(9,Math.round(x*2)), b=Math.min(7,Math.round(y*2));
    target.setAttribute('visibility','visible');
    target.setAttribute('x',a*100-50);
    target.setAttribute('y',750-b*100);
    put('inspect',grid+'  ·  X '+number(a/2)+'   Y '+number(b/2)+' m');
  }
  function clear() {
    target.setAttribute('visibility','hidden');
    put('inspect','起降点  A9B1');
  }
  svg.onpointermove=svg.onpointerdown=inspect;
  svg.onpointerleave=clear;
  el('cells').onchange=()=>cells.style.display=el('cells').checked?'':'none';
  el('route').onchange=()=>route.style.display=el('route').checked?'':'none';
  return plan=>{
    clear();
    route.replaceChildren();
    const points=plan?.mode==='static' ? (plan.preview||[]).filter(p=>p.action==='go_to_target'&&
      finite(p.x)&&finite(p.y)) : [];
    el('route').parentElement.hidden=!points.length;
    if (!points.length) return;
    const path='M900 700'+points.map(p=>'L'+(p.x*200)+' '+(800-p.y*200)).join('');
    route.append(draw('path',{d:path,stroke:'#0b2132','stroke-width':12,fill:'none'}));
    route.append(draw('path',{d:path,stroke:'#5dffe1','stroke-width':6,fill:'none'}));
    for (const p of points) route.append(draw('circle',{cx:p.x*200,cy:800-p.y*200,r:12,
      fill:'#62ffdc',stroke:'#062e37','stroke-width':5}));
  };
}

export function setupPreview() {
  const preview=el('preview-template').content.firstElementChild.cloneNode(true);
  const empty=document.getElementById('gz-empty');
  empty.append(preview);
  const updateGrid=fieldGrid(el('grid'));
  let key;
  return (mode,year,info,plan)=>{
    const host=mode==='gazebo'?empty:el('blank');
    const known=mode!=='replay' && ['2024','2025','2026'].includes(year);
    if (!known) {
      preview.hidden=true;
      key=null;
      return;
    }
    if (host!==preview.parentNode) host.append(preview);
    preview.hidden=false;
    const current=[mode,year,info?.name,plan?.digest].join('/');
    if (key===current) return;
    key=current;
    const grid=year==='2025';
    put('map-title',info?.name || year);
    put('size',year==='2026'?'4 × 5 m':'5 × 4 m');
    const src=grid?'/api/gazebo/nuedc/habitat':'/media/'+year+'.png?v=cage1';
    if (el('field').getAttribute('src')!==src) el('field').src=src;
    el('map').classList.toggle('square',!grid);
    el('grid').style.display=grid?'':'none';
    el('layers').hidden=!grid;
    if (grid) updateGrid(plan);
    else put('inspect',mode==='airsim'?'静态观测  ·  场景示意':
      year==='2024'?'双面货架 · 24 个码位 · 前视相机':'环形赛道 · 移动平台 · 下视相机');
  };
}

export function showPlan(plan,sample,box=el('gz-summary')) {
  const key=[plan?.digest,plan?.id,plan?.error].join('/');
  if (box.dataset.key!==key) {
    box.dataset.key=key;
    box.replaceChildren();
    if (plan?.error) box.append(node('span',plan.error));
    else if (plan) {
      box.title=plan.path;
      const list=node('ol');
      if (['agent','field'].includes(plan.mode)) {
        box.append(node('p',plan.summary));
        const group=node('details');
        group.append(node('summary',(plan.compose?'已验收组合 · ':'可用技能 · ')+plan.preview.length),list);
        box.append(group);
      } else box.append(list);
      for (const step of plan.preview) {
        const li=node('li');
        li.append(node('span',step.description||phaseName(step.action)));
        const pos=finite(step.x)&&finite(step.y);
        const alt=step.target_altitude??step.z;
        const detail=pos?(cell(step.x,step.y)||number(step.x)+', '+number(step.y)):
          finite(alt)?number(alt,1)+' m':step.operation==='inspect'?'复核':step.operation||'';
        if (detail) li.append(node('b',detail));
        list.append(li);
      }
    }
  }
  const n=plan?.mode==='static'?Number(sample?.step?.split('/').at(-1)):0;
  box.querySelectorAll('li').forEach((li,i)=>li.classList.toggle('current',n===i+1));
}

export function meter(label,value,ratio) {
  const row=node('div',null,'wb-meter');
  row.append(node('span',label),node('b',value));
  if (finite(ratio)) {
    const bar=node('i');
    bar.style.setProperty('--used',Math.min(100,Math.max(0,ratio*100))+'%');
    if (ratio>.9) bar.classList.add('hot');
    row.append(bar);
  }
  return row;
}
export function host(state,services) {
  const panel=el('resources');
  const {ram,total,cores,cpu,gpu,disk}=state;
  put('disk','磁盘可用 '+disk+' GiB');
  const key=JSON.stringify([ram,total,cores,cpu,gpu]);
  if (panel.dataset.key!==key) {
    panel.dataset.key=key;
    panel.replaceChildren(meter('CPU · '+cores+' 线程','1 min 负载 '+number(cpu)),
      meter('系统内存',ram+' / '+total+' GiB',ram/total));
    for (const line of (gpu||'').split('\n').filter(Boolean)) {
      const [name,mem,capacity,usage]=line.split(', ');
      const used=parseFloat(mem), max=parseFloat(capacity);
      if (!finite(used)||!max) panel.append(node('small',line));
      else panel.append(meter(name, '利用率 '+usage),
        meter('显存',number(used/1024,1)+' / '+number(max/1024,1)+' GiB',used/max));
    }
  }
  const list=el('services'), id=JSON.stringify(services);
  if (list.dataset.key===id) return;
  list.dataset.key=id;
  list.replaceChildren(...services.map(([name,status,on])=>{
    const row=node('div');
    row.append(node('span',name),node('b',status,on?'online':''));
    return row;
  }));
}

let lastSeries, lastCursor, lastCount;
export function instruments(sample,label,rows=[],cursor=rows.length-1) {
  const d=sample||{};
  put('flight-label',label);
  const height=finite(d.h)?d.h:finite(d.z)?d.z:-d.z_ned;
  const angle=v=>number(v*180/Math.PI,1);
  const values=el('values');
  const position=d.field===2024?['当前货位',d.cell||'—','']:
    d.field===2026?['平台里程',number(d.platform?.d),'m']:
    ['所在网格',d.cell||cell(d.x,d.y)||'—',''];
  const fields=[
    [finite(d.h)?'相对高度':finite(d.z)?'机心 Z':finite(d.z_ned)?'−NED Z':'高度',number(height),'m'],
    ['垂直速度',number(d.vz),'m/s'],position,
    ['横滚',angle(d.roll),'°'],['俯仰',angle(d.pitch),'°'],['偏航',angle(d.yaw),'°'],
    ['X',number(d.x),'m'],['Y',number(d.y),'m'],['水平速度',number(d.speed),'m/s']
  ];
  // Avoid recreating the entire panel at the Gazebo pose rate.
  fields.forEach((field,i)=>{
    let tile=values.children[i];
    if (!tile) {
      tile=node('div');
      tile.append(node('span'),node('b'),node('small'));
      values.append(tile);
    }
    field.forEach((value,k)=>{
      if (tile.children[k].textContent!==value) tile.children[k].textContent=value;
    });
  });
  const profile=el('profile');
  profile.hidden=rows.length<2 || !finite(rows[cursor]?.h);
  if (profile.hidden || (rows===lastSeries && cursor===lastCursor && rows.length===lastCount)) return;
  lastSeries=rows;
  lastCursor=cursor;
  lastCount=rows.length;
  const ctx=el('height').getContext('2d');
  ctx.clearRect(0,0,560,104);
  const end=Math.max(rows.at(-1).t,.01), peak=Math.max(0,...rows.map(r=>r.h||0)), top=Math.max(.1,peak);
  ctx.beginPath();
  for (const r of rows) if (finite(r.h)) ctx.lineTo(3+554*r.t/end,96-86*r.h/top);
  ctx.strokeStyle='#56e0c5';ctx.lineWidth=3;ctx.stroke();
  const x=3+554*rows[cursor].t/end;
  ctx.fillStyle='#fff';ctx.fillRect(x-1,4,2,96);
  put('profile-label','高度曲线  ·  峰值 '+number(peak)+' m   /   '+number(end,1)+' s');
}
