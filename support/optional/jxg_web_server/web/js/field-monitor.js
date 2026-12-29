// One live snapshot, ENU metres. No map labels reveal a goods ID to the operator.
const el=id=>document.getElementById('wb-field-'+id);
const coord=(x,y)=>[16+44*x,236-44*y];
function plot(sample,warehouse) {
  const canvas=el('map'), ctx=canvas.getContext('2d');
  ctx.setTransform(2,0,0,2,0,0);
  ctx.clearRect(0,0,252,252);
  const line=(pts,color,width=1)=>{
    ctx.beginPath();
    for(const [x,y] of pts)ctx.lineTo(...coord(x,y));
    ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();
  };
  const dot=(x,y,r,color)=>{
    ctx.beginPath();ctx.arc(...coord(x,y),r,0,2*Math.PI);ctx.fillStyle=color;ctx.fill();
  };
  const w=warehouse?5:4,h=warehouse?4:5;
  if (warehouse) ctx.translate(0,-22); else ctx.translate(22,0);
  for(let i=0;i<=w;i++)line([[i,0],[i,h]],'#233748');
  for(let i=0;i<=h;i++)line([[0,i],[w,i]],'#233748');
  if(warehouse) {
    for(const x of [1.5,3.5])line([[x,1],[x,3]],'#7890aa',6);
    for(const [i,c] of [...'ABCD'].entries()){
      ctx.fillStyle='#bcd0e2'; ctx.font='12px sans-serif';
      ctx.fillText(c,...coord([1.15,1.65,3.15,3.65][i],3.18));
    }
    if(sample.route?.length)line([[.75,.75],...sample.route],'#5ce6c4',1.6);
    dot(4.25,3.25,6,'#c4d4ec');
  } else {
    ctx.beginPath();
    ctx.arc(...coord(2.25,3.5),33,Math.PI,Math.PI*2);
    ctx.arc(...coord(2.25,2),33,0,Math.PI);
    ctx.closePath();ctx.strokeStyle='#7089a5';ctx.lineWidth=3;ctx.stroke();
    dot(1.125,1.125,6,'#c4d4ec');
    const p=sample.platform;
    if(p){
      ctx.save();ctx.translate(...coord(p.x,p.y));ctx.rotate(-p.yaw);
      ctx.fillStyle='#ffc572';ctx.fillRect(-13,-13,26,26);ctx.restore();
      if(p.parcel)dot(...p.parcel.slice(0,2),3,'#d14c33');
    }
  }
  ctx.translate(...coord(sample.x,sample.y)); ctx.rotate(-sample.yaw);
  ctx.beginPath();ctx.moveTo(10,0);ctx.lineTo(-6,-6);ctx.lineTo(-3,0);ctx.lineTo(-6,6);
  ctx.closePath();ctx.fillStyle='#65fbd2';ctx.fill();ctx.strokeStyle='#081b28';ctx.lineWidth=1;ctx.stroke();
}

const problems={TARGET_AMBIGUOUS:'多候选',TARGET_LOST:'目标丢失',DUPLICATE_OBSERVATION:'重复读数',
  TARGET_MISMATCH:'编号不符',BROADCAST_LOST:'广播丢失'};
const actions={recheck:'本地复核',rescan:'侧移复扫',reacquire:'重新截获',abort:'终止任务',stop:'恢复额度用尽'};
function showRecovery(state){
  const box=el('runtime');
  box.hidden=!state;
  if(!state)return;
  box.classList.toggle('pending',!!state.pending);
  const summary='飞行中推理 '+state.calls+' 次 · 本地复核 '+state.retries+' 次';
  const target=state.target==='follow'?'伴飞':state.target;
  const action=state.action?.startsWith('select_')?'复核 '+state.action.slice(7)+' 号':actions[state.action];
  const detail=state.code?[target,problems[state.code]||state.code,state.pending?'悬停决策中':action].filter(Boolean).join(' · '):'';
  const lines=[summary,detail&&(state.pending?'当前  ':'最近  ')+detail,
    state.fallbacks?'模型不可用，已转本地恢复':''];
  const text=lines.filter(Boolean).join('\n');
  if(box.textContent!==text)box.textContent=text;
}

export function renderField(plan,sample) {
  const card=el('card');
  card.hidden=plan?.mode!=='field'||!sample?.field;
  if(card.hidden)return;
  const racks=sample.field===2024, p=sample.platform;
  if(card.dataset.run!==sample.run){
    card.dataset.run=sample.run;
    el('sku').value=sample.request??'';
  }
  plot(sample,racks);
  showRecovery(sample.runtime);
  el('query').hidden=!racks;
  el('led').hidden=!racks;
  el('led').classList.toggle('on',!!sample.led);
  el('led').textContent=sample.pointer?'指示 '+sample.pointer:'识码灯';
  const items=Object.entries(sample.inventory||{});
  el('note').textContent=racks?
    (sample.request?'抽签 '+sample.request+' · 已复核 '+Object.keys(sample.verified||sample.inventory).length:('已登记 '+items.length+' / '+(sample.expected||24))):
    (p?'平台 '+p.d.toFixed(2)+' m · '+p.elapsed.toFixed(1)+' s':'等待平台广播');
  if(!racks)return;
  function update(){
    const key=el('sku').value.trim();
    const entries=items.filter(([id])=>!key||key===id);
    el('list').textContent=entries.map(([id,value])=>id+' → '+value).join('   ')||'暂无记录';
  }
  el('sku').oninput=update;
  update();
}
