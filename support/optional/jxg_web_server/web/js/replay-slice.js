// All timestamps here are seconds on the recording clock. Never seek to a future frame.
export function floorIndex(rows,t) {
  let lo=0,hi=rows.length;
  while(lo<hi){
    const mid=(lo+hi)>>>1;
    if(rows[mid].t<=t)lo=mid+1;else hi=mid;
  }
  return lo-1;
}

const fmt=(v,n=2)=>Number.isFinite(v)?v.toFixed(n):'—';
const xy=p=>Number.isFinite(p?.x)&&Number.isFinite(p?.y);
const heightOf=p=>p?.h??p?.z??-p?.z_ned;
const value=x=>x==null?'':(typeof x==='string'?x:JSON.stringify(x)).slice(0,4096);
const join=items=>items.filter(Boolean).join(' · ');
const names={OBSERVE:'观察目标',TARGET_AMBIGUOUS:'目标存在歧义',SELECT_TARGET:'已选择目标'};
const requests=new Set(['start','pending','running','processing','in_progress','request','inference_start','observe','target_ambiguous','streaming']);
const failures=new Set(['failed','error','cancelled','timeout','aborted']);
const channels=new Set(['agent','vision','inference','llm','vlm','request','decision','analysis','dispatch','resolved']);

function observationText(o){
  if(!o)return '';
  if(!Array.isArray(o.objects))return '上一步观测 · '+value(o);
  const count=Number.isFinite(o.count)?o.count:o.objects.length;
  const targets=o.objects.slice(0,3).map(obj=>{
    const dx=obj?.offset_px?.right,dy=obj?.offset_px?.up;
    if(!Number.isFinite(dx)||!Number.isFinite(dy))return value(obj?.label);
    return (dx<0?'左':'右')+fmt(Math.abs(dx),0)+' px，'+(dy<0?'下':'上')+fmt(Math.abs(dy),0)+' px';
  });
  return join(['上一步观测',value(o.cell),count+' 个目标',...targets]);
}

function decisionText(d){
  if(!d?.tool)return '';
  const tools={observe:'观察',execute:'执行',finish:'结束',replan:'重新规划',report:'报告'};
  const skills={survey:'巡查',east:'向东复核',west:'向西复核',north:'向北复核',south:'向南复核'};
  const title=join([tools[d.tool]||d.tool,skills[d.skill]||d.skill]);
  return title+'\n'+value(d);
}

// Produce immutable changes for bidirectional scrubbing. A matching result closes only its own request.
export function inferenceIndex(entries){
  const pending=new Map(),timeline=[];
  let completed=null;
  for(const {t,topic,data} of [...entries].sort((a,b)=>a.t-b.t)){
    if(!Number.isFinite(t)||!channels.has(topic)||!data)continue;
    const code=data.code||'';
    const kind=String(data.status||data.event||data.type||data.phase||code||topic).toLowerCase();
    const id=String(data.request_id??data.call_id??data.trace_id??(
      ['request','decision','dispatch','resolved'].includes(topic)?'agent':topic));
    const prompt=value(data.prompt??data.input??data.objective??data.query??data.context?.mission);
    const answer=decisionText(data.decision)||decisionText(data)||
      value(data.answer??data.output??data.response??data.decision??data.result);
    const candidates=Array.isArray(data.candidates)?'候选 '+data.candidates.map(v=>v?.id??v).map(value).join('、'):'';
    const choice=data.selected!=null?'选中 '+value(data.selected):'';
    const label=join([value(data.model??data.target),value(data.role)]);
    const failed=failures.has(kind);
    const active=!failed&&(topic==='request'||topic==='dispatch'||requests.has(kind));
    const prev=pending.get(id);
    const details=join([names[code]||code,candidates,choice,value(data.text??data.message??data.partial)]);
    const fallback=topic==='request'||topic==='dispatch'?'等待模型返回':value(data);
    const item={t,topic,active,failed,label:label||prev?.label||topic,
      prompt:prompt||prev?.prompt||'',body:answer||details||fallback,
      start:prev?.start??t,seconds:data.seconds??(prev?t-prev.start:null)};
    if(active){
      pending.delete(id);pending.set(id,item);
    }else{
      pending.delete(id);completed=item;
    }
    const current=active?item:pending.size?[...pending.values()].at(-1):completed;
    timeline.push({t,current,completed,active});
  }
  return timeline;
}

export function movieInferences(rows,events=[]){
  const entries=[];
  let observation=null;
  for(const [ms,topic,data] of events){
    if(topic==='receipt')observation=data;
    // Legacy journals contain the request role and preceding tool feedback only.
    const input=topic==='request'&&observation?
      {...data,text:observationText(observation)}:data;
    entries.push({t:ms/1000,topic,data:input});
  }
  let lastRequest=null;
  for(const row of rows){
    const request=row.telemetry?.inference;
    if(request&&request.id!==lastRequest){
      lastRequest=request.id;
      entries.push({t:row.t,topic:'analysis',data:{...request,status:'running'}});
    }
    if(row.analysis){
      const a=row.analysis;
      // Older manual recordings only have a receipt and a measured duration.
      if(!request&&!lastRequest&&Number.isFinite(a.seconds)&&a.seconds>0)
        entries.push({t:Math.max(0,row.t-a.seconds),topic:'analysis',data:{status:'running',prompt:a.prompt,target:a.target,text:'按记录耗时估算'}});
      entries.push({t:row.t,topic:'analysis',data:a});
      lastRequest=null;
    }
    for(const e of row.telemetry?.inferenceEvents||[])entries.push({t:row.t,topic:e.topic,data:e.data});
  }
  return inferenceIndex(entries);
}

// A single time axis for pointer, touch, keyboard and event jumps.
export function bindScrub(range,chart,pause,jump){
  range.addEventListener('pointerdown',pause);
  range.oninput=()=>jump(range.valueAsNumber);
  function move(event){
    const box=chart.getBoundingClientRect();
    if(box.width)jump(+range.max*Math.min(1,Math.max(0,(event.clientX-box.left)/box.width)));
  }
  chart.onpointerdown=e=>{
    if(!e.isPrimary||e.button!==0)return;
    chart.setPointerCapture(e.pointerId);
    pause();move(e);
  };
  chart.onpointermove=e=>{if(chart.hasPointerCapture(e.pointerId))move(e);};
  chart.onpointerup=e=>{if(chart.hasPointerCapture(e.pointerId))move(e);};
}

export function markInferences(ctx,entries,duration,width){
  if(!duration)return;
  for(const {t,active} of entries){
    if(t>duration)break;
    ctx.fillStyle=active?'#c8a5ff':'#75baff';
    const x=width*t/duration;
    ctx.beginPath();ctx.moveTo(x-7,0);ctx.lineTo(x+7,0);ctx.lineTo(x,10);ctx.fill();
  }
}

export function slicePanel(root,insight,redraw){
  root.innerHTML='<div class="cut-head"><strong class="fi fi-map">轨迹切片</strong>'+
    '<select aria-label="轨迹时间范围"><option value="0">起飞至此</option><option value="2">近 2 秒</option><option value="5">近 5 秒</option></select></div>'+
    '<canvas width="560" height="260" aria-label="所选时刻的水平航迹与机头方向"></canvas><output></output>';
  insight.innerHTML='<div class="cut-head"><strong class="fi fi-brain">模型推理</strong><span></span></div>'+
    '<div class="cut-thought" tabindex="0"><small></small><div></div><p></p></div>';
  const select=root.querySelector('select'),canvas=root.querySelector('canvas'),ctx=canvas.getContext('2d');
  const output=root.querySelector('output'),badge=insight.querySelector('span');
  const box=insight.querySelector('.cut-thought'),meta=box.querySelector('small'),body=box.querySelector('div'),previous=box.querySelector('p');
  select.onchange=redraw;
  let key,lastTime,prior,span,posesRef,poseCount;
  function showInference(entries,t){
    const event=entries[floorIndex(entries,t)],item=event?.current;
    if(prior===event&&key===entries)return;
    key=entries;prior=event;
    const state=!item?'idle':item.active?'pending':item.failed?'failed':'done';
    insight.dataset.state=state;
    badge.textContent={idle:'暂无记录',pending:'推理中',done:'最近完成',failed:'请求失败'}[state];
    meta.textContent=item?join([fmt(item.t)+' s',item.label,Number.isFinite(item.seconds)?'耗时 '+fmt(item.seconds)+' s':'']):'';
    body.textContent=item?(item.active?[item.prompt,item.body]:[item.body,item.prompt]).filter(Boolean).join('\n'):'此时刻前没有推理记录';
    previous.textContent=item?.active&&event.completed?'上次返回 · '+fmt(event.completed.t)+' s  '+event.completed.body:'';
    box.scrollTop=0;
  }
  function draw(poses,t,position,entries){
    showInference(entries,t);
    const start=+select.value?Math.max(0,t-Number(select.value)):0;
    let first=Math.max(0,floorIndex(poses,start));
    if(poses[first]?.t<start)first++;
    const end=floorIndex(poses,t);
    if(lastTime===t&&posesRef===poses&&span===start&&poses.length===poseCount)return first;
    lastTime=t;posesRef=poses;span=start;poseCount=poses.length;
    const {width:w,height:h}=canvas;
    ctx.clearRect(0,0,w,h);
    let x0=Infinity,y0=Infinity,x1=-Infinity,y1=-Infinity;
    for(let i=first;i<=end;i++){
      const p=poses[i];if(!xy(p))continue;
      x0=Math.min(x0,p.x);x1=Math.max(x1,p.x);y0=Math.min(y0,p.y);y1=Math.max(y1,p.y);
    }
    const valid=xy(position);
    if(valid){
      x0=Math.min(x0,position.x);x1=Math.max(x1,position.x);y0=Math.min(y0,position.y);y1=Math.max(y1,position.y);
    }
    const scale=Math.min((w-92)/Math.max(.75,x1-x0),(h-68)/Math.max(.75,y1-y0));
    const X=p=>w/2+(p.x-(x1+x0)/2)*scale,Y=p=>h/2-(p.y-(y1+y0)/2)*scale;
    ctx.strokeStyle='#203348';ctx.lineWidth=1.5;ctx.beginPath();
    for(let x=0;x<w;x+=40){ctx.moveTo(x,0);ctx.lineTo(x,h);}
    for(let y=0;y<h;y+=40){ctx.moveTo(0,y);ctx.lineTo(w,y);}
    ctx.stroke();
    ctx.strokeStyle='#5ce9c4';ctx.lineWidth=5;ctx.lineJoin='round';ctx.beginPath();
    let linked=false;
    for(let i=first;i<=end;i++){
      const p=poses[i];
      if(!xy(p)){linked=false;continue;}
      if(!linked||p.gap)ctx.moveTo(X(p),Y(p));else ctx.lineTo(X(p),Y(p));
      linked=true;
    }
    if(valid&&linked)ctx.lineTo(X(position),Y(position));
    ctx.stroke();
    if(valid){
      const x=X(position),y=Y(position);
      ctx.strokeStyle='#92bdff6b';ctx.lineWidth=2;ctx.setLineDash([6,6]);ctx.beginPath();
      ctx.moveTo(x,0);ctx.lineTo(x,h);ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();ctx.setLineDash([]);
      ctx.save();ctx.translate(x,y);ctx.fillStyle='#ffcb7d';ctx.strokeStyle='#10243a';ctx.lineWidth=3;
      ctx.beginPath();
      if(Number.isFinite(position.yaw)){
        ctx.rotate(-position.yaw);ctx.moveTo(21,0);ctx.lineTo(-13,13);ctx.lineTo(-7,0);ctx.lineTo(-13,-13);ctx.closePath();
      }else ctx.arc(0,0,9,0,Math.PI*2);
      ctx.fill();ctx.stroke();ctx.restore();
    }
    ctx.fillStyle='#b7cee9';ctx.font='23px system-ui';ctx.fillText('Y ↑',15,33);ctx.fillText('X →',w-67,h-15);
    if(!valid){ctx.fillStyle='#ffc688';ctx.textAlign='center';ctx.fillText('此时刻无定位',w/2,h/2+8);ctx.textAlign='start';}
    output.textContent=valid?'X '+fmt(position.x)+'  Y '+fmt(position.y)+'  '+(Number.isFinite(position.h)?'H ':'Z ')+fmt(heightOf(position))+' m':'—';
    canvas.setAttribute('aria-label',fmt(t)+' 秒 · '+(valid?output.textContent:'无定位'));
    return first;
  }
  draw([],0,null,[]);
  return draw;
}

// Never relabel an older decoded JPEG with a newly requested timestamp.
export function imageCursor(img,label){
  let key,loading,caption,available=false;
  return (url,title,missing='此时刻无相机帧')=>{
    caption=title;
    if(key===url){
      if(!url)label.textContent=missing;
      else if(available&&label.textContent!==caption)label.textContent=caption;
      return;
    }
    key=url;available=false;
    if(loading){
      loading.onload=loading.onerror=null;
      loading.removeAttribute('src');
      loading=null;
    }
    img.hidden=true;
    if(!url){img.removeAttribute('src');label.textContent=missing;return;}
    label.textContent='读取画面…';
    const next=loading=new Image();
    next.id=img.id;next.alt=img.alt;
    next.onload=()=>{
      if(loading!==next)return;
      next.onload=next.onerror=null;loading=null;available=true;
      img.replaceWith(next);img=next;label.textContent=caption;
    };
    next.onerror=()=>{
      if(loading!==next)return;
      loading=null;label.textContent='相机帧不可用';
    };
    next.src=url;
  };
}
