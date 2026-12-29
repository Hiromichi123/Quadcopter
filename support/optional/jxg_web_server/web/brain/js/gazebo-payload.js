// MID-360 and BMI088 are one replaceable unit. Draft edits never mutate a running world.
const el = id => document.getElementById('gz-' + id);
const labels = ['X · mm','Y · mm','Z · mm','横滚 · °','俯仰 · °','偏航 · °'];
const key = 'quad.iris.mid360.v1';
const values = cfg => [...cfg.xyz_mm, ...cfg.rpy_deg];
const valid = cfg => typeof cfg?.enabled === 'boolean' &&
  [cfg.xyz_mm,cfg.rpy_deg].every((triple,i)=>Array.isArray(triple) && triple.length===3 &&
    triple.every(v=>Number.isFinite(v) && Math.abs(v)<=(i?180:300)));
const same = (a,b) => a.enabled===b.enabled && (!a.enabled || values(a).every((v,i)=>v===values(b)[i]));

export function setupPayload(refresh) {
  const enabled=el('mid-enabled'), panel=el('payload'), open=el('payload-open');
  const inputs=labels.map((title,i)=>{
    const label=document.createElement('label'), input=document.createElement('input');
    label.textContent=title;
    Object.assign(input,{type:'number',step:'any',min:i<3?-300:-180,max:i<3?300:180,required:true});
    label.append(input);
    el('mid-fields').append(label);
    return input;
  });
  let defaults, supported=false, applied, sessionId, previewKey, drawing, lastCloud;
  const fill=cfg=>{
    enabled.checked=cfg.enabled;
    values(cfg).forEach((v,i)=>inputs[i].value=v);
  };
  const draft=()=>{
    const numbers=inputs.map(input=>input.valueAsNumber);
    if (!enabled.checked && !numbers.every((v,i)=>Number.isFinite(v)&&inputs[i].validity.valid)) {
      return {...defaults,enabled:false};
    }
    return {enabled:enabled.checked,xyz_mm:numbers.slice(0,3),rpy_deg:numbers.slice(3)};
  };
  el('payload-settings').oninput=()=>refresh();
  el('mid-default').onclick=()=>{fill(defaults);refresh();};
  el('mid-revert').onclick=()=>{fill(applied);refresh();};
  el('mid-apply').onclick=()=>el('load').click();

  function update(capability, session, locked) {
    if (!defaults && valid(capability?.default)) {
      defaults=capability.default;
      let saved;
      try {saved=JSON.parse(localStorage.getItem(key));} catch {}
      fill(valid(saved)?saved:defaults);
    }
    const device=session.flight?.mid360;
    if (sessionId!==session.id) {
      sessionId=session.id;
      lastCloud=null;
      el('mid-cloud').hidden=el('mid-save').hidden=true;
      if (valid(device?.config)) {
        fill(device.config);
        try {localStorage.setItem(key,JSON.stringify(device.config));} catch {}
      }
    }
    const world=el('world').value;
    supported=!!defaults && !!capability?.worlds.includes(world);
    open.hidden=el('payload-settings').hidden=!supported;
    el('payload-na').hidden=supported;
    applied=supported && session.source===world && device?.config;
    const cfg=supported && draft(), ok=!supported || valid(cfg);
    const pending=!!applied && (!ok || !same(cfg,applied));
    if (panel.dataset.pending!==String(pending)) {
      panel.dataset.pending=String(pending);
      el('world').dispatchEvent(new Event('worldchoice'));
    }
    el('mid-live').hidden=!applied?.enabled;
    el('payload-state').textContent='';
    if (!supported) return true;
    for (const input of [enabled, ...inputs, el('mid-default'), el('mid-revert')]) input.disabled=locked;
    el('mount-config').hidden=!cfg.enabled;
    const state=!ok?'参数无效':pending?'待应用':!applied?'待加载':cfg.enabled?'已安装':'未安装';
    el('payload-state').textContent=state;
    open.textContent='挂载 · '+(cfg.enabled?'MID-360 + BMI088':'无雷达')+' · '+state;
    el('mid-apply').disabled=locked || !ok || (!!applied && !pending);
    el('mid-apply').textContent=!session.id?'应用并加载世界':applied&&!pending?'已应用':'应用并重载世界';
    el('mid-revert').hidden=!pending;
    const note=el('mid-note');
    note.classList.toggle('warn',!ok);
    note.textContent=!ok?'请填写六个数值，位置限 ±300 mm，角度限 ±180°。':
      session.flight?.running?'任务执行中，挂载已锁定。':
      pending?'重载将重置场景与飞机，当前设备仍按原配置工作。':
      cfg.enabled?'重载时同步更新碰撞体、重心与惯量。请留意机身和桨叶间隙。':
      '卸下整套 265 g 载荷，停用点云和 BMI088。保留 PX4 飞控 IMU。';
    el('mid-preview').hidden=!ok;
    if (cfg.enabled && ok && previewKey!==JSON.stringify(cfg)) {
      previewKey=JSON.stringify(cfg);
      drawMount(cfg);
    }
    if (!applied?.enabled || !el('mid-live').getClientRects().length) return ok;
    const s=device.stream, paused=session.stats?.paused;
    const health=el('mid-health');
    health.textContent=s?.error || (paused?'已暂停':s?.fresh?'接收中':s?.time_ns?'数据超时':'等待数据');
    health.classList.toggle('warn',!paused && !s?.fresh);
    el('mid-current').textContent=applied.xyz_mm.join(' / ')+' mm　·　'+applied.rpy_deg.join(' / ')+' °';
    for (const [id,data] of [['acc',s?.acc_g],['gyro',s?.gyro_rad_s]]) {
      el('mid-'+id).querySelectorAll('td').forEach((td,i)=>td.textContent=data?data[i].toFixed(3):'—');
    }
    const url='/api/gazebo/'+session.id+'/mid360.pcd';
    el('mid-save').href=url;
    el('mid-save').hidden=!s?.scan_ns;
    if (!s?.scan_ns) el('mid-scan').textContent='等待第一帧点云';
    else if (lastCloud!==s.scan_ns && !drawing) {
      drawing=true;
      fetch(url,{cache:'no-store',signal:AbortSignal.timeout(3000)}).then(async res=>{
        if (!res.ok) throw Error();
        const bytes=await res.arrayBuffer();
        if (sessionId!==session.id) return;
        drawCloud(bytes,s.points);
        lastCloud=s.scan_ns;
      }).catch(()=>{
        if (sessionId===session.id) {
          el('mid-cloud').hidden=true;
          el('mid-scan').textContent='点云读取失败';
        }
      }).finally(()=>{drawing=false;});
    }
    return ok;
  }
  return {update,options:()=>supported?{mid360:draft()}:{}};
}

// Two projections of the same FLU transform used by the Gazebo model.
function drawMount(cfg) {
  const ctx=el('mid-preview').getContext('2d');
  ctx.clearRect(0,0,600,248);
  const [x,y,z]=cfg.xyz_mm, rad=cfg.rpy_deg.map(a=>a*Math.PI/180);
  const [cr,cp,cy]=rad.map(Math.cos),[sr,sp,sy]=rad.map(Math.sin);
  const u=[cy*cp,sy*cp,-sp], v=[cy*sp*sr-sy*cr,sy*sp*sr+cy*cr,cp*sr];
  const w=[cy*sp*cr+sy*sr,sy*sp*cr-cy*sr,cp*cr];
  const point=(a,b,c)=>[x,y,z].map((n,i)=>n+a*u[i]+b*v[i]+c*w[i]);
  const corners=Array.from({length:8},(_,i)=>point(i&1?32.5:-32.5,i&2?32.5:-32.5,i&4?60:0));
  for (const top of [true,false]) {
    const cx=top?150:450, scale=98/Math.max(260,...cfg.xyz_mm.map(n=>Math.abs(n)+80));
    const xy=([a,b,c])=>[cx+scale*(top?-b:a),117-scale*(top?a:c)];
    const line=(a,b,color,width=2)=>{
      ctx.beginPath();ctx.moveTo(...xy(a));ctx.lineTo(...xy(b));ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();
    };
    const rect=(a,b,c,d,color)=>{
      ctx.beginPath();ctx.roundRect(cx+a*scale,117+b*scale,c*scale,d*scale,6);
      ctx.fillStyle=color;ctx.fill();
    };
    if (top) {
      for (const a of [-1,1]) for (const b of [-1,1]) {
        const end=[a*150,b*150,0];
        line([0,0,0],end,'#39516a',10);
        ctx.beginPath();ctx.arc(...xy(end),scale*82,0,Math.PI*2);
        ctx.strokeStyle='#405c76';ctx.lineWidth=2;ctx.stroke();
      }
    } else {
      rect(-230,-35,460,55,'#253e54');
      for (const a of [-155,155]) rect(a-75,-49,150,10,'#55708a');
    }
    rect(-86,top?-105:-55,172,top?210:110,'#3a536a');
    ctx.setLineDash([5,6]);
    line([-250,0,0],[250,0,0],'#839eb3');
    line([0,-250,-250],[0,250,250],'#839eb3');
    ctx.setLineDash([]);
    for (let i=0;i<8;i++) for (const bit of [1,2,4]) {
      if (!(i&bit)) line(corners[i],corners[i|bit],'#59e8c2',3);
    }
    line(point(0,0,30),point(60,0,30),'#ffbf85',4);
    ctx.fillStyle='#adbed0';ctx.font='22px system-ui';ctx.textAlign='center';
    ctx.fillText(top?'俯视 · 机头 ↑':'侧视 · 机头 →',cx,233);
  }
}

function drawCloud(bytes,count) {
  // PCD contains the original interleaved, little-endian float XYZ samples.
  const canvas=el('mid-cloud'), ctx=canvas.getContext('2d');
  const data=new DataView(bytes,bytes.byteLength-count*12);
  const header=new TextDecoder().decode(new Uint8Array(bytes,0,data.byteOffset));
  if (!header.endsWith('DATA binary\n')) throw Error();
  let lowX=0,highX=0,lowY=0,highY=0;
  const points=[];
  for (let i=0;i<data.byteLength;i+=12) {
    const x=data.getFloat32(i,true), y=data.getFloat32(i+4,true), z=data.getFloat32(i+8,true);
    if ((!x&&!y&&!z) || !Number.isFinite(x+y+z)) continue;
    lowX=Math.min(lowX,x); highX=Math.max(highX,x);
    lowY=Math.min(lowY,y); highY=Math.max(highY,y);
    points.push([x,y,z]);
  }
  const scale=Math.min(550/Math.max(1,highY-lowY),282/Math.max(1,highX-lowX));
  const x0=300+(lowY+highY)*scale/2, y0=165+(lowX+highX)*scale/2;
  ctx.clearRect(0,0,600,330);
  ctx.fillStyle='#243b50';
  for(let x=x0%scale;x<600;x+=scale) ctx.fillRect(x,0,1,330);
  for(let y=y0%scale;y<330;y+=scale) ctx.fillRect(0,y,600,1);
  const colors=['#779dd3','#67c6f2','#53e3ce','#90f5b5','#ffcc8d'];
  for (const [x,y,z] of points) {
    ctx.fillStyle=colors[Math.max(0,Math.min(4,Math.floor(z+1)))];
    ctx.fillRect(x0-y*scale,y0-x*scale,2,2);
  }
  ctx.beginPath();ctx.arc(x0,y0,6,0,Math.PI*2);ctx.fillStyle='#ff826e';ctx.fill();
  canvas.hidden=false;
  el('mid-scan').textContent='XY 俯视 · +X ↑ · 1 m / 格 · '+points.length.toLocaleString('zh-CN')+' 点';
}
