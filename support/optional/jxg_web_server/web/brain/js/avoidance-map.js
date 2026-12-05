import { getRosClient, addStatusListener } from './ros-bridge.js?v=2026110701';
import { ROSLIB } from './roslib-shim.js?v=2026110303';

// Display the observed grid, never the controller's unknown-as-free working copy.
export function decodeSafetyMap(msg) {
  const g = msg?.grid, i = g?.info, p = i?.origin?.position, q = i?.origin?.orientation;
  if (msg?.header?.frame_id !== 'startup_navigation' || !msg.session_id || !msg.config_revision ||
      typeof msg.valid !== 'boolean' || !Number.isFinite(msg.observation_age_s) || msg.observation_age_s < 0 ||
      !Number.isInteger(i?.width) || !Number.isInteger(i?.height) || i.width < 1 || i.height < 1 ||
      i.width * i.height > 1e6 || !Number.isFinite(i.resolution) || i.resolution <= 0 ||
      ![p?.x,p?.y,q?.x,q?.y,q?.z,q?.w].every(Number.isFinite) || Math.abs(q.x)+Math.abs(q.y)>1e-5 ||
      Math.abs(q.z*q.z+q.w*q.w-1)>1e-3) throw Error('地图格式或坐标系无效');
  let cells = g.data;
  if (typeof cells === 'string') cells = Int8Array.from(atob(cells), c => c.charCodeAt(0));
  if ((!Array.isArray(cells) && !ArrayBuffer.isView(cells)) || cells.length !== i.width*i.height ||
      Array.from(cells).some(v => !Number.isInteger(v) || v < -1 || v > 100)) throw Error('栅格数据无效');
  return { ...msg, cells, width:i.width, height:i.height, resolution:i.resolution,
    x:p.x, y:p.y, yaw:2*Math.atan2(q.z,q.w) };
}

export class SafetyMapFeed {
  constructor(change, transport=ROSLIB, clock=()=>performance.now()) {
    this.change=change; this.transport=transport; this.clock=clock;
    this.topics=[]; this.generation=0; this.map=null; this.pose=null; this.preview=null; this.perception=null;
    this.error='等待避障地图'; this.ros=null;
  }
  clear() { this.map=this.pose=this.preview=this.perception=null; }
  disconnect() {
    ++this.generation;
    for (const t of this.topics) t.unsubscribe();
    this.topics=[]; this.ros=null; this.clear(); this.change();
  }
  connect(ros) {
    if (ros && ros===this.ros) return;
    this.disconnect(); this.ros=ros;
    if (!ros) { this.error='ROS 未连接'; this.change(); return; }
    this.error='等待避障地图'; const generation=this.generation;
    const sub=(name,messageType,callback,throttle_rate=100)=> {
      const t=new this.transport.Topic({ros,name,messageType,throttle_rate,queue_length:1});
      t.subscribe(m=> { if (generation!==this.generation) return;
        try { callback(m); } catch(e) { this.clear(); this.error=e.message; }
        this.change();
      }); this.topics.push(t);
    };
    sub('/local_safety/map','ros2_tools/msg/LocalSafetyMap',m=> {
      const map=decodeSafetyMap(m);
      if (this.map && (this.map.session_id!==map.session_id || this.map.config_revision!==map.config_revision)) this.clear();
      this.map=map; this.mapAt=this.clock(); this.error='';
    });
    sub('/lidar_data','ros2_tools/msg/LidarPose',m=> {
      if (![m.x,m.y,m.yaw].every(Number.isFinite)) throw Error('机器人位姿无效');
      this.pose=m; this.poseAt=this.clock();
    });
    sub('/jt16/navigation/status','std_msgs/msg/String',m=> {
      const status=JSON.parse(m.data);
      if (status.mode === 'preview') {
        this.preview=status;
        this.previewAt=this.clock();
      }
    },200);
    sub('/local_safety/status','std_msgs/msg/String',m=> {
      const status=JSON.parse(m.data);
      if (status.protocol_version!==2 || status.sensor_source!=='lidar') return;
      this.perception=status;
    },200);
  }
  state() {
    const m=this.map, p=this.perception, now=this.clock();
    const maxAge=p?.config?.perception?.max_observation_age_s ?? .65;
    const age=m ? m.observation_age_s+(now-this.mapAt)/1000 : Infinity;
    const matched=v=>v && v.session_id===m?.session_id && v.revision===m?.config_revision;
    const stale=!m || !m.valid || age>maxAge;
    const preview=matched(this.preview) && now-this.previewAt<1500 ? this.preview : null;
    return {map:m,age,stale,reason:this.error || (!m?'等待避障地图':!m.valid?m.reason||'地图无效':stale?'地图已过期':'实时观测'),
      pose:!stale && this.pose && now-this.poseAt<500 ? this.pose:null,
      config:preview?.footprint, preview};
  }
}

export function createAvoidanceMap(root, makeFeed=change=>new SafetyMapFeed(change)) {
  const canvas=root.querySelector('canvas'), ctx=canvas.getContext('2d'), status=root.querySelector('[data-map-status]');
  const raster=document.createElement('canvas'), pixels=raster.getContext('2d');
  let active=false, zoom=1, pan={x:0,y:0}, lastMap=null, lastSession=null, frame=0, drag=null;
  const feed=makeFeed(()=>schedule());
  function schedule() { if(active && !frame) frame=requestAnimationFrame(()=> {frame=0;draw();}); }
  function draw() {
    const r=canvas.getBoundingClientRect(); if(!r.width || !r.height) return;
    const dpr=Math.min(devicePixelRatio||1,2); canvas.width=Math.round(r.width*dpr);canvas.height=Math.round(r.height*dpr);
    ctx.setTransform(dpr,0,0,dpr,0,0);ctx.fillStyle='#09111c';ctx.fillRect(0,0,r.width,r.height);
    const s=feed.state(), m=s.map;
    status.textContent=`${s.reason}${m ? ` · 观测年龄 ${s.age.toFixed(2)}s · ${m.resolution.toFixed(2)}m/格 · #${m.sequence}`:''}`;
    root.classList.toggle('is-stale',s.stale);
    if(!m) return;
    if(m.session_id!==lastSession) {lastSession=m.session_id;zoom=1;pan={x:0,y:0};}
    if(m!==lastMap) {
      raster.width=m.width;raster.height=m.height;
      const image=pixels.createImageData(m.width,m.height);
      for(let y=0;y<m.height;y++)for(let x=0;x<m.width;x++) {
        const value=m.cells[y*m.width+x], k=((m.height-1-y)*m.width+x)*4;
        const color=value<0?[48,61,80]:value>0?[246,106,102]:[42,118,113];
        image.data.set([...color,255],k);
      }
      pixels.putImageData(image,0,0); lastMap=m;
    }
    const scale=Math.min((r.width-64)/(m.width*m.resolution),(r.height-64)/(m.height*m.resolution))*zoom;
    ctx.translate(r.width/2+pan.x,r.height/2+pan.y);ctx.scale(scale,-scale);
    const cy=Math.cos(m.yaw),sy=Math.sin(m.yaw),wx=m.width*m.resolution,hy=m.height*m.resolution;
    ctx.translate(-m.x-cy*wx/2+sy*hy/2,-m.y-sy*wx/2-cy*hy/2);
    ctx.save();ctx.translate(m.x,m.y);ctx.rotate(m.yaw);ctx.scale(1,-1);ctx.imageSmoothingEnabled=false;
    ctx.globalAlpha=s.stale ? .35 : 1;ctx.drawImage(raster,0,-hy,wx,hy);ctx.restore();
    if(s.pose && s.config) {
      const c=s.config,p=s.pose;
      ctx.save();ctx.translate(p.x,p.y);ctx.rotate(p.yaw);
      const box=(margin,color,dashed)=> {ctx.strokeStyle=color;ctx.lineWidth=2/scale;ctx.setLineDash(dashed?[6/scale,4/scale]:[]);
        ctx.strokeRect(-c.footprint_rear-margin,-c.half_width-margin,c.footprint_front+c.footprint_rear+2*margin,2*(c.half_width+margin));};
      if([c.footprint_front,c.footprint_rear,c.half_width,c.margin,c.hard_margin].every(Number.isFinite)) {
        box(c.margin,'#f4c66a',true);box(c.soft_buffer_enabled?Math.min(c.margin,c.hard_margin):c.margin,'#ff928a',false);box(0,'#eaf7ff',false);
        ctx.setLineDash([]);ctx.beginPath();ctx.moveTo(0,0);ctx.lineTo(c.footprint_front+.18,0);ctx.lineTo(c.footprint_front+.06,.07);ctx.moveTo(c.footprint_front+.18,0);ctx.lineTo(c.footprint_front+.06,-.07);ctx.strokeStyle='#eaf7ff';ctx.stroke();
      }ctx.restore();
    }
    ctx.setTransform(dpr,0,0,dpr,0,0);ctx.fillStyle='#c3d1e2';ctx.font='12px sans-serif';
    ctx.fillRect(22,r.height-25,scale,2);ctx.fillText('1 m',22,r.height-34);
    ctx.fillText(s.preview?'JT16 履带避障预览':'等待 JT16 履带避障状态',22,24);
  }
  canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.4,Math.min(8,zoom*Math.exp(-e.deltaY*.001)));schedule();},{passive:false});
  canvas.addEventListener('pointerdown',e=>{drag={x:e.clientX,y:e.clientY};canvas.setPointerCapture(e.pointerId);});
  canvas.addEventListener('pointermove',e=>{if(!drag)return;pan.x+=e.clientX-drag.x;pan.y+=e.clientY-drag.y;drag={x:e.clientX,y:e.clientY};schedule();});
  for(const name of ['pointerup','pointercancel','lostpointercapture'])canvas.addEventListener(name,()=>{drag=null;});
  root.querySelector('[data-map-reset]').addEventListener('click',()=>{zoom=1;pan={x:0,y:0};schedule();});
  new ResizeObserver(schedule).observe(canvas);
  addStatusListener(()=>{if(active)feed.connect(getRosClient());});
  let timer=null;
  return {setVisible(visible) {active=visible;clearInterval(timer);timer=null;
    if(visible){feed.connect(getRosClient());timer=setInterval(schedule,200);schedule();}
    else {feed.disconnect();if(frame)cancelAnimationFrame(frame);frame=0;}
  }};
}
