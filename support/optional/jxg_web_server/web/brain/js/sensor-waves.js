import { addLidarImuListener, addCameraImuListener, addCameraVioListener, addStatusListener } from './ros-bridge.js?v=2026110701';
import { isPaused, getCurvesHistoryOffset } from './curves.js?v=2026103102';

const finite=v=>typeof v==='number' && Number.isFinite(v) ? v:NaN;
export function imuValues(m) {
  const a=m?.linear_acceleration,g=m?.angular_velocity;
  const acc=[a?.x,a?.y,a?.z].map(finite),gyro=[g?.x,g?.y,g?.z].map(finite),norm=Math.hypot(...acc);
  return {acc,gyro,gravity:norm>1e-3 ? [Math.atan2(acc[1],acc[2])*180/Math.PI,Math.asin(Math.max(-1,Math.min(1,-acc[0]/norm)))*180/Math.PI] : [NaN,NaN]};
}
export class SensorHistory {
  constructor(){this.rows=new Map();}
  add(key,values,time){let b=this.rows.get(key)||[];b.push({time,values});if(b.length>4000)b=b.slice(-4000);this.rows.set(key,b);}
  recent(key,start,end){return (this.rows.get(key)||[]).filter(s=>s.time>=start && s.time<=end);}
  clear(){this.rows.clear();}
}
const specs=[
  ['lidar.acc','雷达加速度','m/s²',['X','Y','Z']],['lidar.gyro','雷达角速度','rad/s',['X','Y','Z']],
  ['lidar.gravity','雷达重力姿态（静止 / 匀速估计，无航向）','°',['Roll','Pitch']],
  ['camera.acc','相机加速度','m/s²',['X','Y','Z']],['camera.gyro','相机角速度','rad/s',['X','Y','Z']],
  ['camera.position','相机 VIO 位置','m',['X','Y','Z']],['camera.quaternion','相机 VIO 四元数','',['W','X','Y','Z']],
];
const colors=['#3987e5','#d95926','#199e70','#c98500'];
const patterns=[[],[8,4],[2,3],[8,3,2,3]];
const history=new SensorHistory();let visible=false,rows=[],online=false,pausedEnd=null;
export function clearSensorWaves(){history.clear();pausedEnd=null;}
export function setSensorWavesVisible(v){visible=!!v;}
export function initSensorWaves(){
  const host=document.querySelector('#brain-sensor-curves-list');if(!host)return;
  rows=specs.map(([key,label,unit,channels])=>{
    const card=document.createElement('section');card.className='sensor-wave-card';
    const title=document.createElement('h3');title.textContent=`${label}${unit?` · ${unit}`:''}`;
    const value=document.createElement('p');value.className='sensor-status';value.textContent='等待数据';
    const canvas=document.createElement('canvas');canvas.setAttribute('aria-label',label+'波形');
    const legend=document.createElement('div');legend.className='sensor-wave-legend';
    channels.forEach((label,i)=>{const item=document.createElement('span'), swatch=document.createElement('i');swatch.style.borderColor=colors[i];swatch.style.borderTopStyle=i?'dashed':'solid';item.append(swatch,document.createTextNode(label));legend.append(item);});
    card.append(title,value,legend,canvas);host.append(card);return {key,channels,value,canvas};
  });
  const imu=(source,m)=>{if(!visible || isPaused() || !online)return;const time=performance.now(),v=imuValues(m);history.add(source+'.acc',v.acc,time);history.add(source+'.gyro',v.gyro,time);if(source==='lidar')history.add('lidar.gravity',v.gravity,time);};
  addLidarImuListener(m=>imu('lidar',m));addCameraImuListener(m=>imu('camera',m));
  addCameraVioListener(m=>{if(!visible || isPaused() || !online)return;const p=m.pose?.pose||m.pose,t=performance.now();history.add('camera.position',[p?.position?.x,p?.position?.y,p?.position?.z].map(finite),t);history.add('camera.quaternion',[p?.orientation?.w,p?.orientation?.x,p?.orientation?.y,p?.orientation?.z].map(finite),t);});
  addStatusListener(s=>{const next=s.connectionStatus==='online';if(next!==online){online=next;history.clear();pausedEnd=null;}});
}
export function renderSensorWaves(windowSec=10){
  if(!visible)return;const now=performance.now();if(isPaused()){if(pausedEnd===null)pausedEnd=now;}else pausedEnd=null;const end=(pausedEnd??now)-getCurvesHistoryOffset()*1000,start=end-windowSec*1000;
  for(const row of rows){
    const {canvas,channels}=row,r=canvas.getBoundingClientRect();if(!r.width||!r.height)continue;
    const dpr=Math.min(devicePixelRatio||1,2);canvas.width=Math.round(r.width*dpr);canvas.height=Math.round(r.height*dpr);
    const c=canvas.getContext('2d');c.setTransform(dpr,0,0,dpr,0,0);c.fillStyle='#0a121e';c.fillRect(0,0,r.width,r.height);
    const samples=history.recent(row.key,start,end),last=history.rows.get(row.key)?.at(-1),fresh=online && last && now-last.time<2000;
    row.value.textContent=`${isPaused()?'已暂停 · ':''}${fresh?'实时':'无数据 / 已过期'} · `+channels.map((label,i)=>`${label} ${fresh && Number.isFinite(last.values[i])?last.values[i].toFixed(3):'—'}`).join('  ');
    const values=samples.flatMap(s=>s.values).filter(Number.isFinite);let lo=values.length?Math.min(...values): -1,hi=values.length?Math.max(...values):1;
    const pad=Math.max(.01,(hi-lo)*.12);lo-=pad;hi+=pad;
    c.strokeStyle='#24334a';c.lineWidth=1;for(let k=1;k<4;k++){const y=r.height*k/4;c.beginPath();c.moveTo(0,y);c.lineTo(r.width,y);c.stroke();}
    c.font='10px monospace';c.fillStyle='#8199b6';c.fillText(hi.toFixed(2),4,12);c.fillText(lo.toFixed(2),4,r.height-5);
    channels.forEach((label,i)=>{c.strokeStyle=colors[i];c.lineWidth=2;c.setLineDash(patterns[i]);c.beginPath();let prior=null;for(const s of samples){const v=s.values[i];if(!Number.isFinite(v)){prior=null;continue;}const x=(s.time-start)/(end-start)*r.width,y=r.height-12-(v-lo)/(hi-lo)*(r.height-24);if(!prior||s.time-prior.time>300)c.moveTo(x,y);else c.lineTo(x,y);prior=s;}c.stroke();});
  }
}
