// Runs on the simulation host. No dependency on the dashboard's selected tab,
// orbit camera, recording timer or visibility settings.
import { GazeboScene } from './gazebo-scene.js?v=atmo2';

const [id,token]=location.hash.slice(1).split('/');
history.replaceState(null,'',location.pathname);
const api='/api/gazebo/'+id+'/';
const headers={'X-Quad-Renderer':token};
const wait=ms=>new Promise(resolve=>setTimeout(resolve,ms));
const target=document.createElement('canvas');
const rgb=new Uint8Array(640*480*3);
const sensor='iris::base_link::down';
let scene, revision, version;

async function capture() {
  const response=await fetch(api+'render',{headers,cache:'no-store'});
  if (!response.ok) {
    if (response.status>=500) throw Error('等待仿真服务');
    return false;
  }
  const state=await response.json();
  if (!scene) scene=new GazeboScene(document.querySelector('canvas'),()=>{});
  if (state.version!==version) {
    scene.lighting.apply(state.light);
    version=state.version;
  }
  if (state.revision!==revision) {
    const data=await (await fetch(api+'scene')).json();
    const result=await scene.load(data,api+'asset/',{visuals:true,collisions:false,grid:false});
    if (result.errors.length) throw Error('场景资源缺失 '+result.errors[0]);
    if (!scene.sensors.has(sensor) || !scene.models.has('iris')) throw Error('未找到 Iris 机载相机');
    revision=state.revision;
    return true; // Loading assets may take seconds. Sample a new pose.
  }
  if (!state.frame) return true;
  if (scene.renderer.getContext().isContextLost()) throw Error('WebGL 上下文已丢失');
  scene.update(state.poses);
  const p=state.pose, iris=scene.models.get('iris');
  iris.position.set(p.x,p.y,p.z);
  iris.rotation.set(p.roll,p.pitch,p.yaw,'ZYX');
  iris.updateWorldMatrix(true,true);
  scene.lighting.setTime(p.sim);
  const {width,height,exposure}=scene.capture(sensor,target);
  if (scene.renderer.getContext().isContextLost()) throw Error('WebGL 上下文已丢失');
  if (width!==640 || height!==480) throw Error('Iris 相机尺寸不符');
  const bytes=scene.pixels.data;
  for (let i=0,j=0;i<bytes.length;i+=4) {
    rgb[j++]=bytes[i];
    rgb[j++]=bytes[i+1];
    rgb[j++]=bytes[i+2];
  }
  const saved=await fetch(api+'render',{method:'POST',body:rgb,
    headers:{...headers,'X-Quad-Frame':state.frame,'X-Quad-Exposure':JSON.stringify(exposure),
      'Content-Type':'application/octet-stream'}});
  if (!saved.ok) throw Error('机载帧提交失败');
  return true;
}

while (id && token) {
  const start=performance.now();
  try {
    if (!await capture()) break;
  } catch (error) {
    console.error(error);
    const message=String(error.message).slice(0,120);
    await fetch(api+'render',{method:'POST',headers:{...headers,'Content-Type':'text/plain'},body:message}).catch(()=>{});
    await wait(2000);
  }
  await wait(Math.max(1,100-(performance.now()-start)));
}
