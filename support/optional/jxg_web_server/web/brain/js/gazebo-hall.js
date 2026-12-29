import {bevel,cabinetMap,glazing} from './gazebo-finishes.js?v=atmo2';
import * as THREE from 'three';
import {sample} from './gazebo-photometry.js?v=atmo2';

// Deterministic, tileable micro-normal textures. Never resample or repaint the
// QR, animal, or landing target pixels. They retain their source UVs and RGB.
function surface(detail) {
  const n=128, bytes=new Uint8Array(n*n*4);
  let state=2026;
  const noise=()=>((state=Math.imul(state,1664525)+1013904223)>>>0)/4294967296-.5;
  for (let y=0;y<n;y++) for (let x=0;x<n;x++) {
    const i=4*(y*n+x), weave=detail==='textile';
    bytes[i]=128+noise()*55+(weave?Math.sin(x*Math.PI/2)*35:0);
    bytes[i+1]=128+noise()*55+(weave?Math.cos(y*Math.PI/2)*35:0);
    bytes[i+2]=242;
    bytes[i+3]=255;
  }
  const tex=new THREE.DataTexture(bytes,n,n);
  tex.wrapS=tex.wrapT=THREE.RepeatWrapping;
  tex.repeat.setScalar(detail==='textile'?15:6);
  tex.generateMipmaps=true;
  tex.minFilter=THREE.LinearMipmapLinearFilter;
  tex.magFilter=THREE.LinearFilter;
  tex.needsUpdate=true;
  return tex;
}

// Map the room slab in metres. Keep expansion joints, scuffs and contact
// darkening on the concrete outside the printed competition mats.
function slabDetail(slab, feet) {
  const {width,height}=slab.geometry.parameters;
  const canvas=document.createElement('canvas');
  const ppm=96;
  canvas.width=Math.round(width*ppm);
  canvas.height=Math.round(height*ppm);
  const ctx=canvas.getContext('2d');
  ctx.fillStyle='#fafafa';
  ctx.fillRect(0,0,canvas.width,canvas.height);
  for (let row=0;row<height;row++) for (let col=0;col<width;col++) {
    const v=233+Math.floor(sample(89,row*32+col)*19);
    ctx.fillStyle='rgb('+v+','+v+','+v+')';
    ctx.fillRect(col*ppm,row*ppm,ppm,ppm);
    ctx.strokeStyle='#bcc1c5';
    ctx.strokeRect(col*ppm+.5,row*ppm+.5,ppm-1,ppm-1);
  }
  for (let i=0;i<12000;i++) {
    ctx.fillStyle='rgba(64,60,52,.07)';
    ctx.fillRect(sample(23,i)*canvas.width,sample(87,i)*canvas.height,1+sample(6,i)**8*12,1);
  }
  const left=slab.position.x-width/2, top=slab.position.y+height/2;
  ctx.shadowBlur=13;
  ctx.shadowColor='#373f49';
  ctx.fillStyle='#868b94';
  for (const obj of feet) {
    const p=obj.position, b=obj.geometry.parameters;
    ctx.fillRect((p.x-left-b.width/2)*ppm,(top-p.y-b.height/2)*ppm,b.width*ppm,b.height*ppm);
  }
  const map=new THREE.CanvasTexture(canvas);
  map.colorSpace=THREE.SRGBColorSpace;
  map.anisotropy=4;
  return map;
}

function woodDetail() {
  const w=512,h=256, data=new Uint8Array(w*h*4);
  for (let y=0;y<h;y++) for (let x=0;x<w;x++) {
    const i=y*w+x, phase=x/w*Math.PI*2;
    const grain=y+.8*Math.sin(phase+Math.sin(y*.11))+.5*Math.sin(phase*2+y*.06);
    const v=230+11*Math.cos(grain*.47)+6*Math.cos(grain*2.8)+8*sample(17,i);
    data.set([v,v-3,v-7,255],i*4);
  }
  const map=new THREE.DataTexture(data,w,h);
  map.colorSpace=THREE.SRGBColorSpace;
  map.minFilter=THREE.LinearMipmapLinearFilter;
  map.magFilter=THREE.LinearFilter;
  map.generateMipmaps=true;
  map.needsUpdate=true;
  return map;
}

// A compact reflection probe approximating the overhead luminaires, side
// windows, concrete walls and warm floor. Three prefilters it for roughness.
function probe() {
  const width=256,height=128,data=new Uint16Array(width*height*4);
  for (let j=0;j<height;j++) for (let i=0;i<width;i++) {
    const k=4*(j*width+i), y=j/height;
    const panel=y>.63&&y<.77&&i%32<5;
    const glass=y>.48&&y<.59&&i>110&&i<200&&i%21>2;
    const color=panel?[4.8,5.1,5.5]:glass?[1.25,1.8,2.4]:y<.45?[.22,.19,.16]:[.45,.52,.62];
    for (let c=0;c<3;c++) data[k+c]=THREE.DataUtils.toHalfFloat(color[c]);
    data[k+3]=THREE.DataUtils.toHalfFloat(1);
  }
  const texture=new THREE.DataTexture(data,width,height,THREE.RGBAFormat,THREE.HalfFloatType);
  texture.mapping=THREE.EquirectangularReflectionMapping;
  texture.needsUpdate=true;
  return texture;
}

// The Gazebo wall is a continuous collision box with painted windows.
// Only the shadow pass needs apertures. Use the actual pane positions and
// sizes, including the transposed 2026 hall, without changing physics or lidar.
function windowMask(root, panes, swapped, walls) {
  if (!panes.length) return;
  const surface=new THREE.Shape();
  surface.moveTo(-4,-.25);
  surface.lineTo(9,-.25);
  surface.lineTo(9,8);
  surface.lineTo(-4,8);
  surface.closePath();
  for (const pane of panes) {
    const p=pane.position, {width,height,depth}=pane.geometry.parameters;
    const x=swapped?p.y:p.x, half=(swapped?height:width)/2;
    const bottom=p.z-depth/2, top=p.z+depth/2;
    for (const [left,right] of [[x-half,x-.025],[x+.025,x+half]]) {
      const hole=new THREE.Path();
      hole.moveTo(left,bottom);
      hole.lineTo(left,top);
      hole.lineTo(right,top);
      hole.lineTo(right,bottom);
      hole.closePath();
      surface.holes.push(hole);
    }
  }
  const geometry=new THREE.ShapeGeometry(surface);
  geometry.rotateX(Math.PI/2);
  if (swapped) geometry.rotateZ(Math.PI/2);
  const mask=new THREE.Mesh(geometry,new THREE.MeshBasicMaterial({
    colorWrite:false,depthWrite:false,side:THREE.DoubleSide,shadowSide:THREE.DoubleSide
  }));
  const axis=swapped?'x':'y';
  mask.position[axis]=panes[0].position[axis]+.2;
  mask.userData.plane=true;
  mask.raycast=()=>{};
  mask.castShadow=true;
  root.add(mask);
  // Independent shadow casters keep the roof and back walls effective when
  // the observer looks through a cutaway. The window wall uses the mask above.
  for (const wall of walls) {
    if (wall.position[axis]>6 && wall.userData.model==='hall_shell' &&
        (swapped?wall.geometry.parameters.width:wall.geometry.parameters.height)<.2) continue;
    const caster=new THREE.Mesh(wall.geometry,mask.material);
    caster.position.copy(wall.position);
    caster.quaternion.copy(wall.quaternion);
    caster.userData.plane=true;
    caster.raycast=()=>{};
    caster.castShadow=true;
    wall.parent.add(caster);
  }
}

export function fitHall(root, scene, hdr) {
  const lights=[], windows=[], strips=[], panes=[], walls=[], feet=[], maps=new Map();
  let slab, mat;
  const texture=type=>{
    if (!maps.has(type)) maps.set(type,surface(type));
    return maps.get(type);
  };
  root.traverse(obj=>{
    const {model,collision,net,plane}=obj.userData;
    if (!obj.isMesh || !model || collision || net || obj.isInstancedMesh) return;
    const m=obj.material;
    if (!m.isMeshStandardMaterial) return;
    const size=obj.geometry.parameters || {};
    if (model==='hall_roof' || (model==='hall_shell' && size.depth>4)) walls.push(obj);
    if (model==='hall_furniture' &&
        size.width && Math.abs(obj.position.z-size.depth/2)<.01) feet.push(obj);
    const trim=(metalness,roughness)=>{m.metalness=metalness;m.roughness=roughness;};
    if (plane && m.map) {
      if (model==='floor') {
        mat=m;
        trim(.015,.69);
        m.normalMap=texture('textile');
        m.normalScale.setScalar(.095);
      } else trim(0,.87);
    } else if (model==='hall_structure' && obj.position.z>4 && size.depth<.1) {
      strips.push(obj);
      m.emissive.set(0xfff6e4);
    } else if (model==='hall_signs' && size.depth>1.5 && Math.min(size.width,size.height)>.01 &&
               Math.min(size.width,size.height)<.02 && Math.max(size.width,size.height)>1.6) {
      trim(.23,.18);
      m.emissive.set(0x9edcfe);
      panes.push(obj);
    } else if (model==='hall_shell') {
      const floor=obj.position.z<0;
      if (floor) slab=obj;
      trim(floor ? .09 : .01,floor ? .42 : .83);
      m.normalMap=texture('plaster');
      m.normalScale.setScalar(floor ? .105 : .16);
    } else if (model==='hall_furniture') {
      obj.castShadow=true;
      const wood=m.color.r>m.color.b;
      if (size.depth>.2) {
        const kind=wood?'carton':'doors';
        if (!maps.has(kind)) maps.set(kind,cabinetMap(wood));
        m.map=maps.get(kind);
      } else if (wood && Math.max(size.width,size.height)>1 && size.depth>.06) m.map=woodDetail();
      if (size.depth>.04) bevel(obj,wood ? .006 : .012);
      trim(wood ? .01 : .32,wood ? .57 : .37);
      m.normalMap=texture('plaster');
      m.normalScale.setScalar(.09);
    } else if (model==='iris') {
      trim(m.vertexColors ? .18 : .44,.38);
    } else if (model==='cart_A' && obj.geometry.type==='CylinderGeometry' && size.radiusTop>.06) {
      trim(0,.96);
    } else if (['guard_frame','cart_A','hall_structure'].includes(model) || model.startsWith('rack_')) {
      obj.castShadow=true;
      if (model==='hall_structure' && size.width) bevel(obj,.009);
      trim(.43,.38);
    }
  });
  if (slab) slab.material.map=slabDetail(slab,feet);
  // Group the eight physical LED strips into four banks at their centroids.
  const swapped=root.children.some(o=>o.name==='cart_A');
  const along=swapped?'y':'x', across=swapped?'x':'y';
  windowMask(root,panes,swapped,walls);
  for (const pane of panes) glazing(pane.material,swapped);
  function source(color,point,angle,penumbra) {
    const light=new THREE.SpotLight(color,0,14,angle,penumbra,2);
    light.position.copy(point);
    light.target.position[along]=2.5;
    light.target.position[across]=2;
    root.add(light,light.target);
    return light;
  }
  const center=group=>group.reduce((sum,o)=>sum.add(o.position),new THREE.Vector3()).divideScalar(group.length);
  for (const right of [false,true]) {
    const half=o=>(o.position[along]>2.5)===right;
    const glass=panes.filter(half);
    if (glass.length) {
      const point=center(glass);
      point[across]-=.10;
      const light=source(0xc1dcff,point,1.25,.93);
      light.target.position[along]=point[along];
      windows.push(light);
    }
    for (const back of [false,true]) {
      const group=strips.filter(o=>half(o) && (o.position[across]>2)===back);
      if (!group.length) continue;
      const point=center(group);
      point.z-=.09;
      const light=source(0xffffff,point,1.07,.76);
      light.target.position[along]=right?3.95:1.05;
      light.target.position[across]=back?3.2:.8;
      lights.push({light,group});
    }
  }
  const key=lights[0]?.light;
  if (key) {
    key.shadow.mapSize.set(1024,1024);
    key.shadow.camera.near=.12;
    key.shadow.camera.far=10;
    key.shadow.bias=-.00016;
    key.shadow.normalBias=.003;
  }
  const environment=hdr?probe():null;
  scene.environment=environment;
  scene.environmentRotation.x=Math.PI/2;
  return {
    apply(c,sky,tint) {
      const level=c.pendants/100;
      for (const [i,{light,group}] of lights.entries()) {
        const power=level*(1+c.uneven*.01*(2*sample(c.seed,i+20)-1));
        light.color.copy(tint);
        light.intensity=power*24;
        for (const strip of group) {
          strip.material.emissive.copy(tint);
          strip.material.emissiveIntensity=power*3.4;
        }
      }
      for (const light of windows) light.intensity=sky*16;
      for (const pane of panes) pane.material.emissiveIntensity=sky*1.4;
      if (mat) mat.roughness=.69-.0046*c.gloss;
      if (key) {
        key.castShadow=level>0 && c.resolution>0;
        key.shadow.radius=c.softness*1.7;
      }
      scene.environmentIntensity=c.reflections*(.28*level+sky*.25);
    },
    dispose(){
      key?.shadow.dispose();
      scene.environment=null;
      environment?.dispose();
      for (const value of maps.values()) value.dispose();
    }
  };
}
