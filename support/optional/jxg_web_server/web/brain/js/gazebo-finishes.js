import * as THREE from 'three';
import {sample} from './gazebo-photometry.js?v=atmo2';

// Round just the visual edges, keeping the original outer dimensions. The
// Gazebo collision and lidar meshes are intentionally unchanged.
export function bevel(mesh, radius) {
  const {width,height,depth}=mesh.geometry.parameters;
  const half=new THREE.Vector3(width,height,depth).multiplyScalar(.5);
  const r=Math.min(radius,half.x*.45,half.y*.45,half.z*.45);
  const shape=new THREE.BoxGeometry(width,height,depth,3,3,3);
  const {position,normal,uv}=shape.attributes;
  const n=new THREE.Vector3(), face=new THREE.Vector3(), p=new THREE.Vector3();
  for (let i=0;i<position.count;i++) {
    n.fromBufferAttribute(position,i);
    face.fromBufferAttribute(normal,i);
    for (const axis of ['x','y','z']) {
      p[axis]=Math.sign(n[axis])*(half[axis]-r);
      n[axis]=Math.abs(n[axis])>half[axis]*.6?Math.sign(n[axis]):0;
    }
    n.normalize();
    p.addScaledVector(n,r);
    position.setXYZ(i,p.x,p.y,p.z);
    normal.setXYZ(i,n.x,n.y,n.z);
    // Preserve uniform material scale across the flat and curved regions.
    const u=face.x ? -face.x*p.z/depth : (face.z||1)*p.x/width;
    const v=face.y ? -face.y*p.z/depth : p.y/height;
    uv.setXY(i,.5+u,.5+v);
  }
  mesh.geometry=shape;
}

// Recessed doors, handles and folded kraft paper are visual details. No
// labels are painted on boxes that could be confused with a competition QR.
export function cabinetMap(carton) {
  const el=document.createElement('canvas');
  el.width=512;
  el.height=384;
  const ctx=el.getContext('2d');
  ctx.fillStyle='#f2f2f2';
  ctx.fillRect(0,0,512,384);
  if (carton) {
    for (let i=0;i<9000;i++) {
      ctx.fillStyle=i%2?'#ffffff56':'#674d3635';
      ctx.fillRect(sample(21,i)*512,sample(23,i)*384,3,1);
    }
    ctx.fillStyle='#d3c6a1';
    ctx.fillRect(226,0,60,384);
    ctx.fillStyle='#887f71';
    ctx.fillRect(254,0,3,384);
    ctx.fillStyle='#ffe9c9';
    ctx.fillRect(228,0,2,384);
  } else {
    ctx.fillStyle='#22292e';
    ctx.fillRect(0,0,512,384);
    for (const x of [4,258]) {
      const grad=ctx.createLinearGradient(x,0,x+250,0);
      for (const [u,c] of [[0,'#939799'],[.025,'#eeeeee'],[.93,'#dadada'],[1,'#969696']]) grad.addColorStop(u,c);
      ctx.fillStyle=grad;
      ctx.fillRect(x,5,250,371);
      const handle=x===4?224:275;
      ctx.fillStyle='#373737';
      ctx.fillRect(handle-3,155,14,80);
      ctx.fillStyle='#ffffff';
      ctx.fillRect(handle,154,6,78);
    }
  }
  const map=new THREE.CanvasTexture(el);
  map.colorSpace=THREE.SRGBColorSpace;
  map.anisotropy=4;
  return map;
}

// The outside is visible only through the glass. Project two distant layers
// from each view ray, so all windows share one horizon and correct parallax.
export function glazing(material,swapped) {
  material.defines={...material.defines,WINDOW_SWAPPED:swapped?1:0};
  material.color.set(0x405465);
  material.onBeforeCompile=shader=>{
    shader.fragmentShader=shader.fragmentShader.replace('#include <emissivemap_fragment>',`
      #include <emissivemap_fragment>
      vec3 rayW=inverseTransformDirection(-vViewPosition,viewMatrix);
      vec3 eyeW=cameraPosition;
      #if WINDOW_SWAPPED == 1
        rayW=rayW.yxz;
        eyeW=eyeW.yxz;
      #endif
      vec2 distant=eyeW.xz+rayW.xz*((32.-eyeW.y)/max(.01,rayW.y));
      vec2 nearBy=eyeW.xz+rayW.xz*((15.-eyeW.y)/max(.01,rayW.y));
      float roof=10.+3.*sin(floor(distant.x/14.)*13.);
      vec2 grid=fract(distant*vec2(.43,.31));
      vec2 pane=smoothstep(vec2(.08),vec2(.15),grid)*(1.-smoothstep(vec2(.7),vec2(.8),grid));
      float wall=(1.-smoothstep(roof-.3,roof+.3,distant.y))*smoothstep(-.4,.2,distant.y);
      vec3 outside=mix(vec3(1.34,1.31,1.18),vec3(.55,.88,1.26),smoothstep(-.3,.54,rayW.z));
      vec3 brick=mix(vec3(.91,.83,.72),vec3(.43,.54,.65),pane.x*pane.y);
      outside=mix(outside,brick,wall*.78);
      float x=nearBy.x;
      float crown=4.2+sin(1.37*x)+.3*cos(4.5*x)+.23*sin(12.*x)+.12*sin(30.*x);
      float trees=(1.-smoothstep(crown-.33,crown+.33,nearBy.y))*smoothstep(-.65,1.4,nearBy.y);
      vec3 leaf=mix(vec3(.15,.28,.17),vec3(.59,.71,.34),smoothstep(-3.,.4,nearBy.y-crown));
      outside=mix(outside,leaf,trees*.89);
      // From an overhead view the ray hits the courtyard before the trees.
      vec2 paving=eyeW.xy+rayW.xy*((eyeW.z+.12)/max(.01,-rayW.z));
      vec2 joint=abs(fract(paving*.74)-.5);
      float seam=smoothstep(.44,.49,max(joint.x,joint.y));
      vec3 yard=mix(vec3(.81,.77,.69),vec3(.5,.53,.52),.6*seam);
      float grass=smoothstep(9.2,9.5,paving.y)*(1.-smoothstep(12.7,13.,paving.y));
      vec3 lawn=vec3(.28,.47,.21)*(.85+.12*sin(paving.x*4.)+.06*cos(paving.y*10.));
      yard=mix(yard,lawn,grass*smoothstep(.6,1.,abs(paving.x-1.25)));
      yard*=.73+.27*smoothstep(7.,10.,paving.y);
      outside=mix(yard,outside,smoothstep(-1.,1.,nearBy.y));
      totalEmissiveRadiance*=outside;
    `);
  };
}
