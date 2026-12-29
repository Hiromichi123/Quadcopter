import * as THREE from 'three';
import {adaptEV} from './gazebo-photometry.js?v=atmo2';

// Use a 1px reduction over the existing HDR mip pyramid. Only four bytes
// cross the GPU boundary. A central weighting avoids following a bright border.
const meterFragment=`
  uniform sampler2D image;
  void main() {
    float sum=0., weight=0.;
    for (int y=-3; y<=3; y++) for (int x=-3; x<=3; x++) {
      vec2 p=vec2(float(x),float(y))/7.;
      vec3 c=textureLod(image,p+.5,4.).rgb;
      float v=dot(c,vec3(.2126,.7152,.0722));
      float w=1./(1.+9.*dot(p,p));
      sum+=w*log2(clamp(v,.001,32.));
      weight+=w;
    }
    float q=floor(clamp((sum/weight+10.)/15.,0.,1.)*65535.+.5);
    gl_FragColor=vec4(floor(q/256.),mod(q,256.),0.,255.)/255.;
  }`;

export const sensorFragment=`
  uniform mat4 previousFromClip;
  uniform vec2 shutter;
  uniform float grain, sensorGain;
  uniform uint salt;

  // Reproject the current depth sample into the previous camera. Integrate
  // a short path along the local velocity, including row-dependent readout.
  vec3 expose(vec2 uv, vec3 base) {
    if (shutter.x+shutter.y<=0.) return base;
    float z=textureLod(depths,uv,0.).r;
    vec4 prev=previousFromClip*vec4(2.*vec3(uv,z)-1.,1.);
    if (prev.w<=.001 || z>=1.) return base;
    vec2 motion=uv-(prev.xy/prev.w*.5+.5);
    float lengthPx=length(motion/pixel);
    float travel=lengthPx*(shutter.x+shutter.y);
    if (travel<.15) return base;
    motion*=min(1.,40./max(travel,.001));
    vec2 origin=uv+motion*(uv.y*shutter.y);
    vec2 shift=motion*shutter.x;
    if (shutter.x*lengthPx<.35) return radiance(origin,0.,base);
    vec3 sum=vec3(0.);
    for (int i=0;i<9;i++) {
      vec2 p=origin+shift*((float(i)+.5)/9.);
      sum+=radiance(clamp(p,pixel*.5,1.-pixel*.5),0.,base);
    }
    return sum/9.;
  }

  // Approximate shot noise scales with sqrt(signal) and read noise with
  // gain. The pattern is stable when paused and varies with simulation time.
  vec3 random3(uvec3 v) {
    v^=v>>16u;
    v*=0x7feb352du;
    v^=v>>15u;
    v*=0x846ca68bu;
    v^=v>>16u;
    return vec3(v)*(1./4294967296.);
  }
  vec3 sensorNoise(vec3 signal) {
    if (grain<=0.) return signal;
    uvec2 xy=uvec2(gl_FragCoord.xy);
    uint pos=xy.x+4096u*xy.y;
    uvec3 h=(pos^salt)+uvec3(1297u,86599u,673781u);
    vec3 n=(random3(h)+random3(h+33629u)+random3(h+71113u)-1.5)*2.;
    vec3 fixedBias=random3(uvec3(pos,pos+997u,pos+3527u))-.5;
    vec3 sigma=sqrt(max(signal,vec3(0.))*sensorGain*.0012+sensorGain*sensorGain*.000024);
    return max(vec3(0.),signal+grain*(sigma*n+fixedBias*.004*sensorGain));
  }`;

export class SensorResponse {
  constructor() {
    this.uniforms={
      previousFromClip:{value:new THREE.Matrix4()}, shutter:{value:new THREE.Vector2()},
      grain:{value:0}, sensorGain:{value:1}, salt:{value:0},
    };
    this.result=new Uint8Array(4);
    this.meter=new THREE.Scene();
    this.target=new THREE.WebGLRenderTarget(1,1,{depthBuffer:false});
    this.quad=new THREE.Mesh(new THREE.PlaneGeometry(2,2),new THREE.ShaderMaterial({
      uniforms:{image:{value:null}},depthTest:false,depthWrite:false,
      vertexShader:'void main(){gl_Position=vec4(position.xy,0.,1.);}',fragmentShader:meterFragment,
    }));
    this.meter.add(this.quad);
    this.reset();
  }
  reset(camera) {
    if (camera) this.history.delete(camera);
    else this.history=new WeakMap();
  }
  meterEV(renderer, screen, texture) {
    this.quad.material.uniforms.image.value=texture;
    renderer.setRenderTarget(this.target);
    renderer.render(this.meter,screen);
    renderer.readRenderTargetPixels(this.target,0,0,1,1,this.result);
    const logL=(this.result[0]*256+this.result[1])/65535*15-10;
    return Math.log2(.26)-logL;
  }
  prepare(renderer, screen, texture, camera, seconds, c) {
    const u=this.uniforms;
    u.shutter.value.set(0,0);
    u.grain.value=0;
    if (!camera) return 0; // Keep the observation viewport free of sensor effects.
    const last=this.history.get(camera);
    const dt=last ? seconds-last.time : 0;
    if (last && dt===0) {
      u.previousFromClip.value.copy(last.transform);
      u.shutter.value.copy(last.shutter);
      u.grain.value=c.noise/100;
      u.sensorGain.value=last.gain;
      u.salt.value=last.salt;
      return last.ev;
    }
    const ev=c.autoEV ? adaptEV(last?.ev,this.meterEV(renderer,screen,texture),dt,c.autoEV) : 0;
    const shutterMs=c.shutterMs ? Math.min(40,c.shutterMs*2**(ev*.6)) : 0;
    const position=new THREE.Vector3().setFromMatrixPosition(camera.matrixWorld);
    const direction=new THREE.Quaternion().setFromRotationMatrix(camera.matrixWorld);
    if (last && dt>0 && dt<.65 && position.distanceTo(last.position)<12*dt+.01 &&
        direction.angleTo(last.direction)<6*dt+.01 && camera.fov===last.fov) {
      const previous=last.projection.clone().multiply(last.inverse);
      u.previousFromClip.value.copy(previous).multiply(camera.matrixWorld).multiply(camera.projectionMatrixInverse);
      u.shutter.value.set(shutterMs,c.readoutMs).multiplyScalar(.001/dt);
    }
    u.salt.value=(Math.imul(c.seed,2246822519)^Math.floor(seconds*1000))>>>0;
    u.grain.value=c.noise/100;
    u.sensorGain.value=THREE.MathUtils.clamp(2**ev*(c.shutterMs ? c.shutterMs/shutterMs : 1),.25,8);
    this.history.set(camera,{time:seconds,position,direction,fov:camera.fov,
      projection:camera.projectionMatrix.clone(),inverse:camera.matrixWorldInverse.clone(),
      transform:u.previousFromClip.value.clone(),shutter:u.shutter.value.clone(),
      ev, gain:u.sensorGain.value, salt:u.salt.value, shutterMs});
    return ev;
  }
  release() {
    this.reset();
    this.target.dispose();
    this.quad.material.uniforms.image.value=null;
  }
}
