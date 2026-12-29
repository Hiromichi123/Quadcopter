import * as THREE from 'three';
import {responseDefaults,atmosphere} from './gazebo-photometry.js?v=atmo2';
import {SensorResponse,sensorFragment} from './gazebo-sensor.js?v=atmo2';
import {fitHall} from './gazebo-hall.js?v=atmo2';

// Sun direction is expressed in Gazebo's Z-up frame (+X towards +Y).
const radians = THREE.MathUtils.degToRad;
const v3 = () => new THREE.Vector3();
function sunlight(k) {
  // Approximate black-body chromaticity, converted from sRGB into scene-linear RGB.
  const t = k / 100;
  const r = t <= 66 ? 255 : 329.6987 * (t - 60) ** -0.1332;
  const g = t <= 66 ? 99.4708 * Math.log(t) - 161.1196 : 288.1222 * (t - 60) ** -0.0755;
  const b = t >= 66 ? 255 : t <= 19 ? 0 : 138.5177 * Math.log(t - 10) - 305.0448;
  return new THREE.Color(...[r,g,b].map(x => THREE.MathUtils.clamp(x / 255, 0, 1))).convertSRGBToLinear();
}

const skyFragment = `
  varying vec3 ray;
  uniform vec3 sunDir, sunRGB, horizon, zenith;
  uniform float coverage, haze, drift;
  float hash(vec2 p) {
    vec3 p3 = fract(p.xyx * .1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
  }
  float noise(vec2 p) {
    vec2 f = fract(p), i = floor(p);
    f = f*f*(3.0-2.0*f);
    return mix(mix(hash(i),hash(i+vec2(1.,0.)),f.x),
               mix(hash(i+vec2(0.,1.)),hash(i+1.),f.x),f.y);
  }
  void main() {
    vec3 d = normalize(ray);
    float alt = max(0., d.z), mu = max(0., dot(d, sunDir));
    float skyMix = 1. - exp(-alt * 4.0 / (1. + haze * 1.5));
    vec3 sky = mix(horizon, zenith, skyMix);
    float clouds = 0.;
    if (coverage > 0. && alt > .001) {
      vec2 p = d.xy * vec2(1.8,2.5) / (alt + .06) + vec2(drift,.24*drift);
      float f = 0., w = .52;
      for (int i=0; i<5; ++i) {
        f += noise(p) * w;
        p = mat2(1.7,1.1,-1.1,1.7) * p + 9.3;
        w *= .5;
      }
      clouds = smoothstep(.75 - .69*coverage, 1. - .69*coverage, f) * smoothstep(0.,.14,alt);
      sky = mix(sky, horizon * (1.45 - .83*f) + sunRGB * (0.07 + .18*pow(mu,8.)), clouds);
    }
    float disc = 1. - smoothstep(.0036,.0058,length(d-sunDir));
    float scatter = .12*pow(mu,6.) + .42*pow(mu,80.) + 1.7*pow(mu,1500.);
    sky += sunRGB * (scatter + 40.*disc) * (1.-.94*clouds) * smoothstep(-.02,.01,d.z);
    gl_FragColor = vec4(sky,1.);
  }`;

// Linear HDR scene, then optical veiling glare from the scene's mip pyramid.
// Occluders block the solar disc before this pass. The same pass serves both cameras.
const lensFragment = `
  #include <tonemapping_pars_fragment>
  uniform sampler2D source;
  uniform float glare, vignette, occlusion, fogDensity;
  uniform sampler2D depths;
  uniform vec2 pixel;
  uniform mat4 unproject;

  vec3 viewAt(vec2 uv) {
    float depth = textureLod(depths,uv,0.).r;
    vec4 v = unproject * vec4(uv*2.-1.,depth*2.-1.,1.);
    return v.xyz/v.w;
  }
  // Reconstruct a view-space normal from the less discontinuous neighbour on each axis.
  // Fixed spiral samples make the same pose repeatable, even with the simulation paused.
  float ambientVisibility(vec2 uv) {
    vec3 p = viewAt(uv);
    if (p.z < -60. || p.z > -.015) return 1.;
    vec3 a = viewAt(uv+vec2(pixel.x,0.))-p, b = p-viewAt(uv-vec2(pixel.x,0.));
    vec3 c = viewAt(uv+vec2(0.,pixel.y))-p, d = p-viewAt(uv-vec2(0.,pixel.y));
    vec3 n = cross(abs(a.z)<abs(b.z)?a:b,abs(c.z)<abs(d.z)?c:d);
    float n2 = dot(n,n);
    if (!(n2 > 0.)) return 1.;
    n *= inversesqrt(n2);
    vec2 axis = vec2(1.,0.);
    float scale = clamp(.18/(-p.z * pixel.y * unproject[1][1]),4.,42.);
    float weight = 0.;
    for(int i=0;i<16;i++) {
      axis = mat2(-.7374,.6755,-.6755,-.7374)*axis;
      vec2 delta = round(axis*(1.+scale*(float(i)+.5)/16.))*pixel;
      vec3 dir = viewAt(clamp(uv+delta,pixel,1.-pixel))-p;
      float dist = max(.001,length(dir));
      weight += max(0.,dot(n,dir)/dist-.055) * (1.-smoothstep(.07,.44,dist));
    }
    float fog = p.z*fogDensity;
    return 1.-min(.76,weight*occlusion*.14)*exp(-fog*fog);
  }
  // A bad half-float in one level must never darken a whole bloom tile.
  vec3 radiance(vec2 uv, float level, vec3 fallback) {
    vec3 value = textureLod(source,uv,level).rgb;
    // Check the IEEE exponent directly: D3D fast math can optimize away isnan().
    const uvec3 exponent = uvec3(0x7f800000u);
    return any(equal(floatBitsToUint(value) & exponent, exponent)) ? fallback : value;
  }
  ${sensorFragment}
  uniform bool invertY;
  varying vec2 st;
  void main() {
    vec2 uv = vec2(st.x, invertY ? 1.-st.y : st.y);
    vec3 base = radiance(uv,0.,vec3(0.));
    vec3 rgb = expose(uv,base);
    if (occlusion > 0.) rgb *= ambientVisibility(uv);
    if (glare > 0.) {
      vec3 fine = radiance(uv,3.,base);
      vec3 medium = radiance(uv,5.,fine);
      vec3 wide = radiance(uv,7.,medium);
      vec3 halo = fine * .40 + medium * .36 + wide * .24;
      rgb = mix(rgb, halo, .15 * glare) + max(halo - .75, vec3(0.)) * glare;
    }
    vec2 edge = uv * 2. - 1.;
    rgb *= exp(-vignette * dot(edge,edge));
    gl_FragColor = sRGBTransferOETF(vec4(ACESFilmicToneMapping(sensorNoise(rgb)),1.));
  }`;

export class Lighting {
  constructor(renderer, scene, invalidate) {
    this.invalidate = invalidate;
    this.renderer = renderer;
    this.scene = scene;
    this.hdr = renderer.extensions.has('EXT_color_buffer_float');
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;
    this.sun = new THREE.DirectionalLight();
    this.sun.castShadow = true;
    this.skyLight = new THREE.HemisphereLight();
    this.skyLight.position.set(0,0,1);
    this.lamp = new THREE.PointLight(0xffe5c5, 0, 45, 2);
    this.lamp.shadow.mapSize.set(512,512);
    this.lamp.shadow.camera.near = .05;
    this.lamp.shadow.camera.far = 45;
    this.lamp.shadow.normalBias = .008;
    this.lamp.shadow.bias = -.0003;
    this.pendants = [];
    this.bulbs = [];
    this.center = v3();
    this.span = 10;
    const u = this.skyUniforms = {
      sunDir:{value:v3()}, sunRGB:{value:new THREE.Color()},
      horizon:{value:new THREE.Color()}, zenith:{value:new THREE.Color()},
      coverage:{value:0}, haze:{value:0}, drift:{value:0},
    };
    const sky = new THREE.Mesh(new THREE.BoxGeometry(2,2,2), new THREE.ShaderMaterial({
      side:THREE.BackSide, depthWrite:false, uniforms:u, fragmentShader:skyFragment,
      vertexShader:`
        varying vec3 ray;
        void main() {
          ray = position;
          vec4 p = projectionMatrix * vec4(mat3(viewMatrix)*position,1.);
          gl_Position = p.xyww;
        }`,
    }));
    sky.frustumCulled = false;
    sky.renderOrder = -10;
    sky.raycast = () => {};
    scene.fog = new THREE.FogExp2(0xffffff, 0);
    scene.add(this.sun, this.sun.target, this.skyLight, this.lamp, sky);
    this.post = new THREE.Scene();
    this.screen = new THREE.OrthographicCamera(-1,1,1,-1,0,1);
    this.seconds=0;
    this.sensor=new SensorResponse();
    this.lens = {
      ...this.sensor.uniforms,
      source:{value:null}, toneMappingExposure:{value:1},
      occlusion:{value:0}, depths:{value:null}, pixel:{value:new THREE.Vector2()},
      unproject:{value:null}, fogDensity:{value:0},
      glare:{value:0}, vignette:{value:0}, invertY:{value:false},
    };
    this.post.add(new THREE.Mesh(new THREE.PlaneGeometry(2,2),new THREE.ShaderMaterial({
      uniforms:this.lens, depthTest:false, depthWrite:false,
      vertexShader:'varying vec2 st; void main(){ st=uv; gl_Position=vec4(position.xy,0.,1.); }',
      fragmentShader:lensFragment,
    })));
    this.buffers = new Map();
  }

  // Fit a stable shadow frustum to the actual obstacles, not to the orbit view.
  frame(root, data, warehouse) {
    this.pendants = [];
    this.bulbs = [];
    this.warehouse = warehouse;
    this.hall?.dispose();
    this.hall = root.children.some(o=>o.name==='hall_shell') ? fitHall(root,this.scene,this.hdr) : null;
    // Warehouse geometry is mostly static. Reuse shadow maps across both cameras.
    this.renderer.shadowMap.autoUpdate = !warehouse;
    if (warehouse) {
      // Attach the lights to this snapshot so changing worlds removes them too.
      for (const entry of data.light || []) {
        if (entry.type !== 'SPOT' || !entry.name.startsWith('pendant_')) continue;
        const {r,g,b} = entry.diffuse;
        const {x,y,z} = entry.pose.position;
        const d = entry.direction;
        const spot = new THREE.SpotLight(new THREE.Color(r,g,b),0,entry.range,
          entry.spotOuterAngle,1-entry.spotInnerAngle/entry.spotOuterAngle);
        spot.position.set(x,y,z);
        spot.target.position.set(x+d.x,y+d.y,z+d.z);
        root.add(spot,spot.target);
        this.pendants.push(spot);
      }
      root.traverse(obj => {
        if (obj.userData.model === 'pendants' && obj.material?.emissive?.r > 0) this.bulbs.push(obj.material);
      });
    }
    const bounds = new THREE.Box3();
    root.updateWorldMatrix(true,true);
    root.traverse(obj => {
      if (obj.isMesh && !obj.userData.plane && !obj.userData.collision) bounds.expandByObject(obj);
    });
    this.home = bounds.getCenter(v3());
    this.center.copy(this.home);
    this.span = THREE.MathUtils.clamp(bounds.getSize(v3()).length() * .8, 6, 100);
    if (this.hall) {
      // Concentrate the shadow texels on the competition volume.
      this.span=5.4;
      const floor=root.children.find(o=>o.name==='floor');
      if (floor) this.home.copy(floor.position);
      this.home.z=1.3;
      this.center.copy(this.home);
    }
    this.apply(this.config);
  }

  // Keep shadows on a vehicle travelling outside the original scene. Recenter
  // in discrete steps to avoid making stationary shadows shimmer with pose noise.
  track(position) {
    const target = position && position.distanceTo(this.home) > this.span * .7 ? position : this.home;
    if (target.distanceTo(this.center) < this.span * .5) return;
    this.renderer.shadowMap.needsUpdate = true;
    this.center.copy(target);
    this.sun.target.position.copy(target);
    this.sun.position.copy(target).addScaledVector(this.skyUniforms.sunDir.value,this.span*3);
  }

  setTime(seconds) {
    if (!Number.isFinite(seconds) || seconds===this.seconds) return;
    if (seconds<this.seconds) this.sensor.reset();
    this.seconds=seconds;
    if (this.config?.weather) this.illuminate();
  }

  apply(config) {
    this.sensor.reset();
    this.config={...responseDefaults,...config};
    this.illuminate();
  }

  illuminate() {
    const c=this.config;
    this.invalidate();
    this.renderer.shadowMap.needsUpdate = true;
    const climate=atmosphere(c,this.seconds);
    const {cover,sky,temperature,drift}=climate;
    this.hall?.apply(c,sky,sunlight(c.ledTemp));
    const u = this.skyUniforms, sun = this.sun, shadow = sun.shadow;
    const elevation = radians(c.elevation), az = radians(c.azimuth);
    const dir = u.sunDir.value.set(Math.cos(az)*Math.cos(elevation), Math.sin(az)*Math.cos(elevation), Math.sin(elevation));
    const haze=c.haze/100;
    const white = new THREE.Color(1,1,1);
    const tint = sunlight(temperature);
    const ambient = new THREE.Color(0x99bfff).lerp(white, cover * .85).lerp(tint,.12);
    sun.color.copy(tint);
    sun.intensity = c.sun * (1 - .96 * cover ** 2);
    u.sunRGB.value.copy(tint).multiplyScalar(sun.intensity);
    u.horizon.value.copy(ambient).lerp(white,.56).multiplyScalar(sky * .55);
    u.horizon.value.add(tint.clone().multiplyScalar(sun.intensity * .18 * (1 - dir.z)));
    u.zenith.value.set(0x347ed5).lerp(new THREE.Color(0xaab6c4),cover).multiplyScalar(sky * .65);
    u.coverage.value = cover;
    u.drift.value=drift;
    u.haze.value = haze;
    this.scene.fog.color.copy(u.horizon.value);
    this.scene.fog.density = haze * haze * .23;
    this.skyLight.color.copy(ambient);
    this.skyLight.groundColor.set(0xb1977d).lerp(ambient,.28).multiplyScalar(c.bounce);
    // The roof screens most of the diffuse skylight. Keep the windows and
    // outdoor sky bright, while allowing the sun's shadow map to shape the shafts.
    // A small diffuse return from the lit floor keeps ceiling details in low light.
    this.skyLight.intensity = this.warehouse ? sky*.24+c.pendants*.0008 :
      this.hall ? sky*.47+c.pendants*.0016 : sky;
    for (const spot of this.pendants) spot.intensity = c.pendants * .53;
    for (const bulb of this.bulbs) bulb.emissiveIntensity = c.pendants * .08;
    this.lamp.position.set(c.lampX,c.lampY,c.lampZ);
    this.lamp.color.copy(tint);
    this.lamp.intensity = c.lamp;
    this.lamp.castShadow = c.resolution > 0 && c.lamp > 0;
    this.lamp.shadow.radius = c.softness;
    this.lens.occlusion.value = c.occlusion;
    this.lens.fogDensity.value = this.scene.fog.density;
    const span = this.span;
    sun.target.position.copy(this.center);
    sun.position.copy(this.center).addScaledVector(dir,span*3);
    Object.assign(shadow.camera, {left:-span,right:span,top:span,bottom:-span,near:.05,far:span*6});
    shadow.camera.updateProjectionMatrix();
    shadow.bias = -.00012;
    shadow.normalBias = span * (this.hall ? .00055 : .0012);
    shadow.radius = c.softness;
    sun.castShadow = c.resolution > 0 && c.sun > 0;
    if (c.resolution && shadow.mapSize.x !== c.resolution) {
      shadow.map?.dispose();
      shadow.map = null;
      shadow.mapSize.setScalar(c.resolution);
    }
    this.lens.glare.value = c.glare;
    this.lens.vignette.value = c.vignette;
    this.lens.toneMappingExposure.value = 2 ** c.ev;
  }

  render(camera, output = null) {
    const r = this.renderer;
    const w = output?.width ?? r.domElement.width, h = output?.height ?? r.domElement.height;
    const key = output ? 'camera' : 'display';
    const samples = !output && r.getPixelRatio() < 1 ? 0 : Math.min(4,r.capabilities.maxSamples);
    let buffer = this.buffers.get(key);
    if (buffer && buffer.samples !== samples) {
      buffer.dispose();
      buffer = null;
    }
    if (!buffer) {
      buffer = new THREE.WebGLRenderTarget(w,h,{
        type:this.hdr ? THREE.HalfFloatType : THREE.UnsignedByteType,
        minFilter:THREE.LinearMipmapLinearFilter, generateMipmaps:true,
        depthTexture:new THREE.DepthTexture(w,h),
        samples,
      });
      this.buffers.set(key,buffer);
    }
    buffer.setSize(w,h);
    r.setRenderTarget(buffer);
    r.render(this.scene,camera);
    const auto=this.sensor.prepare(r,this.screen,buffer.texture,output ? camera : null,this.seconds,this.config);
    this.lens.toneMappingExposure.value=2**(this.config.ev+auto);
    this.lens.source.value = buffer.texture;
    this.lens.depths.value = buffer.depthTexture;
    this.lens.unproject.value = camera.projectionMatrixInverse;
    this.lens.pixel.value.set(1/w,1/h);
    this.lens.invertY.value = !!output;
    r.setRenderTarget(output);
    r.render(this.post,this.screen);
    r.setRenderTarget(null);
    if (output) return {
      sim:this.seconds, autoEV:+auto.toFixed(2),
      shutterMs:+this.sensor.history.get(camera).shutterMs.toFixed(2),
      cloudPct:Math.round(this.skyUniforms.coverage.value*100),
    };
  }

  release() {
    this.sensor.release();
    this.seconds=0;
    this.hall?.dispose();
    this.hall=null;
    this.buffers.forEach(b => b.dispose());
    this.buffers.clear();
    this.bulbs = [];
    this.pendants = [];
    this.sun.shadow.map?.dispose();
    this.sun.shadow.map = null;
    this.lamp.shadow.map?.dispose();
    this.lamp.shadow.map = null;
  }
}
