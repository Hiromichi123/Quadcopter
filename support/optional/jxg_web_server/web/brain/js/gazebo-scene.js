import * as THREE from 'three';
import { Lighting } from './gazebo-lighting.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const vector = v => new THREE.Vector3(v?.x ?? 0, v?.y ?? 0, v?.z ?? 0);
const palette = {
  Grey: 0xbfc8cf, DarkGrey: 0x344252, Black: 0x23282e, White: 0xeef1f4,
  Red: 0xca4533, Green: 0x32965d, Blue: 0x127ab8, Yellow: 0xe9b634,
  Orange: 0xea822d, Wood: 0xae8565, Asphalt: 0x56606a,
};

function transform(object, pose) {
  object.position.copy(vector(pose?.position));
  const q = pose?.orientation;
  if (q) object.quaternion.set(q.x, q.y, q.z, q.w).normalize();
}

function material(visual, collision) {
  if (collision) return new THREE.MeshBasicMaterial({
    color: 0xff6430, wireframe: true, transparent: true, opacity: 0.78, depthTest: false,
  });
  const emission = visual.material?.emissive;
  const emissive = emission ? new THREE.Color(emission.r,emission.g,emission.b) : 0;
  const diffuse = visual.material?.diffuse;
  const script = visual.material?.script?.name?.split('/').pop();
  const vertexColors = !!visual.geometry.mesh && !diffuse && !script;
  const color = vertexColors ? 0xffffff : diffuse ? new THREE.Color(diffuse.r, diffuse.g, diffuse.b) : palette[script] ?? 0x8298ab;
  const opacity = (1 - (visual.transparency ?? 0)) * (diffuse?.a ?? 1);
  return new THREE.MeshStandardMaterial({
    color, emissive, vertexColors, opacity, transparent: opacity < 1, side: THREE.DoubleSide, roughness: 0.82,
  });
}

async function heightmap(h, url) {
  let pixels = h.heights, width = h.width, height = h.height;
  if (!pixels?.length) {
    if (!h.asset) throw Error(h.filename || '缺少高度数据');
    const response = await fetch(url + h.asset);
    if (!response.ok) throw Error(h.filename);
    pixels = new Float32Array(await response.arrayBuffer());
    width = height = Math.sqrt(pixels.length);
    if (width < 2 || !Number.isInteger(width)) throw Error(h.filename);
  }
  const geometry = new THREE.PlaneGeometry(h.size.x, h.size.y, width - 1, height - 1);
  const points = geometry.attributes.position;
  for (let i = 0; i < points.count; i++) points.setZ(i, pixels[i]);
  geometry.translate(...vector(h.origin).toArray());
  geometry.computeVertexNormals();
  return geometry;
}

// The bridge exports unindexed triangles with interleaved XYZ/RGB. Some
// COLLADA meshes contain zero-area faces. A zero normal can yield NaN in
// the HDR target and poison every coarser mip used for glare.
function meshGeometry(vertices, mesh) {
  const edge = new THREE.Vector3(), normal = new THREE.Vector3(), origin = new THREE.Vector3();
  const normals = new Float32Array(vertices.length / 2);
  const scale = mesh.scale && vector(mesh.scale);
  if (scale) {
    for (let i = 0; i < vertices.length; i += 6) {
      origin.fromArray(vertices,i).multiply(scale).toArray(vertices,i);
    }
  }
  let end = 0;
  for (let i = 0; i < vertices.length; i += 18) {
    origin.fromArray(vertices,i);
    normal.fromArray(vertices,i+6).sub(origin);
    edge.fromArray(vertices,i+12).sub(origin);
    const length = normal.cross(edge).length();
    if (!Number.isFinite(length) || length === 0) continue;
    if (end !== i) vertices.copyWithin(end,i,i+18);
    normal.divideScalar(length);
    for (let offset = 0; offset < 9; offset += 3) normal.toArray(normals,end/2+offset);
    end += 18;
  }
  if (!end) throw Error(mesh.filename);
  const shape = new THREE.BufferGeometry();
  const buffer = new THREE.InterleavedBuffer(vertices.subarray(0,end),6);
  shape.setAttribute('position',new THREE.InterleavedBufferAttribute(buffer,3,0));
  shape.setAttribute('color',new THREE.InterleavedBufferAttribute(buffer,3,3));
  shape.setAttribute('normal',new THREE.BufferAttribute(normals.subarray(0,end/2),3));
  if (mesh.centerSubmesh) shape.center();
  return shape;
}

async function geometry(g, url) {
  if (g.box) return new THREE.BoxGeometry(...vector(g.box.size).toArray());
  if (g.cylinder) {
    const { radius, length } = g.cylinder;
    return new THREE.CylinderGeometry(radius, radius, length, 32).rotateX(Math.PI / 2);
  }
  if (g.sphere) return new THREE.SphereGeometry(g.sphere.radius, 32, 20);
  if (g.plane) {
    const plane = new THREE.PlaneGeometry(g.plane.size.x, g.plane.size.y);
    const normal = vector(g.plane.normal).normalize();
    return plane.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 0, 1), normal));
  }
  if (g.heightmap) return heightmap(g.heightmap, url);
  if (g.mesh) {
    if (!g.mesh.asset) throw Error(g.mesh.filename);
    const response = await fetch(url + g.mesh.asset);
    if (!response.ok) throw Error(g.mesh.filename);
    const vertices = new Float32Array(await response.arrayBuffer());
    if (!vertices.length || vertices.length % 18) throw Error(g.mesh.filename);
    return meshGeometry(vertices,g.mesh);
  }
  if (g.polyline?.length) {
    const paths = g.polyline.map(line => new THREE.Shape(line.point.map(p => new THREE.Vector2(p.x, p.y))));
    return new THREE.ExtrudeGeometry(paths, { depth: g.polyline[0].height, bevelEnabled: false });
  }
  throw Error(g.type || '未知几何体');
}

function dispose(group) {
  const geometries = new Set();
  group.traverse(object => {
    if (object.geometry) geometries.add(object.geometry);
    object.material?.map?.dispose();
    object.material?.dispose();
  });
  geometries.forEach(item => item.dispose());
  group.removeFromParent();
}


// Gazebo looks down +X with +Z up. Three cameras look down -Z with +Y up.
function sensorCamera(mount, spec) {
  const w = spec.imageSize?.x || 640, h = spec.imageSize?.y || 360;
  const hfov = spec.horizontalFov || Math.PI / 2;
  const vfov = 2 * Math.atan(Math.tan(hfov / 2) * h / w);
  const camera = new THREE.PerspectiveCamera(THREE.MathUtils.radToDeg(vfov),w/h,
    spec.nearClip || .03, spec.farClip || 500);
  camera.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(
    new THREE.Vector3(0,-1,0), new THREE.Vector3(0,0,1), new THREE.Vector3(-1,0,0)));
  mount.add(camera);
  const scale = Math.min(1,1920/w,1080/h);
  camera.userData = {width:Math.max(1,Math.round(w*scale)),height:Math.max(1,Math.round(h*scale)),hfov};
  return camera;
}

export class GazeboScene {
  constructor(canvas, onPick) {
    this.canvas = canvas;
    this.renderer = new THREE.WebGLRenderer({canvas});  // MSAA is applied to the HDR targets.
    this.camera = new THREE.PerspectiveCamera(45, 1, 0.01, 10000);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(-4, -5, 3);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.maxPolarAngle = Math.PI / 2 - 0.001;
    this.scene = new THREE.Scene();
    this.invalidate = () => { this.viewDirty = this.sensorDirty = true; };
    this.controls.addEventListener('change', () => { this.viewDirty = true; });
    canvas.addEventListener('webglcontextrestored',this.invalidate);
    this.lighting = new Lighting(this.renderer,this.scene,this.invalidate);
    this.sensors = new Map();
    this.output = new THREE.WebGLRenderTarget(1,1,{depthBuffer:false});
    this.mount = new THREE.Object3D();
    this.forward = sensorCamera(this.mount, {horizontalFov:Math.PI/2,imageSize:{x:640,y:360}});
    this.grid = new THREE.GridHelper(100, 100, 0x3c6e83, 0x879bac);
    this.grid.rotation.x = Math.PI / 2;
    this.grid.position.z = 0.003;
    this.scene.add(this.grid);
    this.nodes = new Map();
    this.models = new Map();
    this.generation = 0;
    this.scale = 1;
    this.selection = new THREE.Box3Helper(new THREE.Box3(), 0x007073);
    this.selection.visible = false;
    this.scene.add(this.selection);
    this.resize = () => {
      const w = canvas.clientWidth, h = canvas.clientHeight;
      if (!w || !h) return;
      this.viewDirty = true;
      this.renderer.setPixelRatio(this.scale);
      this.renderer.setSize(w, h, false);
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
    };
    new ResizeObserver(this.resize).observe(canvas);
    let origin;
    canvas.addEventListener('pointerdown', e => { origin = [e.clientX, e.clientY]; });
    canvas.addEventListener('pointerup', event => {
      if (!this.root || event.button !== 0 || !origin ||
          Math.hypot(event.clientX - origin[0], event.clientY - origin[1]) > 5) return;
      const rect = canvas.getBoundingClientRect();
      const ray = new THREE.Raycaster();
      ray.setFromCamera(new THREE.Vector2(
        2 * (event.clientX - rect.left) / rect.width - 1,
        1 - 2 * (event.clientY - rect.top) / rect.height
      ), this.camera);
      const ground = ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0,0,1)), new THREE.Vector3());
      const hit = ray.intersectObject(this.root).find(item => item.object.visible && this.models.get(item.object.userData.model)?.visible && !item.object.userData.plane);
      onPick(hit?.object.userData.model, ground);
    });
  }

  clear() {
    this.generation++;
    if (this.root) dispose(this.root);
    this.root = null;
    this.warehouse = false;
    this.roof = null;
    this.models.clear();
    this.nodes.clear();
    this.sensors.clear();
    this.mount.removeFromParent();
    this.lighting.release();
    this.output.dispose();
    this.pixels = null;
    this.select('');
  }

  async load(data, assetUrl, settings) {
    const generation = ++this.generation;
    const root = new THREE.Group(), nodes = new Map(), models = new Map();
    const sensors = new Map();
    const cache = new Map(), pending = [], errors = new Set();
    let count = 0, collisions = 0;
    function node(parent, item) {
      const group = new THREE.Group();
      group.name = item.name;
      transform(group, item.pose);
      parent.add(group);
      if (item.id != null) nodes.set(item.id, group);
      return group;
    }
    function addShape(parent, visual, model, collision) {
      const g = visual.geometry;
      if (!g || g.type === 'EMPTY' || visual.visible === false) return;
      const key = JSON.stringify(g);
      if (!cache.has(key)) cache.set(key, geometry(g, assetUrl));
      pending.push(cache.get(key).then(async shape => {
        let print;
        const script = visual.material?.script?.name;
        if (!collision && g.plane && script?.startsWith('NUEDC/')) {
          print = await new THREE.TextureLoader().loadAsync('/api/gazebo/nuedc/' +
            encodeURIComponent(script.slice(6)));
          print.colorSpace = THREE.SRGBColorSpace;
          print.anisotropy = 8;
        }
        const mesh = collision && g.plane
          ? new THREE.LineSegments(new THREE.EdgesGeometry(shape), new THREE.LineBasicMaterial({color:0xff6430}))
          : new THREE.Mesh(shape, print
            ? new THREE.MeshStandardMaterial({map:print, roughness:.95, side:THREE.DoubleSide})
            : material(visual, collision));
        transform(mesh, visual.pose);
        const size = g.box?.size;
        const slab = size && Math.min(size.x, size.y) > 20 && size.z < 0.5;
        mesh.userData = {model, collision, plane: !!g.plane || !!g.heightmap || slab};
        mesh.castShadow = !collision && !g.plane && !slab && visual.castShadows !== false;
        mesh.receiveShadow = !collision;
        // Closed primitives can cast from their back faces without losing thin mesh details.
        if (!collision && (g.box || g.cylinder || g.sphere)) mesh.material.shadowSide = THREE.BackSide;
        if (collision) {
          collisions++;
          mesh.renderOrder = 2;
        } else count++;
        parent.add(mesh);
      }).catch(error => errors.add(String(error.message))));
    }
    function addModel(parent, model, top) {
      const group = node(parent, model);
      if (parent === root) models.set(model.name, group);
      for (const link of model.link || []) {
        const frame = node(group, link);
        for (const sensor of link.sensor || []) {
          if (!sensor.camera) continue;
          const mount = new THREE.Object3D();
          transform(mount, sensor.pose);
          frame.add(mount);
          const name = [link.name, sensor.name].join('::');
          sensors.set(name, sensorCamera(mount,sensor.camera));
        }
        for (const visual of link.visual || []) addShape(frame, visual, top, false);
        for (const collision of link.collision || []) addShape(frame, collision, top, true);
      }
      for (const child of model.model || []) addModel(group, child, top);
    }
    for (const model of data.model || []) addModel(root, model, model.name);
    await Promise.all(pending);
    if (generation !== this.generation) {
      dispose(root);
      return null;
    }
    if (this.root) dispose(this.root);
    this.root = root;
    this.nodes = nodes;
    this.sensors = sensors;
    this.models = models;
    this.scene.add(root);
    const cutaway = this.warehouse && this.roof && !this.roof.visible;
    this.roof = models.get('barrel_roof');
    this.warehouse = models.has('warehouse_overview') && models.has('barrel_roof');
    if (cutaway && this.roof) this.roof.visible = false;
    this.lighting.frame(root,data,this.warehouse);
    this.layers(settings);
    return { count, collisions, errors: [...errors] };
  }

  layers({visuals, collisions, grid}) {
    this.viewDirty = true;
    if (this.settings?.visuals !== visuals) this.renderer.shadowMap.needsUpdate = true;
    this.settings = {visuals, collisions, grid};
    this.grid.visible = grid;
    this.root?.traverse(object => {
      if (object.isMesh || object.isLineSegments) object.visible = object.userData.collision ? collisions : visuals;
    });
  }

  update(poses) {
    for (const pose of poses) {
      const object = this.nodes.get(pose[0]);
      if (!object) continue;
      const p = object.position, q = object.quaternion;
      if (p.x === pose[1] && p.y === pose[2] && p.z === pose[3] &&
          q.x === pose[4] && q.y === pose[5] && q.z === pose[6] && q.w === pose[7]) continue;
      this.invalidate();
      this.renderer.shadowMap.needsUpdate = true;
      object.position.fromArray(pose, 1);
      object.quaternion.fromArray(pose, 4).normalize();
    }
  }

  select(name) {
    this.invalidate();
    this.selected = this.models.get(name);
    this.mount.removeFromParent();
    this.selected?.add(this.mount);
    this.last = this.selected?.position.clone();
    this.selection.visible = false;
  }

  showRoof(visible) {
    if (this.warehouse && this.roof.visible !== visible) {
      this.roof.visible = visible;
      this.renderer.shadowMap.needsUpdate = true;
    }
  }

  inside() {
    if (!this.warehouse) return;
    this.viewDirty = true;
    this.showRoof(true);
    this.camera.fov = 70;
    this.camera.updateProjectionMatrix();
    this.controls.maxPolarAngle = Math.PI - .01;
    this.camera.position.set(-14.3,0,4.2);
    this.controls.target.set(-5,0,5.1);
    this.controls.update();
  }

  fit(focus = false, top = false) {
    if (!this.root) return;
    this.viewDirty = true;
    this.showRoof(!top);
    this.camera.fov = 45;
    this.camera.updateProjectionMatrix();
    this.controls.maxPolarAngle = Math.PI / 2 - .001;
    const target = focus && this.selected ? this.selected : this.root;
    const box = new THREE.Box3(), terrain = new THREE.Box3();
    target.updateWorldMatrix(true, true);
    target.traverse(obj => {
      if (obj.isMesh && obj.visible) {
        if (obj.userData.plane) terrain.expandByObject(obj);
        else box.expandByObject(obj);
      }
    });
    if (!terrain.isEmpty() && (terrain.max.z - terrain.min.z > 0.5 || (focus && box.isEmpty()))) {
      box.union(terrain);
    }
    const center = box.isEmpty() ? target.position.clone() : box.getCenter(new THREE.Vector3());
    const radius = box.isEmpty() ? 4 : Math.max(0.35, box.getSize(new THREE.Vector3()).length() / 2);
    const angle = Math.atan(Math.tan(this.camera.fov * Math.PI / 360) * Math.min(1, this.camera.aspect));
    const direction = top ? new THREE.Vector3(0,-0.001,1) : new THREE.Vector3(...(this.warehouse ? [1.48,1.35,.92] : [-1,-1.35,.95]));
    this.controls.target.copy(center);
    this.camera.position.copy(direction.normalize().multiplyScalar(1.08 * radius / Math.sin(angle))).add(center);
    this.controls.update();
  }

  setMount({x,y,z,pitch,yaw,fov}) {
    this.sensorDirty = true;
    this.mount.position.set(x,y,z);
    this.mount.rotation.set(0,THREE.MathUtils.degToRad(pitch),THREE.MathUtils.degToRad(yaw),'ZYX');
    const hfov = THREE.MathUtils.degToRad(fov);
    this.forward.userData.hfov = hfov;
    this.forward.fov = THREE.MathUtils.radToDeg(2*Math.atan(Math.tan(hfov/2)/this.forward.aspect));
    this.forward.updateProjectionMatrix();
  }

  capture(key, canvas) {
    const camera = key === '@front' && this.selected ? this.forward : this.sensors.get(key);
    if (!camera || !this.root) throw Error('请先选择可用的 Three.js 相机');
    const {width:w,height:h,hfov} = camera.userData;
    const selected = this.selection.visible, settings = this.settings;
    const roofVisible = this.roof?.visible;
    const overlay = !settings.visuals || settings.collisions;
    try {
      this.showRoof(true);
      this.selection.visible = this.grid.visible = false;
      if (overlay) this.layers({visuals:true,collisions:false,grid:false});
      this.output.setSize(w,h);
      this.lighting.render(camera,this.output);
      if (canvas.width !== w || canvas.height !== h) {
        canvas.width = w;
        canvas.height = h;
      }
      const ctx = canvas.getContext('2d');
      if (this.pixels?.width !== w || this.pixels?.height !== h) this.pixels = ctx.createImageData(w,h);
      this.renderer.readRenderTargetPixels(this.output,0,0,w,h,new Uint8Array(this.pixels.data.buffer));
      ctx.putImageData(this.pixels,0,0);
      return {width:w,height:h,horizontalFov:hfov,near:camera.near,far:camera.far,
        worldFromThreeCamera:camera.matrixWorld.toArray()};
    } finally {
      this.showRoof(roofVisible);
      if (overlay) this.layers(settings);
      this.grid.visible = settings.grid;
      this.selection.visible = selected;
    }
  }

  draw(follow) {
    if (this.warehouse && !this.viewDirty) return false;
    this.viewDirty = false;
    if (this.selected) {
      if (follow) {
        const delta = this.selected.position.clone().sub(this.last);
        this.camera.position.add(delta);
        this.controls.target.add(delta);
      }
      this.last.copy(this.selected.position);
      this.selected.updateWorldMatrix(true, true);
      this.selection.box.setFromObject(this.selected);
      this.selection.visible = !this.selection.box.isEmpty();
    }
    this.controls.update();
    this.lighting.track(this.selected?.position);
    this.lighting.render(this.camera);
    return true;
  }
}
