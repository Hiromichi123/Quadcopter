/**
 * 地图管理页签：列出板子上的 pcd、加载到 3D 视图、删除。
 *
 * 数据从哪来：浏览器读不到板子的文件系统，列表/删除/读取都走 webserver.py 的
 * `/api/maps` 接口。接口和页面同源（都是 8080），所以不用处理 CORS。
 *
 * 为什么自带一个 3D 视图，而不是复用雷达页签那个：
 *   雷达页签那套是「实时流 + 体素累加」的状态机，且订阅跟录制开关绑定；
 *   把静态地图塞进去要跟它抢显示对象和开关状态。分开之后两边互不干扰，
 *   还能一边开着旧图对照、一边继续建新图。
 *
 * pcd 解析：只认 `DATA binary`（我们自己写的就是 binary，ascii 会明确报错
 * 而不是显示一坨错位的点）。字段按头里的 FIELDS/SIZE/TYPE/COUNT 泛化解析，
 * 不假设布局 —— 万一以后换成别的字段顺序也不用改这里。
 *
 * 单导入方模块（仅 main.js?v=1113 引用），可独立 ?v= 版本号。
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { loadPCDProgressive } from './pcd-loader.js?v=2026103102';
export { parsePCDBinary } from './pcd-loader.js?v=2026103102';

let viewVisible = false;
let els = {};

// ── Three.js ─────────────────────────────────────────────
let renderer = null;
let scene = null;
let camera3d = null;
let controls = null;
let dataGroup = null;
let chunks = [];
let loading = null;
let styleGeneration = 0;
let mat = null;
let rafId = 0;

const POINT_SIZE_KEY = 'web_sim_map_point_size';
const POINT_SIZE_DEFAULT = 0.05;
let pointSize = POINT_SIZE_DEFAULT;
let onlyColored = true;
let colorMode = 'rgb';        // 'height' | 'intensity'

/** 当前加载的地图 {name, count, positions, intensity} */
let loaded = null;
/** 列表数据（来自 /api/maps） */
let maps = [];
/** 正在上传到平台的地图名（同一时刻只允许一个） */
let pushing = null;

// ── 平台上传（地图直传平台地图库）─────────────────────────
// 页面 POST 同源接口 /api/maps/push, 由板子服务端(webserver.py)把
// ~/lidar_maps 下的 PCD 转发到平台 /api/robot/maps/upload。
// 这样避开浏览器跨域预检(平台不返回 CORS 头)和大文件进浏览器内存。
const PLATFORM_KEY = 'jxg_platform_map_upload';
const PLATFORM_DEFAULT = {
  url: 'http://127.0.0.1:8080',
  token: '',
  device: '四足机器人 JXG',
};
let platformCfg = loadPlatformCfg();

// 平台接入后由板子服务端保存令牌/地址（GET /api/devcfg），优先于手填配置
// 本板 API 需要登录令牌(localStorage 的 jxg_admin_token)或 cookie
async function loadPlatformAuth() {
  try {
    let admin = '';
    try { admin = (localStorage.getItem('jxg_admin_token') || '').trim(); } catch { /* 无痕模式 */ }
    const url = '/api/devcfg' + (admin ? `?token=${encodeURIComponent(admin)}` : '');
    const res = await fetch(url, { cache: 'no-store' });
    if (!res.ok) return;
    const d = await res.json();
    if (d && d.token) platformCfg.token = d.token;
    if (d && d.platform_url) platformCfg.url = d.platform_url;
  } catch { /* 旧固件无此接口时继续用 localStorage */ }
}
loadPlatformAuth();

function loadPlatformCfg() {
  try {
    const saved = JSON.parse(localStorage.getItem(PLATFORM_KEY) || '{}');
    const cfg = { ...PLATFORM_DEFAULT, ...saved };
    // 平台上传接口已从 8090 迁到 8080(8090 不再监听), 旧设置自动迁移
    if (/:8090$/.test(cfg.url || '')) cfg.url = cfg.url.replace(/:8090$/, ':8080');
    return cfg;
  } catch {
    return { ...PLATFORM_DEFAULT };
  }
}

function savePlatformCfg(cfg) {
  platformCfg = { ...PLATFORM_DEFAULT, ...cfg };
  try { localStorage.setItem(PLATFORM_KEY, JSON.stringify(platformCfg)); } catch { /* 忽略 */ }
}

async function pushMap(name) {
  await loadPlatformAuth();
  if (pushing) {
    setStateText(`正在上传 ${pushing}，请等待完成`);
    return;
  }
  pushing = name;
  renderList();
  setStateText(`上传 ${name} 至平台…`);
  try {
    // 经板上服务端转发: 浏览器直连平台是跨域请求, 平台预检不返回 CORS 头会被拦。
    const q = new URLSearchParams({
      name,
      device: platformCfg.device || '',
      url: platformCfg.url || '',
      token: platformCfg.token || '',
    });
    const res = await fetch(`/api/maps/push?${q.toString()}`, { method: 'POST', cache: 'no-store' });
    let body = {};
    try { body = await res.json(); } catch { /* 平台/代理异常时可能非 JSON */ }
    if (!res.ok || body.ok === false) throw new Error(body.error || `平台 HTTP ${res.status}`);
    setStateText(`已上传 ${name} 至平台 · ${fmtBytes(body.size || 0)}`, true);
    // 顶部 toast 轻提示(走 main.js 的跨模块 app-toast 通道,避免循环 import)
    window.dispatchEvent(new CustomEvent('app-toast', {
      detail: { message: `上传成功：${name}`, type: 'info' },
    }));
  } catch (err) {
    setStateText(`上传失败：${err.message}`);
  } finally {
    pushing = null;
    renderList();
  }
}


function fmtBytes(n) {
  const v = Number(n) || 0;
  if (v >= 1 << 20) return `${(v / (1 << 20)).toFixed(1)} MB`;
  if (v >= 1 << 10) return `${(v / 1024).toFixed(0)} KB`;
  return `${v} B`;
}
function fmtPoints(n) {
  const v = Number(n) || 0;
  return v >= 10000 ? `${(v / 10000).toFixed(1)} 万点` : `${v} 点`;
}
function fmtTime(sec) {
  if (!Number.isFinite(sec)) return '-';
  const d = new Date(sec * 1000);
  const p = (x) => String(x).padStart(2, '0');
  return `${d.getMonth() + 1}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
}

// ── 着色 ─────────────────────────────────────────────────
const _c = new THREE.Color();
function heightColor(z, out, i) {
  const t = THREE.MathUtils.clamp((z + 2) / 5, 0, 1);
  _c.setHSL((1 - t) * 0.66, 0.85, 0.55);
  out[i] = _c.r; out[i + 1] = _c.g; out[i + 2] = _c.b;
}
function intensityColor(v, out, i) {
  const g = THREE.MathUtils.clamp(v / 255, 0.04, 1);
  out[i] = g * 0.85; out[i + 1] = g * 0.95; out[i + 2] = g;
}
/** packed float32(0x00RRGGBB) → RGB 分量(0~1) */
// JPEG / PCL RGB bytes are sRGB; Three vertex colors must be Linear-sRGB.
const RGB_SRGB_TO_LINEAR = Float32Array.from({ length: 256 }, (_, i) => {
  const c = i / 255;
  return c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4;
});

function unpackRgb(packed, out, i) {
  const u = new Uint32Array(new Float32Array([packed]).buffer)[0];
  out[i] = RGB_SRGB_TO_LINEAR[(u >> 16) & 0xFF];
  out[i + 1] = RGB_SRGB_TO_LINEAR[(u >> 8) & 0xFF];
  out[i + 2] = RGB_SRGB_TO_LINEAR[u & 0xFF];
}
/** '真彩' 模式下无 RGB 的点显示中性灰色 —— 相机没扫到的地方不能是一片黑 */
function colorPoint(mode, z, inten, packed, out, i) {
  if (mode === 'rgb') {
    if (Number.isFinite(packed)) { unpackRgb(packed, out, i); return; }
    // No RGB means uncolored geometry, not a synthetic height color.
    out[i] = out[i + 1] = out[i + 2] = 0.12;
    return;
  }
  if (mode === 'intensity') intensityColor(inten, out, i);
  else heightColor(z, out, i);
}
function styleChunk(chunk) {
  const { cloud, geometry } = chunk;
  const colors = new Float32Array(cloud.count * 3);
  const ids = [];
  for (let i = 0; i < cloud.count; i++) {
    colorPoint(colorMode, cloud.positions[i * 3 + 2], cloud.intensity[i], cloud.rgb[i], colors, i * 3);
    if (Number.isFinite(cloud.rgb[i])) ids.push(i);
  }
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  const filtered = onlyColored && colorMode === 'rgb';
  geometry.setIndex(filtered ? new THREE.BufferAttribute(new Uint32Array(ids), 1) : null);
  geometry.setDrawRange(0, filtered ? ids.length : cloud.count);
}

function updateStyleControls(busy = false) {
  if (els.btnColor) els.btnColor.disabled = busy || !!loading;
  if (els.btnOnlyRgb) {
    els.btnOnlyRgb.disabled = busy || !!loading || colorMode !== 'rgb';
    els.btnOnlyRgb.classList.toggle('is-active', onlyColored);
    els.btnOnlyRgb.setAttribute('aria-pressed', String(onlyColored));
  }
}

async function recolor() {
  const generation = ++styleGeneration;
  updateStyleControls(true);
  try {
    for (const chunk of chunks) {
      if (generation !== styleGeneration) return;
      styleChunk(chunk);
      await new Promise(resolve => setTimeout(resolve, 0));
    }
    if (generation === styleGeneration) updatePlaceholder();
  } finally {
    if (generation === styleGeneration) updateStyleControls();
  }
}

function applyRgbVisibility() { return recolor(); }

function updatePlaceholder() {
  if (!els.placeholder || !loaded) return;
  const visible = onlyColored && colorMode === 'rgb' ? loaded.colored : loaded.count;
  els.placeholder.style.display = visible ? 'none' : '';
  els.placeholder.textContent = loading ? '正在分批加载点云…' : '这张地图没有相机颜色，请重新采集';
}

function disposeCloud() {
  ++styleGeneration;
  for (const chunk of chunks) {
    dataGroup.remove(chunk.object);
    chunk.geometry.dispose();
  }
  chunks = [];
  loaded = null;
}

function addCloudBatch(cloud) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(cloud.positions, 3));
  geometry.computeBoundingSphere();
  const object = new THREE.Points(geometry, mat);
  const chunk = { cloud, geometry, object };
  styleChunk(chunk);
  chunks.push(chunk);
  dataGroup.add(object);
  loaded.count += cloud.count;
  loaded.colored += cloud.colored;
  // Bounded deterministic reservoir: framing only, never reduces displayed points.
  for (let i = 0; i < cloud.count; i++) {
    const x = cloud.positions[i * 3], y = cloud.positions[i * 3 + 1], z = cloud.positions[i * 3 + 2];
    loaded.bounds.minX = Math.min(loaded.bounds.minX, x); loaded.bounds.maxX = Math.max(loaded.bounds.maxX, x);
    loaded.bounds.minY = Math.min(loaded.bounds.minY, y); loaded.bounds.maxY = Math.max(loaded.bounds.maxY, y);
    loaded.bounds.minZ = Math.min(loaded.bounds.minZ, z); loaded.bounds.maxZ = Math.max(loaded.bounds.maxZ, z);
    if (!Number.isFinite(cloud.rgb[i])) continue;
    const seen = ++loaded.sampleSeen;
    loaded.seed = (Math.imul(loaded.seed, 1664525) + 1013904223) >>> 0;
    const slot = seen <= 4096 ? seen - 1 : Math.floor(loaded.seed / 4294967296 * seen);
    if (slot < 4096) loaded.samples[slot] = [x, y, z];
  }
  updatePlaceholder();
}

// ── 场景 ─────────────────────────────────────────────────
function initThree() {
  const canvas = els.canvas;
  renderer = new THREE.WebGLRenderer({ canvas, antialias: false, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setClearColor(0x000000, 0);

  scene = new THREE.Scene();
  camera3d = new THREE.PerspectiveCamera(60, 1, 0.05, 500);
  camera3d.position.set(8, -8, 6);
  camera3d.up.set(0, 0, 1); // z-up(世界系=ROS 坐标,同 scene.js 的机器人视图)

  controls = new OrbitControls(camera3d, canvas);
  controls.enableDamping = true;
  controls.dampingFactor = 0.12;
  controls.maxDistance = 200;

  // 世界系是 z-up(Point-LIO camera_init):数据组不旋转,世界坐标=ROS 坐标
  // (红=x 绿=y 蓝=z),取景数学因此可以直接用点云坐标。
  dataGroup = new THREE.Group();
  scene.add(dataGroup);

  // 网格铺在 XY 平面(=地图的 xy 地面,红绿轴所在平面):
  // GridHelper 默认躺在自己的 XZ 平面,绕 X 转 90° 才转过来。
  const grid = new THREE.GridHelper(60, 60, 0x2a4458, 0x18262f);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.002; // 抬一点,避免与贴地点的 z-fighting
  grid.material.transparent = true;
  grid.material.opacity = 0.5;
  grid.material.depthWrite = false;
  dataGroup.add(grid);
  dataGroup.add(new THREE.AxesHelper(1.5));

  mat = new THREE.PointsMaterial({
    size: pointSize, sizeAttenuation: true, vertexColors: true,
    transparent: false, opacity: 1, depthWrite: true, toneMapped: false,
  });
  resizeRenderer();
  if (typeof ResizeObserver !== 'undefined') {
    new ResizeObserver(() => resizeRenderer()).observe(canvas.parentElement);
  }
  window.addEventListener('resize', resizeRenderer);

  const loop = () => {
    rafId = requestAnimationFrame(loop);
    if (!viewVisible) return;
    controls.update();
    renderer.render(scene, camera3d);
  };
  loop();
}

function resizeRenderer() {
  if (!renderer || !els.canvas) return;
  const w = els.canvas.clientWidth || 0;
  const h = els.canvas.clientHeight || 0;
  if (!w || !h) return;
  renderer.setSize(w, h, false);
  camera3d.aspect = w / h;
  camera3d.updateProjectionMatrix();
}

/** Frame the main RGB region without removing any points from the map. */
function rgbFocusBounds(positions, rgb, count) {
  const ids = [], xs = [], ys = [], zs = [];
  for (let i = 0; i < count; i++) {
    if (!Number.isFinite(rgb[i])) continue;
    ids.push(i); xs.push(positions[i * 3]);
    ys.push(positions[i * 3 + 1]); zs.push(positions[i * 3 + 2]);
  }
  if (!ids.length) return null;
  const middle = Math.floor(ids.length / 2);
  const compare = (a, b) => a - b;
  const mx = xs.sort(compare)[middle], my = ys.sort(compare)[middle], mz = zs.sort(compare)[middle];
  const distances = ids.map((i) => (positions[i * 3] - mx) ** 2
    + (positions[i * 3 + 1] - my) ** 2 + (positions[i * 3 + 2] - mz) ** 2);
  const ordered = distances.slice().sort(compare);
  const cutoff = ids.length >= 20 ? ordered[Math.floor((ids.length - 1) * 0.85)] : Infinity;
  let minX = Infinity, minY = Infinity, minZ = Infinity;
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  for (let j = 0; j < ids.length; j++) {
    if (distances[j] > cutoff) continue;
    const i = ids[j], x = positions[i * 3], y = positions[i * 3 + 1], z = positions[i * 3 + 2];
    minX = Math.min(minX, x); maxX = Math.max(maxX, x);
    minY = Math.min(minY, y); maxY = Math.max(maxY, y);
    minZ = Math.min(minZ, z); maxZ = Math.max(maxZ, z);
  }
  return { minX, maxX, minY, maxY, minZ, maxZ };
}

/** 把「看看这张图」的相机摆到能装下整张地图的位置 */
function frameCamera() {
  if (!loaded || !loaded.count) return;
  let { minX, maxX, minY, maxY, minZ, maxZ } = loaded.bounds;
  if (onlyColored && colorMode === 'rgb') {
    const samples = loaded.samples;
    if (!samples.length) return null;
    const positions = Float32Array.from(samples.flat());
    const rgb = new Float32Array(samples.length);
    const focus = rgbFocusBounds(positions, rgb, samples.length);
    if (focus) ({ minX, maxX, minY, maxY, minZ, maxZ } = focus);
  }
  if (!Number.isFinite(minX)) return null;
  const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2, cz = (minZ + maxZ) / 2;
  const span = Math.max(maxX - minX, maxY - minY, maxZ - minZ, 2);
  controls.target.set(cx, cy, cz);
  // 世界坐标=ROS 坐标(z-up),相机直接放在地图中心的斜上方(z 抬 0.9 span)取全景
  camera3d.position.set(cx + span * 0.8, cy - span * 1.1, cz + span * 0.9);
  controls.update();
  // 给"俯视"按钮留着用:目标点 + 地图跨度
  loaded.center = { x: cx, y: cy, z: cz };
  loaded.span = span;
  return { minX, maxX, minY, maxY, minZ, maxZ };
}

// ── 列表与操作 ───────────────────────────────────────────
function setStateText(text, live = false) {
  if (!els.viewState) return;
  els.viewState.textContent = text;
  els.viewState.classList.toggle('is-live', !!live);
}

function renderList() {
  if (!els.list) return;
  if (!maps.length) {
    els.list.innerHTML = '<li class="maps-empty">还没有地图。到「雷达」页签点「开始建图」录一张。</li>';
    if (els.count) els.count.textContent = '0 个文件';
    return;
  }
  if (els.count) els.count.textContent = `${maps.length} 个文件`;
  els.list.innerHTML = maps.map((m) => {
    const on = loaded && loaded.name === m.name;
    const pending = loading?.name === m.name;
    const meta = [
      m.points != null ? fmtPoints(m.points) : null,
      fmtBytes(m.size),
      m.elapsed_s != null ? `${Number(m.elapsed_s).toFixed(0)}s` : null,
      fmtTime(m.mtime),
    ].filter(Boolean).join(' · ');
    const isPushing = pushing === m.name;
    // 服务端转发拿不到逐字节进度, 只显示进行中状态
    const progress = isPushing
      ? '<div class="maps-upload"><span class="maps-upload-pct">上传中…</span></div>'
      : '';
    return `<li class="maps-item${on ? ' is-loaded' : ''}" data-name="${m.name}">
      <div class="brain-maps-info">
        <span class="maps-name">${m.name}</span>
        <span class="maps-meta">${meta}</span>
        ${progress}
      </div>
      <div class="maps-acts">
        <button type="button" class="lidar-btn" data-act="load">${pending ? '加载中…' : on ? '已加载' : '加载'}</button>
        <button type="button" class="lidar-btn maps-push" data-act="push"${pushing ? ' disabled' : ''}>${isPushing ? '上传中…' : '上传至平台'}</button>
        <button type="button" class="lidar-btn maps-del" data-act="del">删除</button>
      </div>
    </li>`;
  }).join('');
}

async function refreshList() {
  if (!loading) setStateText('读取列表…');
  try {
    const r = await fetch('/api/maps', { cache: 'no-store' });
    if (!r.ok) throw new Error(`HTTP ${r.status}`);
    const j = await r.json();
    maps = j.maps || [];
    renderList();
    if (!loading) setStateText(loaded ? `已加载 ${loaded.name}` : '未加载地图', !!loaded);
  } catch (err) {
    if (els.list) {
      els.list.innerHTML = `<li class="maps-empty">读取失败：${err.message}</li>`;
    }
    if (!loading) setStateText('列表读取失败');
  }
}

async function loadMap(name) {
  if (loading?.name === name || (!loading && loaded?.name === name)) return;
  loading?.controller.abort();
  disposeCloud();
  const request = { name, controller: new AbortController() };
  loading = request;
  loaded = { name, count: 0, colored: 0, samples: [], sampleSeen: 0, seed: 1,
    bounds: { minX: Infinity, minY: Infinity, minZ: Infinity, maxX: -Infinity, maxY: -Infinity, maxZ: -Infinity } };
  updateStyleControls();
  renderList();
  setStateText(`下载 ${name}…`);
  if (els.placeholder) {
    els.placeholder.style.display = '';
    els.placeholder.textContent = `正在分批加载 ${name}…`;
  }
  if (els.info) els.info.textContent = `${name} · 加载中`;
  let framed = false;
  try {
    const response = await fetch(`/api/maps/${encodeURIComponent(name)}`, {
      cache: 'no-store', signal: request.controller.signal,
    });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    await loadPCDProgressive(response, {
      signal: request.controller.signal,
      onHeader(header) {
        if (loading !== request) return;
        colorMode = header.hasRgb ? 'rgb' : 'height';
        if (els.btnColor) {
          els.btnColor.textContent = header.hasRgb ? '着色:真彩' : '着色:高度';
          els.btnColor.classList.toggle('is-active', header.hasRgb);
        }
      },
      onBatch(cloud) {
        if (loading !== request) return;
        addCloudBatch(cloud);
        if (!framed && (colorMode !== 'rgb' || !onlyColored || loaded.colored)) {
          frameCamera(); framed = true;
        }
      },
      onProgress(progress) {
        if (loading !== request) return;
        const percent = Math.floor(progress.processed / progress.totalPoints * 100);
        setStateText(`加载 ${name} · ${percent}% · ${fmtBytes(progress.received)}${progress.totalBytes ? '/' + fmtBytes(progress.totalBytes) : ''} · ${fmtPoints(progress.count)}`);
        if (els.info) els.info.textContent = `${name} · 已显示 ${fmtPoints(progress.count)} · ${percent}%`;
      },
    });
    if (loading !== request) return;
    // RGB fields may contain no camera colors at all; preserve the original height fallback.
    if (!loaded.colored && colorMode === 'rgb') {
      colorMode = 'height';
      if (els.btnColor) { els.btnColor.textContent = '着色:高度'; els.btnColor.classList.remove('is-active'); }
      await recolor();
      if (loading !== request) return;
    }
    const box = frameCamera();
    const span = box ? ` · 跨度 ${(box.maxX-box.minX).toFixed(1)}×${(box.maxY-box.minY).toFixed(1)}×${(box.maxZ-box.minZ).toFixed(1)} m` : '';
    if (els.info) {
      els.info.textContent = `${name} · ${fmtPoints(loaded.count)} · 相机RGB ${fmtPoints(loaded.colored)} (${(100*loaded.colored/loaded.count).toFixed(1)}%) · 未上色 ${fmtPoints(loaded.count-loaded.colored)}${span}`;
      els.info.title = name;
    }
    setStateText(`已加载 ${name}`, true);
    resizeRenderer();
  } catch (err) {
    if (loading !== request) return;
    disposeCloud();
    setStateText(`加载失败：${err.message}`);
    if (els.info) els.info.textContent = '未加载地图';
    if (els.placeholder) {
      els.placeholder.style.display = '';
      els.placeholder.textContent = `加载失败：${err.message}`;
    }
  } finally {
    if (loading === request) {
      loading = null;
      updateStyleControls();
      updatePlaceholder();
      renderList();
    }
  }
}

function clearLoaded() {
  loading?.controller.abort();
  loading = null;
  disposeCloud();
  updateStyleControls();
  if (els.placeholder) {
    els.placeholder.style.display = '';
    els.placeholder.textContent = '左侧列表里点「加载」把某张 pcd 显示到这里\n拖动旋转 · 滚轮缩放';
  }
  if (els.info) els.info.textContent = '未加载地图';
  setStateText('未加载地图');
  renderList();
}

async function deleteMap(name) {
  if (!window.confirm(`删除 ${name}？\n（连同同名的 .json 边车一起删，不可恢复）`)) return;
  if (loading?.name === name) clearLoaded();
  setStateText(`删除 ${name}…`);
  try {
    const r = await fetch(`/api/maps/${encodeURIComponent(name)}`, { method: 'DELETE' });
    const j = await r.json().catch(() => ({}));
    if (!r.ok || j.ok === false) throw new Error(j.error || `HTTP ${r.status}`);
    if (loaded && loaded.name === name) clearLoaded();
    await refreshList();
  } catch (err) {
    setStateText(`删除失败：${err.message}`);
  }
}

function applyPointSize(v) {
  pointSize = THREE.MathUtils.clamp(+v || POINT_SIZE_DEFAULT, 0.01, 0.30);
  if (mat) mat.size = pointSize;
  if (els.sizeVal) els.sizeVal.textContent = pointSize.toFixed(2);
  try { localStorage.setItem(POINT_SIZE_KEY, String(pointSize)); } catch { /* 忽略 */ }
}

// ── 对外 ─────────────────────────────────────────────────
export function setMapViewVisible(visible) {
  viewVisible = !!visible;
  if (!viewVisible) return;
  resizeRenderer();
  // 每次切回来都对一遍列表:期间可能又录了新图、或别人删了文件
  refreshList();
}

export function initMapManager() {
  els = {
    canvas: document.querySelector('#brain-maps-3d-canvas'),
    placeholder: document.querySelector('#brain-maps-placeholder'),
    viewState: document.querySelector('#brain-maps-view-state'),
    info: document.querySelector('#brain-maps-info'),
    list: document.querySelector('#brain-maps-list'),
    count: document.querySelector('#brain-maps-count'),
    btnRefresh: document.querySelector('#brain-maps-btn-refresh'),
    btnReset: document.querySelector('#brain-maps-btn-reset'),
    btnTop: document.querySelector('#brain-maps-btn-top'),
    btnColor: document.querySelector('#brain-maps-btn-color'),
    btnOnlyRgb: document.querySelector('#brain-maps-btn-only-rgb'),
    btnClear: document.querySelector('#brain-maps-btn-clear'),
    btnPlatform: document.querySelector('#brain-maps-btn-platform'),
    sizeRange: document.querySelector('#brain-maps-point-size'),
    sizeVal: document.querySelector('#brain-maps-point-size-val'),
  };
  if (!els.canvas) return;

  initThree();
  if (els.btnColor) {
    els.btnColor.textContent = '着色:真彩';
    els.btnColor.classList.add('is-active');
  }

  const setView = (x, y, z) => {
    camera3d.position.set(x, y, z);
    controls.update();
  };
  els.btnReset?.addEventListener('click', () => (loaded ? frameCamera() : setView(8, -8, 6)));
  // 俯视:相机挪到**当前目标点**正上方(否则地图不在原点时视野跑偏),
  // y 用 -0.02 微偏移而不是精确 0 —— 视线与 camera.up(0,0,1) 平行会退化。
  // 屏幕上方=+y(绿)、右侧=+x(红),就是"地图上的正俯视平面图"。
  els.btnTop?.addEventListener('click', () => {
    const c = loaded?.center ?? { x: 0, y: 0, z: 0 };
    const dist = loaded?.span ? Math.max(10, loaded.span * 1.2) : 20;
    controls.target.set(c.x, c.y, c.z);
    setView(c.x, c.y - 0.02, c.z + dist);
  });
  // 三档循环:高度 → 反射率 → 真彩(有颜色的点用真彩,没有的显示灰色)
  els.btnColor?.addEventListener('click', () => {
    colorMode = colorMode === 'height' ? 'intensity'
      : (colorMode === 'intensity' ? 'rgb' : 'height');
    els.btnColor.textContent = colorMode === 'height' ? '着色:高度'
      : (colorMode === 'intensity' ? '着色:反射率' : '着色:真彩');
    els.btnColor.classList.toggle('is-active', colorMode === 'rgb');
    recolor();
  });
  els.btnOnlyRgb?.addEventListener('click', () => {
    onlyColored = !onlyColored;
    applyRgbVisibility();
    frameCamera();
  });
  els.btnClear?.addEventListener('click', clearLoaded);
  els.btnRefresh?.addEventListener('click', refreshList);
  // 平台上传设置:地址/令牌/上传设备名(默认已内置,改动存 localStorage)
  els.btnPlatform?.addEventListener('click', () => {
    const url = window.prompt('平台上传地址（机器人 HTTP 文件面）', platformCfg.url);
    if (url === null) return;
    const token = window.prompt('机器人令牌（X-Robot-Token）', platformCfg.token);
    if (token === null) return;
    const device = window.prompt('上传设备名称（平台地图卡片显示）', platformCfg.device);
    if (device === null) return;
    savePlatformCfg({ url: url.trim().replace(/\/+$/, ''), token: token.trim(), device: device.trim() });
    setStateText('平台上传设置已保存');
  });

  if (els.sizeRange) {
    els.sizeRange.min = '0.01';
    els.sizeRange.max = '0.30';
    els.sizeRange.step = '0.01';
    let saved = POINT_SIZE_DEFAULT;
    try { saved = parseFloat(localStorage.getItem(POINT_SIZE_KEY)) || POINT_SIZE_DEFAULT; } catch { /* 忽略 */ }
    els.sizeRange.value = String(saved);
    els.sizeRange.addEventListener('input', () => applyPointSize(els.sizeRange.value));
    applyPointSize(saved);
  }

  // 列表用事件委托:条目是 innerHTML 重绘的,逐个绑定会随刷新丢失
  els.list?.addEventListener('click', (ev) => {
    const btn = ev.target.closest('button[data-act]');
    if (!btn) return;
    const name = btn.closest('.maps-item')?.dataset?.name;
    if (!name) return;
    if (btn.dataset.act === 'load') loadMap(name);
    else if (btn.dataset.act === 'push') pushMap(name);
    else if (btn.dataset.act === 'del') deleteMap(name);
  });
}
