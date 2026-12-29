import { GazeboScene } from './gazebo-scene.js?v=atmo2';
import { setupPresets } from './gazebo-presets.js?v=atmo2';
import { collect } from './gazebo-capture.js?v=atmo2';

import {setupPayload} from './gazebo-payload.js?v=mount1';

let payload, presets, opticalKey, opticalTime, opticalStart, opticalFrames, usingNative = false;
const el = id => document.getElementById('gz-' + id);
const api = '/api/gazebo/';
const fields = ['X · m', 'Y · m', 'Z · m', '横滚 · °', '俯仰 · °', '偏航 · °'];
let scene, catalog, stream, timer, raf, cameraTimer, frameURL;
let session = {}, revision, latest = [], busy = false, visible = false, picking = false;
let cameraEpoch = 0, epoch = 0, loading = false, pendingSelection = '';
const coords = fields.map((title, index) => {
  const label = document.createElement('label');
  label.textContent = title;
  const input = document.createElement('input');
  input.type = 'number';
  input.step = index < 3 ? '0.1' : '1';
  input.value = index === 2 ? '0.3' : '0';
  label.append(input);
  el('coords').append(label);
  return input;
});

function message(text, error = false) {
  el('message').textContent = text;
  el('message').classList.toggle('is-error', error);
}

async function request(route, body) {
  const response = await fetch(api + route, body ? {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({id: session.id ?? null, ...body}),
  } : {cache: 'no-store'});
  if (['catalog', 'status'].includes(route) &&
      (!response.ok || !response.headers.get('content-type')?.includes('application/json'))) {
    el('local').hidden = false;
    throw Error('请在 WSL 启动 tools/gazebo_web.sh 并打开它输出的控制台地址。');
  }
  const data = await response.json();
  if (!response.ok) throw Error(data.error || '仿真服务请求失败');
  return data;
}

function fill(select, list, chosen, label = value => value) {
  select.replaceChildren(...list.map(value => new Option(label(value), value)));
  if (list.includes(chosen)) select.value = chosen;
}

function showPath(kind) {
  const key = el(kind).value;
  const [index, ...parts] = key.split('/');
  el(kind + '-path').textContent = key ? catalog[kind + 'Dirs'][index] + '/' + parts.join('/') : '没有匹配文件';
  if (kind === 'world') el('world').dispatchEvent(new Event('worldchoice'));
  if (kind === 'model') {
    const stem = parts.length > 1 ? parts.at(-2) : parts.at(-1)?.split('.')[0];
    let name = stem || '', suffix = 1;
    while (scene?.models.has(name)) name = stem + '_' + suffix++;
    el('name').value = name;
  }
  buttons();
}

function currentWorld() {
  if (!catalog || !session.managed || el('world-search').value) return;
  const found = catalog.worlds.includes(session.source) && session.source;
  if (found) {
    el('world').value = found;
    showPath('world');
  }
}

function filter(kind) {
  if (!catalog) return;
  const select = el(kind);
  const pattern = el(kind + '-search').value.toLowerCase().trim();
  const list = catalog[kind + 's'].filter(key => key.toLowerCase().includes(pattern));
  const initial = kind === 'model' ? list.find(key => key.includes('/block/')) :
    (document.body.classList.contains('workbench') && list.includes('0/nuedc_2025.world')
      ? '0/nuedc_2025.world' : list[0]);
  fill(select, list, select.value || initial, key => {
    const label = key.slice(key.indexOf('/') + 1);
    if (kind === 'world' && key.startsWith('0/nuedc_')) {
      const titles = {'nuedc_2024.world':'立体货架盘点', 'nuedc_2025.world':'野生动物巡查',
        'nuedc_2026.world':'陆空协同'};
      if (titles[label]) return document.body.classList.contains('workbench') ?
        label.slice(6,10)+' · '+titles[label] : label+' · '+titles[label];
    }
    if (kind !== 'world' || label !== 'warehouse.world') return label;
    if (key === '0/warehouse.world') return label + ' · 拱顶仓库 / 4 × 20 m';
    return label + ' · ' + catalog.worldDirs[key.split('/')[0]].split('/').at(-2);
  });
  showPath(kind);
}

async function scan() {
  catalog = await request('catalog');
  el('local').hidden = true;
  filter('world');
  filter('model');
  currentWorld();
  message(`本地资源 · ${catalog.worlds.length} 个世界 / ${catalog.models.length} 个模型`);
}

function updateOptics() {
  const state=session.flight?.optics, card=el('optics');
  card.hidden=!state || !session.managed || !!session.error;
  const preview=el('optics-preview');
  const enhanced=state?.source==='enhanced';
  if (card.hidden || !enhanced || !state.ready) {
    preview.hidden=true;
    preview.removeAttribute('src');
    delete preview.dataset.frame;
  }
  if (card.hidden) return;
  const locked=busy || session.flight.running;
  const dirty=enhanced && Object.entries(presets.snapshot().current).some(([k,v])=>v!==state.light[k]);
  const direction=session.world==='nuedc_2024'?'前视':'下视';
  el('optics-source').textContent=(enhanced?'增强':'原生')+' · '+direction+(session.flight.running?' · 已锁定':'');
  el('native').disabled=locked || !enhanced;
  el('enhance').disabled=locked || !scene.root || (enhanced && !dirty && state.ready);
  el('enhance').textContent=enhanced && !dirty && state.ready?'已应用光照':'应用当前光照';
  card.dataset.waiting=String(enhanced && (!state.ready || dirty));
  const meter=state.exposure, detail=el('exposure');
  detail.hidden=!enhanced || !state.ready || !meter;
  if (!detail.hidden) {
    detail.textContent='云量 '+meter.cloudPct+'%　测光 '+(meter.autoEV>0?'+':'')+meter.autoEV.toFixed(2)+
      ' EV　快门 '+(meter.shutterMs ? meter.shutterMs.toFixed(1)+' ms' : '瞬时');
  }
  const metrics=state.ready?state.fps+' Hz · 延迟 '+state.delay+' ms':state.reason;
  el('optics-info').textContent=enhanced ? (session.stats?.paused?'仿真暂停':metrics)+
    (dirty?' · 当前调整仅预览':'') : '默认使用 Gazebo 原生帧。应用后，后续任务将读取增强图像。';
  const key=session.id+'/'+state.version+'/'+state.sim;
  if (enhanced && state.ready && card.offsetWidth && preview.dataset.frame!==key) {
    preview.dataset.frame=key;
    preview.src=api+session.id+'/enhanced.jpg?t='+state.sim;
  }
}

function buttons() {
  const running = !!session.id && !session.error;
  const managed = running && session.managed;
  const locked = busy || !!session.flight?.running;
  updateOptics();
  const valid = payload.update(catalog?.mid360, session, locked);
  el('load').disabled = locked || !el('world').value || !valid;
  el('world').disabled = el('world-search').disabled = locked;
  el('attach').disabled = locked;
  el('stop').disabled = locked || !session.id;
  el('stop').textContent = !session.id || session.managed ? '关闭仿真' : '断开连接';
  el('refresh').disabled = busy || !running ||
    (session.flight?.running && session.flight.optics?.source==='enhanced');
  el('edit').hidden = running && !managed;
  for (const id of ['move','delete','read']) el(id).disabled = locked || !managed || !scene?.selected ||
    (id !== 'read' && ((session.flight && scene.selected.name === 'iris') ||
      (session.task_map && scene.selected.name === 'guard_frame')));
  el('spawn').disabled = locked || !managed || !el('model').value;
  el('pick').disabled = locked || !managed;
  for (const button of document.querySelectorAll('#gz-view [data-gz]')) {
    const paused = session.stats?.paused;
    const action = button.dataset.gz;
    button.disabled = locked || !managed || (action === 'pause' && paused) ||
      (['play','step'].includes(action) && !paused);
  }
}

const netLabels = ['五面','四周','隐藏'];
let netMode = 0;
function layers() {
  return {netMode, visuals: el('visuals').checked, collisions: el('collision').checked, grid: el('grid').checked};
}

function select(name) {
  el('selection').value = name;
  scene.select(name);
  if (el('follow').checked) scene.fit(true);
  buttons();
}

function pick(name, ground) {
  if (picking && ground) {
    coords[0].value = ground.x.toFixed(3);
    coords[1].value = ground.y.toFixed(3);
    setPicking(false);
    message('已填入地面 X、Y。请检查高度后添加或移动模型。');
  } else if (name) select(name);
}

function setPicking(value) {
  picking = value;
  el('pick').classList.toggle('active', picking);
  el('pick').textContent = picking ? '取消选点' : '在地面选点';
  el('canvas').style.cursor = picking ? 'crosshair' : '';
}

async function syncScene() {
  if (loading) return;
  const current = epoch, nextRevision = session.revision, url = session.id + '/';
  loading = true;
  try {
    const data = await request(url + 'scene');
    if (current !== epoch) return;
    const result = await scene.load(data, api + url + 'asset/', layers());
    if (current !== epoch || !result) return;
    const first = !revision;
    revision = nextRevision;
    scene.update(latest);
    const names = [...scene.models.keys()];
    const chosen = pendingSelection || el('selection').value;
    fill(el('selection'), names, names.includes(chosen) ? chosen : names.find(n => n.includes('iris')) || (scene.warehouse ? 'warehouse_overview' : names[0]));
    pendingSelection = '';
    select(el('selection').value);
    el('count').textContent = `${names.length} 个模型 · ${result.count} 个外观 · ${result.collisions} 个碰撞体`;
    const warnings = [...(data.warnings || []), ...result.errors.map(item => '无法渲染 ' + item)];
    el('warnings').hidden = !warnings.length;
    el('warning-count').textContent = warnings.length + ' 条场景警告 · 查看详情';
    el('warning-list').replaceChildren(...warnings.map(text => {
      const div = document.createElement('div');
      div.textContent = text.replace(/^Error Code 12 Msg: Unable to find uri/, '找不到资源 ');
      return div;
    }));
    el('empty').hidden = true;
    el('views').hidden = false;
    el('net').hidden = !scene.field;
    el('inside').hidden = !scene.warehouse;
    el('top').textContent = scene.warehouse ? '俯视剖面' : '俯视';
    el('fit').textContent = scene.warehouse ? '外观' : '全景';
    if (first) {
      presets.setWarehouse(scene.warehouse);
      if (scene.warehouse) scene.inside();
      else scene.fit();
      currentWorld();
    }
    scene.layers(layers());
    cameraList();
    if (first) message(session.managed ? '已加载 · 本地隔离仿真' : '已连接 · 外部世界只读');
    if (el('name').value && scene.models.has(el('name').value)) showPath('model');
  } finally {
    if (current === epoch) loading = false;
  }
}

function downTopic() {
  return (session.cameras||[]).find(t=>/\/iris\/base_link\/down\/image$/.test(t));
}

function downButton() {
  const topic=downTopic();
  const button=el('down');
  button.textContent=session.world==='nuedc_2024'?'原生前视':'原生下视';
  button.hidden=!topic;
  button.setAttribute('aria-pressed',String(!!topic && el('camera').value===topic));
}

function cameraList() {
  const select = el('camera');
  const choices = new Map([['','关闭画面']]);
  if (scene.models.size) choices.set('web:@front','Three.js · 选中模型机头');
  for (const key of scene.sensors.keys()) choices.set('web:' + key,'Three.js · ' + key);
  for (const key of session.cameras || []) choices.set(key,'Gazebo · ' + key);
  const old = select.value, values = [...choices.keys()];
  if (JSON.stringify(values) !== JSON.stringify([...select.options].map(o => o.value))) {
    fill(select,values,old,key => choices.get(key));
    if (old && !select.value) camera();
  }
  downButton();
}

function drawOptical(now) {
  if (!opticalKey || now - opticalTime < 1000 / Number(el('fps').value) - .5) return;
  opticalTime = now;
  try {
    if (scene.warehouse && !scene.sensorDirty && !scene.lighting.config.noise) {
      if (now-opticalStart > 1000) {
        el('camera-state').textContent = '静态画面';
        opticalFrames = 0;
        opticalStart = now;
      }
      return;
    }
    const info = scene.capture(opticalKey,el('optical'));
    scene.sensorDirty = false;
    const label = opticalKey === '@front' ? scene.selected.name + ' · 机头' : opticalKey;
    el('image-label').textContent = label + ' · ' + info.width + '×' + info.height;
    opticalFrames++;
    if (now - opticalStart > 1000) {
      el('camera-state').textContent = Math.round(1000*opticalFrames/(now-opticalStart)) + ' FPS';
      opticalStart = now;
      opticalFrames = 0;
    }
  } catch (error) {
    clearPreview();
    el('camera').value = '';
    message(error.message,true);
  }
}

function clearPreview() {
  opticalKey = '';
  el('optical').hidden = el('photos').hidden = el('mount').hidden = true;
  el('jpeg').hidden = false;
  el('camera-help').textContent = '此处仅切换观察视角。任务相机在「环境光照」中设置。';
  cameraEpoch++;
  clearTimeout(cameraTimer);
  el('image').hidden = true;
  el('image').removeAttribute('src');
  if (frameURL) URL.revokeObjectURL(frameURL);
  frameURL = null;
  el('preview').hidden = true;
  el('camera-state').textContent = '';
}

async function camera() {
  clearPreview();
  downButton();
  const token = cameraEpoch, choice = el('camera').value;
  el('preview').classList.toggle('down-pointer', session.world!=='nuedc_2024' && /(?:iris.*base_link|quad_agent.*frame)(?:\/|::)down(?:\/image)?$/.test(choice));
  const web = choice.startsWith('web:');
  const topic = web ? '' : choice;
  if (!session.id || session.error) return;
  const fps = Number(el('fps').value);
  const route = api + session.id + '/camera';
  try {
    if (web) {
      opticalKey = choice.slice(4);
      scene.sensorDirty = true;
      opticalTime = -Infinity;
      opticalFrames = 0;
      opticalStart = performance.now();
      el('optical').hidden = el('photos').hidden = el('preview').hidden = false;
      el('mount').hidden = opticalKey !== '@front';
      el('jpeg').hidden = true;
      el('camera-help').textContent = '采集自动隐藏辅助图层。批量使用勾选的已保存预设，最多 12 组。';
    }
    if (!topic && !usingNative) return;
    usingNative = !!topic;
    await request('control', {action:'camera', topic, fps, quality:Number(el('quality').value)});
    if (!topic || token !== cameraEpoch) return;
    el('preview').hidden = false;
    el('camera-help').textContent = '当前为 Gazebo 原生图像，不应用 Three.js 光照。';
    el('image-label').textContent = '等待传感器图像…';
    let tag, frames = 0, start = performance.now(), lastImage = start;
    const read = async () => {
      const before = performance.now();
      try {
        const response = await fetch(route, {cache:'no-store', headers: tag ? {'If-None-Match':tag} : {}});
        if (!response.ok) throw Error('相机已断开');
        const blob = response.status === 204 ? null : await response.blob();
        if (token !== cameraEpoch) return;
        if (blob) {
          lastImage = before;
          tag = response.headers.get('ETag');
          const old = frameURL;
          frameURL = URL.createObjectURL(blob);
          el('image').src = frameURL;
          el('image').hidden = false;
          if (old) URL.revokeObjectURL(old);
          el('image-label').textContent = topic;
          frames++;
        }
        if (before - start >= 1500) {
          el('camera-state').textContent = frames ? Math.round(frames * 1000 / (before - start)) + ' FPS' : '等待新帧';
          if (before - lastImage > 3500) {
            el('image-label').textContent = session.stats?.paused ? '仿真已暂停' : '传感器未输出新帧，请检查话题或重新加载世界';
          }
          start = before;
          frames = 0;
        }
        cameraTimer = setTimeout(read, Math.max(0, 1000 / fps - (performance.now() - before)));
      } catch (error) {
        if (token === cameraEpoch) message(error.message, true);
      }
    };
    read();
  } catch (error) {
    if (token === cameraEpoch) message(error.message, true);
  }
}

function disconnect() {
  usingNative = false;
  epoch++;
  loading = false;
  stream?.close();
  stream = null;
  latest = [];
  revision = undefined;
  clearPreview();
  setPicking(false);
  scene?.clear();
  el('empty').hidden = false;
  el('views').hidden = true;
  el('clock').textContent = el('count').textContent = el('hud').textContent = '';
  el('world-title').textContent = 'Gazebo Classic';
  el('warnings').hidden = true;
  fill(el('selection'), [], '');
  fill(el('camera'), [''], '', () => '关闭画面');
}

async function apply(status) {
  if (session.id !== status.id || status.error) disconnect();
  const previous = session.id === status.id && session.stats;
  session = status;
  buttons();
  if (status.error) return message(status.error, true);
  if (!status.id || !visible) return;
  if (!stream) {
    stream = new EventSource(api + status.id + '/poses');
    stream.addEventListener('aircraft', event=>{
      if (stream!==event.target || !visible) return;
      const pose=JSON.parse(event.data);
      scene.lighting.setTime(pose.sim);
      el('view').dispatchEvent(new CustomEvent('aircraft',{detail:{id:status.id,pose}}));
    });
    stream.onmessage = event => { latest = JSON.parse(event.data); scene.update(latest); };
  }
  el('world-title').textContent = status.label;
  const stats = status.stats;
  if (!status.flight || !previous) scene.lighting.setTime(status.flight?.pose?.sim ?? stats.time);
  el('clock').textContent = (stats.paused ? '暂停' : '运行') + ' · ' + (stats.time ?? 0).toFixed(1) + ' s';
  if (!stats.paused && previous && stats.real > previous.real && stats.time >= previous.time) {
    const ratio = (stats.time - previous.time) / (stats.real - previous.real);
    el('clock').textContent += ' · ' + ratio.toFixed(2) + '×';
  }
  cameraList();
  if (revision !== status.revision) await syncScene();
}

async function poll() {
  const current = epoch;
  if (!visible || busy) return;
  try {
    const status = await request('status');
    if (visible && current === epoch && !busy) await apply(status);
  } catch (error) {
    if (visible && current === epoch) message(error.message, true);
  }
}

async function action(type, params = {}) {
  if (busy) return;
  busy = true;
  buttons();
  el('view').setAttribute('aria-busy','true');
  message(type === 'load' ? '正在加载场景与仿真资源…' : '正在处理…');
  try {
    const status = await request('control', {action:type, ...params});
    if (type === 'spawn') pendingSelection = params.name;
    if (type === 'delete') el('selection').value = '';
    message(({stop:'已断开仿真', spawn:'已添加模型', delete:'已移除模型'})[type] || '操作已提交');
    await apply(status);
  } catch (error) {
    message(error.message, true);
  } finally {
    busy = false;
    el('view').setAttribute('aria-busy','false');
    buttons();
    el('world').dispatchEvent(new Event('sessionchange'));
  }
}

function edit(type) {
  const name = type === 'spawn' ? el('name').value.trim() : el('selection').value;
  if (type === 'delete' && !confirm('从仿真世界移除 ' + name + '？')) return;
  const pose = coords.map((input, i) => input.valueAsNumber * (i < 3 ? 1 : Math.PI / 180));
  if (type !== 'delete' && !pose.every(Number.isFinite)) return message('请填写全部位置和角度。', true);
  action(type, {model:el('model').value, name, pose});
}

function bind() {
  scene = new GazeboScene(el('canvas'), pick);
  presets = setupPresets(scene);
  el('view').addEventListener('lightchange',updateOptics);
  el('native').onclick=()=>action('optics',{source:'native'});
  el('enhance').onclick=()=>action('optics',{source:'enhanced',light:presets.snapshot().current});
  el('optics-preview').onload=()=>{el('optics-preview').hidden=false;};
  el('optics-preview').onerror=()=>{el('optics-preview').hidden=true;};
  for (const id of ['photo','batch']) el(id).onclick = async () => {
    el('photo').disabled = el('batch').disabled = true;
    try {
      const count = await collect(scene,presets,opticalKey,session,id === 'batch');
      presets.note('已导出 ' + count + ' 张光照相机图像。');
    } catch (error) { presets.note(error.message,true); }
    finally { el('photo').disabled = el('batch').disabled = false; }
  };
  el('scan').onclick = () => scan().catch(error => message(error.message, true));
  for (const kind of ['world','model']) {
    el(kind + '-search').oninput = () => filter(kind);
    el(kind).onchange = () => showPath(kind);
  }
  payload = setupPayload(buttons);
  el('load').onclick = () => action('load', {world:el('world').value, ...payload.options()});
  el('attach').onclick = () => action('attach', {world:el('external').value});
  for (const key of ['stop','refresh']) el(key).onclick = () => action(key);
  for (const button of document.querySelectorAll('#gz-view [data-gz]')) {
    button.onclick = () => action(button.dataset.gz);
  }
  for (const key of ['grid','visuals','collision']) el(key).onchange = () => scene.layers(layers());
  el('selection').onchange = () => select(el('selection').value);
  el('scale').onchange = () => { scene.scale = Number(el('scale').value); scene.resize(); };
  el('net').onclick = () => {
    netMode = (netMode+1) % netLabels.length;
    el('net').textContent = '防护网 · ' + netLabels[netMode];
    scene.layers(layers());
  };
  el('fit').onclick = () => { el('follow').checked = false; scene.fit(); };
  el('inside').onclick = () => { el('follow').checked = false; scene.inside(); };
  el('top').onclick = () => { el('follow').checked = false; scene.fit(false, true); };
  el('focus').onclick = () => scene.fit(true);
  el('down').onclick = () => {
    const topic=downTopic();
    if (!topic) return;
    el('camera').value = el('camera').value===topic?'':topic;
    camera();
  };
  el('follow').onchange = () => { if (el('follow').checked) scene.fit(true); };
  el('pick').onclick = () => setPicking(!picking);
  for (const key of ['spawn','move','delete']) el(key).onclick = () => edit(key);
  el('read').onclick = () => {
    const obj = scene.selected;
    const angles = obj.rotation.clone().setFromQuaternion(obj.quaternion,'ZYX');
    const values = [...obj.position.toArray(), ...[angles.x, angles.y, angles.z].map(x => x * 180 / Math.PI)];
    coords.forEach((input, i) => input.value = +values[i].toFixed(4));
  };
  for (const id of ['camera','fps','quality']) el(id).onchange = camera;
  let corner = 0;
  el('corner').onclick = () => {
    corner = (corner + 1) % 4;
    el('preview').dataset.corner = corner;
  };
  el('enlarge').onclick = () => {
    el('enlarge').textContent = el('preview').classList.toggle('large') ? '还原' : '放大';
  };
  el('full').onclick = () => document.fullscreenElement ? document.exitFullscreen() : el('view').requestFullscreen();
  document.addEventListener('fullscreenchange', () => el('full').textContent = document.fullscreenElement ? '退出全屏' : '全屏');
  document.addEventListener('visibilitychange', () => setVisible(document.body.classList.contains('gazebo-active')));
}

export function setVisible(show) {
  show = show && !document.hidden;
  if (visible === show) return;
  if (!scene) bind();
  visible = show;
  if (!show) {
    presets.stop();
    clearInterval(timer);
    cancelAnimationFrame(raf);
    if (el('camera').value) {
      el('camera').value = '';
      camera();
    }
    disconnect();
    return;
  }
  scene.resize();
  buttons();
  scan().catch(error => message(error.message, true));
  poll();
  timer = setInterval(poll, 900);
  let frames = 0, last = performance.now();
  function draw(now) {
    if (!visible) return;
    if (scene.root) {
      if (scene.draw(el('follow').checked)) frames++;
      drawOptical(now);
      if (now - last > 600) {
        const obj = scene.selected;
        const info = obj ? obj.name + ' · XYZ ' + obj.position.toArray().map(x => x.toFixed(2)).join(' / ') + ' m' : '';
        const rate = frames > 1 ? Math.round(frames * 1000 / (now - last)) + ' FPS' : '静态画面';
        el('hud').textContent = rate + '  ' + info;
        frames = 0;
        last = now;
      }
    }
    raf = requestAnimationFrame(draw);
  }
  raf = requestAnimationFrame(draw);
}


// Copy before WebGL discards the drawing buffer, including stationary warehouse scenes.
export function snapshot(canvas) {
  if (!visible || !scene?.root || !session.id || session.error) throw Error('请先加载 Gazebo 世界');
  scene.viewDirty = true;
  scene.draw(false);
  const src = el('canvas');
  const scale = Math.min(1,1280/src.width,960/src.height);
  canvas.width = Math.round(src.width*scale);
  canvas.height = Math.round(src.height*scale);
  canvas.getContext('2d').drawImage(src,0,0,canvas.width,canvas.height);
  return {world:session.world, stats:session.stats, hud:el('hud').textContent,
          light:presets.snapshot().current, lightTime:scene.lighting.seconds,
          position:scene.selected?.position.toArray(), selected:scene.selected?.name};
}
