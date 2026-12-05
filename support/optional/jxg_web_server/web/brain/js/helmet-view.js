/** Explicit local inference control; never publishes robot commands. */
let visible = false;
let busy = false;
let polling = false;
let els = {};
let lastState = null;
let stateAbort = null;
let modelsReady = false;
let confidenceTimer = null;
let confidenceSending = false;
let confidencePending = null;
let confidenceRevision = 0;

function showConfidence(value) {
  if (!els.confidence || !els.confidenceNumber) return;
  els.confidence.value = String(Math.round(value * 100));
  els.confidenceNumber.value = els.confidence.value;
}
function changeConfidence(event) {
  const raw = event.target.value;
  const percent = Number(raw);
  if (raw === '' || !Number.isInteger(percent) || percent < 1 || percent > 99) {
    els.confidenceStatus.textContent = '请输入1到99之间的整数百分比';
    return;
  }
  showConfidence(percent / 100);
  confidencePending = percent / 100;
  confidenceRevision++;
  els.confidenceStatus.textContent = '正在应用…';
  clearTimeout(confidenceTimer);
  confidenceTimer = setTimeout(() => { confidenceTimer = null; sendConfidence(); }, 150);
}
async function sendConfidence() {
  if (confidenceSending || confidencePending === null) return;
  confidenceSending = true;
  const confidence = confidencePending;
  const revision = confidenceRevision;
  confidencePending = null;
  // Discard any older state response that could overwrite this input.
  stateAbort?.abort();
  try {
    const state = await request('settings', {method:'POST', headers:{'Content-Type':'application/json'},
      body:JSON.stringify({confidence})});
    if (revision === confidenceRevision) {
      els.confidenceStatus.textContent = `已设置${Math.round(confidence * 100)}%，下一检测帧生效`;
      render(state);
    }
  } catch (error) {
    if (revision === confidenceRevision) els.confidenceStatus.textContent = `设置失败：${error.message}`;
  } finally {
    confidenceSending = false;
    if (confidencePending !== null && confidenceTimer === null) sendConfidence();
  }
}
const labels = {stopped:'已停止', loading:'加载模型中', starting_camera:'连接Insight相机中', waiting_camera:'等待相机新帧', running:'推理中', failed:'推理失败'};

// ── 作业交底语音播报 (板端 A311 喇叭) ──
// 后端 /api/briefing/* 直接 pub /rl_briefing/play, 节点没起时由后端按需拉起。
const BRIEFING_LABELS = {elevator:'电梯', forklift:'叉车', lifting:'吊装', warehouse:'仓库', height:'高处'};
const briefingOrder = [];      // 已选场景, 按点选顺序连播
let briefingBusy = false;
let briefingPolling = false;

function sceneTitle(id) { return BRIEFING_LABELS[id] || id; }

function refreshBriefingChips() {
  els.briefScenes?.querySelectorAll('.scene-chip').forEach((chip) => {
    const n = briefingOrder.indexOf(chip.dataset.scene);
    chip.classList.toggle('is-active', n >= 0);
    const orderEl = chip.querySelector('.chip-order');
    if (orderEl) orderEl.textContent = n >= 0 ? String(n + 1) : '';
  });
}

function toggleBriefingScene(scene) {
  if (!scene) return;
  const i = briefingOrder.indexOf(scene);
  if (i >= 0) briefingOrder.splice(i, 1); else briefingOrder.push(scene);
  refreshBriefingChips();
}

/** /rl_briefing/status 原文 → 给操作员看的一行 */
function briefingText(raw) {
  const t = String(raw || '').trim();
  if (!t || t === 'idle') return '就绪';
  if (t === 'stopped') return '已停止';
  if (t.startsWith('playing: ')) {
    const m = t.slice(9).match(/^(\S+)\s*(?:\((\d+\/\d+)\))?$/);
    return m ? `播报中：${sceneTitle(m[1])}${m[2] ? `（${m[2]}）` : ''}` : '播报中';
  }
  if (t.startsWith('done: '))
    return `已播完：${t.slice(6).split(',').map(sceneTitle).join('→')}`;
  if (t.startsWith('not found: ')) return `未找到音频：${t.slice(11)}`;
  if (t.startsWith('wav load failed: ')) return `音频读取失败：${t.slice(17)}`;
  if (t.startsWith('audio open failed')) return '音频设备打开失败（喇叭未接？）';
  if (t.startsWith('audio list: ')) return `可用场景：${t.slice(12)}`;
  return t;
}

function renderBriefing(state) {
  if (!els.briefStatus) return;
  if (!state || state.ok === false) {
    els.briefStatus.textContent = '播报接口不可用';
    return;
  }
  const text = briefingText(state.status);
  els.briefStatus.textContent = state.running === false && (state.status === 'idle' || !state.status)
    ? '播报节点未运行（点播放会自动启动）'
    : text;
  if (els.briefPlay) els.briefPlay.disabled = briefingBusy;
  if (els.briefStop) els.briefStop.disabled = briefingBusy;
}

async function pollBriefing() {
  if (!visible || briefingPolling) return;
  briefingPolling = true;
  try {
    const res = await fetch('/api/briefing/state', {cache:'no-store', signal:AbortSignal.timeout(4000)});
    renderBriefing(await res.json());
  } catch { /* 忽略这一轮 */ }
  finally { briefingPolling = false; }
}

async function sendBriefing(cmd) {
  if (briefingBusy) return;
  briefingBusy = true;
  if (els.briefPlay) els.briefPlay.disabled = true;
  if (els.briefStop) els.briefStop.disabled = true;
  try {
    const res = await fetch('/api/briefing/play', {
      method:'POST', body:cmd, cache:'no-store', signal:AbortSignal.timeout(10000)});
    const data = await res.json().catch(() => null);
    if (!res.ok || !data || !data.ok)
      throw Error((data && data.error) || ('HTTP ' + res.status));
    if (els.briefStatus) {
      els.briefStatus.textContent = cmd === 'stop'
        ? '已请求停止播报'
        : `已发送播放：${briefingOrder.map(sceneTitle).join('→')}${data.started ? '（正在启动播报节点…）' : ''}`;
    }
  } catch (error) {
    if (els.briefStatus) els.briefStatus.textContent = `播报失败：${error.message}`;
  } finally {
    briefingBusy = false;
    pollBriefing();
  }
}

function playBriefing() {
  if (!briefingOrder.length) {
    if (els.briefStatus) els.briefStatus.textContent = '请先点选至少一个交底场景';
    return;
  }
  sendBriefing(briefingOrder.join(','));
}
function stopBriefing() { sendBriefing('stop'); }

async function request(path, options = {}) {
  const response = await fetch(`/api/helmet/${path}`, {...options, cache:'no-store', signal:options.signal || AbortSignal.timeout(12000)});
  const data = await response.json();
  if (!response.ok || !data.ok) throw Error(data.error || '推理接口不可用');
  return data;
}
function render(state) {
  lastState = state;
  if (!confidenceSending && confidencePending === null && confidenceTimer === null
      && Number.isFinite(state.confidence)) showConfidence(state.confidence);
  els.status.textContent = `${labels[state.state] || state.state} · ${state.model_id || ''}`;
  els.detail.textContent = state.error || (state.frame_available
    ? `后端 ${state.backend === 'rknn' ? 'RK3576 NPU' : 'ONNX CPU'} · 输入 ${state.input_size}×${state.input_size} · 整帧 ${state.inference_ms} ms · 实测 ${state.fps} FPS · 结果龄 ${Number(state.frame_age_s).toFixed(1)}s · 图像延迟 ${Number(state.source_latency_s || 0).toFixed(1)}s\n${Object.entries((state.detections || []).reduce((counts, d) => { counts[d.label] = (counts[d.label] || 0) + 1; return counts; }, {})).map(([label, count]) => `${label} ${count}`).join(' · ') || '当前中心区域无检测结果'}\n检测模式仅显示中心正方形叠框画面；香烟检测不等于确认抽烟行为。火焰/烟雾为辅助识别，可能漏检或误报，不替代消防报警系统。`
    : (state.state === 'starting_camera' ? '正在连接Insight校正彩色图像；复用或启动发布服务，保持现有深度设置。' : state.camera_status || '无新鲜检测画面；启动推理将读取Insight彩色图像。'));
  if (state.frame_available && state.camera_status) els.detail.textContent += `\n${state.camera_status}`;
  if (state.frame_available && Number.isFinite(state.applied_confidence))
    els.detail.textContent += `
当前帧置信度阈值 ${Math.round(state.applied_confidence * 100)}%`;
  renderButtons();
}
async function poll() {
  if (!visible || busy || polling || confidenceSending) return;
  const revision = confidenceRevision;
  polling = true;
  const controller = new AbortController();
  stateAbort = controller;
  const timer = setTimeout(() => controller.abort(), 12000);
  try {
    const state = await request('state', {signal:controller.signal});
    if (visible && !busy && !controller.signal.aborted && revision === confidenceRevision) render(state);
  } catch (error) {
    if (visible && !controller.signal.aborted) els.status.textContent = `状态不可用：${error.message}`;
  } finally {
    clearTimeout(timer);
    if (stateAbort === controller) stateAbort = null;
    polling = false;
  }
}
async function command(action) {
  if (busy) return;
  busy = true;
  stateAbort?.abort();
  renderButtons();
  try {
    render(await request(action, {method:'POST', headers:{'Content-Type':'application/json'},
      body:JSON.stringify({model_id:els.model.value})}));
  } catch (error) { els.detail.textContent = `操作失败：${error.message}`; }
  finally { busy = false; renderButtons(); }
}
function renderButtons() {
  els.buttons.forEach(button => {
    const action = button.dataset.helmetAction;
    button.disabled = busy || (action !== 'stop' && !modelsReady)
      || (action === 'start' && ['running','loading','starting_camera','waiting_camera'].includes(lastState?.state));
  });
  els.model.disabled = busy || !modelsReady;
}
export function setHelmetViewVisible(value) {
  visible = !!value;
  if (visible) { poll(); pollBriefing(); } else stateAbort?.abort();
}
export function initHelmetView() {
  els = {model:document.querySelector('#brain-helmet-model'), status:document.querySelector('#brain-helmet-status'),
    detail:document.querySelector('#brain-helmet-detail'), source:document.querySelector('#brain-helmet-source'),
    confidence:document.querySelector('#brain-helmet-confidence'),
    confidenceNumber:document.querySelector('#brain-helmet-confidence-number'),
    confidenceStatus:document.querySelector('#brain-helmet-confidence-status'),
    briefScenes:document.querySelector('#brain-helmet-briefing-scenes'),
    briefStatus:document.querySelector('#brain-helmet-briefing-status'),
    briefPlay:document.querySelector('#brain-helmet-briefing-play'),
    briefStop:document.querySelector('#brain-helmet-briefing-stop'),
    buttons:Array.from(document.querySelectorAll('[data-helmet-action]'))};
  if (!els.model) return;
  els.confidence?.addEventListener('input', changeConfidence);
  els.confidenceNumber?.addEventListener('input', changeConfidence);
  els.buttons.forEach(button => button.addEventListener('click', () => command(button.dataset.helmetAction)));
  els.briefScenes?.querySelectorAll('.scene-chip').forEach(chip =>
    chip.addEventListener('click', () => toggleBriefingScene(chip.dataset.scene)));
  els.briefPlay?.addEventListener('click', playBriefing);
  els.briefStop?.addEventListener('click', stopBriefing);
  setInterval(pollBriefing, 1500);
  renderButtons();
  request('models').then(data => {
    els.model.replaceChildren(...data.models.map(model => {
      const option = document.createElement('option'); option.value = model.id; option.textContent = model.label; return option;
    }));
    modelsReady = data.models.length > 0;
    renderButtons();
    els.source.textContent = data.models.map(model => `${model.label} · ${model.license || '许可待核验'}`).join('\n');
  }).catch(error => { els.status.textContent = `模型列表不可用：${error.message}`; });
  setInterval(poll, 1000);
}
