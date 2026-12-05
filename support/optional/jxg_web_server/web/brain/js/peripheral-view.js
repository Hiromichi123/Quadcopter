/**
 * 外设状态页签：扬声器 / 麦克风 / 雷达 / 摄像头。
 *
 * 数据链路：GET /api/peripherals/state（web_server 进程内聚合，与其它 /api 接口同一套鉴权）
 *   speaker    A311 USB 音频播放子流状态 + briefing_player 进程 + 最近播报场景
 *   microphone 同一张卡的录音子流状态 + asr_node 进程
 *   lidar      /livox/lidar 帧率与时效 + end1 网口载波
 *   cameras    彩色 + 两路红外的采集缓冲状态
 *
 * 只在页签可见时轮询（2s），隐藏时立即停掉，避免后台持续请求。
 */
let visible = false;
let timer = 0;
let els = {};
const POLL_MS = 2000;

function el(id) { return document.querySelector('#' + id); }

const esc = (v) => String(v ?? '').replace(/[&<>"']/g, (c) => (
  {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));

function fmtAge(v) {
  if (v === null || v === undefined || Number.isNaN(Number(v))) return '—';
  return Number(v).toFixed(2) + ' s';
}

function card(name, state, tone, rows) {
  const dot = tone ? `<i class="peripheral-dot ${tone}"></i>` : '';
  const body = rows.map(([k, v]) => (
    `<div class="peripheral-row"><span>${esc(k)}</span><b>${esc(v)}</b></div>`)).join('');
  return `<article class="peripheral-card">`
    + `<div class="peripheral-head"><span class="peripheral-name">${esc(name)}</span>`
    + `<span class="peripheral-state">${dot}${esc(state)}</span></div>${body}</article>`;
}

function speakerCard(s) {
  if (!s || !s.present) return card('扬声器', '未检测到 A311', 'is-bad',
    [['设备', '—'], ['音频状态', '—']]);
  const playing = !!s.playing;
  const raw = String(s.briefing || '');
  // 播报节点 2Hz 心跳固定发 idle，不是"最近一次播报"的时间
  const idleHeartbeat = raw === '' || raw === 'idle';
  const brief = idleHeartbeat ? '空闲' : raw.replace(/^playing:\s*/, '播放中：');
  const state = playing ? '播放中' : (s.player ? '空闲 · 播报节点在运行' : '空闲');
  return card('扬声器', state, playing ? 'is-ok' : '', [
    ['设备', s.device || 'A311'],
    ['ALSA 状态', s.alsa || 'closed'],
    ['播报节点', s.player ? '运行中' : '未运行'],
    ['最近播报', brief],
    ['播报距今', idleHeartbeat ? '—' : fmtAge(s.briefing_age_s)],
  ]);
}

function micCard(m) {
  if (!m || !m.present) return card('麦克风', '未检测到 A311', 'is-bad',
    [['设备', '—'], ['音频状态', '—']]);
  const cap = !!m.capturing;
  return card('麦克风', cap ? '录音中' : '空闲', cap ? 'is-ok' : '', [
    ['设备', m.device || 'A311'],
    ['ALSA 状态', m.alsa || 'closed'],
    ['ASR 节点', m.asr ? '运行中' : '未运行'],
  ]);
}

function lidarCard(l) {
  if (!l) return card('雷达', '无数据', 'is-bad', []);
  const fresh = l.cloud_age_s !== null && Number(l.cloud_age_s) <= 2;
  let state = '离线', tone = 'is-bad';
  if (fresh) { state = '在线'; tone = 'is-ok'; }
  else if (l.carrier === true) { state = '网口有载波 · 无点云'; tone = 'is-warn'; }
  const carrier = l.carrier === null || l.carrier === undefined
    ? '—' : (l.carrier ? '有载波' : '无载波');
  return card('雷达', state, tone, [
    ['点云帧率', Number(l.hz || 0).toFixed(1) + ' Hz'],
    ['累计帧数', String(l.frames ?? 0)],
    ['点云时延', fmtAge(l.cloud_age_s)],
    ['位姿时延', fmtAge(l.pose_age_s)],
    [String(l.link || 'end1') + ' 网口', carrier],
  ]);
}

function cameraCard(item) {
  const d = item.detail || {};
  const running = d.state === 'running';
  const rows = [];
  if (d.width && d.height) rows.push(['分辨率', `${d.width}×${d.height}`]);
  if (d.camera_source) rows.push(['来源', d.camera_source]);
  rows.push(['帧时延', fmtAge(d.frame_age_s)]);
  if (!running && d.error) rows.push(['提示', d.error]);
  return card(item.label || ('摄像头 ' + item.cam),
    running ? '采集中' : '未就绪', running ? 'is-ok' : 'is-warn', rows);
}

function render(data) {
  if (!els.grid) return;
  els.grid.innerHTML = speakerCard(data.speaker)
    + micCard(data.microphone)
    + lidarCard(data.lidar);
  if (els.cameras) {
    const cams = Array.isArray(data.cameras) ? data.cameras : [];
    els.cameras.innerHTML = cams.length
      ? cams.map(cameraCard).join('')
      : '<article class="peripheral-card"><span class="peripheral-name">无摄像头数据</span></article>';
  }
  if (els.updated) {
    els.updated.textContent = '更新于 ' + new Date().toLocaleTimeString('zh-CN', {hour12: false});
  }
}

async function refresh() {
  if (!visible) return;
  try {
    const res = await fetch('/api/peripherals/state', {
      cache: 'no-store',
      signal: AbortSignal.timeout(8000),
    });
    const data = await res.json().catch(() => null);
    if (!res.ok || !data || !data.ok)
      throw Error((data && data.error) || ('HTTP ' + res.status));
    render(data);
  } catch (error) {
    if (els.updated) els.updated.textContent = '读取失败：' + (error.message || error);
  }
}

export function initPeripheralView() {
  els = {
    grid: el('brain-peripherals-grid'),
    cameras: el('brain-peripherals-cameras'),
    updated: el('brain-peripherals-updated'),
  };
}

export function setPeripheralViewVisible(value) {
  visible = !!value;
  clearInterval(timer);
  timer = 0;
  if (!visible) return;
  refresh();
  timer = setInterval(refresh, POLL_MS);
}
