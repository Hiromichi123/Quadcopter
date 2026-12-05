/**
 * dog_node · 网页驱动页签。
 *
 * 职责：
 *  - 生命周期状态（phase/pid/source/日志/错误）与启停、重启
 *  - 任务进度（/api/mission/state 里的 /dog/mission_status 缓存）
 *  - 前置条件（ROS 就绪、导航位姿新鲜度、安全模式）
 *  - 急停：直接向 /api/mission/cmd 发 abort，无需二次确认
 *  - 最近日志（/api/debug/log target=dog）
 *
 * 与 SLAM 页签不同：本页签不切换中央视图，避免打断当前查看的内容。
 */

const els = {};
let visible = false;
let stateTimer = 0;
let missionTimer = 0;
let poseTimer = 0;
let logTimer = 0;
let busy = false;

let dogState = {};
let mission = null;
let missionStale = true;
let pose = null;
let rosReady = false;
let logOffset = 0;
let logPid = 0;

function el(id) {
  return document.querySelector('#' + id);
}

function fmtTime(value) {
  return value || '—';
}

export function initDogView() {
  els.badge = el('brain-dog-badge');
  els.msg = el('brain-dog-msg');
  els.pid = el('brain-dog-pid');
  els.started = el('brain-dog-started');
  els.logsize = el('brain-dog-logsize');
  els.error = el('brain-dog-error');
  els.pre = el('brain-dog-pre');
  els.ros = el('brain-dog-ros');
  els.pose = el('brain-dog-pose');
  els.safety = el('brain-dog-safety');
  els.name = el('brain-dog-mission-name');
  els.phase = el('brain-dog-mission-phase');
  els.step = el('brain-dog-mission-step');
  els.elapsed = el('brain-dog-mission-elapsed');
  els.prompt = el('brain-dog-prompt');
  els.start = el('brain-dog-start');
  els.stop = el('brain-dog-stop');
  els.restart = el('brain-dog-restart');
  els.estop = el('brain-dog-estop');
  els.openMission = el('brain-dog-open-mission');
  els.log = el('brain-dog-log');
  if (!els.start) return;

  els.start.addEventListener('click', startDog);
  els.stop.addEventListener('click', stopDog);
  els.restart.addEventListener('click', restartDog);
  els.estop.addEventListener('click', emergencyStop);
  els.openMission?.addEventListener('click', () => el('brain-mission-tab')?.click());
}

export function setDogViewVisible(next) {
  visible = !!next;
  clearInterval(stateTimer);
  clearInterval(missionTimer);
  clearInterval(poseTimer);
  clearInterval(logTimer);
  stateTimer = missionTimer = poseTimer = logTimer = 0;
  if (!visible) return;
  pollState();
  pollMission();
  pollPose();
  pollLog();
  stateTimer = setInterval(pollState, 2000);
  missionTimer = setInterval(pollMission, 2000);
  poseTimer = setInterval(pollPose, 2000);
  logTimer = setInterval(pollLog, 1000);
}

function setMsg(text) {
  if (els.msg) els.msg.textContent = text || '';
}

async function startDog() {
  if (busy) return;
  const reason = startBlockedReason();
  if (reason) {
    setMsg(reason);
    return;
  }
  busy = true;
  renderButtons();
  setMsg('正在启动 dog_node…');
  try {
    const res = await fetch('/api/debug/start', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ target: 'dog' }),
    });
    const obj = await res.json().catch(() => null);
    if (!res.ok || !obj || !obj.ok) {
      throw Error((obj && obj.error) || ('HTTP ' + res.status));
    }
    logOffset = 0;
    if (els.log) els.log.textContent = '';
    setMsg(`已启动（pid ${obj.pid}），等待任务下发`);
  } catch (error) {
    setMsg(`启动被拒：${error.message}`);
  } finally {
    busy = false;
    pollState();
  }
}

async function stopDog(skipConfirm = false) {
  if (busy) return;
  if (!skipConfirm && missionActive()) {
    const ok = window.confirm('任务正在进行，停止 dog_node 会中断任务并让狗收尾，确定继续？');
    if (!ok) return;
  }
  busy = true;
  renderButtons();
  setMsg('正在停止 dog_node…');
  try {
    const res = await fetch('/api/debug/stop', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ target: 'dog' }),
    });
    const obj = await res.json().catch(() => null);
    if (!res.ok || !obj || !obj.ok) {
      throw Error((obj && obj.error) || ('HTTP ' + res.status));
    }
    setMsg(obj.already_stopped ? 'dog_node 已不在运行' : '停止中…');
  } catch (error) {
    setMsg(`停止被拒：${error.message}`);
  } finally {
    busy = false;
    pollState();
  }
}

async function restartDog() {
  if (busy) return;
  if (missionActive()) {
    const ok = window.confirm('任务正在进行，重启会中断任务且不会自动恢复，确定继续？');
    if (!ok) return;
  }
  await stopDog(true);
  setMsg('等待 dog_node 退出…');
  for (let i = 0; i < 30; i += 1) {
    await sleep(600);
    await pollState();
    if (!dogState.running) break;
  }
  if (dogState.running) {
    setMsg('停止超时，未重启；请查看日志');
    return;
  }
  await startDog();
}

async function emergencyStop() {
  setMsg('已发送急停（abort）');
  try {
    const res = await fetch('/api/mission/cmd', {
      method: 'POST',
      body: 'abort',
      signal: AbortSignal.timeout(4000),
    });
    if (!res.ok) throw Error('HTTP ' + res.status);
    setMsg('急停已发送：dog_node 将停速并收尾');
  } catch (error) {
    setMsg(`急停发送失败：${error.message}`);
  }
}

function sleep(ms) {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

function missionActive() {
  return !!mission && ['running', 'waiting_confirm'].includes(mission.phase);
}

function startBlockedReason() {
  if (!rosReady) return '请先启动 ROS 通信（调试页或顶栏）';
  if (!pose || pose.fresh === false) return '导航位姿不可用，请先启动 SLAM';
  return '';
}

async function pollState() {
  if (!visible) return;
  try {
    const res = await fetch('/api/debug/state', { cache: 'no-store' });
    const obj = await res.json();
    if (!obj || !obj.ok || !obj.targets) return;
    rosReady = !!(obj.targets.ros && obj.targets.ros.ready);
    dogState = obj.targets.dog || {};
    renderState();
  } catch {
    /* 服务重启空窗，忽略这一轮 */
  }
}

async function pollMission() {
  if (!visible) return;
  try {
    const res = await fetch('/api/mission/state', { cache: 'no-store' });
    const obj = await res.json();
    // 该接口返回 {ts, origin, status}，没有 ok 字段；status 为 null 表示狗端未上线
    if (!obj || typeof obj !== 'object') return;
    const st = obj.status && obj.status.data ? obj.status.data : null;
    const ts = obj.status && Number(obj.status.ts) ? Number(obj.status.ts) : 0;
    mission = st;
    missionStale = !st || !ts || (Date.now() / 1000 - ts) > 3;
    renderMission();
  } catch {
    missionStale = true;
    renderMission();
  }
}

async function pollPose() {
  if (!visible) return;
  try {
    const res = await fetch('/api/slam/pose', {
      cache: 'no-store',
      signal: AbortSignal.timeout(3000),
    });
    const obj = await res.json();
    pose = res.ok && obj && obj.ok ? obj : null;
  } catch {
    pose = null;
  }
  renderPreconditions();
}

async function pollLog() {
  if (!visible || !els.log) return;
  try {
    const res = await fetch(`/api/debug/log?target=dog&offset=${logOffset}`, {
      cache: 'no-store',
      signal: AbortSignal.timeout(4000),
    });
    if (!res.ok) return;
    const obj = await res.json();
    if (!obj || !obj.ok) return;
    if (dogState.pid && dogState.pid !== logPid) {
      logPid = dogState.pid;
      logOffset = 0;
      els.log.textContent = '';
      return;
    }
    logOffset = Number(obj.offset) || logOffset;
    if (!obj.text) return;
    const clean = obj.text
      .replace(/\x1b\[[0-9;]*[A-Za-z]|\x1b\][^\x07\x1b]*(?:\x07|\x1b\\)/g, '')
      .replace(/\r/g, '');
    if (!clean) return;
    els.log.textContent += clean;
    const lines = els.log.textContent.split('\n');
    if (lines.length > 60) {
      els.log.textContent = `…(仅保留最近 60 行)\n${lines.slice(-60).join('\n')}`;
    }
    els.log.scrollTop = els.log.scrollHeight;
  } catch {
    /* 忽略这一轮 */
  }
}

function renderState() {
  const st = dogState || {};
  const running = !!st.running;
  const stopping = !!st.stopping;
  if (els.badge) {
    if (stopping) {
      els.badge.textContent = '停止中…';
      els.badge.classList.remove('is-on');
      els.badge.classList.add('is-ext');
    } else if (running) {
      els.badge.textContent = `运行中${st.ready ? ' · 就绪' : ' · 启动中'}`;
      els.badge.classList.toggle('is-on', st.source === 'page');
      els.badge.classList.toggle('is-ext', st.source !== 'page');
    } else {
      els.badge.textContent = '未运行';
      els.badge.classList.remove('is-on', 'is-ext');
    }
  }
  if (els.pid) els.pid.textContent = st.pid ? String(st.pid) : '—';
  if (els.started) els.started.textContent = fmtTime(st.started_at);
  if (els.logsize) {
    els.logsize.textContent = st.log_size ? `${(st.log_size / 1024).toFixed(1)} KB` : '—';
  }
  if (els.error) {
    els.error.hidden = !st.error;
    els.error.textContent = st.error || '';
  }
  renderPreconditions();
  renderButtons();
}

function renderPreconditions() {
  if (els.ros) {
    els.ros.textContent = rosReady ? '就绪' : '未就绪';
  }
  if (els.pose) {
    const fresh = !!pose && pose.fresh !== false;
    const hz = Number(pose?.hz);
    els.pose.textContent = fresh && hz > 0 ? `${hz.toFixed(1)} Hz` : '无';
  }
  if (els.safety) {
    els.safety.textContent = mission?.safety_mode || '—';
  }
  const ready = rosReady && !!pose && pose.fresh !== false;
  els.pre?.classList.toggle('is-stale', !ready);
  // 位姿/ROS 状态变化会影响启动按钮是否可用：这里同步刷新一次
  renderButtons();
}

function renderMission() {
  const st = missionStale ? null : mission;
  const labels = {
    idle: '空闲 · 待任务',
    running: '执行中',
    waiting_confirm: '等待确认',
    done: '已完成',
    failed: '失败',
    aborted: '已中止',
    rejected: '已拒绝',
  };
  if (els.name) els.name.textContent = st?.name || (missionStale ? '狗端未上线' : '—');
  if (els.phase) els.phase.textContent = st ? (labels[st.phase] || st.phase || '—') : '—';
  if (els.step) {
    els.step.textContent = st && Number.isFinite(Number(st.index)) && Number(st.total) > 0
      ? `${st.index}/${st.total}`
      : '—';
  }
  if (els.elapsed) {
    els.elapsed.textContent = st && Number.isFinite(Number(st.elapsed_s))
      ? `${Math.floor(Number(st.elapsed_s))}s`
      : '—';
  }
  if (els.prompt) {
    const waiting = st && st.phase === 'waiting_confirm';
    els.prompt.hidden = !waiting;
    els.prompt.textContent = waiting ? (st.prompt || '狗端暂停，等待「继续/放弃」') : '';
  }
  renderPreconditions();
  renderButtons();
}

function renderButtons() {
  const running = !!dogState.running;
  const stopping = !!dogState.stopping;
  const pageOwned = dogState.source === 'page';
  if (els.start) {
    const reason = startBlockedReason();
    els.start.disabled = busy || running || stopping || !!reason;
    els.start.title = reason;
  }
  if (els.stop) {
    els.stop.disabled = busy || !running || stopping || !pageOwned;
    els.stop.title = running && !pageOwned ? '手工启动的实例，本页不代为停止' : '';
  }
  if (els.restart) {
    els.restart.disabled = busy || !running || stopping || !pageOwned;
  }
  // 急停始终可用：没有任务时发送 abort 也不会产生动作
  if (els.estop) els.estop.disabled = false;
}
