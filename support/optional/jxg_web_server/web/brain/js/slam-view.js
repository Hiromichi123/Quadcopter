/**
 * SLAM · Point-LIO 页签。
 *
 * 职责：
 *  - 展示生命周期状态（phase/ready/pid/模式/错误/日志大小）
 *  - 启停与重启（start 支持「保存几何地图」「彩色重建」两个开关）
 *  - 镜像中央点云视图里的导航位姿与录制状态
 *
 * 中央视图固定为 lidar：点云渲染与录制按钮由 lidar-view 提供；
 * 本模块通过板端 /api/slam/pose 拉取导航位姿，刷新页签摘要与画布 HUD。
 */

const els = {};
let visible = false;
let stateTimer = 0;
let poseTimer = 0;
let busy = false;
let rosReady = false;
let poseData = null;

function el(id) {
  return document.querySelector('#' + id);
}

function setMsg(text) {
  if (els.msg) els.msg.textContent = text || '';
}

export function initSlamView() {
  els.badge = el('brain-slam-badge');
  els.msg = el('brain-slam-msg');
  els.start = el('brain-slam-start');
  els.stop = el('brain-slam-stop');
  els.restart = el('brain-slam-restart');
  els.mapping = el('brain-slam-mapping');
  els.reconstruction = el('brain-slam-reconstruction');
  els.mode = el('brain-slam-mode');
  els.pid = el('brain-slam-pid');
  els.started = el('brain-slam-started');
  els.logsize = el('brain-slam-logsize');
  els.error = el('brain-slam-error');
  els.rec = el('brain-slam-rec');
  els.poseRow = el('brain-slam-pose');
  els.poseX = el('brain-slam-pose-x');
  els.poseY = el('brain-slam-pose-y');
  els.poseZ = el('brain-slam-pose-z');
  els.poseYaw = el('brain-slam-pose-yaw');
  els.poseHz = el('brain-slam-pose-hz');
  els.openMaps = el('brain-slam-open-maps');
  if (!els.start) return;

  els.start.addEventListener('click', startSlam);
  els.stop.addEventListener('click', stopSlam);
  els.restart.addEventListener('click', restartSlam);
  els.openMaps?.addEventListener('click', () => el('brain-maps-tab')?.click());
}

export function setSlamViewVisible(next) {
  visible = !!next;
  clearInterval(stateTimer);
  clearInterval(poseTimer);
  stateTimer = poseTimer = 0;
  if (!visible) {
    poseData = null;
    return;
  }
  pollState();
  pollRecording();
  pollPose();
  stateTimer = setInterval(() => { pollState(); pollRecording(); }, 2000);
  poseTimer = setInterval(pollPose, 250);
}

/**
 * 位姿走板端接口，不再经 rosbridge：
 * rosbridge 的 RELIABLE 读端会堵住发布端的 KEEP_LAST 队列（位姿过一会儿就不动）。
 */
async function pollPose() {
  if (!visible) return;
  try {
    const res = await fetch('/api/slam/pose', {
      cache: 'no-store',
      signal: AbortSignal.timeout(3000),
    });
    const obj = await res.json();
    poseData = res.ok && obj && obj.ok ? obj : null;
  } catch {
    poseData = null;
  }
  renderPose();
}

async function startSlam() {
  if (busy) return;
  busy = true;
  renderButtons();
  setMsg('正在启动 SLAM…');
  try {
    const res = await fetch('/api/debug/start', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        target: 'slam',
        reconstruction: !!els.reconstruction?.checked,
        slam_mapping: !!els.mapping?.checked,
      }),
    });
    const obj = await res.json().catch(() => null);
    if (!res.ok || !obj || !obj.ok) {
      throw Error((obj && obj.error) || ('HTTP ' + res.status));
    }
    setMsg(`已启动（pid ${obj.pid}），建图保存时停止会先导出 PCD`);
  } catch (error) {
    setMsg(`启动被拒：${error.message}`);
  } finally {
    busy = false;
    pollState();
  }
}

async function stopSlam() {
  if (busy) return;
  busy = true;
  renderButtons();
  setMsg('正在停止 SLAM（雷达驱动继续运行）…');
  try {
    const res = await fetch('/api/debug/stop', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ target: 'slam' }),
    });
    const obj = await res.json().catch(() => null);
    if (!res.ok || !obj || !obj.ok) {
      throw Error((obj && obj.error) || ('HTTP ' + res.status));
    }
    setMsg(obj.already_stopped ? 'SLAM 已不在运行' : '停止中，建图模式下需等待 PCD 导出');
  } catch (error) {
    setMsg(`停止被拒：${error.message}`);
  } finally {
    busy = false;
    pollState();
  }
}

async function restartSlam() {
  if (busy) return;
  if (!window.confirm('重启 SLAM 会中断当前导航并重新初始化定位，确定继续？')) return;
  busy = true;
  renderButtons();
  setMsg('正在重启 SLAM…');
  try {
    const res = await fetch('/api/debug/slam/restart', { method: 'POST' });
    const obj = await res.json().catch(() => null);
    if (!res.ok || !obj || !obj.ok) {
      throw Error((obj && obj.error) || ('HTTP ' + res.status));
    }
    setMsg('已发出重启请求');
  } catch (error) {
    setMsg(`重启失败：${error.message}`);
  } finally {
    busy = false;
    pollState();
  }
}

async function pollState() {
  if (!visible) return;
  try {
    const res = await fetch('/api/debug/state', { cache: 'no-store' });
    const obj = await res.json();
    if (!obj || !obj.ok || !obj.targets) return;
    rosReady = !!obj.targets.ros?.ready;
    renderState(obj.targets.slam || {});
  } catch { /* 服务重启空窗，忽略这一轮 */ }
}

function renderState(st) {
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
  if (els.mode) {
    els.mode.textContent = '导航' +
      (st.slam_mapping ? ' + 建图保存' : '') +
      (st.reconstruction ? ' + 彩色重建' : '');
  }
  if (els.pid) els.pid.textContent = st.pid ? String(st.pid) : '—';
  if (els.started) els.started.textContent = st.started_at || '—';
  if (els.logsize) {
    els.logsize.textContent = st.log_size ? `${(st.log_size / 1024).toFixed(1)} KB` : '—';
  }
  if (els.error) {
    els.error.hidden = !st.error;
    els.error.textContent = st.error || '';
  }
  const locked = running || stopping;
  if (els.mapping) {
    els.mapping.disabled = locked;
    if (running) els.mapping.checked = !!st.slam_mapping;
  }
  if (els.reconstruction) {
    els.reconstruction.disabled = locked;
    if (running) els.reconstruction.checked = !!st.reconstruction;
  }
  renderButtons(st);
}

function renderButtons(st = {}) {
  const running = !!st.running;
  const stopping = !!st.stopping;
  const pageOwned = st.source === 'page';
  if (els.start) {
    els.start.disabled = busy || running || stopping || !rosReady;
    els.start.title = !rosReady ? '请先在「调试 → ROS 通信」启动 ROS' : '';
  }
  if (els.stop) {
    els.stop.disabled = busy || !running || stopping || !pageOwned;
    els.stop.title = running && !pageOwned ? '手工启动的实例，本页不代为停止' : '';
  }
  if (els.restart) {
    els.restart.disabled = busy || !running || stopping || !pageOwned;
  }
}

async function pollRecording() {
  if (!visible || !els.rec) return;
  try {
    const res = await fetch('/api/slam-record/state', {
      cache: 'no-store',
      signal: AbortSignal.timeout(6000),
    });
    const result = await res.json();
    if (!res.ok || !result.ok) throw Error(result.error || '录制接口不可用');
    const state = result.state || 'idle';
    const labels = {
      idle: '未录制 · 在中央画布点「开始录制地图」定义保存窗口',
      starting: '录制开始中 · 等待有效点云',
      recording: `录制中 · ${Math.floor(result.elapsed_s || 0)}s · ${result.frames || 0} 帧`,
      saving: '保存中 · 正在导出 PCD，导航继续运行',
      saved: `已保存${result.pcd_path ? ' · ' + result.pcd_path : ''}`,
      empty: '未保存：录制窗口内没有有效点云',
      failed: `录制失败：${result.error || '查看录制日志'}`,
    };
    els.rec.textContent = labels[state] || `录制状态：${state}`;
    els.rec.classList.toggle('is-recording', state === 'starting' || state === 'recording');
  } catch (error) {
    els.rec.textContent = `录制状态不可用：${error.message}`;
  }
}

/**
 * 导航位姿同时写两处：页签内的摘要，以及中央点云视图的 HUD。
 * 数据来自 /api/slam/pose（板端订阅 /lidar_data），frequency 由板端统计。
 */
function renderPose() {
  if (!visible || !els.poseRow) return;
  const fresh = !!poseData && poseData.fresh !== false;
  const fmt = (v) => (Number.isFinite(v) ? v.toFixed(2) : '-');
  const hz = Number(poseData?.hz);
  const hzText = fresh && Number.isFinite(hz) && hz > 0 ? `${hz.toFixed(1)} Hz` : '—';
  const write = (id, text) => {
    const node = el(id);
    if (node) node.textContent = text;
  };
  write('brain-slam-pose-x', fmt(poseData?.x));
  write('brain-slam-pose-y', fmt(poseData?.y));
  write('brain-slam-pose-z', fmt(poseData?.z));
  write('brain-slam-pose-yaw', fmt(poseData?.yaw));
  write('brain-slam-pose-hz', hzText);

  write('brain-lidar-pose-x', fmt(poseData?.x));
  write('brain-lidar-pose-y', fmt(poseData?.y));
  write('brain-lidar-pose-z', fmt(poseData?.z));
  write('brain-lidar-pose-yaw', fmt(poseData?.yaw));
  write('brain-lidar-pose-hz', hzText);

  els.poseRow.classList.toggle('is-stale', !fresh);
  el('brain-lidar-pose-hud')?.classList.toggle('is-stale', !fresh);
}
