// Camera telemetry uses receiver time; header stamps describe the source frame only.
const MAX_AGE_MS = 2000;
const AXES = ['x', 'y', 'z'];
export const numberText = (value, digits = 3) => Number.isFinite(value) ? value.toFixed(digits) : '—';
export function attitude(quaternion, unavailable = false) {
  if (unavailable || !quaternion) return null;
  const values = ['w', ...AXES].map(key => quaternion[key]);
  if (!values.every(Number.isFinite)) return null;
  const norm = Math.hypot(...values);
  if (norm < 1e-8) return null;
  const [w, x, y, z] = values.map(value => value / norm);
  return { q: {w, x, y, z}, rpy: {
    x: Math.atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y)) * 180 / Math.PI,
    y: Math.asin(Math.max(-1, Math.min(1, 2 * (w*y - z*x)))) * 180 / Math.PI,
    z: Math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z)) * 180 / Math.PI,
  }};
}
export function createTelemetry() {
  return Object.fromEntries(['imu', 'vio', 'status'].map(key => [key, {message: null, at: null, times: []}]));
}
export function receiveTelemetry(state, key, message, now) {
  const stream = state[key];
  stream.message = message;
  stream.at = now;
  stream.times.push(now);
  stream.times = stream.times.filter(time => now - time <= 2000).slice(-1000);
}
export function resetTelemetry(state) {
  Object.assign(state, createTelemetry());
}
export function streamInfo(stream, online, now) {
  const age = stream.at == null ? null : Math.max(0, now - stream.at);
  const fresh = online && age != null && age < MAX_AGE_MS;
  const times = stream.times.filter(time => now - time <= 2000);
  const interval = times.length > 1 ? times.at(-1) - times[0] : 0;
  return { fresh, age, hz: fresh && interval > 0 ? (times.length - 1) * 1000 / interval : null };
}
export function renderTelemetry(state, online, now, set) {
  const imu = streamInfo(state.imu, online, now), vio = streamInfo(state.vio, online, now);
  const status = streamInfo(state.status, online, now);
  set('camera-telemetry-status', `相机 IMU：${imu.fresh ? '实时' : '无数据 / 已过期'} · VIO：${vio.fresh ? '实时' : '无数据 / 已过期'}`);
  for (const [key, info] of [['imu', imu], ['vio', vio], ['status', status]]) {
    set(`cam-${key}-hz`, info.hz == null ? '—' : `${numberText(info.hz, 1)} Hz`);
    set(`cam-${key}-age`, info.age == null ? '—' : `${numberText(info.age / 1000, 2)} s${info.fresh ? '' : ' · 已过期'}`);
    if (key !== 'status') set(`cam-${key}-frame`, info.fresh ? state[key].message?.header?.frame_id || '—' : '—');
  }
  const message = imu.fresh ? state.imu.message : null;
  for (const axis of AXES) {
    set(`cam-acc-${axis}`, numberText(message?.linear_acceleration?.[axis]));
    set(`cam-gyr-${axis}`, numberText(message?.angular_velocity?.[axis]));
    const velocity = message?.angular_velocity?.[axis];
    set(`cam-gyr-${axis}-d`, numberText(Number.isFinite(velocity) ? velocity * 180 / Math.PI : NaN, 1));
  }
  const imuAttitude = attitude(message?.orientation, message?.orientation_covariance?.[0] === -1);
  set('cam-imu-attitude-note', !imu.fresh ? '无数据 / 已过期' : imuAttitude ? '有效 IMU 姿态 · RPY 为四元数换算' : '未提供有效姿态');
  const pose = vio.fresh ? (state.vio.message?.pose?.pose || state.vio.message?.pose) : null;
  const vioAttitude = attitude(pose?.orientation);
  for (const [kind, rotation] of [['imu', imuAttitude], ['vio', vioAttitude]]) {
    for (const key of ['w', ...AXES]) set(`cam-${kind}-q-${key}`, numberText(rotation?.q[key], 4));
    for (const axis of AXES) set(`cam-${kind}-rpy-${axis}`, numberText(rotation?.rpy[axis], 1));
  }
  for (const axis of AXES) set(`cam-vio-${axis}`, numberText(pose?.position?.[axis]));
  set('cam-vio-attitude-note', !vio.fresh ? '无数据 / 已过期' : vioAttitude ? 'RPY 为 VIO 四元数换算' : '未提供有效姿态');
  // Keep the original ID for consumers that still read the legacy summary.
  set('cam-vio-q', vioAttitude ? ['w', ...AXES].map(key => `${key}=${numberText(vioAttitude.q[key], 4)}`).join(' ') : '—');
  set('cam-vio-status-text', status.fresh ? state.status.message || '等待状态' : '无数据 / 已过期');
}
export function renderCapture(data, set) {
  set('cam-capture-state', data?.state || '未知');
  set('cam-capture-error', data?.error || '—');
  set('cam-capture-available', data?.frame_available === true ? '有图像' : '无图像');
  set('cam-capture-age', Number.isFinite(data?.frame_age_s) && data.frame_age_s >= 0 ? `${numberText(data.frame_age_s, 2)} s` : '—');
  set('cam-capture-size', Number.isFinite(data?.width) && Number.isFinite(data?.height) ? `${data.width} × ${data.height}` : '—');
  set('cam-capture-frame', typeof data?.frame_id === 'number' || typeof data?.frame_id === 'string' ? String(data.frame_id) : '—');
}
export function createCapturePoller(render, options = {}) {
  const request = options.fetch || ((...args) => fetch(...args));
  const schedule = options.setTimeout || setTimeout;
  const cancel = options.clearTimeout || clearTimeout;
  let active = false, epoch = 0, timer = null, controller = null;
  async function poll(generation) {
    if (!active || generation !== epoch) return;
    const current = new AbortController();
    controller = current;
    const timeout = schedule(() => current.abort(), 3000);
    try {
      const response = await request('/api/camera/state', {cache: 'no-store', signal: current.signal});
      const data = await response.json();
      if (!response.ok || !data || typeof data !== 'object') throw new Error('相机状态接口不可用');
      if (active && generation === epoch && !current.signal.aborted) render(data);
    } catch (error) {
      if (active && generation === epoch) render({state: '不可用', error: error.name === 'AbortError' ? '相机状态请求超时' : error.message, frame_available: false});
    } finally {
      cancel(timeout);
      if (controller === current) controller = null;
      if (active && generation === epoch) timer = schedule(() => poll(generation), 2000);
    }
  }
  return {
    setVisible(visible) {
      if (!!visible === active) return;
      active = !!visible;
      epoch++;
      if (timer != null) cancel(timer);
      timer = null;
      controller?.abort();
      controller = null;
      if (active) poll(epoch);
    },
  };
}
