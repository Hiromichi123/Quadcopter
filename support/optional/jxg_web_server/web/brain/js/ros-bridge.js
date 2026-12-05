/**
 * brain ROS 数据通道(单连接方案)。
 *
 * 不再自建 rosbridge WebSocket,而是复用上层原生桥 js/ros-bridge.js 的同一条
 * /ws 连接:rosbridge 协议帧(含 "op")由 C++ web_server 分流到内部
 * rosbridge(127.0.0.1:9090),回包原样透传。浏览器全程只有一条 WS,
 * /ws 断开即遥测与传感器数据同时停止。
 *
 * 生命周期:
 *   connectRos() → 等原生 /ws online → 创建协议客户端并发出订阅
 *   (首条 op 帧触发 C++ 惰性连接上游,握手成功即转发)
 *   收到 rb_status up → 'online';rb_status down → 订阅作废、状态 'error'
 *   disconnectRos() 只退订 brain 订阅并 detach,绝不断开共享的原生连接
 *   (原生连接由页面顶部连接框与自动重连管理)。
 */
import { ROSLIB } from './roslib-shim.js?v=2026110303';
import { ROS_URL_DEFAULT as NATIVE_ROS_URL_DEFAULT, getRosUrl as getNativeRosUrl, getStatusSnapshot as getNativeStatusSnapshot, addStatusListener as addNativeStatusListener, addRbStatusListener } from '../../js/ros-bridge.js?v=2026110303';

// 对外展示的连接地址:与原生桥同源同一条 /ws
export const ROS_URL_DEFAULT = NATIVE_ROS_URL_DEFAULT;
export let connectionStatus = 'offline';
/** rosbridge 上游状态:'unknown' | 'up' | 'down'(数据灯用) */
export let rbStatus = 'unknown';
let ros = null;               // 当前协议客户端实例(attach 到 rb down/断开)
let brainDetached = true;     // true=brain 未请求连接(初始/手动断开态)
let connectWaiters = [];      // connectRos 待决 Promise
const listeners = new Map();
const subscriptions = new Map();
const desired = { camera: null, telemetry: false, lidar: false, frames: false, lidarSource: 'raw' };
const sensorQos = { reliability: 'best_effort', durability: 'volatile', history: 'keep_last', depth: 2 };
const emit = (key, value) => { for (const fn of listeners.get(key) || []) fn(value); };
function listen(key, fn) {
  if (!listeners.has(key)) listeners.set(key, new Set());
  listeners.get(key).add(fn);
  return () => listeners.get(key).delete(fn);
}
function status(value) { connectionStatus = value; emit('status', { connectionStatus: value, rbStatus }); }
export const getRosClient = () => (connectionStatus === 'online' ? ros : null);
export const getStatusSnapshot = () => ({ connectionStatus, rbStatus });
/** 传输层由原生桥统一管理(页面顶部连接框);brain 侧不再单独改地址 */
export const setRosUrl = () => {};
export const addStatusListener = fn => { const remove = listen('status', fn); fn({ connectionStatus, rbStatus }); return remove; };
export const addCameraFrameListener = fn => listen('camera', fn);
export const addCameraImuListener = fn => listen('cameraImu', fn);
export const addCameraVioListener = fn => listen('cameraVio', fn);
export const addCameraVioStatusListener = fn => listen('cameraStatus', fn);
export const addLidarFrameListener = fn => listen('frame', fn);
export const addLidarImuListener = fn => listen('lidarImu', fn);
export const addLidarRecStatusListener = fn => listen('record', fn);

function subscribe(key, enabled, topic, type, callback, throttle = 100) {
  if (subscriptions.has(key) && (!enabled || !ros)) {
    try { subscriptions.get(key).unsubscribe(); } catch { /* 连接已断 */ }
    subscriptions.delete(key);
  }
  if (!enabled || subscriptions.has(key) || !ros) return;
  const sub = new ROSLIB.Topic({ ros, name: topic, messageType: type, throttle_rate: throttle, queue_length: 1, qos: sensorQos });
  sub.subscribe(callback);
  subscriptions.set(key, sub);
}
let subscribedChannel = null;
let subscribedLidarTopic = null;

// ── 原始点云二进制 WS (绕过 rosbridge 的 JSON/base64) ─────────────────────
// 服务端帧: 'P','C', ver=1, flags=0, u32be count, float32le xyz[count*3]
let pc2Socket = null;
let pc2RetryTimer = null;

const wantsPc2 = () => desired.frames && desired.lidarSource === 'raw' && !brainDetached;

function pc2WsUrl() {
  let base = NATIVE_ROS_URL_DEFAULT;
  try { base = getNativeRosUrl() || base; } catch { /* 保持默认 */ }
  try {
    const u = new URL(base, location.href);
    u.protocol = u.protocol === 'wss:' ? 'wss:' : 'ws:';
    u.pathname = '/api/lidar/pc2/ws';
    u.search = '';
    let tok = '';
    try { tok = (localStorage.getItem('jxg_admin_token') || '').trim(); } catch { /* 无痕模式 */ }
    if (tok) u.searchParams.set('token', tok);
    return u.toString();
  } catch {
    return '';
  }
}

/** 二进制帧 → 与 PointCloud2 同形的轻量对象, 可直接交给现有 decodePointCloud2 */
function readPc2Frame(buf) {
  if (buf.byteLength < 8) return null;
  const bytes = new Uint8Array(buf);
  if (bytes[0] !== 0x50 || bytes[1] !== 0x43) return null;  // 'P','C'
  const count = new DataView(buf).getUint32(4, false);
  if (!count || buf.byteLength < 8 + count * 12) return null;
  return {
    data: bytes.subarray(8, 8 + count * 12),
    point_step: 12,
    width: count,
    height: 1,
    is_bigendian: false,
    fields: [
      { name: 'x', offset: 0, datatype: 7, count: 1 },
      { name: 'y', offset: 4, datatype: 7, count: 1 },
      { name: 'z', offset: 8, datatype: 7, count: 1 },
    ],
    header: { frame_id: 'livox_lidar_pc2' },
  };
}

function schedulePc2Retry() {
  if (pc2RetryTimer || !wantsPc2()) return;
  pc2RetryTimer = setTimeout(() => { pc2RetryTimer = null; openPc2(); }, 2000);
}

function openPc2() {
  if (pc2Socket || pc2RetryTimer || brainDetached) return;
  const url = pc2WsUrl();
  if (!url) return;
  let sock;
  try { sock = new WebSocket(url); } catch { schedulePc2Retry(); return; }
  sock.binaryType = 'arraybuffer';
  pc2Socket = sock;
  sock.onmessage = ev => {
    if (!(ev.data instanceof ArrayBuffer)) return;  // 只认二进制帧
    const msg = readPc2Frame(ev.data);
    if (msg) emit('frame', msg);
  };
  sock.onclose = () => {
    if (pc2Socket === sock) pc2Socket = null;
    schedulePc2Retry();
  };
  sock.onerror = () => { try { sock.close(); } catch { /* 已断开 */ } };
}

function closePc2() {
  if (pc2RetryTimer) { clearTimeout(pc2RetryTimer); pc2RetryTimer = null; }
  if (pc2Socket) {
    const s = pc2Socket; pc2Socket = null;
    try { s.close(); } catch { /* 已断开 */ }
  }
}

function applyDesired() {
  if (subscribedChannel !== desired.camera) {
    subscribe('camera', false); subscribedChannel = desired.camera;
  }
  const channel = desired.camera;
  const topic = channel === 'color' ? '/camera/camera/color/image_rect_raw/compressed' : `/camera/camera/${channel}/image_rect_raw`;
  subscribe('camera', !!channel, topic, channel === 'color' ? 'sensor_msgs/msg/CompressedImage' : 'sensor_msgs/msg/Image', msg => emit('camera', { channel, topic, msg }));
  subscribe('cameraImu', desired.telemetry, '/camera/camera/imu', 'sensor_msgs/msg/Imu', msg => emit('cameraImu', msg), 50);
  subscribe('cameraVio', desired.telemetry, '/camera/camera/vio_100hz', 'geometry_msgs/msg/PoseStamped', msg => emit('cameraVio', msg));
  subscribe('cameraStatus', desired.telemetry, '/camera/camera/vio_status', 'std_msgs/msg/String', msg => emit('cameraStatus', String(msg.data || '')));
  subscribe('lidarImu', desired.lidar, '/livox/imu', 'sensor_msgs/msg/Imu', msg => emit('lidarImu', msg), 50);
  // 点云源:raw = 雷达原始帧 /livox/lidar_pc2,走二进制 WS(5Hz,立即可见);
  //         map = 建图转发帧 /lidar_recorder/frame,走 rosbridge(需建图开关)。
  if (desired.lidarSource === 'raw') {
    if (subscribedLidarTopic !== null) { subscribe('frame', false); subscribedLidarTopic = null; }
    if (desired.frames && !brainDetached) openPc2(); else closePc2();
  } else {
    closePc2();
    const lidarTopic = '/lidar_recorder/frame';
    if (subscribedLidarTopic !== lidarTopic) {
      subscribe('frame', false); subscribedLidarTopic = lidarTopic;
    }
    subscribe('frame', desired.frames, lidarTopic, 'sensor_msgs/msg/PointCloud2', msg => emit('frame', msg), 0);
  }
  subscribe('record', true, '/lidar_recorder/status', 'std_msgs/msg/String', msg => {
    try { emit('record', JSON.parse(msg.data)); } catch { /* Ignore incomplete status frames. */ }
  });
}
export function setCameraChannel(value) { desired.camera = ['color', 'infra1', 'infra2'].includes(value) ? value : null; applyDesired(); }
export function setCameraTelemetryEnabled(value) { desired.telemetry = !!value; applyDesired(); }
export function setLidarEnabled(value) { desired.lidar = !!value; applyDesired(); }
export function setLidarRecordStreamEnabled(value) { desired.frames = !!value; applyDesired(); }
export function setLidarSource(value) { desired.lidarSource = value === 'map' ? 'map' : 'raw'; applyDesired(); }
export const getLidarSource = () => desired.lidarSource;

/** 退订全部订阅并释放协议客户端(共享的原生连接保持不动) */
function teardown() {
  closePc2();
  for (const sub of subscriptions.values()) { try { sub.unsubscribe(); } catch { /* Closed socket. */ } }
  subscriptions.clear();
  subscribedChannel = null;
  subscribedLidarTopic = null;
  if (ros) { try { ros.close(); } catch { /* 忽略 */ } ros = null; }
}

function settleConnect(ok, err) {
  const waiters = connectWaiters; connectWaiters = [];
  for (const w of waiters) ok ? w.resolve() : w.reject(err);
}

/** 原生连接已在线:创建协议客户端并按期望状态发订阅(首条 op 帧触发上游握手) */
function attach() {
  if (ros || brainDetached) return;
  if (getNativeStatusSnapshot().connectionStatus !== 'online') return; // 原生未就绪:等状态监听再触发
  ros = new ROSLIB.Ros();
  applyDesired();
  // 上游在本连接上仍然存活时(rb_status 只会变一次)直接置在线,避免重复 attach 卡连接中
  if (rbStatus === 'up') {
    ros.isConnected = true;
    status('online');
    settleConnect(true);
  }
}

// 原生 /ws 状态驱动 brain 数据通道:在线即附加,断开即整体下线
addNativeStatusListener(({ connectionStatus: nativeStatus }) => {
  if (nativeStatus === 'online') {
    if (brainDetached) return;
    attach();
  } else if (nativeStatus === 'offline' || nativeStatus === 'error') {
    teardown();
    rbStatus = 'unknown'; // 新连接对应全新的上游状态
    if (!brainDetached) {
      status(nativeStatus === 'error' ? 'error' : 'offline');
      settleConnect(false, new Error('原生连接已断开'));
    }
  } else if (nativeStatus === 'connecting' && !brainDetached && connectionStatus !== 'online') {
    status('connecting');
  }
});

// rosbridge 上游状态驱动 online/error:up → 数据通道就绪;down → 订阅全部作废
addRbStatusListener((data) => {
  rbStatus = data === 'up' ? 'up' : 'down';
  if (rbStatus === 'up') {
    if (brainDetached || !ros) return;
    ros.isConnected = true;
    status('online');
    settleConnect(true);
  } else {
    if (brainDetached) return;
    teardown();
    status('error');
    settleConnect(false, new Error('rosbridge 上游已断开'));
  }
});

export function connectRos() {
  if (!brainDetached && connectionStatus === 'online') return Promise.resolve();
  brainDetached = false;
  return new Promise((resolve, reject) => {
    connectWaiters.push({ resolve, reject });
    if (connectionStatus !== 'connecting') status('connecting');
    attach(); // 原生已在线则立即附加;否则等原生状态监听触发
  });
}

export function disconnectRos() {
  brainDetached = true;
  teardown();
  // 注意:不重置 rbStatus——上游挂在共享的原生连接上,brain detach 不会影响它
  status('offline');
  settleConnect(false, new Error('连接已断开'));
}
