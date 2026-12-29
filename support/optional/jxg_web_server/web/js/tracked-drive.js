const namespace = '/tracked_base';
const commandTopic = namespace + '/command';
const velocityTopic = namespace + '/rc_cmd_vel';
const ackTopic = namespace + '/cmd_state';
const heartbeatTopic = namespace + '/heartbeat';
const panel = document.querySelector('[data-tracked-drive]');
const legacy = new URL(location.href);
legacy.port = '8080';
legacy.pathname = '/';
legacy.search = '';
legacy.hash = '';
panel.querySelector('#jt16-legacy-link').href = legacy.href;
const movement = panel.closest('#movement-control-view');
const status = panel.querySelector('[data-drive-status]');
const arm = panel.querySelector('[data-drive-arm]');
const pwm = panel.querySelector('[data-drive-pwm]');
const levers = ['throttle', 'steering'].map((name) => panel.querySelector('[data-drive-' + name + ']'));
const pointers = new Map();
const url = new URL(location.href);
url.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
url.pathname = '/ws';
url.search = '';
url.hash = '';

let socket;
let heartbeatAt = -Infinity;
let ready = false;
let connectedAt = -Infinity;
let permitted = false;
let dragging = false;
let pending = 0;
let requestedAt = 0;
let enabled = false;

let seq = Date.now() * 1000 + Math.floor(Math.random() * 1000);

function send(message) {
  if (socket?.readyState !== WebSocket.OPEN || socket.bufferedAmount > 2048) return false;
  socket.send(JSON.stringify(message));
  return true;
}

function command(cmd, id = ++seq) {
  return send({ op: 'publish', topic: commandTopic, msg: { data: JSON.stringify({ cmd, seq: id }) } });
}

function refresh() {
  arm.disabled = !ready || permitted;
  for (const lever of levers) lever.disabled = !permitted;
}

function stop(lock = false, force = false) {
  const active = dragging || pending || enabled;
  dragging = false;
  enabled = false;
  pending = 0;
  pointers.clear();
  for (const lever of levers) lever.value = 0;
  if (lock) permitted = false;
  if ((active || force) && !command('disable')) socket?.close();
  refresh();
}

function connect() {
  const ws = new WebSocket(url);
  socket = ws;
  ws.addEventListener('open', () => {
    connectedAt = performance.now();
    status.textContent = '等待差速桥上线…';
    send({ op: 'subscribe', topic: heartbeatTopic, type: 'std_msgs/msg/String', queue_length: 1 });
    send({ op: 'subscribe', topic: ackTopic, type: 'std_msgs/msg/String' });
    send({ op: 'advertise', topic: commandTopic, type: 'std_msgs/msg/String', queue_size: 1 });
    send({ op: 'advertise', topic: velocityTopic, type: 'geometry_msgs/msg/Twist', queue_size: 1 });
  });
  ws.addEventListener('message', (event) => {
    let message, data;
    try {
      message = JSON.parse(event.data);
      if (message.op !== 'publish') return;
      data = JSON.parse(message.msg.data);
    } catch {
      return;
    }
    if (message.topic === heartbeatTopic) {
      heartbeatAt = performance.now();
      if (Array.isArray(data.commanded_pulse_us)) {
        const [left, right] = data.commanded_pulse_us;
        pwm.textContent = '目标 PWM · 油门 ' + left + ' µs · 转向 ' + right + ' µs';
      }
      ready = ['usbgpio', 'sysfs'].includes(data.backend) && data.drive_mode === 'rc_mixed'
        && data.mapping_confirmed && data.state !== 'FAULT';
      if (!ready || (enabled && data.state !== 'ENABLED' && heartbeatAt - requestedAt > 550)) stop(true);
      status.textContent = ready ? (permitted ? '手柄已就绪' : '底盘在线，手柄已锁定') : '底盘未就绪或故障';
      refresh();
    } else if (message.topic === ackTopic && pending && data.seq === pending && data.code !== 0) {
      pending = 0;
      if (data.code === 2 && data.state === 'ENABLED' && dragging) {
        enabled = true;
        publishVelocity();
      } else {
        stop(true);
        status.textContent = '底盘拒绝使能';
      }
    }
  });
  ws.addEventListener('close', () => {
    ready = false;
    stop(true);
    pwm.textContent = '目标 PWM 未连接';
    status.textContent = '连接已断开，正在重连…';
    setTimeout(connect, 1500);
  });
}

function publishVelocity() {
  const [throttle, steering] = levers.map((lever) => Number(lever.value) / 100);
  // The receiving controller mixes the throttle and steering channels into wheel speeds.
  const forward = 0.5 * throttle;
  const yaw = 2.5 * steering;
  if (!send({ op: 'publish', topic: velocityTopic, msg: {
    linear: { x: forward, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: yaw },
  } })) stop(true);
}

arm.addEventListener('click', () => {
  if (!ready || movement?.hidden) return;
  permitted = true;
  status.textContent = '手柄已就绪';
  refresh();
});
panel.querySelector('[data-drive-stop]').addEventListener('click', () => {
  stop(true, true);
  status.textContent = '手柄已锁定';
});
window.addEventListener('blur', () => stop(true));
window.addEventListener('pagehide', () => stop(true));
if (movement) {
  new MutationObserver(() => {
    if (movement.hidden) stop(true);
  }).observe(movement, { attributes: true, attributeFilter: ['hidden'] });
}
document.addEventListener('visibilitychange', () => { if (document.hidden) stop(true); });
for (const lever of levers) {
  const release = (event) => {
    if (pointers.get(lever) !== event.pointerId) return;
    pointers.delete(lever);
    lever.value = 0;
    if (!pointers.size) stop();
    else if (enabled) publishVelocity();
  };

  lever.addEventListener('pointerdown', (event) => {
    event.preventDefault();
    if (event.button !== 0 || !permitted || !ready || pointers.has(lever)) return;
    lever.setPointerCapture(event.pointerId);
    pointers.set(lever, event.pointerId);
    updateLever(lever, event);
    if (dragging) {
      if (enabled) publishVelocity();
      return;
    }
    dragging = true;
    requestedAt = performance.now();
    pending = ++seq;
    if (!command('enable', pending)) stop(true);
  });
  lever.addEventListener('pointermove', (event) => {
    if (pointers.get(lever) === event.pointerId) updateLever(lever, event);
  });
  for (const eventName of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    lever.addEventListener(eventName, release);
  }
  lever.addEventListener('keydown', (event) => {
    if (event.key !== 'Tab') event.preventDefault();
  });
}

function updateLever(lever, event) {
  const rect = lever.getBoundingClientRect();
  const position = 1 - (event.clientY - rect.top - 8) / Math.max(1, rect.height - 16);
  lever.value = Math.round(Math.max(-1, Math.min(1, 2 * position - 1)) * 100);
}

setInterval(() => {
  const now = performance.now();
  if (!ready && socket?.readyState === WebSocket.OPEN
      && now - Math.max(connectedAt, heartbeatAt) > 2000) {
    status.textContent = '差速桥未上线，请检查 USB-PWM 模块连接';
    pwm.textContent = '目标 PWM 未连接';
  }
  if (ready && now - heartbeatAt > 1250) {
    ready = false;
    stop(true);
    status.textContent = '底盘心跳超时';
  } else if (pending && now - requestedAt > 350) {
    stop(true);
    status.textContent = '底盘使能超时';
  } else if (enabled) {
    publishVelocity();
  }
}, 50);
if (location.port!=='18771' && !new URLSearchParams(location.search).has('workbench')) connect();
