const ROOT = '/camera-live/';
const LABELS = { usb1: '左视', usb2: '右视', usb3: '前视' };
const SUBJECTS = { waiting: '等待画面', connecting: '正在连接', offline: '离线', unconfigured: '未配置' };
let elements, single, feeds, selected = 'usb1', visible = false, timer, request;

function clearFeed(feed, text = '等待画面') {
  if (feed.url) URL.revokeObjectURL(feed.url);
  feed.url = feed.frame = undefined;
  feed.image.removeAttribute('src');
  feed.image.hidden = true;
  feed.placeholder.textContent = text;
  feed.placeholder.hidden = false;
  feed.ready = false;
}
function reset() {
  clearTimeout(timer);
  request?.abort();
  request = undefined;
  clearFeed(single);
  feeds.forEach(feed => clearFeed(feed));
  elements.fusion.hidden = selected !== 'fusion';
  elements.detail.textContent = '';
  if (selected === 'rear') {
    clearFeed(single, '后视摄像头待接入');
    elements.status.textContent = '后视待接入';
    return;
  }
  elements.status.textContent = '等待画面';
  if (selected === 'fusion') single.placeholder.hidden = true;
  if (visible && !document.hidden) void poll();
}
async function updateFeed(feed, key, controller) {
  const options = { cache: 'no-store', signal: controller.signal };
  try {
    const response = await fetch(ROOT + key + '.json', options);
    if (!response.ok) throw Error('采集服务暂不可用');
    const data = await response.json();
    if (request !== controller) return;
    if (data.state !== 'running' || !data.frame_id) {
      clearFeed(feed, SUBJECTS[data.state] || '等待画面');
      return;
    }
    if (data.frame_id !== feed.frame) {
      const response = await fetch(ROOT + key + '.jpg', options);
      if (!response.ok || !response.headers.get('Content-Type')?.includes('image/jpeg')) throw Error('暂未取得画面');
      const blob = await response.blob();
      if (request !== controller) return;
      if (feed.url) URL.revokeObjectURL(feed.url);
      feed.url = URL.createObjectURL(blob);
      feed.image.src = feed.url;
      feed.image.alt = LABELS[key] + '相机画面';
      feed.image.hidden = false;
      feed.placeholder.hidden = true;
      feed.frame = data.frame_id;
      feed.seenAt = performance.now();
      feed.ready = true;
    } else if (performance.now() - feed.seenAt > 8000) {
      clearFeed(feed, '画面已中断，等待新帧');
    }
  } catch (error) {
    if (request === controller) clearFeed(feed, error.name === 'AbortError' ? '读取超时' : error.message);
  }
}
async function poll() {
  const controller = new AbortController();
  request = controller;
  const deadline = setTimeout(() => controller.abort(), 2500);
  try {
    if (selected === 'fusion') {
      await Promise.all(feeds.map(feed => updateFeed(feed, feed.key, controller)));
      if (request !== controller) return;
      const count = feeds.filter(feed => feed.ready).length;
      elements.status.textContent = count === 3 ? '三向画面' : count ? count + '/3 路画面在线' : '等待画面';
      elements.detail.textContent = '左视 · 前视 · 右视';
    } else {
      await updateFeed(single, selected, controller);
      if (request !== controller) return;
      elements.status.textContent = single.ready ? '实时画面' : single.placeholder.textContent;
      elements.detail.textContent = LABELS[selected];
    }
  } finally {
    clearTimeout(deadline);
    if (request === controller) {
      request = undefined;
      if (visible && !document.hidden) timer = setTimeout(poll, 300);
    }
  }
}
export function initCameraView() {
  const root = document.querySelector('#brain-visual-camera');
  if (!root) return;
  elements = {
    status: root.querySelector('#brain-cam-stream-state'),
    detail: root.querySelector('#brain-cam-topic'),
    fusion: root.querySelector('.chassis-fusion'),
  };
  single = { image: root.querySelector('#brain-cam-color-img'), placeholder: root.querySelector('#brain-cam-placeholder') };
  feeds = [...root.querySelectorAll('[data-camera-feed]')].map(pane => ({
    key: pane.dataset.cameraFeed, image: pane.querySelector('img'), placeholder: pane.querySelector('p'),
  }));
  const channels = [...root.querySelectorAll('[data-cam-channel]')];
  channels.forEach(button => button.addEventListener('click', () => {
    selected = button.dataset.camChannel;
    for (const channel of channels) channel.classList.toggle('is-active', channel === button);
    reset();
  }));
  document.addEventListener('visibilitychange', reset);
}
export function setCameraViewVisible(value) {
  if (!elements || visible === value) return;
  visible = value;
  reset();
}
