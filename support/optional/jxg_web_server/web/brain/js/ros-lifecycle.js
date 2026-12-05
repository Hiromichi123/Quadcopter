const PHASES = { queued: '准备关闭', stopping_dog: '停止 dog_node', saving_map: '等待地图保存',
  stopping_slam: '停止 SLAM', stopping_ros: '关闭 ROS 通信', complete: 'ROS 已关闭',
  interrupted: '关闭流程中断', failed: '关闭未完成' };

// HTTP owns board services; WebSocket connection state must never toggle their lifecycle.
export class RosLifecycleClient {
  constructor({ request = (...args) => fetch(...args), transport, render, locked = () => false, url }) {
    Object.assign(this, { request, transport, render, locked, url });
    this.state = null;
    this.busy = false;
    this.polling = false;
    this.error = '';
    this.disposed = false;
    this.connecting = false;
    this.connectSince = 0;
    this.retryAt = 0;
    this.attempts = 0;
  }

  view() {
    const ros = this.state?.targets?.ros, shutdown = this.state?.shutdown;
    const closing = shutdown?.active;
    const starting = ros?.running && !ros.ready && ros.source === 'page' && !ros.error;
    return {
      label: closing ? '正在关闭…' : starting ? '启动中…' :
        (ros?.running || this.state?.targets?.dog?.running || this.state?.targets?.slam?.running) ? '关闭 ROS' : '启动 ROS',
      disabled: !this.state || this.busy || closing || starting || this.locked() || ros?.source === 'external',
      active: !!ros?.running,
      message: [this.error, shutdown?.error, closing ? PHASES[shutdown.phase] : '', ros?.error,
        ros?.source === 'external' ? '外部启动的 ROS，网页不代停' : '',
        !ros?.running && (this.state?.targets?.dog?.running || this.state?.targets?.slam?.running) ? 'ROS 未运行，仍有其他节点存活' : '',
        ros?.ready ? 'ROS 服务已就绪' : ros?.running ? '等待 ROS 通信就绪' : 'ROS 服务未启动'].filter(Boolean).join('；'),
    };
  }

  notify() { if (!this.disposed) this.render(this.view()); }

  async api(path, body) {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 6000);
    try {
      const response = await this.request('/api/debug/' + path, { cache: 'no-store', signal: controller.signal,
        ...(body ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) } : {}) });
      const data = await response.json();
      if (!response.ok || !data?.ok) throw new Error(data?.error || `HTTP ${response.status}`);
      return data;
    } finally { clearTimeout(timer); }
  }

  async poll() {
    if (this.polling || this.disposed) return;
    this.polling = true;
    try {
      const data = await this.api('state');
      if (this.disposed) return;
      if (!data.targets?.ros || !data.shutdown) throw new Error('服务端未提供独立 ROS 状态，请更新后端');
      const wasRunning = this.state?.targets?.ros?.running;
      this.state = data;
      this.error = '';
      if (!wasRunning && data.targets.ros.running) { this.attempts = 0; this.retryAt = 0; }
      this.syncConnection();
    } catch (error) {
      if (!this.disposed) { this.error = `状态不可确认：${error.message}`; this.state = null; }
    } finally {
      this.polling = false;
      this.notify();
    }
  }

  syncConnection() {
    const ros = this.state.targets.ros;
    const status = this.transport.status();
    if (!ros.running) {
      if (status === 'online' || status === 'connecting') this.transport.disconnect();
      this.attempts = 0;
      return;
    }
    // Keep transport until the final shutdown stage so failures remain observable.
    if (!ros.ready || this.state.shutdown.active || this.locked()) return;
    if (status === 'online') { this.attempts = 0; return; }
    if (this.connecting || status === 'connecting') {
      if (Date.now() - this.connectSince > 8000) this.transport.disconnect();
      return;
    }
    if (this.attempts >= 3 || Date.now() < this.retryAt) return;
    this.connecting = true;
    this.connectSince = Date.now();
    this.attempts++;
    this.transport.setUrl(this.url);
    Promise.resolve(this.transport.connect()).catch(error => {
      this.error = `ROS 已启动，网页连接失败：${error.message}；刷新页面可重试连接`;
    }).finally(() => {
      this.connecting = false;
      this.retryAt = Date.now() + 2000;
      this.notify();
    });
  }

  async toggle() {
    if (this.view().disabled || this.disposed) return;
    const action = ['ros', 'slam', 'dog'].some(key => this.state.targets[key]?.running) ? 'stop' : 'start';
    this.busy = true;
    this.error = '';
    this.notify();
    try {
      await this.api(action, { target: 'ros' });
      // Never retry a timed-out POST. Read authoritative state instead.
      await this.poll();
    } catch (error) {
      this.error = `请求未确认：${error.message}；不会自动重发，请核对状态`;
      this.state = null;
    } finally {
      this.busy = false;
      this.notify();
    }
  }

  start() {
    this.poll();
    this.timer = setInterval(() => this.poll(), 1500);
  }

  dispose() {
    this.disposed = true;
    clearInterval(this.timer);
  }
}
