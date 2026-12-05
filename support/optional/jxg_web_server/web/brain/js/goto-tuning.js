import { getRosClient, addStatusListener } from './ros-bridge.js?v=2026110701';
import { ROSLIB } from './roslib-shim.js?v=2026110303';

const FIELDS = [
  ['kp_vx', '线速度 P', '1/s'], ['kp_yaw', '角速度 P', '1/s'],
  ['kd_yaw', '角速度 D', ''], ['max_vx', '最大前进速度', 'm/s'],
  ['max_yaw_rate', '最大角速度', 'rad/s'], ['derivative_limit', 'D 项限幅', 'rad/s'],
  ['tol_xy', '位置到点死区', 'm'], ['tol_yaw', '终点航向容差', 'rad'],
];
const NAMES = FIELDS.map(([name]) => name);
const TYPES = { describe_parameters: 'rcl_interfaces/srv/DescribeParameters',
  get_parameters: 'rcl_interfaces/srv/GetParameters',
  set_parameters_atomically: 'rcl_interfaces/srv/SetParametersAtomically',
  save_parameters: 'std_srvs/srv/Trigger', get_persistence_state: 'std_srvs/srv/Trigger' };

// Only configuration services: this module must never publish commands or start a mission.
export class GotoTuningClient {
  constructor(onChange, transport = ROSLIB) {
    this.onChange = onChange;
    this.transport = transport;
    this.ros = null;
    this.active = false;
    this.ready = false;
    this.busy = false;
    this.generation = 0;
    this.specs = {};
    this.values = {};
    this.pending = new Map();
    this.drafts = new Map();
    this.writing = false;
    this.message = '未连接 ROS';
    this.warning = '';
    this.timer = null;
    this.poll = null;
    this.cancel = null;
    this.lastWrite = -Infinity;
    this.invalid = new Set();
    this.saving = false;
    this.persistence = null;
    this.persistenceAvailable = false;
    this.saveNotice = '';
    this.saveUnknown = false;
  }

  notify(message) {
    if (message !== undefined) this.message = message;
    this.onChange(this);
  }

  connect(ros) {
    if (ros === this.ros) return;
    if (this.writing) this.warning = '连接中断：已发写入结果未知，可能迟到生效；不会重发，请核对回读。';
    if (this.saving) { this.saveUnknown = true; this.saveNotice = '保存结果未知：连接已中断，不会自动重试'; }
    this.saving = false;
    this.persistenceAvailable = false;
    this.persistence = null;
    this.writing = false;
    ++this.generation;
    if (this.cancel) this.cancel();
    this.cancel = null;
    this.ros = ros;
    this.ready = false;
    this.busy = false;
    this.specs = {};
    this.values = {};
    this.clearPending();
    this.stopPoll();
    this.notify(ros ? '等待同步狗端参数' : '未连接 ROS');
    if (ros && this.active) this.start();
  }

  clearPending() {
    clearTimeout(this.timer);
    this.timer = null;
    this.pending.clear();
    this.drafts.clear();
    this.invalid.clear();
  }

  stopPoll() {
    clearInterval(this.poll);
    this.poll = null;
  }

  setActive(active) {
    if (this.active === active) return;
    this.active = active;
    this.clearPending();
    this.stopPoll();
    // Already sent writes cannot be recalled; let their readback finish.
    this.ready = false;
    this.notify(active ? '正在同步…' : '面板已暂停，未发送的修改已丢弃');
    if (active && this.ros) this.start();
  }

  start() {
    this.stopPoll();
    this.poll = setInterval(() => this.sync(), 2000);
    this.sync();
  }

  request(method, args, generation) {
    return new Promise((resolve, reject) => {
      let done = false;
      const finish = (error, result) => {
        if (done) return;
        done = true;
        clearTimeout(timeout);
        if (this.cancel === cancel) this.cancel = null;
        if (generation !== this.generation) return reject(new Error('连接已变更'));
        error ? reject(error) : resolve(result);
      };
      const cancel = () => finish(new Error('连接已断开'));
      const timeout = setTimeout(() => finish(new Error('服务请求超时')), 4000);
      this.cancel = cancel;
      try {
        const service = new this.transport.Service({ ros: this.ros,
          name: `/dog/goto/${method}`, serviceType: TYPES[method] });
        service.callService(new this.transport.ServiceRequest(args),
          result => finish(null, result), error => finish(new Error(String(error))));
      } catch (error) { finish(error); }
    });
  }

  async read(generation) {
    if (Object.keys(this.specs).length !== NAMES.length) {
      const response = await this.request('describe_parameters', { names: NAMES }, generation);
      if (!Array.isArray(response.descriptors) || response.descriptors.length !== NAMES.length)
        throw new Error('参数描述不完整，请更新 dog_node');
      const specs = {};
      response.descriptors.forEach((d, i) => {
        const r = d.floating_point_range?.[0];
        if (d.name !== NAMES[i] || d.type !== 3 || d.read_only ||
            d.floating_point_range?.length !== 1 || !r ||
            ![r.from_value, r.to_value, r.step].every(Number.isFinite) ||
            r.from_value >= r.to_value || r.step <= 0 || r.step > r.to_value - r.from_value)
          throw new Error(`不支持的参数描述：${NAMES[i]}`);
        specs[d.name] = { min: r.from_value, max: r.to_value, step: r.step };
      });
      this.specs = specs;
    }
    const response = await this.request('get_parameters', { names: NAMES }, generation);
    if (!Array.isArray(response.values) || response.values.length !== NAMES.length)
      throw new Error('参数回读不完整');
    const values = {};
    response.values.forEach((p, i) => {
      const name = NAMES[i], spec = this.specs[name];
      if (p.type !== 3 || !Number.isFinite(p.double_value) ||
          p.double_value < spec.min || p.double_value > spec.max)
        throw new Error(`参数回读无效：${name}`);
      values[name] = p.double_value;
    });
    this.values = values;
  }

  acceptPersistence(response) {
    if (response.success !== true) throw new Error(response.message || '保存状态读取失败');
    const state = JSON.parse(response.message);
    if (state.schema_version !== 1 || typeof state.saving !== 'boolean' ||
        typeof state.load_error !== 'string' || typeof state.save_error !== 'string' ||
        (state.saved !== null && (typeof state.saved !== 'object' ||
        typeof state.saved?.saved_at !== 'string' || !state.saved.saved_at ||
        !state.saved.parameters || Object.keys(state.saved.parameters).length !== NAMES.length ||
        !NAMES.every(name => Number.isFinite(state.saved.parameters[name]) &&
          state.saved.parameters[name] >= this.specs[name]?.min &&
          state.saved.parameters[name] <= this.specs[name]?.max))))
      throw new Error('不支持的保存状态格式');
    this.persistence = state;
    this.persistenceAvailable = true;
  }

  async readPersistence(generation) {
    try {
      const response = await this.request('get_persistence_state', {}, generation);
      this.acceptPersistence(response);
      if (this.saveUnknown && !this.persistence.saving) {
        this.saveUnknown = false;
        this.saveNotice = this.persistence.save_error ? `保存失败：${this.persistence.save_error}` : '已重新查询狗端保存状态';
      }
    } catch (error) {
      if (generation !== this.generation) throw error;
      this.persistenceAvailable = false;
      if (!this.saveUnknown) this.saveNotice = `保存不可用：${error.message}；请确认 dog_node 已加载新版`;
    }
  }

  canSave() {
    return this.ready && this.active && !!this.ros && this.persistenceAvailable &&
      !this.persistence?.saving && !this.busy && !this.saving && !this.saveUnknown &&
      !this.pending.size && !this.drafts.size && !this.invalid.size;
  }

  persistenceText() {
    if (this.saving) return '正在保存狗端全部参数…';
    if (!this.persistenceAvailable) return this.saveNotice || '保存状态未同步';
    const p = this.persistence;
    const detail = p.saved ?
      (NAMES.every(name => this.values[name] === p.saved.parameters[name]) ?
        '已保存，当前值与保存值一致' : '当前参数与保存值不同（有未保存修改）') + ` · ${p.saved.saved_at}` : '未保存过';
    return [this.saveNotice, p.saving ? '狗端仍在保存，暂勿重复操作' : '', detail,
      p.load_error ? `启动加载失败，已用内置默认值：${p.load_error}` : '',
      p.save_error ? `最近保存失败：${p.save_error}` : '',
      this.pending.size || this.drafts.size || this.invalid.size ? '等待全部参数有效且回读确认后才能保存' : ''].filter(Boolean).join('；');
  }

  async save() {
    if (!this.canSave()) return false;
    const generation = this.generation;
    this.busy = true;
    this.saving = true;
    this.saveNotice = '';
    this.notify();
    let replied = false;
    try {
      const response = await this.request('save_parameters', {}, generation);
      if (typeof response.success !== 'boolean') throw new Error('保存响应格式无效');
      replied = true;
      if (!response.success) { this.saveNotice = `保存失败：${response.message}`; return false; }
      this.acceptPersistence(response);
      // A second browser may have changed runtime values while this snapshot was saved.
      await this.read(generation);
      await this.readPersistence(generation);
      this.saveNotice = '保存请求已完成';
      return true;
    } catch (error) {
      if (generation !== this.generation) return false;
      this.saveUnknown = !replied;
      this.saveNotice = `${replied ? '保存响应已收到，但回读失败' : '保存结果未知，不会自动重试'}：${error.message}`;
      return false;
    } finally {
      if (generation === this.generation) {
        this.saving = false;
        this.busy = false;
        this.notify();
      }
    }
  }

  async sync() {
    if (!this.active || !this.ros || this.busy || this.pending.size) return;
    const generation = this.generation;
    this.busy = true;
    this.notify();
    try {
      await this.read(generation);
      await this.readPersistence(generation);
      this.ready = this.active;
      this.notify('已同步狗端当前值');
    } catch (error) {
      if (generation !== this.generation) return;
      this.ready = false;
      this.specs = {};
      this.clearPending();
      this.notify(`调参不可用：${error.message}；请确认 dog_node 已启动并加载新版服务`);
    } finally {
      if (generation === this.generation) {
        this.busy = false;
        this.notify();
        this.schedule();
      }
    }
  }

  edit(name, value, final = false) {
    const spec = this.specs[name];
    if (!this.ready || !this.active || !this.ros || !spec || this.saving) return false;
    if (!Number.isFinite(value) || value < spec.min || value > spec.max) {
      this.invalid.add(name);
      this.pending.delete(name);
      this.drafts.delete(name);
      this.notify(`输入无效：${name} 必须在 ${spec.min}–${spec.max} 之间`);
      return false;
    }
    this.invalid.delete(name);
    this.pending.set(name, value);
    this.drafts.set(name, value);
    this.notify('修改待发送…');
    this.schedule(final);
    return true;
  }

  schedule(final = false) {
    if (this.busy || !this.ready || !this.active || !this.pending.size) return;
    if (this.timer !== null && !final) return;
    clearTimeout(this.timer);
    const delay = final ? 0 : Math.max(0, 200 - (Date.now() - this.lastWrite));
    this.timer = setTimeout(() => { this.timer = null; this.flush(); }, delay);
  }

  async flush() {
    if (this.busy || !this.ready || !this.active || !this.ros || !this.pending.size) return;
    const generation = this.generation;
    const patch = [...this.pending];
    this.pending.clear();
    this.busy = true;
    this.lastWrite = Date.now();
    this.writing = true;
    this.notify('正在提交；等待狗端回读确认…');
    let acknowledged = false;
    try {
      const response = await this.request('set_parameters_atomically', {
        parameters: patch.map(([name, value]) => ({ name, value: { type: 3, double_value: value } })),
      }, generation);
      if (typeof response.result?.successful !== 'boolean') throw new Error('写入响应格式无效');
      acknowledged = true;
      this.writing = false;
      const rejected = !response.result.successful;
      if (rejected) this.clearPending();
      await this.read(generation);
      for (const [name] of patch) if (!this.pending.has(name)) this.drafts.delete(name);
      this.ready = this.active;
      this.notify(rejected ? `狗端拒绝：${response.result.reason || '未说明原因'}` :
        (this.pending.size ? '已回读；还有新修改待发送…' : '已回读确认（控制周期将使用）'));
    } catch (error) {
      if (generation !== this.generation) return;
      this.ready = false;
      this.specs = {};
      this.clearPending();
      this.writing = false;
      if (!acknowledged) this.warning = '写入结果未知：已发请求无法撤回，可能迟到生效；不会自动重发，请留意后续回读。';
      this.notify(`${acknowledged ? '回读失败，尚不能确认当前值' : '写入结果未知'}：${error.message}`);
    } finally {
      if (generation === this.generation) {
        this.busy = false;
        this.notify();
        this.schedule();
      }
    }
  }
}

let client, panel, status, warning, saveButton, saveStatus;
let visible = false, suspended = false;
const rows = new Map();

function render(state) {
  status.textContent = state.message;
  warning.textContent = state.warning;
  saveButton.disabled = !state.canSave();
  saveStatus.textContent = state.persistenceText();
  for (const [name, row] of rows) {
    const spec = state.specs[name];
    for (const input of [row.slider, row.number]) {
      input.disabled = !state.ready || !state.active || state.saving;
      if (spec) {
        input.min = spec.min;
        input.max = spec.max;
        input.step = spec.step;
      }
      if (state.drafts.has(name)) input.value = state.drafts.get(name);
      else if (!state.ready || (document.activeElement !== row.number &&
          document.activeElement !== row.slider)) {
        input.value = state.values[name] ?? '';
      }
    }
    const value = state.values[name];
    row.confirmed.textContent = value === undefined ? '狗端：未同步' :
      `狗端：${value.toFixed(2)}${name === 'tol_yaw' ? `（${(value * 180 / Math.PI).toFixed(1)}°）` : ''}`;
  }
}

function updateActive() {
  if (client) client.setActive(visible && panel.open && !document.hidden && !suspended);
}

export function initGotoTuning() {
  panel = document.querySelector('#brain-goto-tuning-panel');
  if (!panel || client) return;
  status = panel.querySelector('.goto-tuning-status');
  warning = panel.querySelector('.goto-tuning-warning');
  saveButton = panel.querySelector('.goto-tuning-save');
  saveStatus = panel.querySelector('.goto-tuning-save-status');
  const container = panel.querySelector('.goto-tuning-fields');
  for (const [name, label, unit] of FIELDS) {
    const row = document.createElement('div');
    row.className = 'goto-tuning-row';
    row.innerHTML = `<label for="goto-${name}">${label} <small>${unit}</small></label>
      <input id="goto-${name}" type="range" disabled aria-label="${label}">
      <input type="number" disabled aria-label="${label}数值" inputmode="decimal">
      <span class="goto-tuning-confirmed">狗端：未同步</span>`;
    const slider = row.querySelector('input[type="range"]');
    const number = row.querySelector('input[type="number"]');
    const confirmed = row.querySelector('.goto-tuning-confirmed');
    rows.set(name, { slider, number, confirmed });
    for (const input of [slider, number]) {
      const change = final => {
        const value = input.value.trim() === '' ? NaN : Number(input.value);
        if (client.edit(name, value, final)) {
          (input === slider ? number : slider).value = input.value;
          input.setCustomValidity('');
        } else input.setCustomValidity('请输入允许范围内的有效数值');
      };
      input.addEventListener('input', () => change(false));
      input.addEventListener('change', () => change(true));
      input.addEventListener('blur', () => render(client));
    }
    container.appendChild(row);
  }
  client = new GotoTuningClient(render);
  render(client);
  saveButton.addEventListener('click', () => client.save());
  panel.addEventListener('toggle', updateActive);
  document.addEventListener('visibilitychange', updateActive);
  window.addEventListener('pagehide', () => { suspended = true; updateActive(); });
  window.addEventListener('pageshow', () => { suspended = false; updateActive(); });
  addStatusListener(() => client.connect(getRosClient()));
  updateActive();
}

export function setGotoTuningVisible(value) {
  visible = value;
  updateActive();
}
