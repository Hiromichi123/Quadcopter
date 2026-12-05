import { getRosClient, addStatusListener } from './ros-bridge.js?v=2026110701';
import { ROSLIB } from './roslib-shim.js?v=2026110303';

const API = '/api/avoidance/config';
const MODES = { disabled: '关闭（无保护）', observe: '仅观察（无保护）', enforce: '开启任务通道保护' };
const clone = value => JSON.parse(JSON.stringify(value));
const same = (a, b) => a === b || (object(a) && object(b) &&
  Object.keys(a).length === Object.keys(b).length && Object.keys(a).every(key => Object.hasOwn(b, key) && same(a[key], b[key])));
const object = value => value && typeof value === 'object' && !Array.isArray(value);

function validateConfig(config, fields) {
  if (!object(config) || config.mode !== 'enforce' ||
      Object.keys(config).sort().join() !== 'control,mode,perception') return false;
  if (Number.isFinite(config.control?.hard_margin) && Number.isFinite(config.control?.margin) &&
      config.control.hard_margin > config.control.margin) return false;
  return ['control', 'perception'].every(group => {
    const specs = fields.filter(field => field.group === group), values = config[group];
    return object(values) && Object.keys(values).sort().join() === specs.map(f => f.name).sort().join() &&
      specs.every(f => f.type === 'boolean' ? typeof values[f.name] === 'boolean' :
        Number.isFinite(values[f.name]) && values[f.name] >= f.min && values[f.name] <= f.max);
  });
}

function validateDocument(doc) {
  if (!doc || doc.ok !== true || doc.schema_version !== 3 || typeof doc.revision !== 'string' || !doc.revision ||
      !Array.isArray(doc.fields) || !doc.fields.length) throw new Error('避障配置响应不完整');
  const keys = new Set();
  for (const f of doc.fields) {
    const key = `${f.group}.${f.name}`;
    if (!['control', 'perception'].includes(f.group) || !/^[a-z][a-z0-9_]*$/.test(f.name) || keys.has(key) ||
        typeof f.label !== 'string' || typeof f.unit !== 'string' || typeof f.description !== 'string' ||
        typeof f.advanced !== 'boolean' || !['number','boolean'].includes(f.type || 'number') || ![f.min, f.max, f.step].every(Number.isFinite) ||
        f.min >= f.max || f.step <= 0 || f.step > f.max - f.min) throw new Error('参数描述无效');
    keys.add(key);
  }
  if (!validateConfig(doc.config, doc.fields) || !validateConfig(doc.defaults, doc.fields) ||
      doc.calibration?.required !== false || doc.policy?.sensor_source !== 'lidar' || doc.policy?.calibration_required !== false) throw new Error('配置值或标定状态无效');
  return doc;
}

// HTTP only saves next-start configuration; ROS topics below are read-only diagnostics.
export class AvoidanceClient {
  constructor(onChange, fetcher = (...args) => fetch(...args), transport = ROSLIB, clock = () => Date.now()) {
    this.onChange = onChange;
    this.fetcher = fetcher;
    this.transport = transport;
    this.clock = clock;
    this.active = false;
    this.doc = null;
    this.draft = null;
    this.baseRevision = null;
    this.invalid = new Set();
    this.dirty = false;
    this.loading = false;
    this.saving = false;
    this.unknown = false;
    this.message = '尚未读取保存配置';
    this.error = '';
    this.ros = null;
    this.generation = 0;
    this.readGeneration = 0;
    this.runtime = {};
    this.topics = [];
    this.poll = null;
    this.freshness = null;
  }

  notify() { this.onChange(this); }

  async request(method, body) {
    const controller = new AbortController();
    let timer;
    const timeout = new Promise((_, reject) => {
      timer = setTimeout(() => { controller.abort(); reject(new Error('请求超时')); }, 5000);
    });
    try {
      return await Promise.race([timeout, (async () => {
        const response = await this.fetcher(API, { method, cache: 'no-store', credentials: 'same-origin',
          signal: controller.signal, headers: { 'Content-Type': 'application/json' },
          ...(body ? { body: JSON.stringify(body) } : {}) });
        const result = await response.json();
        if (!response.ok || result.ok !== true) {
          const error = new Error(result.error || result.message || `HTTP ${response.status}`);
          error.status = response.status;
          throw error;
        }
        return validateDocument(result);
      })()]);
    } finally { clearTimeout(timer); }
  }

  setActive(active) {
    if (active === this.active) return;
    this.active = active;
    ++this.readGeneration;
    this.loading = false;
    clearInterval(this.poll);
    clearInterval(this.freshness);
    this.poll = this.freshness = null;
    this.unsubscribe();
    if (active) {
      this.refresh();
      this.subscribe();
      this.poll = setInterval(() => this.refresh(), 5000);
      this.freshness = setInterval(() => this.notify(), 500);
    }
    this.notify();
  }

  async refresh(manual = false) {
    if (this.loading || this.saving) return false;
    this.loading = true;
    const generation = ++this.readGeneration;
    this.notify();
    try {
      const doc = await this.request('GET');
      if (generation !== this.readGeneration) return false;
      this.doc = doc;
      if ((!this.dirty || manual && same(this.draft, doc.config)) && !this.invalid.size) this.resetDraft();
      if (manual) this.unknown = false;
      if (!this.unknown) this.error = '';
      if (!this.unknown) this.message = this.conflict() ? '保存配置已被其他页面修改；草稿已保留，请撤销后重新编辑。' :
        this.dirty ? '有未保存修改；当前运行配置不受影响。' : '已读取保存配置；保存后下次启动相关链路生效。';
      this.notify();
      return true;
    } catch (error) {
      if (generation === this.readGeneration) { this.error = `读取失败：${error.message}`; this.notify(); }
      return false;
    } finally {
      if (generation === this.readGeneration) { this.loading = false; this.notify(); }
    }
  }

  resetDraft() {
    this.draft = clone(this.doc.config);
    this.baseRevision = this.doc.revision;
    this.invalid.clear();
    this.dirty = false;
  }

  revert() {
    if (!this.doc || this.saving) return;
    this.resetDraft();
    this.message = '已撤销草稿，使用最近读取的保存值；未改动运行配置。';
    this.notify();
  }

  restoreDefaults() {
    if (!this.doc || this.saving) return;
    this.draft = clone(this.doc.defaults);
    this.baseRevision = this.doc.revision;
    this.invalid.clear();
    this.dirty = !same(this.draft, this.doc.config);
    this.message = '默认值仅放入草稿，仍需显式保存；默认值不是实机标定。';
    this.notify();
  }

  edit(group, name, raw) {
    if (!this.draft || this.saving) return false;
    const spec = this.doc.fields.find(f => f.group === group && f.name === name);
    if (!spec) return false;
    const key = `${group}.${name}`;
    const value = spec.type === 'boolean' ? raw : typeof raw === 'string' && !raw.trim() ? NaN : Number(raw);
    if (spec.type === 'boolean' ? typeof value !== 'boolean' : !Number.isFinite(value) || value < spec.min || value > spec.max) {
      this.invalid.add(key); this.dirty = true; this.notify(); return false;
    }
    this.invalid.delete(key);
    this.draft[group][name] = value;
    this.dirty = this.invalid.size > 0 || !same(this.draft, this.doc.config);
    this.notify();
    return true;
  }

  setMode(mode) {
    if (!this.draft || this.saving || mode !== 'enforce') return false;
    this.draft.mode = mode;
    this.dirty = this.invalid.size > 0 || !same(this.draft, this.doc.config);
    this.notify();
  }

  conflict() { return this.doc && this.baseRevision !== this.doc.revision && this.dirty; }
  validationError() {
    const c=this.draft?.control;
    return c && c.hard_margin > c.margin ? '硬保护距离不得大于期望缓冲间距。' : '';
  }
  canSave() { return !!this.doc && this.dirty && !this.invalid.size && !this.saving && !this.unknown &&
    !this.conflict() && validateConfig(this.draft, this.doc.fields); }

  async save() {
    if (!this.canSave()) return false;
    ++this.readGeneration;
    this.loading = false;
    this.saving = true;
    this.error = '';
    this.message = '正在保存；不会启动或重启任何链路。';
    this.notify();
    try {
      this.doc = await this.request('POST', { expected_revision: this.baseRevision, config: clone(this.draft) });
      this.resetDraft();
      this.message = '配置已保存；下次启动相关链路生效，当前运行配置未改变。';
      return true;
    } catch (error) {
      if (error.status >= 400 && error.status < 500) {
        this.error = error.status === 409 ? '版本冲突：配置已变化，请重新读取；草稿保留，撤销后再编辑。' : `保存被拒绝：${error.message}`;
      } else {
        this.unknown = true;
        this.error = `保存结果未知：${error.message}。不会自动重试，请点击“重新读取”核对。`;
      }
      this.message = '草稿已保留；保存不代表运行配置已生效。';
      return false;
    } finally { this.saving = false; this.notify(); }
  }

  connect(ros) {
    if (ros === this.ros) return;
    this.unsubscribe();
    this.ros = ros;
    if (this.active) this.subscribe();
    this.notify();
  }

  unsubscribe() {
    ++this.generation;
    for (const topic of this.topics) topic.unsubscribe();
    this.topics = [];
    this.runtime = {};
  }

  subscribe() {
    if (!this.ros) return;
    const generation = this.generation;
    for (const [key, name] of [['control', '/dog/safety/status'], ['perception', '/local_safety/status']]) {
      const topic = new this.transport.Topic({ ros: this.ros, name, messageType: 'std_msgs/msg/String' });
      topic.subscribe(msg => {
        if (generation !== this.generation || !this.active) return;
        try {
          const value = JSON.parse(msg.data);
          if (!object(value) || value.protocol_version !== 2 || value.sensor_source !== 'lidar' || value.calibration_required !== false || typeof value.reason !== 'string' ||
              typeof value.revision !== 'string' || !value.revision ||
              typeof value.calibration_validated !== 'boolean' || !object(value.config?.[key]) ||
              (key === 'control' ? !Object.hasOwn(MODES, value.mode) || typeof value.map_valid !== 'boolean' ||
                typeof value.blocked !== 'boolean' : typeof value.valid !== 'boolean')) throw new Error('状态格式无效');
          this.runtime[key] = { value, received: this.clock() };
        } catch { delete this.runtime[key]; }
        this.notify();
      });
      this.topics.push(topic);
    }
  }

  current(key) {
    const entry = this.runtime[key];
    return this.active && this.ros && entry && this.clock() - entry.received < 3000 ? entry.value : null;
  }

  runtimeText() {
    const control = this.current('control'), perception = this.current('perception');
    if (!control) return '当前运行状态：未知（未连接、未启动、心跳过期或协议不兼容；旧链路需重启）。';
    const mode = `当前模式：${MODES[control.mode]}；控制配置版本 ${control.revision}。`;
    if (control.mode === 'disabled') return `${mode} 当前不提供碰撞保护。`;
    if (control.mode === 'observe') return `${mode} 仅观察，不限制速度或修正目标。${perception?.reason || '感知状态未知'}`;
    if (!perception) return `${mode} 保护未就绪：感知状态未知或已过期。`;
    if (control.revision !== perception.revision) return `${mode} 保护未就绪：控制与感知配置版本不一致。`;
    if (!control.map_valid || !perception.valid || control.blocked)
      return `${mode} 正在阻挡/保护未就绪：${control.last_velocity_reason || control.reason || perception.reason || '缺少有效安全地图'}。`;
    if (!this.doc || control.revision !== this.doc.revision || !this.matchesSaved(control, perception))
      return `${mode} 当前配置与保存配置不同或无法核对；待重启相关链路应用，暂不标记就绪。`;
    return `${mode} 任务通道保护就绪（诊断状态，不是实机安全保证）。`;
  }

  matchesSaved(control, perception) {
    return control.mode === this.doc.config.mode && this.doc.fields.every(f =>
      (f.group === 'control' ? control : perception)?.config?.[f.group]?.[f.name] === this.doc.config[f.group][f.name]);
  }

  savedText() {
    if (!this.doc) return '已保存配置：未知';
    const control = this.current('control'), perception = this.current('perception');
    const matching = control && control.revision === this.doc.revision && control.mode === this.doc.config.mode &&
      this.doc.fields.filter(f => f.group === 'control').every(f => control.config.control[f.name] === this.doc.config.control[f.name]) &&
      (control.mode === 'disabled' || perception?.revision === this.doc.revision && this.matchesSaved(control, perception));
    return `${this.doc.saved === false ? '尚未保存（内置默认）' : '已保存'}：${MODES[this.doc.config.mode]}；版本 ${this.doc.revision}。${matching ? '运行配置与保存值一致。' :
      control ? '待重启相关链路应用，或运行值与保存值不一致。' : '尚无新鲜运行状态，不能确认是否已生效。'}${this.dirty ? ' 有未保存草稿。' : ''}`;
  }
}

let client, panel, visible = false, suspended = false, fieldSignature = '';
const rows = new Map();

function buildFields(fields) {
  rows.clear();
  const common = panel.querySelector('.avoidance-fields');
  common.replaceChildren();
  for (const f of fields) {
    const row = document.createElement('div'); row.className = 'avoidance-row';
    const label = document.createElement('label'); label.htmlFor = `avoidance-${f.group}-${f.name}`;
    label.textContent = `${f.label}${f.unit ? ` (${f.unit})` : ''}`;
    if (f.type === 'boolean') {
      const input=document.createElement('input');input.type='checkbox';input.id=label.htmlFor;
      const values=document.createElement('p');values.className='cam-meta avoidance-values';
      input.addEventListener('change',()=>client.edit(f.group,f.name,input.checked));
      row.append(label,input,values);common.appendChild(row);
      rows.set(`${f.group}.${f.name}`,{slider:null,input,values,spec:f});continue;
    }
    const slider = document.createElement('input'); slider.type = 'range';
    slider.min = f.min; slider.max = f.max; slider.step = f.step;
    slider.setAttribute('aria-label', `${f.label}滑动调节`);
    const input = document.createElement('input'); input.type = 'number'; input.inputMode = 'decimal';
    input.id = label.htmlFor; input.min = f.min; input.max = f.max; input.step = 'any';
    const values = document.createElement('p'); values.className = 'cam-meta avoidance-values';
    for (const control of [slider, input]) {
      const edit = () => {
        if (client.saving) return;
        const raw = control.value;
        const valid = client.edit(f.group, f.name, raw);
        input.setCustomValidity(valid ? '' : '请输入允许范围内的有限数值');
        // A range may snap to its suggested step; never copy that rounded value back to a numeric draft.
        if (valid) (control === slider ? input : slider).value = raw;
      };
      control.addEventListener('input', edit);
      control.addEventListener('change', edit);
      control.addEventListener('blur', () => render(client));
    }
    row.append(label, slider, input, values); common.appendChild(row);
    rows.set(`${f.group}.${f.name}`, { slider, input, values, spec: f });
  }
}

function render(state) {
  panel.querySelector('.avoidance-status').textContent = state.message;
  panel.querySelector('.avoidance-error').textContent = state.error || state.validationError() || (state.invalid.size ? '有无效输入，请修正后保存。' : '');
  panel.querySelector('.avoidance-saved').textContent = state.savedText();
  panel.querySelector('.avoidance-runtime').textContent = state.runtimeText();
  panel.querySelector('.avoidance-calibration').textContent = state.doc ?
    `雷达单源；无需额外标定验收。${state.doc.calibration.reason || ''}` : '感知策略：未读取';
  panel.querySelector('.avoidance-save').disabled = !state.canSave();
  panel.querySelector('.avoidance-refresh').disabled = state.saving || state.loading;
  for (const selector of ['.avoidance-revert', '.avoidance-defaults'])
    panel.querySelector(selector).disabled = !state.doc || state.saving;
  if (!state.doc) return;
  const signature = JSON.stringify(state.doc.fields);
  if (signature !== fieldSignature) { fieldSignature = signature; buildFields(state.doc.fields); }
  for (const [key, { slider, input, values, spec: f }] of rows) {
    input.disabled = state.saving;
    if (slider) slider.disabled=state.saving;
    if (!state.invalid.has(key)) {
      if (f.type === 'boolean') input.checked=state.draft[f.group][f.name];
      else if (document.activeElement !== input) input.value = state.draft[f.group][f.name];
      if (slider && document.activeElement !== slider) slider.value = state.draft[f.group][f.name];
    }
    input.setAttribute('aria-invalid', String(state.invalid.has(key)));
    if (!state.invalid.has(key)) input.setCustomValidity('');
    const running = state.current(f.group)?.config?.[f.group]?.[f.name];
    const display=value=>typeof value==='boolean'?(value?'开启':'关闭'):Number.isFinite(value)?value:'未知';
    values.textContent = `保存 ${display(state.doc.config[f.group][f.name])} · 运行 ${display(running)}`;
    if (f.name==='hard_margin') values.textContent+=`；实际硬边界：${display(state.current('control')?.config?.control?.effective_hard_margin)} m`;
  }
}

function updateActive() { if (client) client.setActive(visible && !document.hidden && !suspended); }

export function initAvoidanceView() {
  panel = document.querySelector('#brain-avoidance-control-view');
  if (!panel || client) return;
  client = new AvoidanceClient(render);
  panel.querySelector('.avoidance-save').addEventListener('click', () => client.save());
  panel.querySelector('.avoidance-refresh').addEventListener('click', () => client.refresh(true));
  panel.querySelector('.avoidance-revert').addEventListener('click', () => client.revert());
  panel.querySelector('.avoidance-defaults').addEventListener('click', () => client.restoreDefaults());
  document.addEventListener('visibilitychange', updateActive);
  window.addEventListener('pagehide', () => { suspended = true; updateActive(); });
  window.addEventListener('pageshow', () => { suspended = false; updateActive(); });
  addStatusListener(() => client.connect(getRosClient()));
  render(client); updateActive();
}

export function setAvoidanceViewVisible(value) { visible = value; updateActive(); }
