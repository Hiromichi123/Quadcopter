/* ============================================================
   yolo-view.js · 8088 大脑控制台
   智能分析（实时监控 + 告警中心）/ 算法布控（会话 + 规则）/ 模型管理
   数据面：本机 /api/yolo/*（web_bridge 内置，直连 yolo_node 9123）
   ============================================================ */

const $ = (sel) => document.querySelector(sel);
const $$ = (sel) => Array.from(document.querySelectorAll(sel));

const Y = {
  bound: false,
  tab: "",
  state: null,
  sessions: [],
  alarms: [],
  total: 0,
  pending: 0,
  page: 0,
  size: 20,
  hours: 24,
  stateFilter: "",
  q: "",
  selected: new Set(),
  models: [],
  modelsDir: "",
  rules: [],
  timers: { analysis: 0, deploy: 0, models: 0, frame: 0 },
  deployDraft: null,
};

function esc(value) {
  return String(value == null ? "" : value).replace(/[&<>"']/g, (ch) => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
  }[ch]));
}

function num(value, digits) {
  const n = Number(value);
  if (!Number.isFinite(n)) return "0";
  return digits == null ? String(n) : n.toFixed(digits);
}

function fmtBytes(size) {
  const n = Number(size) || 0;
  if (n >= 1048576) return `${(n / 1048576).toFixed(1)} MB`;
  if (n >= 1024) return `${(n / 1024).toFixed(0)} KB`;
  return `${n} B`;
}

function toast(message, isError) {
  const el = document.createElement("div");
  el.className = "yolo-toast" + (isError ? " err" : "");
  el.textContent = message;
  document.body.appendChild(el);
  setTimeout(() => el.remove(), 2600);
}

async function api(path, options) {
  const res = await fetch(path, Object.assign({ credentials: "same-origin", cache: "no-store" }, options || {}));
  let data = {};
  try { data = await res.json(); } catch (e) { /* 非 JSON 响应 */ }
  if (!res.ok || data.ok === false) throw new Error(data.error || `HTTP ${res.status}`);
  return data;
}

/* ------------------------------------------------------------------ 弹框 */
function closeModal() {
  $$(".yolo-modal-layer").forEach((el) => el.remove());
}

function modal(title, bodyHtml, wide, onMount) {
  closeModal();
  const layer = document.createElement("div");
  layer.className = "yolo-modal-layer";
  layer.innerHTML = `<div class="yolo-modal${wide ? " wide" : ""}">
      <div class="yolo-modal-head"><b>${esc(title)}</b><button class="yolo-x" data-close type="button">×</button></div>
      <div class="yolo-modal-body">${bodyHtml}</div>
    </div>`;
  document.body.appendChild(layer);
  layer.addEventListener("click", (ev) => {
    if (ev.target === layer || ev.target.hasAttribute("data-close")) closeModal();
  });
  if (onMount) onMount(layer);
  return layer;
}

/* ================================================================ 智能分析 */
const STATE_LABEL = {
  running: "运行中", loading: "加载中", waiting_camera: "等画面",
  stopped: "已停止", failed: "失败", unknown: "未上报",
};
const STATE_CLS = { running: "on", loading: "wait", waiting_camera: "wait", failed: "bad" };
const ALARM_STATE = { new: "待处理", acked: "已确认", closed: "已关闭", false_positive: "误报" };
const ALARM_LEVEL = { info: "提示", warn: "注意", alarm: "告警", critical: "严重" };

function modelLabel(id) {
  const m = Y.models.find((item) => item.id === id);
  return m ? m.label : (id || "—");
}

function roiText(roi) {
  if (!roi || roi.length < 4 || !(roi[2] > 0)) return "中心区域";
  return `区域 ${num(roi[0] * 100, 0)}%,${num(roi[1] * 100, 0)}% · ${num(roi[2] * 100, 0)}×${num(roi[3] * 100, 0)}%`;
}

async function analysisRefresh() {
  try {
    const [state, alarms, summary] = await Promise.all([
      api("/api/yolo/state"),
      api(`/api/yolo/alarms?hours=${Y.hours}&state=${encodeURIComponent(Y.stateFilter)}&q=${encodeURIComponent(Y.q)}&page=${Y.page}&size=${Y.size}`),
      api(`/api/yolo/alarms/summary?hours=${Y.hours}`),
    ]);
    Y.state = state;
    Y.sessions = (state.sessions || []).filter((s) => s.name);
    Y.alarms = alarms.items || [];
    Y.total = alarms.total || 0;
    Y.pending = summary.pending || 0;
    renderLive();
    renderAlarmSummary(summary);
    renderAlarms();
    $("#yolo-live-note").textContent = `${Y.sessions.length} 路会话 · ${new Date().toLocaleTimeString("zh-CN")}`;
    $("#yolo-live-note").classList.remove("bad");
  } catch (err) {
    $("#yolo-live-note").textContent = `读取失败：${err.message}`;
    $("#yolo-live-note").classList.add("bad");
  }
}

function renderLive() {
  const list = $("#yolo-model-list");
  $("#yolo-model-count").textContent = `${Y.sessions.length} 路`;
  if (!Y.sessions.length) {
    list.innerHTML = '<div class="yolo-empty">尚无布控，请到「算法布控」页配置</div>';
  } else {
    list.innerHTML = Y.sessions.map((s) => {
      const cls = STATE_CLS[s.state] || "";
      return `<div class="yolo-card ${s.state === "running" ? "" : "off"}">
        <div class="yolo-card-row"><span class="yolo-dot ${cls}"></span><b>${esc((s.name || "").toUpperCase())}</b>
          <span>${esc(modelLabel(s.model))}</span>
          <span style="margin-left:auto">${esc(STATE_LABEL[s.state] || s.state)}</span></div>
        <div class="yolo-card-meta"><span>阈值 ${num((s.confidence || 0) * 100, 0)}%</span>
          <span>${num(s.fps, 1)} FPS</span><span>检出 ${(s.detections || []).length}</span>
          <span>${esc(roiText(s.roi))}</span>${s.error ? `<span style="color:#fb7185">${esc(s.error)}</span>` : ""}</div>
      </div>`;
    }).join("");
  }
  renderOverlay();
}

function renderOverlay() {
  const overlay = $("#yolo-overlay");
  if (!overlay) return;
  const parts = [];
  (Y.sessions || []).forEach((s) => {
    const w = Number(s.source_width) || 0;
    const h = Number(s.source_height) || 0;
    if (!w || !h) return;
    (s.detections || []).forEach((d) => {
      const x1 = Number(d.x1) || 0, y1 = Number(d.y1) || 0;
      const x2 = Number(d.x2) || 0, y2 = Number(d.y2) || 0;
      if (x2 <= x1 || y2 <= y1) return;
      parts.push(`<div class="yolo-box" style="left:${(x1 / w) * 100}%;top:${(y1 / h) * 100}%;
        width:${((x2 - x1) / w) * 100}%;height:${((y2 - y1) / h) * 100}%;--slot-color:#22d3ee">
        <span>${esc(d.label)} ${num((Number(d.score) || 0) * 100, 0)}%</span></div>`);
    });
  });
  overlay.innerHTML = parts.join("");
}

function renderAlarmSummary(summary) {
  const box = $("#yolo-alarm-summary");
  if (!box) return;
  const levels = summary.levels || {};
  box.innerHTML = `
    <button class="yolo-stat ${Y.stateFilter === "new" ? "active" : ""}" data-alarm-state="new">
      <b>${summary.pending || 0}</b><span>待处理</span></button>
    <button class="yolo-stat ${Y.stateFilter === "" ? "active" : ""}" data-alarm-state="">
      <b>${summary.total || 0}</b><span>范围内总数</span></button>
    <div class="yolo-stat"><b>${levels.alarm || 0}</b><span>告警级</span></div>
    <div class="yolo-stat"><b>${levels.critical || 0}</b><span>严重级</span></div>`;
}

function renderAlarms() {
  const body = $("#yolo-alarm-table tbody");
  const empty = $("#yolo-alarm-empty");
  const table = $("#yolo-alarm-table");
  if (!Y.alarms.length) {
    body.innerHTML = "";
    table.style.display = "none";
    empty.hidden = false;
    renderPager();
    return;
  }
  table.style.display = "";
  empty.hidden = true;
  body.innerHTML = Y.alarms.map((a) => `
    <tr data-alarm-id="${esc(a.id)}">
      <td><input type="checkbox" data-alarm-pick="${esc(a.id)}" ${Y.selected.has(a.id) ? "checked" : ""}/></td>
      <td>${a.image ? `<img class="yolo-thumb" alt="证据" src="/api/yolo/alarms/${encodeURIComponent(a.id)}/image?t=${Math.round(a.ts || 0)}"/>`
        : '<span class="yolo-tag">无</span>'}</td>
      <td>${esc(a.time || "")}</td>
      <td>${esc(a.slot || "—")}</td>
      <td><b>${esc(a.label)}</b></td>
      <td>${num((a.score || 0) * 100, 0)}%</td>
      <td><span class="yolo-tag ${esc(a.level)}">${esc(ALARM_LEVEL[a.level] || a.level)}</span></td>
      <td><span class="yolo-tag ${esc(a.state)}">${esc(ALARM_STATE[a.state] || a.state)}</span></td>
      <td><button class="yolo-btn" data-alarm-open="${esc(a.id)}" type="button">详情</button></td>
    </tr>`).join("");
  $("#yolo-alarm-note").textContent = `共 ${Y.total} 条 · 待处理 ${Y.pending}`;
  renderPager();
}

function renderPager() {
  const pager = $("#yolo-alarm-pager");
  if (!pager) return;
  const pages = Math.max(1, Math.ceil(Y.total / Y.size));
  pager.innerHTML = `<button class="yolo-btn" data-page="${Y.page - 1}" ${Y.page <= 0 ? "disabled" : ""}>上一页</button>
    <span>第 ${Y.page + 1} / ${pages} 页</span>
    <button class="yolo-btn" data-page="${Y.page + 1}" ${Y.page + 1 >= pages ? "disabled" : ""}>下一页</button>`;
}

async function openAlarmDetail(id) {
  try {
    const data = await api(`/api/yolo/alarms/${encodeURIComponent(id)}`);
    const a = data.alarm;
    modal(`告警详情 · ${a.label}`, `
      <div class="yolo-detail">
        <div class="yolo-detail-stage">
          ${a.image ? `<img alt="证据图" src="/api/yolo/alarms/${encodeURIComponent(a.id)}/image?t=${Date.now()}"/>`
            : '<div class="empty">该告警没有证据图</div>'}
        </div>
        <div class="yolo-detail-side">
          <div class="yolo-kv"><span>时间</span><b>${esc(a.time)}</b></div>
          <div class="yolo-kv"><span>标签</span><b>${esc(a.label)}</b></div>
          <div class="yolo-kv"><span>置信度</span><b>${num((a.score || 0) * 100, 1)}%</b></div>
          <div class="yolo-kv"><span>等级</span><b>${esc(ALARM_LEVEL[a.level] || a.level)}</b></div>
          <div class="yolo-kv"><span>状态</span><b>${esc(ALARM_STATE[a.state] || a.state)}</b></div>
          <div class="yolo-kv"><span>会话</span><b>${esc(a.slot || "—")}</b></div>
          <div class="yolo-kv"><span>模型</span><b>${esc(a.model || "—")}</b></div>
          <div class="yolo-kv"><span>规则</span><b>${esc(a.rule || "—")}</b></div>
          <div class="yolo-actions" style="margin-top:8px">
            <button class="yolo-btn" data-alarm-set="acked" type="button">确认</button>
            <button class="yolo-btn" data-alarm-set="false_positive" type="button">标记误报</button>
            <button class="yolo-btn" data-alarm-set="closed" type="button">关闭</button>
          </div>
        </div>
      </div>`, true, (layer) => {
      layer.addEventListener("click", async (ev) => {
        const btn = ev.target.closest("[data-alarm-set]");
        if (!btn) return;
        try {
          await api(`/api/yolo/alarms/${encodeURIComponent(id)}/state?state=${btn.dataset.alarmSet}`, { method: "POST" });
          toast("状态已更新");
          closeModal();
          analysisRefresh();
        } catch (err) { toast(err.message, true); }
      });
    });
  } catch (err) { toast(err.message, true); }
}

async function alarmAckSelected() {
  const ids = Array.from(Y.selected);
  if (!ids.length) { toast("请先勾选告警", true); return; }
  try {
    const data = await api("/api/yolo/alarms/ack", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ ids }),
    });
    toast(`已确认 ${data.acked} 条`);
    Y.selected.clear();
    analysisRefresh();
  } catch (err) { toast(err.message, true); }
}

function updateFrame(imgId, emptyId) {
  const img = $("#" + imgId);
  const empty = $("#" + emptyId);
  if (!img) return;
  img.src = `/api/camera/frame?t=${Date.now()}`;
  img.hidden = false;
  if (empty) empty.hidden = true;
  img.onerror = () => {
    img.hidden = true;
    if (empty) { empty.hidden = false; empty.textContent = "相机画面不可用"; }
  };
}

function startAnalysis() {
  if (Y.timers.analysis) return;
  analysisRefresh();
  Y.timers.analysis = setInterval(analysisRefresh, 2500);
  updateFrame("yolo-live-img", "yolo-stage-empty");
  Y.timers.frame = setInterval(() => updateFrame("yolo-live-img", "yolo-stage-empty"), 1200);
}

/* ================================================================ 算法布控 */
async function deployRefresh() {
  try {
    const [sessions, models, rules] = await Promise.all([
      api("/api/yolo/sessions"),
      api("/api/yolo/models"),
      api("/api/yolo/rules"),
    ]);
    Y.sessions = sessions.sessions || [];
    Y.models = models.models || [];
    Y.modelsDir = models.models_dir || Y.modelsDir;
    Y.rules = rules.rules || [];
    renderSessions();
    renderRules();
    $("#yolo-deploy-note").textContent = `${Y.sessions.length} 路布控 · ${Y.rules.length} 条规则`;
    $("#yolo-deploy-note").classList.remove("bad");
  } catch (err) {
    $("#yolo-deploy-note").textContent = `读取失败：${err.message}`;
    $("#yolo-deploy-note").classList.add("bad");
  }
}

function renderSessions() {
  const box = $("#yolo-session-list");
  if (!Y.sessions.length) {
    box.innerHTML = '<div class="yolo-empty">还没有布控会话，点「新增布控」开始</div>';
    return;
  }
  box.innerHTML = Y.sessions.map((s) => {
    const cls = STATE_CLS[s.state] || "";
    return `<div class="yolo-card ${s.enabled ? "" : "off"}" data-session="${esc(s.slot)}">
      <div class="yolo-card-row"><span class="yolo-dot ${cls}"></span><b>${esc((s.name || s.slot).toUpperCase())}</b>
        <span>${esc(modelLabel(s.model))}</span>
        <span style="margin-left:auto">${esc(STATE_LABEL[s.state] || s.state)}</span></div>
      <div class="yolo-card-meta"><span>阈值 ${num((s.confidence || 0) * 100, 0)}%</span>
        <span>${num(s.fps_cfg, 1)} FPS</span><span>检出 ${s.detections || 0}</span>
        <span>${esc(roiText(s.roi))}</span></div>
      <div class="yolo-actions">
        <button class="yolo-btn" data-session-act="edit" data-slot="${esc(s.slot)}" type="button">编辑</button>
        <button class="yolo-btn" data-session-act="${s.enabled ? "stop" : "start"}" data-slot="${esc(s.slot)}" type="button">${s.enabled ? "停用" : "启用"}</button>
        <button class="yolo-btn danger" data-session-act="remove" data-slot="${esc(s.slot)}" type="button">删除</button>
      </div>
    </div>`;
  }).join("");
}

function renderRules() {
  const box = $("#yolo-rule-list");
  if (!Y.rules.length) {
    box.innerHTML = '<div class="yolo-empty">还没有告警规则</div>';
    return;
  }
  box.innerHTML = Y.rules.map((r) => `
    <div class="yolo-rule">
      <div class="yolo-rule-head">
        <b>${esc(r.label || `规则 ${r.id}`)}</b>
        <span class="yolo-actions">
          <span class="yolo-tag ${r.enabled ? "acked" : ""}">${r.enabled ? "启用" : "停用"}</span>
          <button class="yolo-btn" data-rule-act="edit" data-rule="${r.id}" type="button">编辑</button>
          <button class="yolo-btn danger" data-rule-act="delete" data-rule="${r.id}" type="button">删除</button>
        </span>
      </div>
      <div class="yolo-rule-meta">
        <span>标签：${r.labels && r.labels.length ? esc(r.labels.join("、")) : "任意"}</span>
        <span>阈值 ${num((r.min_conf || 0) * 100, 0)}%</span>
        <span>最少 ${r.min_count || 1}</span>
        <span>冷却 ${r.cooldown_s || 0}s</span>
        <span>持续 ${r.dwell_s || 0}s</span>
        <span>等级 ${esc(ALARM_LEVEL[r.level] || r.level)}</span>
      </div>
    </div>`).join("");
}

function modelOptions(selected) {
  return Y.models.map((m) => `<option value="${esc(m.id)}" ${m.id === selected ? "selected" : ""}>${esc(m.label)}（${esc(m.id)}）</option>`).join("");
}

function openSessionEditor(slot) {
  const existing = Y.sessions.find((s) => s.slot === slot) || null;
  const freeSlots = ["s1", "s2", "s3", "s4"].filter((s) => !Y.sessions.some((item) => item.slot === s));
  const target = existing ? existing.slot : (freeSlots[0] || "s1");
  const roi = existing && existing.roi ? existing.roi : [0, 0, 0, 0];
  modal(existing ? `编辑布控 · ${target.toUpperCase()}` : "新增布控", `
    <form class="yolo-form" id="yolo-session-form">
      <div class="row">
        <label>槽位<select name="slot" ${existing ? "disabled" : ""}>
          ${(existing ? [target] : freeSlots.length ? freeSlots : ["s1", "s2", "s3", "s4"]).map((s) => `<option value="${s}" ${s === target ? "selected" : ""}>${s.toUpperCase()}</option>`).join("")}
        </select></label>
        <label>名称<input name="name" maxlength="20" value="${esc(existing ? (existing.name || existing.slot) : target.toUpperCase())}"/></label>
      </div>
      <label>模型<select name="model">${modelOptions(existing ? existing.model : (Y.models[0] && Y.models[0].id))}</select></label>
      <div class="row">
        <label>置信度阈值（%）<input name="confidence" type="number" min="1" max="99" value="${num((existing ? existing.confidence : 0.4) * 100, 0)}"/></label>
        <label>推理帧率 FPS<input name="fps" type="number" min="0.1" max="30" step="0.5" value="${num(existing ? existing.fps_cfg : 5, 1)}"/></label>
      </div>
      <label>ROI 区域（x,y,w,h，0~1；w/h 为 0 表示中心区域）
        <input name="roi" value="${roi.map((v) => num(v, 3)).join(",")}"/></label>
      <label class="yolo-check"><input name="enabled" type="checkbox" ${!existing || existing.enabled ? "checked" : ""}/>保存后立即启用</label>
      <div class="actions">
        <button class="yolo-btn" data-close type="button">取消</button>
        <button class="yolo-btn primary" type="submit">保存</button>
      </div>
    </form>`, false, (layer) => {
    const form = layer.querySelector("#yolo-session-form");
    form.addEventListener("submit", async (ev) => {
      ev.preventDefault();
      const roiValues = String(form.roi.value || "").split(/[,\s]+/).map((v) => Number(v) || 0);
      while (roiValues.length < 4) roiValues.push(0);
      const payload = {
        slot: existing ? target : form.slot.value,
        name: form.name.value.trim() || target,
        model: form.model.value,
        confidence: (Number(form.confidence.value) || 40) / 100,
        fps: Number(form.fps.value) || 5,
        roi: roiValues.slice(0, 4),
        enabled: form.enabled.checked,
      };
      try {
        await api("/api/yolo/sessions", {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify(payload),
        });
        toast("布控已保存");
        closeModal();
        deployRefresh();
      } catch (err) { toast(err.message, true); }
    });
  });
}

function openRuleEditor(id) {
  const rule = Y.rules.find((r) => String(r.id) === String(id)) || null;
  modal(rule ? `编辑规则 · ${rule.label}` : "新增告警规则", `
    <form class="yolo-form" id="yolo-rule-form">
      <label>规则名称<input name="label" maxlength="40" value="${esc(rule ? rule.label : "")}" placeholder="例如：湿滑地面告警"/></label>
      <label>匹配标签（逗号分隔，留空=任意标签）
        <input name="labels" value="${esc(rule && rule.labels ? rule.labels.join(",") : "")}" placeholder="wet-floor,fire"/></label>
      <div class="row">
        <label>置信度下限（%）<input name="min_conf" type="number" min="1" max="99" value="${num((rule ? rule.min_conf : 0.55) * 100, 0)}"/></label>
        <label>最少目标数<input name="min_count" type="number" min="1" max="20" value="${rule ? rule.min_count : 1}"/></label>
      </div>
      <div class="row">
        <label>冷却秒数<input name="cooldown_s" type="number" min="0" max="86400" value="${rule ? rule.cooldown_s : 300}"/></label>
        <label>持续秒数（0=立即）<input name="dwell_s" type="number" min="0" max="3600" value="${rule ? rule.dwell_s : 0}"/></label>
      </div>
      <div class="row">
        <label>等级<select name="level">
          ${["info", "warn", "alarm", "critical"].map((lv) => `<option value="${lv}" ${(rule ? rule.level : "warn") === lv ? "selected" : ""}>${ALARM_LEVEL[lv]}</option>`).join("")}
        </select></label>
        <label class="yolo-check" style="align-self:flex-end"><input name="enabled" type="checkbox" ${!rule || rule.enabled ? "checked" : ""}/>启用</label>
      </div>
      <div class="actions">
        <button class="yolo-btn" data-close type="button">取消</button>
        <button class="yolo-btn primary" type="submit">保存</button>
      </div>
    </form>`, false, (layer) => {
    const form = layer.querySelector("#yolo-rule-form");
    form.addEventListener("submit", async (ev) => {
      ev.preventDefault();
      const payload = {
        label: form.label.value.trim() || "告警规则",
        labels: String(form.labels.value || "").split(/[,，\s]+/).map((v) => v.trim()).filter(Boolean),
        min_conf: (Number(form.min_conf.value) || 55) / 100,
        min_count: Number(form.min_count.value) || 1,
        cooldown_s: Number(form.cooldown_s.value) || 0,
        dwell_s: Number(form.dwell_s.value) || 0,
        level: form.level.value,
        enabled: form.enabled.checked,
      };
      if (rule) payload.id = rule.id;
      try {
        await api("/api/yolo/rules", {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify(payload),
        });
        toast("规则已保存");
        closeModal();
        deployRefresh();
      } catch (err) { toast(err.message, true); }
    });
  });
}

async function sessionAction(slot, action) {
  if (action === "remove" && !confirm(`删除布控 ${slot.toUpperCase()}？`)) return;
  try {
    await api(`/api/yolo/sessions/${encodeURIComponent(slot)}/action?action=${action}`, { method: "POST" });
    toast(action === "remove" ? "已删除" : (action === "stop" ? "已停用" : "已启用"));
    deployRefresh();
  } catch (err) { toast(err.message, true); }
}

function startDeploy() {
  if (Y.timers.deploy) return;
  deployRefresh();
  Y.timers.deploy = setInterval(deployRefresh, 4000);
  updateFrame("yolo-deploy-img", "yolo-deploy-empty");
  Y.timers.frame = setInterval(() => updateFrame("yolo-deploy-img", "yolo-deploy-empty"), 1500);
}

/* ================================================================ 模型管理 */
async function modelsRefresh() {
  try {
    const data = await api("/api/yolo/models");
    Y.models = data.models || [];
    Y.modelsDir = data.models_dir || "";
    renderModels();
    $("#yolo-models-note").textContent = `${Y.models.length} 个模型 · ${Y.modelsDir}`;
    $("#yolo-models-note").classList.remove("bad");
  } catch (err) {
    $("#yolo-models-note").textContent = `读取失败：${err.message}`;
    $("#yolo-models-note").classList.add("bad");
  }
}

function renderModels() {
  const box = $("#yolo-model-grid");
  const empty = $("#yolo-model-empty");
  $("#yolo-model-total").textContent = `${Y.models.length} 个`;
  if (!Y.models.length) {
    box.innerHTML = "";
    empty.hidden = false;
    return;
  }
  empty.hidden = true;
  box.innerHTML = Y.models.map((m) => `
    <div class="yolo-model">
      <div class="yolo-model-head"><b title="${esc(m.label)}">${esc(m.label)}</b>
        ${m.running ? '<span class="yolo-tag acked">运行中</span>' : ""}
        ${m.builtin ? '<span class="yolo-tag">内置</span>' : ""}
      </div>
      <div class="yolo-model-sub"><span title="${esc(m.id)}">${esc(m.id)}</span>
        <span title="${esc(m.file)}">${esc(m.file)}</span></div>
      <div class="yolo-model-meta">
        <span class="yolo-tag">${esc(m.task)}</span><span class="yolo-tag">${esc(m.backend)}</span>
        <span class="yolo-tag">${m.size}×${m.size}</span><span class="yolo-tag">${num(m.fps, 1)} FPS</span>
        <span class="yolo-tag">${(m.classes || []).length} 类</span>
      </div>
      <div class="yolo-model-foot"><span>${fmtBytes(m.file_size)}</span>
        <span class="yolo-actions">
          <button class="yolo-btn" data-model-edit="${esc(m.id)}" type="button">编辑</button>
          <button class="yolo-btn danger" data-model-del="${esc(m.id)}" type="button">删除</button>
        </span></div>
    </div>`).join("");
}

function modelFormFields(model) {
  return `
    <label>显示名<input name="label" maxlength="80" value="${esc(model ? model.label : "")}"/></label>
    <div class="row">
      <label>任务类型<input name="task" maxlength="32" value="${esc(model ? model.task : "detect")}"/></label>
      <label>后端<select name="backend">
        <option value="rknn" ${!model || model.backend === "rknn" ? "selected" : ""}>rknn（NPU）</option>
        <option value="opencv_face" ${model && model.backend === "opencv_face" ? "selected" : ""}>opencv_face（CPU）</option>
      </select></label>
    </div>
    <div class="row">
      <label>输入尺寸<input name="size" type="number" min="32" max="4096" step="32" value="${model ? model.size : 640}"/></label>
      <label>设计帧率<input name="fps" type="number" min="0.1" max="60" step="0.5" value="${model ? num(model.fps, 1) : 5}"/></label>
    </div>
    <label>类别（逗号分隔，顺序与模型输出一致）
      <textarea name="classes">${esc(model ? (model.classes || []).join(", ") : "")}</textarea></label>
    <label>显示类别下标（逗号分隔，留空=全部）
      <input name="display_classes" value="${esc(model ? (model.display_classes || []).join(", ") : "")}"/></label>`;
}

function openModelEditor(id) {
  const model = Y.models.find((m) => m.id === id) || null;
  if (!model) return;
  modal(`编辑模型 · ${model.id}`, `
    <form class="yolo-form" id="yolo-model-form">
      <label>模型 ID<input name="model_id" maxlength="64" value="${esc(model.id)}"/></label>
      <label>设备文件名<input value="${esc(model.file)}" disabled/></label>
      ${modelFormFields(model)}
      <div class="actions">
        <button class="yolo-btn" data-close type="button">取消</button>
        <button class="yolo-btn primary" type="submit">保存</button>
      </div>
    </form>`, false, (layer) => {
    const form = layer.querySelector("#yolo-model-form");
    form.addEventListener("submit", async (ev) => {
      ev.preventDefault();
      const payload = {
        model_id: form.model_id.value.trim(),
        label: form.label.value.trim(),
        task: form.task.value.trim(),
        backend: form.backend.value,
        size: Number(form.size.value) || 640,
        fps: Number(form.fps.value) || 5,
        classes: String(form.classes.value || "").split(/[,，\n]+/).map((v) => v.trim()).filter(Boolean),
        display_classes: String(form.display_classes.value || "").split(/[,，\s]+/).map((v) => Number(v)).filter((v) => Number.isFinite(v)),
      };
      try {
        await api(`/api/yolo/models/${encodeURIComponent(model.id)}`, {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify(payload),
        });
        toast("模型信息已更新");
        closeModal();
        modelsRefresh();
      } catch (err) { toast(err.message, true); }
    });
  });
}

function openModelUpload() {
  modal("上传 YOLO 模型", `
    <form class="yolo-form" id="yolo-upload-form">
      <label>模型文件（.rknn / .onnx）
        <input name="file" type="file" accept=".rknn,.onnx"/></label>
      <div class="row">
        <label>设备文件名<input name="name" maxlength="128" placeholder="留空取所选文件名"/></label>
        <label>模型 ID<input name="model_id" maxlength="64" placeholder="留空取文件名去扩展名"/></label>
      </div>
      ${modelFormFields(null)}
      <p class="yolo-note">上传目录：${esc(Y.modelsDir || "读取中…")}</p>
      <div class="actions">
        <button class="yolo-btn" data-close type="button">取消</button>
        <button class="yolo-btn primary" type="submit">上传并入库</button>
      </div>
    </form>`, false, (layer) => {
    const form = layer.querySelector("#yolo-upload-form");
    form.addEventListener("submit", async (ev) => {
      ev.preventDefault();
      const file = form.file.files && form.file.files[0];
      if (!file) { toast("请选择模型文件", true); return; }
      if (!Y.modelsDir) { toast("模型目录未知，请先刷新", true); return; }
      const name = form.name.value.trim() || file.name;
      const modelId = form.model_id.value.trim() || file.name.replace(/\.[^.]+$/, "");
      const submit = form.querySelector('button[type="submit"]');
      submit.disabled = true;
      submit.textContent = "上传中…";
      try {
        const res = await fetch(`/api/fs/?op=upload&dir=${encodeURIComponent(Y.modelsDir)}`, {
          method: "PUT", credentials: "same-origin",
          headers: { "X-Filename": name }, body: file,
        });
        const up = await res.json().catch(() => ({}));
        if (!res.ok || up.ok === false) throw new Error(up.error || `上传失败 HTTP ${res.status}`);
        await api("/api/yolo/models/register", {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            name, model_id: modelId,
            label: form.label.value.trim() || modelId,
            task: form.task.value.trim() || "detect",
            backend: form.backend.value,
            size: Number(form.size.value) || 640,
            fps: Number(form.fps.value) || 5,
            classes: String(form.classes.value || "").split(/[,，\n]+/).map((v) => v.trim()).filter(Boolean),
            display_classes: String(form.display_classes.value || "").split(/[,，\s]+/).map((v) => Number(v)).filter((v) => Number.isFinite(v)),
          }),
        });
        toast("模型已入库，可立即布控");
        closeModal();
        modelsRefresh();
      } catch (err) {
        toast(err.message, true);
        submit.disabled = false;
        submit.textContent = "上传并入库";
      }
    });
  });
}

async function modelDelete(id) {
  const model = Y.models.find((m) => m.id === id);
  if (!confirm(`删除模型 ${model ? model.label : id}？设备上的模型文件也会删除。`)) return;
  try {
    await api(`/api/yolo/models/${encodeURIComponent(id)}`, { method: "DELETE" });
    toast("模型已删除");
    modelsRefresh();
  } catch (err) { toast(err.message, true); }
}

function startModels() {
  if (!Y.timers.models) Y.timers.models = setInterval(modelsRefresh, 6000);
  modelsRefresh();
}

/* ================================================================ 绑定 */
function bindAnalysis() {
  $("#yolo-live-refresh")?.addEventListener("click", () => analysisRefresh());
  $("#yolo-alarm-hours")?.addEventListener("change", (ev) => {
    Y.hours = Number(ev.target.value) || 24; Y.page = 0; analysisRefresh();
  });
  $("#yolo-alarm-state")?.addEventListener("change", (ev) => {
    Y.stateFilter = ev.target.value; Y.page = 0; analysisRefresh();
  });
  let timer = 0;
  $("#yolo-alarm-search")?.addEventListener("input", (ev) => {
    clearTimeout(timer);
    const value = ev.target.value.trim();
    timer = setTimeout(() => { Y.q = value; Y.page = 0; analysisRefresh(); }, 320);
  });
  $("#yolo-alarm-refresh")?.addEventListener("click", () => analysisRefresh());
  $("#yolo-alarm-ack")?.addEventListener("click", alarmAckSelected);
  $("#yolo-alarm-summary")?.addEventListener("click", (ev) => {
    const btn = ev.target.closest("[data-alarm-state]");
    if (!btn) return;
    Y.stateFilter = btn.dataset.alarmState; Y.page = 0; analysisRefresh();
  });
  $("#yolo-alarm-pager")?.addEventListener("click", (ev) => {
    const btn = ev.target.closest("[data-page]");
    if (!btn || btn.disabled) return;
    Y.page = Math.max(0, Number(btn.dataset.page) || 0);
    analysisRefresh();
  });
  $("#yolo-alarm-table")?.addEventListener("click", (ev) => {
    const pick = ev.target.closest("[data-alarm-pick]");
    if (pick) {
      if (pick.checked) Y.selected.add(pick.dataset.alarmPick);
      else Y.selected.delete(pick.dataset.alarmPick);
      return;
    }
    const open = ev.target.closest("[data-alarm-open]");
    if (open) { openAlarmDetail(open.dataset.alarmOpen); return; }
    const row = ev.target.closest("tr[data-alarm-id]");
    if (row) openAlarmDetail(row.dataset.alarmId);
  });
  $("#yolo-alarm-export")?.addEventListener("click", (ev) => {
    ev.preventDefault();
    const params = new URLSearchParams({ hours: String(Y.hours) });
    if (Y.stateFilter) params.set("state", Y.stateFilter);
    if (Y.q) params.set("q", Y.q);
    window.open(`/api/yolo/alarms/export.csv?${params.toString()}`, "_blank");
  });
}

function bindDeploy() {
  $("#yolo-deploy-refresh")?.addEventListener("click", () => deployRefresh());
  $("#yolo-session-new")?.addEventListener("click", () => openSessionEditor(null));
  $("#yolo-rule-new")?.addEventListener("click", () => openRuleEditor(null));
  $("#yolo-session-list")?.addEventListener("click", (ev) => {
    const btn = ev.target.closest("[data-session-act]");
    if (!btn) return;
    const slot = btn.dataset.slot;
    const act = btn.dataset.sessionAct;
    if (act === "edit") openSessionEditor(slot);
    else sessionAction(slot, act);
  });
  $("#yolo-rule-list")?.addEventListener("click", async (ev) => {
    const btn = ev.target.closest("[data-rule-act]");
    if (!btn) return;
    const id = btn.dataset.rule;
    if (btn.dataset.ruleAct === "edit") { openRuleEditor(id); return; }
    if (!confirm("删除这条告警规则？")) return;
    try {
      await api(`/api/yolo/rules/${encodeURIComponent(id)}`, { method: "DELETE" });
      toast("规则已删除");
      deployRefresh();
    } catch (err) { toast(err.message, true); }
  });
}

function bindModels() {
  $("#yolo-models-refresh")?.addEventListener("click", () => modelsRefresh());
  $("#yolo-models-reload")?.addEventListener("click", async () => {
    try {
      await api("/api/yolo/models/reload", { method: "POST" });
      toast("已重新加载模型库");
      modelsRefresh();
    } catch (err) { toast(err.message, true); }
  });
  $("#yolo-models-upload")?.addEventListener("click", openModelUpload);
  $("#yolo-model-grid")?.addEventListener("click", (ev) => {
    const edit = ev.target.closest("[data-model-edit]");
    if (edit) { openModelEditor(edit.dataset.modelEdit); return; }
    const del = ev.target.closest("[data-model-del]");
    if (del) modelDelete(del.dataset.modelDel);
  });
}

/* ================================================================ 导出 */
export function initYoloViews() {
  if (Y.bound) return;
  Y.bound = true;
  bindAnalysis();
  bindDeploy();
  bindModels();
}

function stopTimers() {
  clearInterval(Y.timers.analysis); clearInterval(Y.timers.deploy);
  clearInterval(Y.timers.models); clearInterval(Y.timers.frame);
  Y.timers.analysis = 0; Y.timers.deploy = 0; Y.timers.models = 0; Y.timers.frame = 0;
}

export function setYoloTabVisible(tab) {
  if (Y.tab === tab) return;
  Y.tab = tab;
  stopTimers();
  closeModal();
  if (tab === "analysis") startAnalysis();
  else if (tab === "deploy") startDeploy();
  else if (tab === "models") startModels();
}
