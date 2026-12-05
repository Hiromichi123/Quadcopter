/**
 * 语音生成（TTS 语音库）页签。
 *
 * 数据链路：
 *   表单 → POST /api/voice/save {id?,name,text} → 元数据落盘（待生成）
 *   生成 → POST /api/voice/generate {id} → web_server fork scripts/voice_gen.py
 *          （edge-tts 云端合成 → 48k 单声道 wav → ~/briefing_audio/voice_<id>.wav）
 *   播放 → POST /api/voice/play {id} → 复用 /rl_briefing/play，从板端 A311 喇叭出声
 *
 * 状态：pending 待生成 / generating 生成中 / done 已完成 / failed 生成失败。
 * 只在页签可见时轮询（1.5s），生成中能实时看到状态变化。
 */

const STATUS_TEXT = {pending: '待生成', generating: '生成中', done: '已完成', failed: '生成失败'};
let visible = false;
let timer = 0;
let items = [];
let lastSig = '';      // 上次渲染的数据指纹，避免轮询空转重绘
let editingId = '';
let busy = false;
let els = {};

function el(id) { return document.querySelector('#' + id); }

function setHint(text) {
  if (els.hint) els.hint.textContent = text;
}

export function initVoiceView() {
  els = {
    name: el('brain-voice-name'),
    text: el('brain-voice-text'),
    save: el('brain-voice-save'),
    cancel: el('brain-voice-cancel'),
    stop: el('brain-voice-stop'),
    hint: el('brain-voice-hint'),
    count: el('brain-voice-count'),
    list: el('brain-voice-list'),
  };
  if (!els.list) return;
  els.save.addEventListener('click', saveVoice);
  els.cancel.addEventListener('click', resetForm);
  els.stop.addEventListener('click', () => send('stop', {}, '已请求停止播放'));
}

export function setVoiceViewVisible(value) {
  visible = !!value;
  clearInterval(timer);
  timer = 0;
  if (!visible) return;
  loadList();
  timer = setInterval(loadList, 1500);
}

async function api(path, body) {
  const response = await fetch(`/api/voice/${path}`, {
    method: body === undefined ? 'GET' : 'POST',
    headers: body === undefined ? undefined : {'Content-Type': 'application/json'},
    body: body === undefined ? undefined : JSON.stringify(body),
    cache: 'no-store',
    signal: AbortSignal.timeout(15000),
  });
  const data = await response.json().catch(() => null);
  if (!response.ok || !data || !data.ok)
    throw Error((data && data.error) || ('HTTP ' + response.status));
  return data;
}

async function loadList() {
  if (!visible) return;
  try {
    const data = await api('list');
    const next = Array.isArray(data.items) ? data.items : [];
    // 数据没变就不重绘：1.5s 轮询整表替换会让按钮的可点区间被反复销毁
    const sig = JSON.stringify(next);
    if (sig === lastSig) return;
    lastSig = sig;
    items = next;
    renderList();
  } catch (error) {
    if (els.hint) els.hint.textContent = `列表不可用：${error.message}`;
  }
}

function formatTime(ts) {
  const sec = Number(ts);
  if (!Number.isFinite(sec) || sec <= 0) return '—';
  const d = new Date(sec * 1000);
  const p = (n) => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
}

function genText(it) {
  if (it.status === 'generating') return '计时中…';
  const s = Number(it.gen_seconds);
  return Number.isFinite(s) && s > 0 ? `${s.toFixed(1)} s` : '—';
}

function renderList() {
  if (!els.list) return;
  if (els.count) els.count.textContent = `${items.length} 条`;
  if (!items.length) {
    els.list.innerHTML = '<li class="maps-empty">还没有语音，填好名称和内容后点「保存」。</li>';
    return;
  }
  const frag = document.createDocumentFragment();
  for (const it of items) {
    const li = document.createElement('li');
    li.className = 'voice-item';
    li.dataset.id = it.id;

    const head = document.createElement('div');
    head.className = 'voice-item-head';
    const name = document.createElement('span');
    name.className = 'voice-item-name';
    name.textContent = it.name;
    const badge = document.createElement('span');
    badge.className = `voice-status is-${it.status}`;
    badge.textContent = STATUS_TEXT[it.status] || it.status;
    head.append(name, badge);
    li.append(head);

    const meta = document.createElement('p');
    meta.className = 'voice-item-meta';
    meta.textContent = `创建时间 ${formatTime(it.created_at)} · 生成耗时 ${genText(it)}`;
    li.append(meta);

    const text = document.createElement('p');
    text.className = 'voice-item-text';
    text.textContent = it.text;
    li.append(text);

    if (it.status === 'failed' && it.error) {
      const err = document.createElement('p');
      err.className = 'voice-item-error';
      err.textContent = it.error;
      li.append(err);
    }

    const actions = document.createElement('div');
    actions.className = 'voice-item-actions';
    const add = (label, cls, disabled, handler) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'lidar-btn ' + cls;
      b.textContent = label;
      b.disabled = !!disabled || busy;
      b.addEventListener('click', handler);
      actions.append(b);
    };
    add('▶ 播放', 'is-play', it.status !== 'done', () => playVoice(it));
    add(it.status === 'done' ? '重新生成' : '生成', 'is-gen',
        it.status === 'generating', () => generateVoice(it));
    add('编辑', 'is-edit', false, () => editVoice(it));
    add('删除', 'is-del', false, () => deleteVoice(it));
    li.append(actions);
    frag.append(li);
  }
  els.list.replaceChildren(frag);
}

function editVoice(it) {
  editingId = it.id;
  els.name.value = it.name;
  els.text.value = it.text;
  els.cancel.hidden = false;
  els.save.textContent = '保存修改';
  setHint(`正在编辑「${it.name}」；修改内容后需要重新生成。`);
  els.name.focus();
}

function resetForm() {
  editingId = '';
  els.name.value = '';
  els.text.value = '';
  els.cancel.hidden = true;
  els.save.textContent = '保存';
  setHint('填写名称与内容后保存。');
}

async function saveVoice() {
  if (busy) return;
  const name = els.name.value.trim();
  const text = els.text.value.trim();
  if (!name) { setHint('请填写语音名称'); return; }
  if (!text) { setHint('请填写语音内容'); return; }
  busy = true;
  renderList();
  const wasEditing = !!editingId;
  let newId = '';
  try {
    const data = await api('save', {id: editingId, name, text});
    if (!wasEditing) newId = data.id || '';
    setHint(wasEditing ? '已保存；内容有变化时状态会回到「待生成」。' : '已添加，开始生成语音…');
    resetForm();
    await loadList();
  } catch (error) {
    setHint(`保存失败：${error.message}`);
  } finally {
    busy = false;
    renderList();
  }
  // 新建后直接生成，省一次点击
  const created = newId ? items.find((x) => x.id === newId) : null;
  if (created && created.status === 'pending') generateVoice(created);
}

async function generateVoice(it) {
  if (busy) return;
  busy = true;
  renderList();
  setHint(`正在生成「${it.name}」…`);
  try {
    await api('generate', {id: it.id});
    await loadList();
  } catch (error) {
    setHint(`生成失败：${error.message}`);
  } finally {
    busy = false;
    renderList();
  }
}

async function playVoice(it) {
  if (busy) return;
  busy = true;
  renderList();
  setHint(`正在播放「${it.name}」…`);
  try {
    await api('play', {id: it.id});
    setHint(`正在播放「${it.name}」（板端喇叭）`);
  } catch (error) {
    setHint(`播放失败：${error.message}`);
  } finally {
    busy = false;
    renderList();
  }
}

async function deleteVoice(it) {
  if (busy) return;
  if (!window.confirm(`删除语音「${it.name}」及其音频？`)) return;
  busy = true;
  renderList();
  try {
    await api('delete', {id: it.id});
    if (editingId === it.id) resetForm();
    setHint(`已删除「${it.name}」`);
    await loadList();
  } catch (error) {
    setHint(`删除失败：${error.message}`);
  } finally {
    busy = false;
    renderList();
  }
}

async function send(action, body, okText) {
  try {
    await api(action, body);
    setHint(okText);
  } catch (error) {
    setHint(`操作失败：${error.message}`);
  }
}
