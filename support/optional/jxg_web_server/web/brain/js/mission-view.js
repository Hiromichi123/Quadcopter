/**
 * 任务系统页签（两个）：**任务状态**（执行页） + **任务管理**（列表/编排）。
 *
 *   任务状态（brain-mission-control-view）—— 只干"执行 + 看情况"：
 *     · 当前加载的任务  · 下发执行 / 停止（急停）（按钮和状态栏都放大，现场远看也清楚）
 *     · 相位/进度/结果  · 狗端等确认时的「继续 / 放弃」
 *   任务管理（brain-mission-mgr-control-view）—— 只管"存、选、改、看"：
 *     · 任务列表（点行选中 / 修改 / 删除 / 新增）
 *     · 「加载到执行页」把选中的任务送去执行页（会**自动切到任务状态页签**）
 *     · 任务文件导出 / 导入
 *     · 子页面：点「新增」或「修改」才进来 —— 步骤编排（调色板/参数就地改/排序复制删除）
 *
 * 三个名字别混：**选中**（任务管理里选中的，决定编辑和导出对象）、
 * **加载**（送去执行页的那个，决定"下发执行"发什么）、**运行中**（狗端正在跑的那个，来自 2Hz 状态）。
 *
 * 链路（不变）：
 *   本页 → (rosbridge :9090) → /dog/mission (std_msgs/String, JSON) → dog_node 解析执行
 *          ←                    /dog/mission_status (2Hz 心跳 + 变化时)     ← 进度/等确认
 *          →                    /dog/mission_cmd   (confirm/reject/abort)
 *
 * 几个刻意的取舍：
 *
 * 1. **状态以狗端发的为准**（和雷达建图开关那套同一个设计）。刷新页面/断线重连后，
 *    靠 2Hz 的状态自动对齐，本页不自己记"任务跑到哪了"。状态超过 1.5s 没来就显示
 *    「狗端未上线」并把下发按钮禁掉 —— 否则操作员点了没反应会以为是自己点的姿势不对。
 *
 * 2. **自己建 ROSLIB.Topic，不往 ros-bridge.js?v=982 里加东西**。那个文件是全局单例、
 *    被 8 个模块共享（改它要同步 bump 9 处 ?v=，漏一处会加载两份模块实例导致订阅静默失效）。
 *    这里只借它的连接：getRosClient()。写法照 js/ros-debug.js?v=2026102001
 *
 * 3. **本页的校验只是"提前告诉操作员"，权威校验在狗端**（core_2026 的 mission_plan.cpp）。
 *    两边不一致时以狗端为准，状态里会带 rejected + 原因。
 *
 * 两个面板共用一份状态（任务表、选中、加载、ROS 连接），所以是**一个模块**、
 * 三个出口（init / setXMissionViewVisible / setMissionMgrViewVisible），不拆成两个文件。
 */
import { getRosClient, addStatusListener } from './ros-bridge.js?v=2026110701';
import { ROSLIB } from './roslib-shim.js?v=2026110303';
import { createMissionMap } from './mission-map.js?v=2026103102';
import { loadPCDProgressive } from './pcd-loader.js?v=2026103102';
import { validOrigin, worldToNavigation, navigationToWorld } from './navigation-frame.js?v=2026103102';
let rxOrigin = null, navigationOrigin = null, navigationOriginAt = 0;

const MISSION_TOPIC        = '/tracked_base/mission';
const MISSION_CMD_TOPIC    = '/tracked_base/mission_cmd';
const MISSION_STATUS_TOPIC = '/tracked_base/mission_status';

const LS_MISSIONS_KEY  = 'web_tracked_missions_v1';           // 已存任务列表（形状没变，向后兼容）
const LS_SELECTED_KEY  = 'web_tracked_mission_selected_v1';   // 任务管理里选中的任务名
const LS_LOADED_KEY    = 'web_tracked_mission_loaded_v1';     // 任务状态页里加载的任务名
const STATUS_STALE_MS  = 1500;   // 状态多久没来就认为狗端不在

/** 正在跑的相位里，这两个不允许再下发新任务（狗端也会丢，但界面先说清楚） */
const RUNNING_PHASES = ['running', 'waiting_confirm'];

/**
 * 步骤类型表 —— 与狗端 `mission_plan.hpp` 的 StepType 一一对应，字段名就是 JSON 的键。
 * `def` 是新增该步骤时的默认值（照狗端 HAL 的默认值取，点一下就是能跑的）。
 */
const STEP_TYPES = [
    { type: 'goto', label: '到点（仅位置）',
      fields: [
          { k: 'x', label: 'x（启动前向）', unit: 'm', def: 1.0, step: 0.1 },
          { k: 'y', label: 'y', unit: 'm', def: 0.0, step: 0.1 },
          { k: 'goto_timeout_s', label: '超时', unit: 's', def: 120, step: 5 },
      ], extra: ['z'] },
    { type: 'goto_pose', label: '带航向到点',
      fields: [
          { k: 'x', label: 'x（启动前向）', unit: 'm', def: 1.0, step: 0.1 },
          { k: 'y', label: 'y', unit: 'm', def: 0.0, step: 0.1 },
          { k: 'yaw', label: '航向', unit: 'rad', def: 0, step: 0.1 },
          { k: 'goto_timeout_s', label: '超时', unit: 's', def: 120, step: 5 },
      ],
      // z 只用于在 3D 视图里把航点标记放到点击的高度上；**不进 JSON**
      // （planOf 只导出 fields，extra 不会出去 —— 狗端的 goto 是 2D 的）
      extra: ['z'] },
    { type: 'wait', label: '等待',
      fields: [{ k: 'duration_s', label: '时长', unit: 's', def: 5, step: 1 }] },

];

const STEP_BY_TYPE = new Map(STEP_TYPES.map((s) => [s.type, s]));

/** 相位 → 给操作员看的中文 + 颜色档（'ok' | 'warn' | 'bad' | ''） */
const PHASE_TEXT = {
    idle:            ['空闲（等待下发）', ''],
    running:         ['执行中', 'ok'],
    waiting_confirm: ['等待确认', 'warn'],
    done:            ['已完成', 'ok'],
    aborted:         ['已急停中止', 'warn'],
    failed:          ['失败', 'bad'],
    rejected:        ['任务被拒', 'bad'],
};

let els = {};
let rosOnline = false;

let txMission = null;   // ROSLIB.Topic 发布器
let txCmd     = null;
let rxStatus  = null;

/** 已存任务 [{name, confirm, steps, savedAt}] */
let missions = [];
let localMissions = [];
const LS_SERVER_NAMES_KEY = 'web_tracked_mission_server_names_v1';
let knownServerNames = new Set();
let initialized = false, disposed = false, mutationBusy = false;
let lifecycleGeneration = 0;
let pollTimer = null, countdownTimer = null, activeRequest = null;
let requestQueue = Promise.resolve(), pollPromise = null;
let scheduleSynced = false, clockOffset = 0, syncedAt = 0, dueRefreshKey = '';
let scheduleFingerprint = '';
/** 任务管理里选中的任务名（空 = 没选） */
let selectedName = '';
/** 任务状态页里加载的任务名（空 = 没加载） */
let loadedName = '';
// One-shot execution preference, never stored in saved missions or daily schedules.
let executionAuto = false;
let executionPending = null;
/** 任务列表：搜索词 + 当前页（与平台任务模板列表一致的筛选/分页逻辑） */
let missionSearch = '';
let missionPage = 0;
const MISSION_PAGE_SIZE = 10;

// ── 平台下发记录（任务历史）──────────────────────────────
// 平台的任务/任务历史是权威记录；本板只读展示，方便现场不切平台也能看到下发结果。
// 复用地图直传那套平台地址/令牌配置（localStorage），浏览器跨源 GET，令牌走 X-Robot-Token。
const PLATFORM_KEY = 'jxg_platform_map_upload';
const PLATFORM_RUNS_DEFAULT = {
    url: 'http://127.0.0.1:8080',
    token: '',
};

// 平台配对后由板子服务端保存令牌/地址（GET /api/devcfg），优先于手填配置
let platformAuthCfg = null;
let platformAuthLoading = false;
/** 本板网页 API 需要登录令牌(localStorage 的 jxg_admin_token)或 cookie */
function loadPlatformAuth() {
    if (platformAuthCfg || platformAuthLoading) return;
    platformAuthLoading = true;
    let admin = '';
    try { admin = (localStorage.getItem('jxg_admin_token') || '').trim(); } catch { /* 无痕模式 */ }
    const url = '/api/devcfg' + (admin ? `?token=${encodeURIComponent(admin)}` : '');
    fetch(url, { cache: 'no-store' })
        .then((r) => (r.ok ? r.json() : null))
        .then((d) => {
            if (d && (d.token || d.platform_url)) {
                platformAuthCfg = { url: String(d.platform_url || ''), token: String(d.token || '') };
            }
        })
        .catch(() => { /* 旧固件无此接口时继续用 localStorage */ })
        .finally(() => { platformAuthLoading = false; });
}
loadPlatformAuth();
const PLATFORM_RUNS_POLL_MS = 5000;
const PLATFORM_RUNS_PAGE_SIZE = 10;
const RUN_STATUS = {
    sent:      ['已下发', 'is-ok'],
    pending:   ['等待执行', 'is-warn'],
    queued:    ['待执行', 'is-warn'],
    running:   ['执行中', 'is-ok'],
    paused:    ['已暂停', 'is-warn'],
    done:      ['已完成', 'is-ok'],
    failed:    ['异常终止', 'is-bad'],
    cancelled: ['已取消', 'is-bad'],
};
const RUN_TRIGGER = { manual: '临时任务', schedule: '计划任务', trigger: '触发任务' };
let platformRuns = [];
let platformRunsAt = 0;
let platformRunsError = '';
let platformRunsLoading = false;
let platformRunsSearch = '';
let platformRunsPage = 0;
let platformRunsTimer = null;
let platformRunsActive = false;
let platformRunsAbort = null;
// 单条平台下发记录详情（只读；由任务管理子页面展示）
let platformRunDetailId = 0;
let platformRunDetail = null;
let platformRunDetailError = '';
let platformRunDetailAt = 0;
let platformRunDetailLoading = false;
let platformRunDetailAbort = null;

// 平台离线时仍可查看最近一次成功拉取的记录（浏览器本地缓存，按记录 id 分条）
const PLATFORM_RUNS_CACHE_KEY = 'jxg_platform_runs_cache_v1';
const PLATFORM_RUN_DETAIL_CACHE_KEY = (id) => `jxg_platform_run_detail_v1_${id}`;
let platformRunsFromCache = false;
let platformRunsCachedAt = 0;
let platformRunDetailFromCache = false;

function readCache(key) {
    try { return JSON.parse(localStorage.getItem(key) || 'null'); } catch { return null; }
}
function writeCache(key, value) {
    try { localStorage.setItem(key, JSON.stringify(value)); } catch { /* 空间不足/无痕模式忽略 */ }
}
function loadPlatformRunsCache() {
    const cached = readCache(PLATFORM_RUNS_CACHE_KEY);
    if (!cached || !Array.isArray(cached.runs)) return false;
    platformRuns = cached.runs;
    platformRunsCachedAt = Number(cached.at) || 0;
    platformRunsFromCache = true;
    return true;
}
function savePlatformRunsCache() {
    writeCache(PLATFORM_RUNS_CACHE_KEY, { at: platformRunsAt, runs: platformRuns.slice(0, 200) });
}

function statusIdentity(status) {
    // Heartbeat elapsed_s changes even for the same old rejection.
    return JSON.stringify([status?.phase, status?.name, status?.index, status?.total, status?.msg]);
}

function executionLocked() {
    return !!executionPending || !rosOnline || !lastStatus ||
        nowMs() - lastStatusAt >= STATUS_STALE_MS || RUNNING_PHASES.includes(lastStatus.phase);
}

function setExecutionAuto(value) {
    if (executionLocked()) return false;
    executionAuto = !!value;
    renderStatus();
    return true;
}

function loadForExecution(name) {
    if (executionPending || (lastStatus && RUNNING_PHASES.includes(lastStatus.phase))) return false;
    if (!findMission(name)) return false;
    loadedName = name;
    executionAuto = false;
    persistMissions();
    renderStatus();
    return true;
}
/** 任务管理子页面里正在编辑的草稿 {name, confirm, steps}；不在子页面时是 null */
let draft = null;
/** 进编排层时那份任务的原名（'' = 新增）。保存时用它判断"是不是改了已加载那个的名字" */
let draftOrigin = '';
let scheduleStates = new Map();
/** 点云地图视图（编辑器里那个）—— 懒建：真用到编辑器时才创建 WebGL 上下文 */
let mapView = null;
/** 当前已装进视图的地图名（避免重复加载同一张） */
let mapLoadedName = '';
let mapLoading = null;
let mapListGeneration = 0;
/** 地图列表（来自 webserver 的 /api/maps）*/
let mapList = [];
/** 任务管理的两个子视图：'list' | 'editor' */
let mgrView = 'list';

let lastStatus = null;        // 最近一条状态（对象）
let lastStatusAt = 0;         // 本地收到时刻 —— 不信狗端的时间戳
let staleTimer = null;
let lastRunningTag = null;    // 上一拍"哪个任务在跑"，用来决定要不要重画列表

// ── 小工具 ───────────────────────────────────────────────
function nowMs() { return Date.now(); }

function num(v, fallback = 0) {
    const n = Number(v);
    return Number.isFinite(n) ? n : fallback;
}

function esc(s) {
    return String(s == null ? '' : s)
        .replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;')
        .replace(/"/g, '&quot;').replace(/'/g, '&#39;');
}

function defaultParams(type) {
    const def = STEP_BY_TYPE.get(type);
    const p = {};
    for (const f of def ? def.fields : []) p[f.k] = f.def;
    for (const f of (def && def.text) || []) p[f.k] = f.def;
    return p;
}

function makeStep(type) { return { type, params: defaultParams(type) }; }

function isWaypoint(type) { return type === 'goto' || type === 'goto_pose'; }

/**
 * 步骤的**归一化**：一律转成编排格式 `{type, params:{...}}`，认不出的类型丢掉。
 *
 * 为什么要它：步骤有两种写法在流通 ——
 *   · 编排格式 `{type:'move', params:{vx:0.1,...}}`（本模块内部、编辑器用）
 *   · JSON 平铺 `{type:'move', vx:0.1,...}`（下发给狗端的、导入文件里的）
 * 早期版本把后者直接存进了 localStorage，读回来就会 `s.params` 是 undefined。
 * 所有外部来源（localStorage / 导入文件 / 粘贴的 JSON）都要先过这一道。
 */
function normalizeSteps(raw) {
    return (raw || []).map((s) => {
        if (!s || !s.type) return null;
        const def = STEP_BY_TYPE.get(s.type);
        if (!def) return null;                    // 不认识的类型：狗端也会拒，别留着
        const params = defaultParams(s.type);     // 先铺一层默认值
        const src = (s.params && typeof s.params === 'object') ? s.params : s;
        for (const f of def.fields) {
            if (src[f.k] != null) params[f.k] = num(src[f.k], f.def);
        }
        // 文本类字段（话题 / 类型 / 负载）：平台下发的是平铺字符串，原样留着
        for (const f of (def.text || [])) {
            const v = src[f.k];
            params[f.k] = v == null ? f.def : (typeof v === 'object' ? JSON.stringify(v) : String(v));
        }
        // 界面专用的额外字段（如 goto 的 z）：存是要存的，导出 JSON 时不会带上
        for (const k of (def.extra || [])) {
            if (src[k] != null) params[k] = num(src[k], 0);
        }
        return { type: s.type, params };
    }).filter(Boolean);
}

function stepLabel(type) {
    const d = STEP_BY_TYPE.get(type);
    return d ? d.label : type;
}

/** 新任务/模板的默认内容：一条能跑起来的最短序列，操作员改数字即可 */
function templateMission() {
    return {
        name: '巡检A',
        confirm: 'each',
        steps: [],
    };
}

/** 把 {name, confirm, steps} 变成下发给狗端的那份 JSON 对象 */
function planOf(m) {
    const plan = {
        version: 1,
        name: String(m.name || '未命名任务').slice(0, 32),
        confirm: m.confirm === 'none' ? 'none' : 'each',
        steps: (m.steps || []).map((s) => {
            const def = STEP_BY_TYPE.get(s.type);
            const out = { type: s.type };
            for (const f of def ? def.fields : []) out[f.k] = num(s.params[f.k], f.def);
            for (const f of (def && def.text) || []) out[f.k] = String(s.params[f.k] ?? f.def ?? '');
            return out;
        }),
    };
    // 这份任务的航点是在哪张点云图上取的（自描述；狗端解析器忽略未知键）
    if (m.map) plan.map = String(m.map).slice(0, 128);
    return plan;
}

function findMission(name) { return missions.find((m) => m.name === name) || null; }
function selectedMission() { return findMission(selectedName); }
function loadedMission() { return findMission(loadedName); }

/**
 * 本地检查 —— 只是**提前提醒**，不是权威。狗端（mission_plan.cpp）才是。
 *
 * 唯一一条值得提醒的是"没进 RL 就要移动"：狗端刻意不按计划文本拒它
 * （上一轮任务可能还站着，那时"只移动"完全合法），而是在执行到那一步时
 * 看狗**当时的真实状态**。所以这里只能提示"除非它已经在 RL 模式"。
 */
function lint(steps) {
    const warns = [];
    if (steps?.length > 64) warns.push('任务最多包含 64 步。');
    return warns;
}

// ── 点云地图 / 航点 ──────────────────────────────────────
/**
 * 懒建地图视图。只有真进编辑器才创建 WebGL 上下文 —— 两个页签都不看的时候
 * 不该白白占一份 GPU 资源。
 */
function ensureMapView() {
    if (mapView || !els.mapCanvas) return mapView;
    mapView = createMissionMap({
        canvas: els.mapCanvas,
        onPick: (x, y, z) => {
            if (!draft) return;
            if (!navigationOrigin?.session_id || Date.now()-navigationOriginAt > 3000) {
                if (els.mapHint) els.mapHint.textContent = '导航原点未就绪，禁止添加地图航点；先启动定位链路。';
                return;
            }
            if (draft.navigationSession && draft.navigationSession !== navigationOrigin.session_id && draft.steps.some(s => isWaypoint(s.type))) {
                if (els.mapHint) els.mapHint.textContent = '导航原点已变化，请清除旧航点后重新选点。';
                return;
            }
            draft.navigationSession = navigationOrigin.session_id;
            const nav = worldToNavigation({x,y,z:0}, navigationOrigin);
            // 地图点选默认只要求位置；需要终点朝向时选「带航向到点」。
            const step = makeStep('goto');
            step.params.x = Number(nav.x.toFixed(3));
            step.params.y = Number(nav.y.toFixed(3));
            step.params.z = Number(nav.z.toFixed(3));
            draft.steps.push(step);
            renderEditor();
        },
        onHint: (text) => { if (els.mapHint) els.mapHint.textContent = text; },
    });
    return mapView;
}

/** 拉一次地图列表（webserver 的 /api/maps），填进下拉框 */
async function refreshMapList() {
    if (!els.mapSelect) return;
    const generation = ++mapListGeneration, owner = draft;
    try {
        const res = await fetch('/api/maps', { cache: 'no-store' });
        if (!res.ok) throw Error(`HTTP ${res.status}`);
        const data = await res.json();
        if (generation !== mapListGeneration || owner !== draft) return;
        mapList = Array.isArray(data.maps) ? data.maps : [];
    } catch (e) {
        if (generation !== mapListGeneration || owner !== draft) return;
        mapList = [];
        if (els.mapState && !mapLoading && !mapLoadedName) els.mapState.textContent = '读不到地图列表（webserver 起了吗？）';
        return;
    }
    const cur = draft && draft.map ? draft.map : '';
    els.mapSelect.innerHTML = '<option value="">（不关联地图）</option>' +
        mapList.map((m) => {
            const pts = m.points ? `${Number(m.points).toLocaleString()} 点` : '';
            const when = m.started_at ? String(m.started_at).replace('T', ' ').slice(5) : '';
            const extra = [pts, when].filter(Boolean).join(' · ');
            return `<option value="${esc(m.name)}"${m.name === cur ? ' selected' : ''}>` +
                   `${esc(m.name.replace(/^map_/, '').replace(/\.pcd$/, ''))}` +
                   `${extra ? '（' + esc(extra) + '）' : ''}</option>`;
        }).join('');
    if (els.mapState && !mapLoading && !mapLoadedName) {
        els.mapState.textContent = mapList.length
            ? `${mapList.length} 张可选`
            : '板上还没有地图（去「雷达」页签建一张）';
    }
}

function cancelMapLoad() {
    mapLoading?.controller.abort();
    mapLoading = null;
}

/** Progressive reference cloud; ownership guards prevent stale tasks from changing the editor. */
async function loadMapIntoView(name) {
    if (!draft) return;
    const view = ensureMapView();
    if (!view) return;
    draft.map = name || '';
    if (mapLoading?.name === name && mapLoading.owner === draft) { updateWaypointMarkers(); return; }
    cancelMapLoad();
    mapLoadedName = '';
    view.beginCloud();
    updateWaypointMarkers();
    if (!name) {
        if (els.mapPlaceholder) els.mapPlaceholder.hidden = false;
        if (els.mapState) els.mapState.textContent = '未关联地图';
        return;
    }
    const request = { name, owner: draft, controller: new AbortController() };
    mapLoading = request;
    const current = () => mapLoading === request && draft === request.owner && mgrView === 'editor';
    if (els.mapPlaceholder) els.mapPlaceholder.hidden = true;
    if (els.mapState) els.mapState.textContent = `加载 ${name} …`;
    try {
        const res = await fetch(`/api/maps/${encodeURIComponent(name)}`, {
            cache: 'no-store', signal: request.controller.signal,
        });
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        const result = await loadPCDProgressive(res, {
            signal: request.controller.signal,
            onBatch(cloud) { if (current()) view.addCloudBatch(cloud); },
            onProgress(progress) {
                if (!current() || !els.mapState) return;
                const percent = Math.floor(progress.processed / progress.totalPoints * 100);
                els.mapState.textContent = `${name} · ${percent}% · ${(progress.received / 1048576).toFixed(1)} MB · ${progress.count.toLocaleString()} 点`;
            },
        });
        if (!current()) return;
        view.finishCloud();
        mapLoadedName = name;
        if (els.mapState) els.mapState.textContent = `${name} · ${result.count.toLocaleString()} 点`;
        updateWaypointMarkers();
    } catch (error) {
        if (!current()) return;
        view.clearCloud();
        updateWaypointMarkers();
        if (els.mapState) els.mapState.textContent = `加载失败：${error.message}`;
    } finally {
        if (mapLoading === request) mapLoading = null;
    }
}

/** Task coordinates stay in startup-navigation frame; visual markers use the z=0 reference plane. */
function updateWaypointMarkers() {
    if (!mapView) return;
    const steps = (draft?.steps || []).map((step, index) => ({ ...step, stepIndex: index + 1 }))
        .filter(step => isWaypoint(step.type));
    const ws = navigationOrigin ? steps.map(step => ({
        ...navigationToWorld({ x: num(step.params.x), y: num(step.params.y), z: num(step.params.z, 0) }, navigationOrigin),
        stepIndex: step.stepIndex,
    })) : [];
    mapView.setWaypoints(ws);
    if (els.mapHint) els.mapHint.textContent = steps.length && !navigationOrigin
        ? '等待导航原点，航点暂不可定位；原点就绪后自动回显。'
        : '点云仅供参考；单击世界 z=0 平面添加航点。编号按路径顺序，边框颜色每8点循环；标签下方为任务步骤号。';
}

// ── ROS 话题 ─────────────────────────────────────────────
function ensureTopics() {
    const ros = getRosClient();
    if (!ros) return false;
    // 已经建好 → 直接算成功。原来写的是
    //   `if (!ros || txMission || txCmd || rxStatus) return false;`
    // 语义反了：applyDesired() 在**刚连上 ros 时就调过一次** ensureTopics()，
    // 于是操作员点「下发执行」时三个话题早已非空 → 这里返回 false →
    // sendLoaded()/sendCmd() 在 `if (!ensureTopics()) return` 处静默返回，
    // 一个字节都不发。表现就是"点了没反应 / 抓不到任何 WebSocket 帧"
    // （2026-09-30 实机定位；同一个门也把「继续/放弃/急停」三个按钮一起锁死了）。
    if (txMission && txCmd && rxStatus) return true;

    const mk = (name, cb) => {
        const t = new ROSLIB.Topic({
            ros, name, messageType: 'std_msgs/msg/String',
            compression: 'none', throttle_rate: 0, queue_length: 0, queue_size: 1,
        });
        if (cb) t.subscribe(cb);
        return t;
    };
    txMission = mk(MISSION_TOPIC);
    txCmd     = mk(MISSION_CMD_TOPIC);
    rxStatus  = mk(MISSION_STATUS_TOPIC, onStatus);
    rxOrigin = mk('/navigation_origin', msg => {
        try {
            const origin = JSON.parse(msg.data);
            if (!validOrigin(origin) || origin.frame !== 'startup_navigation' || !origin.session_id) return;
            navigationOrigin = origin;
            navigationOriginAt = Date.now();
            updateWaypointMarkers();
        } catch (e) { console.warn('[mission] 无效导航原点', e); }
    });
    try { txMission.advertise(); } catch (e) { console.warn('[mission] advertise 失败:', e); }
    try { txCmd.advertise(); }     catch (e) { console.warn('[mission] advertise 失败:', e); }
    console.info('[mission] 📡 已订阅', MISSION_STATUS_TOPIC);
    return true;
}

function teardownTopics() {
    for (const t of [txMission, txCmd, rxStatus, rxOrigin]) {
        if (!t) continue;
        try { t.unsubscribe(); } catch (e) { /* 忽略 */ }
        try { t.unadvertise(); } catch (e) { /* 忽略 */ }
    }
    txMission = txCmd = rxStatus = rxOrigin = null;
    navigationOrigin = null; navigationOriginAt = 0;
    updateWaypointMarkers();
}

/** 连接状态变了就重建/拆掉话题 —— 每次重连 ros 都是新对象。 */
function applyDesired() {
    if (rosOnline) {
        ensureTopics();
    } else {
        teardownTopics();
        lastStatus = null;
        renderStatus();
    }
}

function publish(topic, text) {
    if (!topic) return false;
    try {
        topic.publish(new ROSLIB.Message({ data: text }));
        return true;
    } catch (e) {
        console.warn('[mission] 发布失败:', e);
        return false;
    }
}

function sendCmd(cmd) {
    if (!ensureTopics()) return;
    publish(txCmd, cmd);
    console.info('[mission] 📤 指令', cmd);
}

/** 下发加载到执行页的那个任务 */
function sendLoaded() {
    const m = loadedMission();
    if (!m || executionLocked()) return false;
    if (!ensureTopics()) return false;
    if (!navigationOrigin?.session_id || Date.now() - navigationOriginAt > 3000 ||
        (m.steps.some(s => isWaypoint(s.type)) && m.navigationSession !== navigationOrigin.session_id)) {
        alert('当前导航原点与任务航点不匹配。请启动定位，在当前原点下重新选点或确认坐标后保存。');
        return false;
    }
    const plan = planOf(m);
    plan.navigation_session = navigationOrigin.session_id;
    plan.confirm = executionAuto ? 'none' : 'each';
    if (!publish(txMission, JSON.stringify(plan))) {
        if (els.result) els.result.textContent = '下发失败，未确认执行；不会自动重发';
        return false;
    }
    executionPending = { name: plan.name, activeSeen: false, sentAt: nowMs(),
        previousRejection: lastStatus?.phase === 'rejected' ? statusIdentity(lastStatus) : null };
    renderStatus();
    if (els.result) els.result.textContent = `已下发「${plan.name}」（${executionAuto ? '全自动' : '半自动'}），等履带导航回应…`;
    console.info('[mission] 📤 下发任务', plan.name, plan.steps.length, '步');
    return true;
}

function onStatus(msg) {
    try {
        const status = JSON.parse(msg && msg.data ? msg.data : '{}');
        if (!status || typeof status !== 'object' || !Object.hasOwn(PHASE_TEXT, status.phase)) return;
        lastStatus = status;
        lastStatusAt = nowMs();
        if (executionPending && status.name === executionPending.name) {
            if (RUNNING_PHASES.includes(status.phase)) executionPending.activeSeen = true;
            if ((executionPending.activeSeen && ['done', 'failed', 'aborted', 'rejected'].includes(status.phase)) ||
                (status.phase === 'rejected' && statusIdentity(status) !== executionPending.previousRejection))
                executionPending = null;
        }
    } catch (e) {
        console.warn('[mission] 状态不是合法 JSON:', msg && msg.data);
        return;
    }
    renderStatus();
}

/** 切到「任务状态」页签 —— 借用 main.js?v=1117 已有的页签点击处理，不反向依赖它 */
function goToExecTab() {
    const btn = document.querySelector('#brain-mission-tab');
    if (btn && typeof btn.click === 'function') btn.click();
}

// ── 渲染：任务状态（执行页）───────────────────────────────
function setConnState() {
    if (!els.connState) return;
    const fresh = lastStatus && (nowMs() - lastStatusAt) < STATUS_STALE_MS;
    if (!rosOnline) {
        els.connState.textContent = '未连接 ROS';
        els.connState.classList.remove('is-live');
    } else if (!fresh) {
        els.connState.textContent = '履带导航未上线';
        els.connState.classList.remove('is-live');
    } else {
        els.connState.textContent = '履带导航在线';
        els.connState.classList.add('is-live');
    }
}

function renderStatus() {
    const st = lastStatus;

    // 加载信息
    if (els.loadedInfo) {
        const m = loadedMission();
        if (m) {
            els.loadedInfo.textContent =
                `已加载：「${m.name}」（${m.steps.length} 步 · 本次${executionAuto ? '全自动' : '半自动'}）`;
        } else if (loadedName) {
            els.loadedInfo.textContent = `已加载的「${loadedName}」找不到了（可能被删了）—— 去任务管理重新加载`;
        } else {
            els.loadedInfo.textContent = '未加载任务 —— 去「任务管理」页签选一个，点「加载到执行页」';
        }
    }

    // 大状态栏：相位 + 第几步 + 用时
    if (els.phase) {
        let text = '—', tone = '';
        if (st) {
            const [t, tn] = PHASE_TEXT[st.phase] || [st.phase || '—', ''];
            text = t; tone = tn;
            if (st.phase === 'running' || st.phase === 'waiting_confirm') {
                const nm = st.name ? `「${st.name}」` : '';
                text = `${t}\n${nm}第 ${st.index}/${st.total} 步 · ${stepLabel(st.type)}` +
                       ` · 已 ${num(st.elapsed_s).toFixed(1)}s`;
            }
        }
        els.phase.textContent = text;
        els.phase.hidden = !st;
        els.phase.classList.toggle('is-live', tone === 'ok');
        els.phase.classList.toggle('is-warn', tone === 'warn');
        els.phase.classList.toggle('is-bad', tone === 'bad');
    }

    if (els.progress) {
        let text = '尚未执行。';
        if (st && (st.phase === 'running' || st.phase === 'waiting_confirm')) {
            text = `正在跑第 ${st.index}/${st.total} 步：${stepLabel(st.type)}`;
        } else if (st && st.phase !== 'idle') {
            text = st.msg || text;
        } else if (st) {
            text = st.msg || '等待下发任务';
        }
        if (st) {
            const modeText = st.safety_mode === 'enforce' ? '近场保护：强制门禁（不等于全场景安全保证）'
                : st.safety_mode === 'observe' ? '近场保护：仅观测，不提供碰撞保护'
                : '近场保护：未启用';
            const navText = {
                arrival_reapproach: '停车后偏移，正在安全重新接近目标',
                detouring: '正沿临时路线绕过障碍', recovering_turn: '正在安全转向脱困',
                recovering_reverse: '后方已确认空闲，正在短距退让',
                recovery_reverse_start: '准备短距退让', recovery_reverse_complete: '退让完成，重新规划',
                recovery_waiting_replan: '已停速，等待重新规划', recovery_route_changed: '通路变化，已停速重规划',
                recovery_no_route_or_certified_rear: '暂未找到绕行通路，后方不满足安全退让条件',
                recovery_route_complete: '绕行阶段完成，继续前往原目标',
                waiting_clearance: '已停速，等待安全通路', goal_adjusted: '目标已回退或侧移到自由区域',
                driving_adjusted: '正驶向修正目标', adjusted_arrival: '已到达安全修正目标',
                blocked: '受阻，任务不继续', driving: '局部安全导航中', arrived: '已到达原目标',
                observe_ready_no_protection: '感知数据就绪（仅观测）',
                observe_invalid_no_protection: '感知数据无效（仅观测）',
            }[st.navigation_state] || '';
            for (const [code, label] of Object.entries({
                recovery_time_budget_exhausted: '累计恢复时间达到上限',
                recovery_episode_timeout: '本次脱困超时',
                recovery_attempt_budget_exhausted: '恢复尝试次数达到上限',
                recovery_stall_rounds_exhausted: '10轮无进展恢复已达到上限',
                recovery_plan_budget_exhausted: '累计路径搜索次数达到上限',
                recovery_rear_not_observed_free: '后方真实空闲证据不足或出现障碍',
                recovery_invalid_input: '恢复所需的地图或位姿无效',
            })) text = text.replaceAll(code, label);
            text += `\n${modeText}${navText ? ` · ${navText}` : ''}`;
            if (st.mode === 'simulation') text += '\n模拟模式 · PWM 关闭';
            if (st.phase === 'running' && st.msg) text += `\n${st.msg}`;
        }
        els.progress.textContent = text;
        els.progress.hidden = !st;
    }

    // 等确认：大提示 + 两个大按钮
    const waiting = !!st && st.phase === 'waiting_confirm';
    if (els.gate) els.gate.hidden = !waiting;
    if (els.gateMsg) {
        els.gateMsg.hidden = !waiting;
        if (waiting) els.gateMsg.textContent = st.prompt || '履带导航暂停，等待确认';
    }

    if (els.result) {
        if (st && (st.phase === 'done' || st.phase === 'failed' ||
                   st.phase === 'aborted' || st.phase === 'rejected')) {
            els.result.textContent = st.msg || '';
            els.result.style.color = (st.phase === 'failed' || st.phase === 'rejected')
                ? 'var(--c-danger, #e07070)' : '';
        } else {
            els.result.textContent = '';
        }
        const adjusted = Array.isArray(st?.navigation_results)
            ? st.navigation_results.filter(r => r?.outcome === 'adjusted_arrival').slice(0, 200) : [];
        if (adjusted.length) {
            const point = p => Number.isFinite(p?.x) && Number.isFinite(p?.y)
                ? `(${p.x.toFixed(2)}, ${p.y.toFixed(2)})` : '(未知)';
            const summaries = adjusted.map(r => `第 ${Number.isInteger(r.index) ? r.index : '?'} 步：修正到达 ` +
                `${point(r.original)} → ${point(r.effective)}${r.reason ? `；${r.reason}` : ''}`);
            els.result.textContent += `${els.result.textContent ? '\n' : ''}${summaries.join('\n')}`;
        }
    }

    setConnState();

    // 平台式状态卡：状态 chip + 第 x/y 步 + 用时 + 进度条
    if (els.chip) {
        const [text, tone] = st ? (PHASE_TEXT[st.phase] || [st.phase || '—', '']) : ['空闲', ''];
        els.chip.textContent = text;
        els.chip.className = `mission-chip${tone ? ' is-' + tone : ''}`;
    }
    if (els.stepInfo) {
        els.stepInfo.textContent = st && Number.isFinite(Number(st.index)) && Number(st.total)
            ? `第 ${st.index}/${st.total} 步 · ${stepLabel(st.type)}`
            : (st && st.name ? st.name : '—');
    }
    if (els.elapsed) {
        els.elapsed.textContent = st && Number.isFinite(Number(st.elapsed_s))
            ? `已 ${num(st.elapsed_s).toFixed(1)}s` : '';
    }
    if (els.progressFill) {
        const total = Number(st && st.total) || 0;
        const idx = Number(st && st.index) || 0;
        const pct = !total ? 0 : (st.phase === 'done' ? 100 : Math.min(100, Math.round(idx / total * 100)));
        els.progressFill.style.width = `${pct}%`;
        els.progressFill.className = st && st.phase === 'done' ? 'is-done'
            : (st && st.phase === 'failed' ? 'is-bad' : '');
    }

    // 按钮可用性
    const running = !!st && RUNNING_PHASES.includes(st.phase);
    const hasLoaded = !!loadedMission();
    const modeLocked = executionLocked();
    if (els.autoMode) {
        els.autoMode.checked = executionAuto;
        els.autoMode.disabled = !hasLoaded || modeLocked;
    }
    if (els.modeInfo) {
        els.modeInfo.textContent = `${executionAuto ? '全自动：执行后不再逐步确认' : '半自动：危险步骤前逐步确认'}。仅本次手动执行生效，安全检查不变。` +
            (executionPending ? (executionPending.activeSeen ? ' 本次任务执行中，模式已锁定。' : ' 等待狗端确认，模式已锁定；结果不明时先核对狗端状态，不会自动重发。') :
             running ? ' 狗端有任务执行中，模式不可切换（可能由其它客户端或定时器下发）。' :
             modeLocked ? ' 等待连接及新鲜狗端状态。' : '');
    }
    if (els.btnSend) {
        els.btnSend.disabled = !hasLoaded || modeLocked;
        els.btnSend.title = !hasLoaded ? '先到「任务管理」里选一个任务并点「加载到执行页」'
                           : executionPending ? '已下发，等待狗端确认本次任务结束；不会自动重发'
                           : running ? '当前任务还在跑，等它结束或先急停'
                           : modeLocked ? '等待连接及新鲜狗端状态'
                           : `以${executionAuto ? '全自动' : '半自动'}模式下发当前任务`;
    }
    if (els.btnAbort) els.btnAbort.disabled = !rosOnline;   // 急停永不禁用（在线时）

    // 列表里那个"执行中"标记变了才重画（否则 2Hz 重画会打断点击）
    const tag = running ? (st.name || '') : '';
    if (tag !== lastRunningTag) {
        lastRunningTag = tag;
        renderSaved();
    }
}

// ── 渲染：任务管理（统一列表）──────────────────────────
function fmtSavedAt(ts) {
    const v = Number(ts);
    if (!Number.isFinite(v) || v <= 0) return '—';
    const d = new Date(v);
    const p = n => String(n).padStart(2, '0');
    return `${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
}

function missionMatches(m, q) {
    if (!q) return true;
    return [m.name, m.map, m.confirm, ...(m.steps || []).map(s => `${s.type} ${stepLabel(s.type)}`)]
        .some(v => String(v || '').toLowerCase().includes(q));
}

/** 每日时刻可能上百个（每 10 分钟 = 144 个），列表里合并成一句摘要，完整时刻放 title */
function timesSummary(times) {
    const list = (times || []).slice().sort();
    const n = list.length;
    if (!n) return '未设置时刻';
    if (n === 1) return `每天 ${list[0]}`;
    const toMin = (t) => {
        const [h, m] = String(t).split(':').map(Number);
        return (Number(h) || 0) * 60 + (Number(m) || 0);
    };
    const gaps = list.map((t, i) => ((toMin(list[(i + 1) % n]) - toMin(t)) + 1440) % 1440);
    if (n >= 6 && gaps[0] > 0 && gaps.every((g) => g === gaps[0])) {
        const g = gaps[0];
        const every = g === 60 ? '每小时整点'
            : (g % 60 === 0 ? `每 ${g / 60} 小时` : `每 ${g} 分钟`);
        return `${every} · 每天 ${n} 次`;
    }
    if (n <= 4) return `每天 ${list.join('、')}`;
    return `每天 ${n} 个时刻（${list[0]}–${list[n - 1]}）`;
}

function fmtShortAt(ms) {
    const d = new Date(ms);
    const p = (n) => String(n).padStart(2, '0');
    return `${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
}

/** 定时行第二行：下一次时间 + 最近一次被跳过/失败的原因（与云端“截止/最近”同思路） */
function scheduleHintText(daily, labels) {
    const slots = Array.isArray(daily?.slots) ? daily.slots : [];
    if (!slots.length) return '';
    const now = nowMs() + clockOffset;
    let next = null;
    let last = null;
    for (const slot of slots) {
        const at = parseScheduleTime(slot.next_at);
        if (!Number.isFinite(at)) continue;
        if (at > now && (!next || at < next.at)) next = { at, slot };
        if (at <= now && (!last || at > last.at)) last = { at, slot };
    }
    const parts = [];
    if (next) parts.push(`下次 ${fmtShortAt(next.at)}`);
    if (last && last.slot.last_status && last.slot.last_status !== 'scheduled') {
        parts.push(`${last.slot.time} ${labels[last.slot.last_status] || last.slot.last_status}`);
    }
    return parts.join(' · ');
}

function renderSaved() {
    const running = !!lastStatus && RUNNING_PHASES.includes(lastStatus.phase);
    if (els.savedCount) els.savedCount.textContent = `${missions.length} 个`;
    const labels = {published:'已发布', skipped_offline:'任务端离线，已跳过', skipped_busy:'任务执行中，已跳过', skipped_unknown:'状态未知，已跳过', failed:'发布失败', dispatching:'正在发布', scheduled:'等待定时'};
    const q = (missionSearch || '').trim().toLowerCase();
    const rowsAll = missions.filter(m => missionMatches(m, q));
    const pages = Math.max(1, Math.ceil(rowsAll.length / MISSION_PAGE_SIZE));
    missionPage = Math.min(Math.max(0, missionPage), pages - 1);
    const rows = rowsAll.slice(missionPage * MISSION_PAGE_SIZE, (missionPage + 1) * MISSION_PAGE_SIZE);
    const row = m => {
        const daily = scheduleStates.get(m.name);
        const isDaily = !!daily?.enabled;
        const badges = [
            m.name === loadedName ? '<span class="mission-badge is-loaded">已加载</span>' : '',
            running && lastStatus.name === m.name ? '<span class="mission-badge is-running">执行中</span>' : '',
            isDaily ? '<span class="mission-badge is-daily">定时</span>' : '',
        ].join('');
        const schedText = isDaily ? timesSummary(daily.times) : '单次';
        const schedHint = isDaily ? scheduleHintText(daily, labels) : '';
        const schedTitle = isDaily ? (daily.times || []).join('、') : '一次性任务：在任务状态页手动下发';
        const isRunning = running && lastStatus.name === m.name;
        return `<tr data-name="${esc(m.name)}" class="${m.name === selectedName ? 'is-selected' : ''}" tabindex="0" title="点这一行选中">
          <td><div class="mission-name">${esc(m.name)}</div><div class="mission-badges">${badges}</div></td>
          <td>${m.map ? `<span class="mission-map">${esc(m.map)}</span>` : '<span class="mission-muted">未绑定</span>'}</td>
          <td class="mission-num">${m.steps.length}</td>
          <td>
            <div class="${isDaily ? 'mission-sched-main' : 'mission-muted'}" title="${esc(schedTitle)}">${esc(schedText)}</div>
            ${schedHint ? `<div class="mission-sched-sub">${esc(schedHint)}</div>` : ''}
          </td>
          <td class="mission-muted">${fmtSavedAt(m.savedAt)}</td>
          <td><div class="mission-actions">
            <button type="button" class="mission-link muted" data-act="detail">详情</button>
            ${isRunning
              ? '<button type="button" class="mission-link danger" data-act="cancel" title="取消当前执行：立即停速并回趴下">取消</button>'
              : '<button type="button" class="mission-link" data-act="run">执行</button>'}
            <button type="button" class="mission-link" data-act="edit">编辑</button>
            <button type="button" class="mission-link" data-act="dup">复制</button>
            ${isDaily ? '<button type="button" class="mission-link muted" data-act="disable">关闭定时</button>' : ''}
            <button type="button" class="mission-link danger" data-act="del">删除</button>
          </div></td>
        </tr>`;
    };
    if (els.tbody) els.tbody.innerHTML = rows.map(row).join('');
    if (els.empty) {
        els.empty.hidden = rowsAll.length > 0;
        els.empty.textContent = q ? '没有匹配的任务' : '还没有任务，点「+ 新增任务」开始编排。';
    }
    if (els.pager) {
        els.pager.innerHTML = pages > 1
            ? `<button type="button" class="mission-link" data-page="${missionPage - 1}" ${missionPage <= 0 ? 'disabled' : ''}>‹ 上一页</button>
               <span>${missionPage + 1} / ${pages}</span>
               <button type="button" class="mission-link" data-page="${missionPage + 1}" ${missionPage >= pages - 1 ? 'disabled' : ''}>下一页 ›</button>`
            : '';
    }
    renderSelectionInfo();
}

// ── 渲染：平台下发记录（平台任务历史，只读）────────────────
function platformRunsCfg() {
    try {
        const saved = JSON.parse(localStorage.getItem(PLATFORM_KEY) || '{}');
        return {
            url: String((platformAuthCfg && platformAuthCfg.url) || saved.url || PLATFORM_RUNS_DEFAULT.url).replace(/\/+$/, ''),
            token: String((platformAuthCfg && platformAuthCfg.token) || saved.token || PLATFORM_RUNS_DEFAULT.token),
        };
    } catch {
        return { ...PLATFORM_RUNS_DEFAULT };
    }
}

function platformRunStatus(run) {
    return RUN_STATUS[run?.status] || [run?.status || '未知', ''];
}

/** 平台记录时间是秒级时间戳（本机任务的 savedAt 是毫秒），统一按秒换算 */
function fmtRunAt(ts) {
    const v = Number(ts);
    if (!Number.isFinite(v) || v <= 0) return '—';
    return fmtSavedAt(v * 1000);
}

/**
 * 平台 current_index 是 **0 基的当前步下标**（0 = 第 1 步执行中），不是已完成数量：
 * 进度按“已完成步数 / 总步数”算，running 时最多 99%，done 才是 100%。
 * stepsLen: 详情里的步骤数（列表接口的 total 有时为 null）
 */
function platformRunProgress(run, stepsLen = 0) {
    const total = Math.max(1, Number(stepsLen) || Number(run?.total) || 0);
    const cur = Math.max(0, Number(run?.current_index) || 0);
    const done = run?.status === 'done';
    const completed = Math.min(cur, total);
    const progress = done ? 100 : Math.min(99, Math.round(completed / total * 100));
    const at = done ? total : Math.min(completed + 1, total);
    return { total, progress, at };
}

async function fetchPlatformRuns() {
    if (platformRunsLoading || disposed || !els.platformRunsTbody) return;
    loadPlatformAuth();  // 首次失败(未登录/未配对)时随轮询重试
    const cfg = platformRunsCfg();
    platformRunsLoading = true;
    platformRunsAbort?.abort();
    const ctrl = new AbortController();
    platformRunsAbort = ctrl;
    const timeout = setTimeout(() => ctrl.abort(), 4000);
    try {
        const res = await fetch(`${cfg.url}/api/robot/task_runs?limit=100`, {
            headers: cfg.token ? { 'X-Robot-Token': cfg.token } : {},
            cache: 'no-store', signal: ctrl.signal,
        });
        let data = {};
        try { data = await res.json(); } catch { /* 平台异常时可能非 JSON */ }
        if (!res.ok) throw Error(data.error || `平台 HTTP ${res.status}`);
        platformRuns = Array.isArray(data.runs) ? data.runs : [];
        platformRunsAt = nowMs();
        platformRunsError = '';
        platformRunsFromCache = false;
        savePlatformRunsCache();
    } catch (e) {
        platformRunsError = e?.name === 'AbortError' ? '平台响应超时' : (e?.message || '平台不可达');
        if (e?.name !== 'AbortError') {
            // 平台离线：保留（或恢复）最近一次成功记录，避免页面空白
            if (!platformRuns.length) loadPlatformRunsCache();
            else { platformRunsFromCache = true; platformRunsCachedAt = platformRunsAt || platformRunsCachedAt; }
        }
    } finally {
        clearTimeout(timeout);
        if (platformRunsAbort === ctrl) platformRunsAbort = null;
        platformRunsLoading = false;
        renderPlatformRuns();
        // 详情页打开时跟随列表轮询一起刷新最新进度
        if (mgrView === 'detail' && platformRunDetailId) {
            fetchPlatformRunDetail(platformRunDetailId, true);
        }
    }
}

function renderPlatformRuns() {
    if (!els.platformRunsTbody) return;
    const q = (platformRunsSearch || '').trim().toLowerCase();
    const rowsAll = platformRuns.filter(run => !q
        || [run.code, run.name, run.task_code, RUN_TRIGGER[run.trigger] || run.trigger,
            platformRunStatus(run)[0]]
            .some(v => String(v || '').toLowerCase().includes(q)));
    const pages = Math.max(1, Math.ceil(rowsAll.length / PLATFORM_RUNS_PAGE_SIZE));
    platformRunsPage = Math.min(Math.max(0, platformRunsPage), pages - 1);
    const rows = rowsAll.slice(platformRunsPage * PLATFORM_RUNS_PAGE_SIZE,
        (platformRunsPage + 1) * PLATFORM_RUNS_PAGE_SIZE);
    els.platformRunsTbody.innerHTML = rows.map(run => {
        const [label, cls] = platformRunStatus(run);
        const { total, progress, at } = platformRunProgress(run);
        const barCls = run.status === 'done' ? 'is-done'
            : (run.status === 'failed' || run.status === 'cancelled' ? 'is-bad' : '');
        return `<tr>
          <td class="mission-muted">${esc(run.code || '—')}</td>
          <td><div class="mission-name">${esc(run.name || '—')}</div>${run.task_code ? `<div class="mission-muted">${esc(run.task_code)}</div>` : ''}</td>
          <td class="mission-muted" title="${esc(run.map || '')}">${esc(platformMapName(run.map))}</td>
          <td><span class="mission-badge">${esc(RUN_TRIGGER[run.trigger] || run.trigger || '—')}</span></td>
          <td><span class="mission-chip ${cls}">${esc(label)}</span></td>
          <td><div class="mission-run-progress">
            <div class="mission-progress-bar"><i class="${barCls}" style="width:${progress}%"></i></div>
            <div class="mission-run-progress-label"><span>${progress}%</span><span>第 ${at}/${total} 步</span></div>
          </div></td>
          <td class="mission-muted">${fmtRunAt(run.created_at)}</td>
          <td class="mission-muted">${fmtRunAt(run.started_at)}</td>
          <td class="mission-muted">${fmtRunAt(run.finished_at)}</td>
          <td class="mission-ta-r"><div class="mission-actions">
            <button type="button" class="mission-link" data-run-detail="${esc(run.id)}">详情</button>
          </div></td>
        </tr>`;
    }).join('');
    if (els.platformRunsState) {
        els.platformRunsState.textContent = platformRunsFromCache
            ? `平台离线 · 显示 ${fmtSavedAt(platformRunsCachedAt)} 的缓存 · 共 ${platformRuns.length} 条`
            : platformRunsError ? `平台不可达：${platformRunsError}`
            : (platformRunsAt ? `共 ${platformRuns.length} 条 · 更新于 ${fmtSavedAt(platformRunsAt)}`
                              : '正在读取平台记录…');
    }
    if (els.platformRunsEmpty) {
        els.platformRunsEmpty.hidden = rowsAll.length > 0;
        els.platformRunsEmpty.textContent = platformRunsError
            ? '读取平台下发记录失败，请检查平台地址 / 令牌与网络'
            : (q ? '没有匹配的下发记录' : '暂无平台下发记录，平台下发后会在此留档');
    }
    if (els.platformRunsPager) {
        els.platformRunsPager.innerHTML = pages > 1
            ? `<button type="button" class="mission-link" data-page="${platformRunsPage - 1}" ${platformRunsPage <= 0 ? 'disabled' : ''}>‹ 上一页</button>
               <span>${platformRunsPage + 1} / ${pages}</span>
               <button type="button" class="mission-link" data-page="${platformRunsPage + 1}" ${platformRunsPage >= pages - 1 ? 'disabled' : ''}>下一页 ›</button>`
            : '';
    }
}

function setPlatformRunsPolling(on) {
    platformRunsActive = !!on;
    if (on) {
        fetchPlatformRuns();
        if (!platformRunsTimer) platformRunsTimer = setInterval(fetchPlatformRuns, PLATFORM_RUNS_POLL_MS);
    } else {
        if (platformRunsTimer) { clearInterval(platformRunsTimer); platformRunsTimer = null; }
        platformRunsAbort?.abort();
        platformRunsAbort = null;
    }
}

// ── 渲染：平台下发记录详情（与平台任务详情同构，只读）───────
function openPlatformRunDetail(id) {
    platformRunDetailId = Number(id) || 0;
    platformRunDetail = null;
    platformRunDetailError = '';
    platformRunDetailAt = 0;
    platformRunDetailFromCache = false;
    showMgrView('detail');
    fetchPlatformRunDetail(platformRunDetailId);
}

function closePlatformRunDetail() {
    platformRunDetailId = 0;
    platformRunDetail = null;
    platformRunDetailError = '';
    platformRunDetailFromCache = false;
    platformRunDetailAbort?.abort();
    platformRunDetailAbort = null;
    showMgrView('list');
}

async function fetchPlatformRunDetail(id, silent = false) {
    if (!id || platformRunDetailLoading || disposed) return;
    loadPlatformAuth();  // 首次失败(未登录/未配对)时随轮询重试
    const cfg = platformRunsCfg();
    platformRunDetailLoading = true;
    if (!silent) renderPlatformRunDetail();
    platformRunDetailAbort?.abort();
    const ctrl = new AbortController();
    platformRunDetailAbort = ctrl;
    const timeout = setTimeout(() => ctrl.abort(), 4000);
    try {
        const res = await fetch(`${cfg.url}/api/robot/task_runs/${encodeURIComponent(id)}`, {
            headers: cfg.token ? { 'X-Robot-Token': cfg.token } : {},
            cache: 'no-store', signal: ctrl.signal,
        });
        let data = {};
        try { data = await res.json(); } catch { /* 平台异常时可能非 JSON */ }
        if (!res.ok) throw Error(data.error || `平台 HTTP ${res.status}`);
        platformRunDetail = data.run || null;
        platformRunDetailError = platformRunDetail ? '' : '下发记录不存在';
        platformRunDetailAt = nowMs();
        platformRunDetailFromCache = false;
        if (platformRunDetail) {
            writeCache(PLATFORM_RUN_DETAIL_CACHE_KEY(id), { at: platformRunDetailAt, run: platformRunDetail });
        }
    } catch (e) {
        platformRunDetailError = e?.name === 'AbortError' ? '平台响应超时' : (e?.message || '平台不可达');
        if (!platformRunDetail && e?.name !== 'AbortError') {
            const cached = readCache(PLATFORM_RUN_DETAIL_CACHE_KEY(id));
            if (cached && cached.run) {
                platformRunDetail = cached.run;
                platformRunDetailAt = Number(cached.at) || 0;
                platformRunDetailFromCache = true;
            }
        }
    } finally {
        clearTimeout(timeout);
        if (platformRunDetailAbort === ctrl) platformRunDetailAbort = null;
        platformRunDetailLoading = false;
        renderPlatformRunDetail();
    }
}

/** 平台步骤可能是平铺字段（{type, x, ...}）或 {type, params}，两种都认 */
function runStepFields(step) {
    const def = STEP_BY_TYPE.get(step?.type);
    if (def) {
        return def.fields.map(f => ({ k: f.k, label: f.label, unit: f.unit, def: f.def }));
    }
    const src = step && typeof step === 'object' ? step : {};
    return Object.keys(src)
        .filter(k => k !== 'type' && k !== 'label' && k !== 'params'
            && (src[k] == null || typeof src[k] !== 'object'))
        .map(k => ({ k, label: k, unit: '', def: '' }));
}

/** 平台地图文件名较长，列表只显示去掉 .pcd 的地图名 */
function platformMapName(name) {
    const text = String(name || '').replace(/\.pcd$/i, '');
    return text || '未绑定';
}

/** 步骤绑定的 ROS 发布/订阅话题（平台任务里的 step_pub / step_sub） */
function stepRosHtml(step) {
    const render = (key, label) => (Array.isArray(step?.[key]) ? step[key] : []).map((item) => {
        if (!item || typeof item !== 'object') return '';
        const payload = item.payload && typeof item.payload === 'object' ? item.payload : {};
        const values = Object.keys(payload).map((k) => {
            const v = payload[k];
            const text = Array.isArray(v) ? v.join(', ') : (v && typeof v === 'object' ? JSON.stringify(v) : String(v));
            return text ? `${k}=${text}` : '';
        }).filter(Boolean).join(' · ');
        const wait = Number(item.wait_s) > 0 ? `等待 ${item.wait_s}s` : '';
        return `<span class="mission-run-kv">${label} <b>${esc(item.topic || '')}</b>`
            + `${item.type ? ` <em>${esc(item.type)}</em>` : ''}`
            + `${values ? ` <span>${esc(values)}</span>` : ''}`
            + `${wait ? ` <span>${esc(wait)}</span>` : ''}</span>`;
    }).join('');
    return render('step_pub', '发布') + render('step_sub', '订阅');
}

function renderPlatformRunSteps(run) {
    const steps = Array.isArray(run?.steps) ? run.steps : [];
    // current_index 是 0 基的当前步下标：i < cur 已完成，i === cur 正在执行
    const cur = Math.max(0, Number(run?.current_index) || 0);
    // sent 也算当前步执行中：下发后立刻把第一步标成执行中，避免跳过「执行中」直接到终态
    const running = ['sent', 'running', 'paused'].includes(run?.status);
    const stopped = ['failed', 'cancelled', 'aborted'].includes(run?.status);
    const html = steps.map((step, i) => {
        const def = STEP_BY_TYPE.get(step?.type);
        const isPoint = step?.type === 'goto' || step?.type === 'goto_pose';
        // 与平台详情一致：优先用点位名，其次「点位 N」，最后才是步骤类型名
        const label = step?.label || (isPoint ? `点位 ${i + 1}` : (def?.label || step?.type || '步骤'));
        const fields = runStepFields(step).map(f => {
            const raw = step?.params && typeof step.params === 'object' ? step.params[f.k] : step?.[f.k];
            const v = raw == null ? f.def : raw;
            return v == null || v === '' ? ''
                : `<span class="mission-run-kv">${esc(f.label)} <b>${esc(v)}${esc(f.unit || '')}</b></span>`;
        }).join('');
        const ros = stepRosHtml(step);
        const done = run?.status === 'done' || i < cur;
        const active = running && i === cur;
        // 首步失败时 current_index 就是 0：不能再要求 cur > 0，否则会显示成「待执行」
        const stoppedHere = stopped && i === cur;
        const flag = done ? '已完成' : active ? '执行中'
            : stoppedHere ? (run?.status === 'failed' ? '失败' : '已中止') : '待执行';
        const cls = done ? ' is-done' : active ? ' is-current' : stoppedHere ? ' is-bad' : '';
        return `<div class="mission-run-step${cls}">
          <span class="mission-run-step-no">${i + 1}</span>
          <div class="mission-run-step-main">
            <div class="mission-run-step-title">${esc(label)} <em>${esc(step?.type || '')}</em></div>
            ${fields ? `<div class="mission-run-step-fields">${fields}</div>` : ''}
            ${ros ? `<div class="mission-run-step-fields mission-run-step-ros">${ros}</div>` : ''}
          </div>
          <span class="mission-run-step-flag">${flag}</span>
        </div>`;
    }).join('');
    return { steps, html };
}

function renderPlatformRunDetail() {
    if (!els.runDetailInfo) return;
    const run = platformRunDetail;
    if (!run) {
        if (els.runDetailTitle) els.runDetailTitle.textContent = '任务详情';
        if (els.runDetailChip) { els.runDetailChip.textContent = '—'; els.runDetailChip.className = 'mission-chip'; }
        if (els.runDetailStep) els.runDetailStep.textContent = '—';
        if (els.runDetailCode) els.runDetailCode.textContent = '—';
        if (els.runDetailProgress) { els.runDetailProgress.style.width = '0%'; els.runDetailProgress.className = ''; }
        if (els.runDetailInfo) els.runDetailInfo.innerHTML = '';
        if (els.runDetailCount) els.runDetailCount.textContent = '0 步';
        if (els.runDetailSteps) {
            els.runDetailSteps.innerHTML = `<div class="mission-empty">${
                platformRunDetailError ? esc(platformRunDetailError) : '加载中…'}</div>`;
        }
        if (els.runDetailState) {
            els.runDetailState.textContent = platformRunDetailError
                ? `读取平台记录失败：${platformRunDetailError}` : '正在读取平台记录…';
        }
        return;
    }
    const [label, cls] = platformRunStatus(run);
    const { steps, html } = renderPlatformRunSteps(run);
    const { total, progress, at } = platformRunProgress(run, steps.length);
    const trigger = RUN_TRIGGER[run.trigger] || run.trigger || '—';
    const infoItems = [
        ['运行编号', run.code || `#${run.id}`],
        ['任务模板', run.name || '—'],
        ['模板编号', run.task_code || '—'],
        ['绑定地图', run.map || '未绑定'],
        ['确认模式', run.confirm === 'none' ? '自动执行（none）' : '逐步确认（each）'],
        ['触发方式', trigger],
        ['下发时间', fmtRunAt(run.created_at)],
        ['开始时间', fmtRunAt(run.started_at)],
        ['结束时间', fmtRunAt(run.finished_at)],
        ['执行结果', run.error || label],
        ['步骤数量', `${steps.length} 步`],
        ['当前进度', `${progress}%（第 ${at}/${Math.max(1, steps.length || total)} 步）`],
    ];
    if (els.runDetailTitle) els.runDetailTitle.textContent = run.name || '任务详情';
    if (els.runDetailChip) {
        els.runDetailChip.textContent = label;
        els.runDetailChip.className = `mission-chip ${cls}`;
    }
    if (els.runDetailStep) els.runDetailStep.textContent = `第 ${at}/${Math.max(1, steps.length || total)} 步`;
    if (els.runDetailCode) els.runDetailCode.textContent = `${run.code || ''} · ${trigger}`;
    if (els.runDetailProgress) {
        const barCls = run.status === 'done' ? 'is-done'
            : (run.status === 'failed' || run.status === 'cancelled' ? 'is-bad' : '');
        els.runDetailProgress.className = barCls;
        els.runDetailProgress.style.width = `${progress}%`;
    }
    if (els.runDetailState) {
        els.runDetailState.textContent = platformRunDetailFromCache
            ? `平台离线 · 显示 ${fmtSavedAt(platformRunDetailAt)} 的缓存 · 只读`
            : platformRunDetailError
            ? `平台不可达：${platformRunDetailError}（显示上次结果）`
            : (platformRunDetailAt ? `更新于 ${fmtSavedAt(platformRunDetailAt)} · 只读，操作请在平台执行`
                                   : '只读，操作请在平台执行');
    }
    if (els.runDetailInfo) {
        els.runDetailInfo.innerHTML = infoItems.map(([k, v]) =>
            `<div class="mission-detail-item"><span>${esc(k)}</span><b>${esc(v)}</b></div>`).join('');
    }
    if (els.runDetailCount) els.runDetailCount.textContent = `${steps.length} 步`;
    if (els.runDetailSteps) {
        els.runDetailSteps.innerHTML = html || '<div class="mission-empty">该记录没有执行步骤</div>';
    }
}

// ── 渲染：本机任务模板详情（只读，与云端任务模板详情同构）───────
let tmplDetailName = '';

function openTemplateDetail(name) {
    if (!findMission(name)) return;
    tmplDetailName = name;
    showMgrView('tmpl');
}

function templateStepHtml(step, i) {
    const def = STEP_BY_TYPE.get(step.type) || { fields: [], text: [] };
    const kvs = [...(def.fields || []), ...(def.text || [])].map((f) => {
        const raw = step.params ? step.params[f.k] : null;
        const v = raw == null ? f.def : raw;
        if (v == null || v === '') return '';
        return `<span class="mission-run-kv">${esc(f.label)} <b>${esc(v)}${esc(f.unit || '')}</b></span>`;
    }).join('');
    return `<div class="mission-run-step">
      <span class="mission-run-step-no">${i + 1}</span>
      <div class="mission-run-step-main">
        <div class="mission-run-step-title">${esc(stepLabel(step.type))} <em>${esc(step.type)}</em></div>
        ${kvs ? `<div class="mission-run-step-fields">${kvs}</div>` : ''}
      </div>
    </div>`;
}

function renderTemplateDetail() {
    const m = findMission(tmplDetailName);
    if (!els.tmplDetailSteps) return;
    if (!m) {
        if (els.tmplDetailTitle) els.tmplDetailTitle.textContent = '任务详情';
        if (els.tmplDetailChip) { els.tmplDetailChip.textContent = '—'; els.tmplDetailChip.className = 'mission-chip'; }
        if (els.tmplDetailSteps) els.tmplDetailSteps.innerHTML = '<div class="mission-empty">任务不存在，可能已被删除</div>';
        return;
    }
    const daily = scheduleStates.get(m.name);
    const isDaily = !!daily?.enabled;
    const labels = {published:'已发布', skipped_offline:'任务端离线，已跳过', skipped_busy:'任务执行中，已跳过', skipped_unknown:'状态未知，已跳过', failed:'发布失败', dispatching:'正在发布', scheduled:'等待定时'};
    const infoItems = [
        ['任务名', m.name],
        ['绑定地图', m.map || '未绑定'],
        ['步骤数量', `${m.steps.length} 步`],
        ['确认模式', m.confirm === 'none' ? '自动执行（none）' : '逐步确认（each）'],
        ['定时', isDaily ? timesSummary(daily.times) : '单次（手动下发）'],
        ['下次执行', isDaily ? (scheduleHintText(daily, labels) || '—') : '—'],
        ['更新时间', fmtSavedAt(m.savedAt)],
        ['来源', isDaily ? '平台/本机定时计划' : '本机任务模板'],
    ];
    if (els.tmplDetailTitle) els.tmplDetailTitle.textContent = m.name;
    if (els.tmplDetailChip) {
        els.tmplDetailChip.textContent = isDaily ? '定时' : '单次';
        els.tmplDetailChip.className = `mission-chip ${isDaily ? 'is-warn' : ''}`;
    }
    if (els.tmplDetailStepsHint) els.tmplDetailStepsHint.textContent = `${m.steps.length} 步`;
    if (els.tmplDetailCount) els.tmplDetailCount.textContent = `${m.steps.length} 步`;
    if (els.tmplDetailInfo) {
        els.tmplDetailInfo.innerHTML = infoItems.map(([k, v]) =>
            `<div class="mission-detail-item"><span>${esc(k)}</span><b>${esc(v)}</b></div>`).join('');
    }
    // 定时：摘要 + 今天已发生的时刻状态 + 下一次；完整时刻在列表 title 里
    if (els.tmplDetailSchedule && isDaily) {
        const slots = Array.isArray(daily.slots) ? daily.slots : [];
        const happened = slots.filter((slot) => slot.last_status && slot.last_status !== 'scheduled');
        const nextAt = slots.map((slot) => parseScheduleTime(slot.next_at))
            .filter(Number.isFinite).sort((a, b) => a - b)[0];
        const lines = [
            `<div class="mission-sched-main" title="${esc((daily.times || []).join('、'))}">${esc(timesSummary(daily.times))}</div>`,
            ...happened.map((slot) =>
                `<div class="mission-slot">${esc(slot.time)} · ${esc(labels[slot.last_status] || slot.last_status)}</div>`),
            `<div class="mission-slot">下次 ${Number.isFinite(nextAt) ? esc(fmtShortAt(nextAt)) : '—'}</div>`,
        ];
        els.tmplDetailSchedule.innerHTML = lines.join('');
        els.tmplDetailSchedule.hidden = false;
    } else if (els.tmplDetailSchedule) {
        els.tmplDetailSchedule.innerHTML = '';
        els.tmplDetailSchedule.hidden = true;
    }
    if (els.tmplDetailSteps) {
        els.tmplDetailSteps.innerHTML = m.steps.map(templateStepHtml).join('')
            || '<div class="mission-empty">这个任务没有步骤</div>';
    }
    if (els.tmplDetailRun) els.tmplDetailRun.disabled = !m.steps.length;
}

/** 复制任务：只复制本地定义（定时与服务器记录不复制，避免意外触发） */
function duplicateMission(name) {
    const m = findMission(name);
    if (!m || mutationBusy) return;
    const copy = {
        name: uniqueName(`${name}_副本`), confirm: m.confirm || 'each', map: m.map || '',
        steps: normalizeSteps(m.steps), savedAt: nowMs(),
    };
    localMissions.push(copy);
    rebuildMissions();
    selectedName = copy.name;
    persistMissions();
    renderSaved();
}

function renderSelectionInfo() {
    const m = selectedMission();
    if (els.selected) {
        els.selected.textContent = m
            ? `当前选中：「${m.name}」（${(m.steps || []).length} 步 · 确认=${m.confirm || 'each'}）`
            : '当前选中：无 —— 点上面一行选中，或「+ 新增任务」';
    }
    if (els.btnLoad) {
        els.btnLoad.disabled = !m;
        els.btnLoad.title = m ? `把「${m.name}」送到任务状态页，之后在那边点「下发执行」`
                              : '先在列表里选中一个任务';
    }
    if (els.btnExport) els.btnExport.disabled = !m;
}

// ── 渲染：任务管理子页面（步骤编排）───────────────────────
function renderEditor() {
    if (!draft) return;
    if (els.editorTitle) els.editorTitle.textContent = `编排：${draft.name || '（未命名）'}`;
    if (els.name) els.name.value = draft.name;
    if (els.confirm) els.confirm.value = draft.confirm === 'none' ? 'none' : 'each';
    renderScheduleEditor();

    if (els.stepList) {
        if (draft.steps.length === 0) {
            els.stepList.innerHTML = '<li class="maps-empty">还没有步骤。点下面的按钮加一步。</li>';
        } else {
            els.stepList.innerHTML = draft.steps.map((s, i) => {
                const def = STEP_BY_TYPE.get(s.type) || { fields: [] };
                const inputs = def.fields.map((f) => `
                    <label class="mission-param" title="${esc(f.label)}（${esc(f.unit)}）">
                      ${esc(f.label)}
                      <input type="number" class="brain-ros-url-input mission-param-input"
                             style="width:62px" step="${f.step}" data-idx="${i}" data-key="${esc(f.k)}"
                             value="${esc(s.params[f.k])}" />
                    </label>`).join('') + (def.text || []).map((f) => `
                    <label class="mission-param mission-param-text" title="${esc(f.label)}">
                      ${esc(f.label)}
                      <input type="text" class="brain-ros-url-input mission-param-input"
                             data-idx="${i}" data-key="${esc(f.k)}"
                             value="${esc(s.params[f.k] ?? f.def ?? '')}" />
                    </label>`).join('');
                return `
                <li class="maps-item" data-idx="${i}">
                  <div class="brain-maps-info">
                    <span class="maps-name">${i + 1}. ${esc(stepLabel(s.type))}</span>
                    <span class="maps-meta">${esc(s.type)}</span>
                    <div class="mission-params">${inputs}</div>
                  </div>
                  <div class="maps-acts">
                    <button type="button" class="lidar-btn" data-act="up"   data-idx="${i}" ${i === 0 ? 'disabled' : ''}>↑</button>
                    <button type="button" class="lidar-btn" data-act="down" data-idx="${i}" ${i === draft.steps.length - 1 ? 'disabled' : ''}>↓</button>
                    <button type="button" class="lidar-btn" data-act="dup"  data-idx="${i}">复制</button>
                    <button type="button" class="lidar-btn maps-del" data-act="del" data-idx="${i}">删除</button>
                  </div>
                </li>`;
            }).join('');
        }
        if (els.stepCount) els.stepCount.textContent = `${draft.steps.length} 步`;
    }

    updateWaypointMarkers();

    const warns = lint(draft.steps);
    if (els.lint) {
        els.lint.textContent = warns.length ? '⚠ ' + warns.join('；') : '';
        els.lint.style.color = warns.length ? '#e0b070' : '';
    }
}

function showMgrView(which) {
    mgrView = which;
    if (els.mgrListView) els.mgrListView.hidden = which !== 'list';
    if (els.editorView) els.editorView.hidden = which !== 'editor';
    if (els.runDetailView) els.runDetailView.hidden = which !== 'detail';
    if (els.tmplDetailView) els.tmplDetailView.hidden = which !== 'tmpl';
    if (which === 'tmpl') renderTemplateDetail();
    if (which === 'editor') {
        renderEditor();
        // 画布在被隐藏时尺寸是 0，显示出来必须重新对齐（Three.js 不会自己知道）
        ensureMapView();
        mapView?.resize();
        refreshMapList();
        // 这份任务原来关联过地图就自动装回来
        const want = draft && draft.map ? draft.map : '';
        if (want !== mapLoadedName) loadMapIntoView(want);
        else updateWaypointMarkers();
    } else {
        cancelMapLoad(); ++mapListGeneration;
        if (!mapLoadedName) mapView?.clearCloud();
        draft = null; draftOrigin = ''; mapView?.setWaypoints([]); renderSaved();
    }
    const panelEl = document.querySelector('#control-panel');
    if (panelEl) panelEl.scrollTop = 0;   // 两层内容长度差很多，留着旧位置会看着像没切换
}

// ── 存档 ─────────────────────────────────────────────────
function loadMissions() {
    try {
        const raw = JSON.parse(localStorage.getItem(LS_MISSIONS_KEY) || '[]');
        localMissions = Array.isArray(raw)
            ? raw.filter((m) => m && m.name)
                 .map((m) => { const {schedule, ...plain} = m; return {...plain, steps: normalizeSteps(m.steps)}; })
            : [];
    } catch (e) {
        localMissions = [];
    }
    try { knownServerNames = new Set(JSON.parse(localStorage.getItem(LS_SERVER_NAMES_KEY) || '[]')); } catch { knownServerNames = new Set(); }
    rebuildMissions();
    try {
        selectedName = localStorage.getItem(LS_SELECTED_KEY) || '';
        loadedName   = localStorage.getItem(LS_LOADED_KEY) || '';
    } catch (e) {
        selectedName = loadedName = '';
    }

}

function persistMissions() {
    try {
        localStorage.setItem(LS_MISSIONS_KEY, JSON.stringify(localMissions));
        localStorage.setItem(LS_SERVER_NAMES_KEY, JSON.stringify([...knownServerNames]));
        localStorage.setItem(LS_SELECTED_KEY, selectedName);
        localStorage.setItem(LS_LOADED_KEY, loadedName);
    } catch (e) { /* 隐私模式等写不进就只当次有效 */ }
}

/** 普通任务只存本地；持久定义及关闭后的定义以服务器为准。 */
async function saveDraft() {
    if (!draft || mutationBusy) return false;
    const name = String(draft.name || '').trim();
    if (!name || name.length > 32) { alert('任务名不能为空且不能超过32字'); return false; }
    if (!draft.steps.length) { alert('任务里至少要有一个步骤'); return false; }
    const setting = draft.schedule || {enabled:false, times:[]};
    const validTime = t => /^([01]\d|2[0-3]):[0-5]\d$/.test(t);
    let times = [...(setting.times || [])];
    if (!setting.enabled && (!times.length || times.length > 24 || times.some(t => !validTime(t)) || new Set(times).size !== times.length)) {
        times = [...(scheduleStates.get(draftOrigin)?.times || ['09:00'])];
    }
    if (setting.enabled && (!times.length || times.length > 24 || times.some(t => !validTime(t)) || new Set(times).size !== times.length)) {
        alert('请设置1～24个有效时间（HH:mm），同一任务内时间不能重复'); return false;
    }
    const hasWaypoints = draft.steps.some(s => isWaypoint(s.type));
    if (hasWaypoints && navigationOrigin?.session_id !== draft.navigationSession) {
        if (!navigationOrigin?.session_id || Date.now() - navigationOriginAt > 3000 ||
            !confirm('这些航点必须使用当前启动时的车辆坐标系。已核对全部坐标并绑定当前导航原点？')) return false;
        draft.navigationSession = navigationOrigin.session_id;
    }
    const origin = draftOrigin;
    const entry = {name, confirm:draft.confirm, map:draft.map || '', navigationSession:draft.navigationSession, steps:normalizeSteps(draft.steps), savedAt:nowMs()};
    mutationBusy = true;
    try {
        if (setting.enabled || scheduleStates.has(origin) || knownServerNames.has(origin)) await fetchSchedules(true);
        if (draft.serverOrigin && !scheduleStates.has(origin)) throw Error('原服务器任务已删除，请取消编辑并刷新');
        if ((name !== origin && findMission(name)) || (!draft.serverOrigin && scheduleStates.has(name))) throw Error('已有同名任务，请换一个任务名（不会覆盖原任务）');
        if (setting.enabled || scheduleStates.has(origin) || knownServerNames.has(origin)) {
            await scheduleRequest('', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({
                name, old_name:scheduleStates.has(origin) ? origin : '', enabled:!!setting.enabled, times:times.slice().sort(), mission:planOf(entry),
                ui:{steps:entry.steps, map:entry.map, savedAt:entry.savedAt, confirm:entry.confirm}
            })});
        }
        localMissions = localMissions.filter(m => m.name !== origin && m.name !== name);
        if (!setting.enabled) localMissions.push(entry);
        rebuildMissions(); selectedName = name;
        if (loadedName === origin && origin) loadedName = name;
        persistMissions(); renderSaved(); return true;
    } catch (error) { alert(`保存未完成：${error.message}`); return false; }
    finally { mutationBusy = false; }
}

/** 起个不重名的名字（新增任务时用，避免一进去就覆盖别人） */
function uniqueName(base) {
    if (!findMission(base)) return base;
    for (let i = 2; i < 100; ++i) {
        const n = `${base}${i}`;
        if (!findMission(n)) return n;
    }
    return `${base}_${nowMs()}`;
}

// ── 对外 ─────────────────────────────────────────────────
/** 任务状态页签（执行页）可见性 */
export function setMissionViewVisible(visible) {
    if (!visible) return;
    renderStatus();
}

/** 任务管理页签可见性 */
export function setMissionMgrViewVisible(visible) {
    if (!visible) {
        setPlatformRunsPolling(false);
        cancelMapLoad(); ++mapListGeneration;
        if (!mapLoadedName) mapView?.clearCloud();
        return;
    }
    fetchSchedules(); // 常驻单实例请求，不覆盖编辑草稿
    showMgrView(mgrView);
    renderSelectionInfo();
    setPlatformRunsPolling(true);
}

export function initMissionView() {
    if (initialized) return;
    initialized = true;
    els = {
        // 任务状态（执行页）
        execPanel:   document.querySelector('#brain-mission-control-view'),
        connState:   document.querySelector('#brain-mission-conn-state'),
        loadedInfo:  document.querySelector('#brain-mission-loaded'),
        btnSend:     document.querySelector('#brain-mission-btn-send'),
        autoMode:    document.querySelector('#brain-mission-auto-mode'),
        modeInfo:    document.querySelector('#brain-mission-mode-info'),
        btnAbort:    document.querySelector('#brain-mission-btn-abort'),
        gate:        document.querySelector('#brain-mission-gate'),
        gateMsg:     document.querySelector('#brain-mission-gate-msg'),
        btnContinue: document.querySelector('#brain-mission-btn-continue'),
        btnGiveup:   document.querySelector('#brain-mission-btn-giveup'),
        phase:       document.querySelector('#brain-mission-phase'),
        progress:    document.querySelector('#brain-mission-progress'),
        result:      document.querySelector('#brain-mission-result'),
        chip:        document.querySelector('#brain-mission-chip'),
        stepInfo:    document.querySelector('#brain-mission-step-info'),
        elapsed:     document.querySelector('#brain-mission-elapsed'),
        progressFill: document.querySelector('#brain-mission-progress-fill'),

        // 任务管理（列表 + 编排）
        mgrPanel:    document.querySelector('#brain-mission-mgr-control-view'),
        mgrListView: document.querySelector('#brain-mission-mgr-list-view'),
        editorView:  document.querySelector('#brain-mission-editor-view'),
        tbody:       document.querySelector('#brain-mission-tbody'),
        empty:       document.querySelector('#brain-mission-empty'),
        pager:       document.querySelector('#brain-mission-pager'),
        search:      document.querySelector('#brain-mission-search'),
        // 平台下发记录（任务历史，只读）
        platformRunsState:  document.querySelector('#brain-platform-runs-state'),
        platformRunsTbody:  document.querySelector('#brain-platform-runs-tbody'),
        platformRunsEmpty:  document.querySelector('#brain-platform-runs-empty'),
        platformRunsPager:  document.querySelector('#brain-platform-runs-pager'),
        platformRunsSearch: document.querySelector('#brain-platform-runs-search'),
        platformRunsRefresh: document.querySelector('#brain-platform-runs-refresh'),
        // 平台下发记录详情（只读子页面）
        runDetailView:     document.querySelector('#brain-mission-run-detail-view'),
        runDetailTitle:    document.querySelector('#brain-run-detail-title'),
        runDetailChip:     document.querySelector('#brain-run-detail-chip'),
        runDetailStep:     document.querySelector('#brain-run-detail-step'),
        runDetailCode:     document.querySelector('#brain-run-detail-code'),
        runDetailProgress: document.querySelector('#brain-run-detail-progress'),
        runDetailState:    document.querySelector('#brain-run-detail-state'),
        runDetailInfo:     document.querySelector('#brain-run-detail-info'),
        runDetailSteps:    document.querySelector('#brain-run-detail-steps'),
        runDetailCount:    document.querySelector('#brain-run-detail-count'),
        runDetailBack:     document.querySelector('#brain-run-detail-back'),
        // 本机任务模板详情（只读子页面）
        tmplDetailView:       document.querySelector('#brain-mission-tmpl-detail-view'),
        tmplDetailTitle:      document.querySelector('#brain-tmpl-detail-title'),
        tmplDetailChip:       document.querySelector('#brain-tmpl-detail-chip'),
        tmplDetailStepsHint:  document.querySelector('#brain-tmpl-detail-steps'),
        tmplDetailInfo:       document.querySelector('#brain-tmpl-detail-info'),
        tmplDetailSchedule:   document.querySelector('#brain-tmpl-detail-schedule'),
        tmplDetailSteps:      document.querySelector('#brain-tmpl-detail-step-list'),
        tmplDetailCount:      document.querySelector('#brain-tmpl-detail-count'),
        tmplDetailBack:       document.querySelector('#brain-tmpl-detail-back'),
        tmplDetailRun:        document.querySelector('#brain-tmpl-detail-run'),
        tmplDetailEdit:       document.querySelector('#brain-tmpl-detail-edit'),
        savedCount:  document.querySelector('#brain-mission-saved-count'),
        selected:    document.querySelector('#brain-mission-selected'),
        btnNew:      document.querySelector('#brain-mission-btn-new'),
        btnLoad:     document.querySelector('#brain-mission-btn-load'),
        btnExport:   document.querySelector('#brain-mission-btn-export'),
        btnImport:   document.querySelector('#brain-mission-btn-import'),
        fileInput:   document.querySelector('#brain-mission-file-input'),

        // 子页面：步骤编排
        editorTitle: document.querySelector('#brain-mission-editor-title'),
        name:        document.querySelector('#brain-mission-name'),
        confirm:     document.querySelector('#brain-mission-confirm'),
        scheduleEnable: document.querySelector('#brain-mission-schedule-enable'),
        scheduleTimes: document.querySelector('#brain-mission-schedule-times'),
        scheduleAdd: document.querySelector('#brain-mission-schedule-add'),
        countdown: document.querySelector('#brain-mission-countdown'),
        countdownNames: document.querySelector('#brain-mission-countdown-names'),
        countdownTime: document.querySelector('#brain-mission-countdown-time'),
        countdownText: document.querySelector('#brain-mission-countdown-text'),
        scheduleHint: document.querySelector('#brain-mission-schedule-hint'),
        stepList:    document.querySelector('#brain-mission-step-list'),
        stepCount:   document.querySelector('#brain-mission-step-count'),
        palette:     document.querySelector('#brain-mission-palette'),
        btnTemplate: document.querySelector('#brain-mission-btn-template'),
        btnClear:    document.querySelector('#brain-mission-btn-clear'),
        lint:        document.querySelector('#brain-mission-lint'),
        btnSave:     document.querySelector('#brain-mission-btn-save'),
        btnCancel:   document.querySelector('#brain-mission-btn-cancel'),

        // 子页面：点云地图与航点
        mapSelect:      document.querySelector('#brain-mission-map-select'),
        mapReload:      document.querySelector('#brain-mission-map-reload'),
        mapCanvas:      document.querySelector('#brain-mission-map-canvas'),
        mapPlaceholder: document.querySelector('#brain-mission-map-placeholder'),
        mapState:       document.querySelector('#brain-mission-map-state'),
        mapHint:        document.querySelector('#brain-mission-map-hint'),
    };
    // 两个面板都没在（例如 mobile.html 没同步改）就直接退出，不抛异常
    if (!els.execPanel && !els.mgrPanel) return;

    loadMissions();
    startSchedulePolling();
    showMgrView('list');
    renderStatus();

    // ── 任务管理：列表选择 / 执行 / 编辑 / 复制 / 删除 / 新增 ────
    const onMissionClick = async ev => {
        const row = ev.target.closest('tr[data-name]');
        if (!row || mutationBusy) return;
        const nm = row.dataset.name, m = findMission(nm);
        if (!m) return;
        const btn = ev.target.closest('button[data-act]');
        if (!btn) { selectedName = nm; persistMissions(); renderSaved(); return; }
        const act = btn.dataset.act;
        if (act === 'cancel') {
            // 取消当前执行：与「停止（急停）」同一条 abort 指令，立即停速并回趴下
            if (!confirm(`取消任务「${nm}」的当前执行？机器人会立即停速并回趴下。`)) return;
            sendCmd('abort');
            if (els.result) els.result.textContent = `已请求取消「${nm}」…`;
            return;
        }
        if (act === 'run') {
            if (loadForExecution(nm)) goToExecTab();   // 与平台「执行」一致: 直接进执行页
            return;
        }
        if (act === 'dup') { duplicateMission(nm); return; }
        if (act === 'detail') { openTemplateDetail(nm); return; }
        if (act === 'edit') {
            const daily = scheduleStates.get(nm);
            draft = {...m, serverOrigin:!!daily, steps:normalizeSteps(m.steps), schedule:{enabled:!!daily?.enabled, times:[...(daily?.times?.length ? daily.times : ['09:00'])]}};
            draftOrigin = nm; showMgrView('editor');
        } else if (act === 'disable' || act === 'del') {
            const remove = act === 'del';
            if (remove && !confirm(`删除任务「${nm}」并取消全部定时？`)) return;
            mutationBusy = true; btn.disabled = true;
            try {
                await disableSchedule(nm, remove);
                if (remove) {
                    localMissions = localMissions.filter(x => x.name !== nm); knownServerNames.delete(nm); rebuildMissions();
                    if (selectedName === nm) selectedName = '';
                    if (loadedName === nm) loadedName = '';
                }
                persistMissions(); renderSaved(); renderStatus();
            } catch (e) { alert(`操作未完成：${e.message}`); }
            finally { mutationBusy = false; btn.disabled = false; }
        }
    };
    els.tbody?.addEventListener('click', onMissionClick);
    els.tbody?.addEventListener('keydown', ev => {
        if ((ev.key === 'Enter' || ev.key === ' ') && ev.target.matches('tr[data-name]')) {
            ev.preventDefault(); onMissionClick(ev);
        }
    });
    // 搜索 / 分页（与平台列表一致：输入即筛选，翻页不发请求）
    els.search?.addEventListener('input', () => {
        missionSearch = els.search.value || '';
        missionPage = 0;
        renderSaved();
    });
    els.pager?.addEventListener('click', ev => {
        const b = ev.target.closest('button[data-page]');
        if (!b || b.disabled) return;
        const p = Number(b.dataset.page);
        if (!Number.isFinite(p)) return;
        missionPage = p;
        renderSaved();
    });

    // 平台下发记录：搜索 / 翻页 / 手动刷新（数据由 5s 轮询更新）
    els.platformRunsSearch?.addEventListener('input', () => {
        platformRunsSearch = els.platformRunsSearch.value || '';
        platformRunsPage = 0;
        renderPlatformRuns();
    });
    els.platformRunsPager?.addEventListener('click', ev => {
        const b = ev.target.closest('button[data-page]');
        if (!b || b.disabled) return;
        const p = Number(b.dataset.page);
        if (!Number.isFinite(p)) return;
        platformRunsPage = p;
        renderPlatformRuns();
    });
    els.platformRunsRefresh?.addEventListener('click', () => fetchPlatformRuns());
    els.platformRunsTbody?.addEventListener('click', ev => {
        const btn = ev.target.closest('button[data-run-detail]');
        if (!btn) return;
        const id = Number(btn.dataset.runDetail);
        if (Number.isFinite(id) && id > 0) openPlatformRunDetail(id);
    });
    els.runDetailBack?.addEventListener('click', () => closePlatformRunDetail());

    // 本机任务模板详情：返回 / 执行 / 编辑
    els.tmplDetailBack?.addEventListener('click', () => showMgrView('list'));
    els.tmplDetailRun?.addEventListener('click', () => {
        if (!tmplDetailName || !loadForExecution(tmplDetailName)) return;
        goToExecTab();
    });
    els.tmplDetailEdit?.addEventListener('click', () => {
        const m = findMission(tmplDetailName);
        if (!m) return;
        const daily = scheduleStates.get(m.name);
        draft = {...m, serverOrigin:!!daily, steps:normalizeSteps(m.steps),
                 schedule:{enabled:!!daily?.enabled, times:[...(daily?.times?.length ? daily.times : ['09:00'])]}};
        draftOrigin = m.name;
        showMgrView('editor');
    });

    els.btnNew?.addEventListener('click', () => {
        draft = templateMission();
        draft.name = uniqueName(draft.name);
        draftOrigin = '';                 // 新增：没有"原名"
        draft.map = '';
        draft.schedule = {enabled:false,times:['09:00']};
        showMgrView('editor');
    });

    els.btnLoad?.addEventListener('click', () => {
        if (!loadForExecution(selectedName)) return;
        goToExecTab();                  // 加载完直接把人送到执行页
    });

    // ── 任务状态：执行 / 急停 / 确认 ─────────────────────
    els.autoMode?.addEventListener('change', () => {
        setExecutionAuto(els.autoMode.checked);
        renderStatus();
    });
    els.btnSend?.addEventListener('click', sendLoaded);
    els.btnAbort?.addEventListener('click', () => sendCmd('abort'));
    els.btnContinue?.addEventListener('click', () => sendCmd('confirm'));
    els.btnGiveup?.addEventListener('click', () => sendCmd('reject'));

    // ── 任务管理：文件导出/导入 ──────────────────────────
    els.btnExport?.addEventListener('click', () => {
        const m = selectedMission();
        if (!m) return;
        const plan = planOf(m);
        const blob = new Blob([JSON.stringify(plan, null, 2)], { type: 'application/json' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = `${plan.name || 'mission'}.json`;
        a.click();
        setTimeout(() => URL.revokeObjectURL(url), 1000);
    });
    els.btnImport?.addEventListener('click', () => els.fileInput?.click());
    els.fileInput?.addEventListener('change', () => {
        const f = els.fileInput.files && els.fileInput.files[0];
        if (!f) return;
        const reader = new FileReader();
        reader.onload = () => {
            try {
                const parsed = JSON.parse(String(reader.result));
                if (!Array.isArray(parsed.steps) || parsed.steps.some(step => !STEP_BY_TYPE.has(step?.type))) {
                    throw new Error('履带任务仅支持到点、带航向到点和等待');
                }
                const steps = normalizeSteps(parsed.steps);
                if (steps.length === 0) throw new Error('文件里没有能识别的步骤');
                const name = String(parsed.name || f.name.replace(/\.json$/i, '') || '导入的任务');
                const entry = {
                    name, confirm: parsed.confirm === 'none' ? 'none' : 'each',
                    steps, savedAt: nowMs(),
                };
                if (findMission(name)) throw Error('已有同名任务，请先修改文件中的任务名');
                localMissions.push(entry); rebuildMissions();
                selectedName = name;
                persistMissions();
                renderSaved();
            } catch (e) {
                alert(`导入失败：${e.message}`);
            }
        };
        reader.readAsText(f);
        els.fileInput.value = '';   // 允许重复导入同一个文件
    });

    els.scheduleEnable?.addEventListener('change', () => {
        if (!draft) return;
        draft.schedule.enabled = els.scheduleEnable.checked; renderScheduleEditor();
    });
    els.scheduleAdd?.addEventListener('click', () => {
        if (!draft) return;
        draft.schedule.times.push(''); renderScheduleEditor();
    });
    els.scheduleTimes?.addEventListener('input', ev => {
        const input = ev.target.closest('input[data-time-index]');
        if (input && draft) draft.schedule.times[Number(input.dataset.timeIndex)] = input.value;
    });
    els.scheduleTimes?.addEventListener('click', ev => {
        const button = ev.target.closest('button[data-time-index]');
        if (!button || !draft) return;
        draft.schedule.times.splice(Number(button.dataset.timeIndex), 1); renderScheduleEditor();
    });
    // ── 子页面：任务名 / 确认方式 / 步骤编辑 ─────────────
    els.name?.addEventListener('input', () => {
        if (!draft) return;
        draft.name = els.name.value;
        if (els.editorTitle) els.editorTitle.textContent = `编排：${draft.name || '（未命名）'}`;
    });
    els.confirm?.addEventListener('change', () => {
        if (!draft) return;
        draft.confirm = els.confirm.value === 'none' ? 'none' : 'each';
    });
    els.palette?.addEventListener('click', (ev) => {
        const btn = ev.target.closest('button[data-add]');
        if (!btn || !draft) return;
        draft.steps.push(makeStep(btn.dataset.add));
        renderEditor();
    });
    els.btnTemplate?.addEventListener('click', () => {
        if (!draft) return;
        draft.steps = templateMission().steps;
        renderEditor();
    });
    els.btnClear?.addEventListener('click', () => {
        if (!draft) return;
        draft.steps = [];
        renderEditor();
    });
    els.stepList?.addEventListener('click', (ev) => {
        const btn = ev.target.closest('button[data-act]');
        if (!btn || !draft) return;
        const i = Number(btn.dataset.idx);
        if (!Number.isInteger(i) || i < 0 || i >= draft.steps.length) return;
        const act = btn.dataset.act;
        if (act === 'up' && i > 0) {
            [draft.steps[i - 1], draft.steps[i]] = [draft.steps[i], draft.steps[i - 1]];
        } else if (act === 'down' && i < draft.steps.length - 1) {
            [draft.steps[i + 1], draft.steps[i]] = [draft.steps[i], draft.steps[i + 1]];
        } else if (act === 'dup') {
            draft.steps.splice(i + 1, 0, { type: draft.steps[i].type, params: { ...draft.steps[i].params } });
        } else if (act === 'del') {
            draft.steps.splice(i, 1);
        } else {
            return;
        }
        renderEditor();
    });
    // 参数输入：改一个数字就地更新（不重排列表，否则输入框会失焦）
    els.stepList?.addEventListener('input', (ev) => {
        const inp = ev.target.closest('input[data-key]');
        if (!inp || !draft) return;
        const i = Number(inp.dataset.idx);
        if (!Number.isInteger(i) || i < 0 || i >= draft.steps.length) return;
        draft.steps[i].params[inp.dataset.key] = inp.value;
        updateWaypointMarkers();
    });

    // ── 子页面：点云地图 ─────────────────────────────────
    els.mapSelect?.addEventListener('change', () => {
        loadMapIntoView(els.mapSelect.value);
    });
    els.mapReload?.addEventListener('click', () => refreshMapList());

    // ── 子页面出口：保存 / 取消 ──────────────────────────
    els.btnSave?.addEventListener('click', async () => {
        if (els.btnSave.disabled) return;
        els.btnSave.disabled=true;
        let saved;
        try {saved=await saveDraft();} finally {els.btnSave.disabled=false;}
        if (!saved) return;
        showMgrView('list');
        // 执行页显示的是"已加载那个任务"的名字/步数；保存（尤其改了名）之后要**立刻**跟上，
        // 否则要等下一次 2Hz 心跳才刷新（最多 0.5s 的空窗，看着像没生效）。
        renderStatus();
    });
    els.btnCancel?.addEventListener('click', () => showMgrView('list'));

    // ── 连接状态 ─────────────────────────────────────────
    addStatusListener((s) => {
        const on = s.connectionStatus === 'online';
        if (on !== rosOnline) {
            rosOnline = on;
            applyDesired();
        }
        setConnState();
    });
    staleTimer = setInterval(renderStatus, 500);
}

// 所有 API 请求（读/写）串行；超时丢弃响应，卸载后不再应用。
function queueRequest(work) {
    const next = requestQueue.then(() => { if (disposed) throw Error('页面已卸载'); return work(); });
    requestQueue = next.catch(() => {});
    return next;
}
function parseScheduleTime(value) {
    if (typeof value === 'number') return value < 1e12 ? value * 1000 : value;
    if (!value) return NaN;
    let text = String(value);
    // 无时区 ISO 是北京时间，不使用客户端所在时区解释。
    if (/^\d{4}-\d\d-\d\d[T ]\d\d:\d\d(?::\d\d(?:\.\d+)?)?$/.test(text)) text += '+08:00';
    return Date.parse(text);
}
function formatScheduleDate(value) {
    const ms = parseScheduleTime(value);
    return Number.isFinite(ms) ? new Date(ms).toLocaleString('zh-CN', {timeZone:'Asia/Shanghai', hour12:false}) + '（北京时间）' : '—';
}
function serverEntry(record) {
    const ui = record.ui || {}, plan = record.mission || {};
    return {name:record.name, confirm:plan.confirm === 'none' ? 'none' : 'each',
        steps:normalizeSteps(Array.isArray(ui.steps) ? ui.steps : plan.steps),
        map:ui.map ?? plan.map ?? '', savedAt:ui.savedAt || 0};
}
function rebuildMissions() {
    const merged = new Map(localMissions.map(m => [m.name,m]));
    for (const record of scheduleStates.values()) merged.set(record.name, serverEntry(record));
    missions = [...merged.values()];
}
function applySchedules(data, started) {
    const serverNow = parseScheduleTime(data.server_now);
    if (!Array.isArray(data.schedules) || !Number.isFinite(serverNow)) throw Error('后台定时响应缺少计划列表或服务器时间');
    const records = data.schedules.map(record => ({...record,
        times:Array.isArray(record.times) ? record.times : (record.time ? [record.time] : []),
        slots:Array.isArray(record.slots) ? record.slots : (record.time ? [{time:record.time,next_at:record.next_at,last_status:record.last_status}] : [])}));
    const names = new Set(records.map(r => r.name));
    localMissions = localMissions.filter(m => !knownServerNames.has(m.name) || names.has(m.name));
    scheduleStates = new Map(records.map(r => [r.name,r]));
    for (const r of records) {
        localMissions = localMissions.filter(m => m.name !== r.name);
        if (!r.enabled) localMissions.push(serverEntry(r));
    }
    knownServerNames = names;
    clockOffset = serverNow - (started + nowMs()) / 2;
    syncedAt = nowMs(); scheduleSynced = true;
    rebuildMissions(); persistMissions();
    const fingerprint = JSON.stringify(records);
    if (fingerprint !== scheduleFingerprint) {
        scheduleFingerprint = fingerprint; renderSaved(); renderStatus();
    }
    renderCountdown();
}
function scheduleRequest(suffix = '', options = {}) {
    const generation = lifecycleGeneration;
    return queueRequest(async () => {
        if (generation !== lifecycleGeneration) throw Error('请求已过期');
        const controller = new AbortController(); activeRequest = controller;
        const started = nowMs();
        let timeout;
        try {
            const data = await Promise.race([
                (async () => {
                    const response = await fetch('/api/mission/schedules' + suffix, {...options,cache:'no-store',signal:controller.signal});
                    const body = await response.json();
                    if (!response.ok || !body.ok) throw Error(body.error || `HTTP ${response.status}`);
                    return body;
                })(),
                new Promise((_,reject) => { timeout = setTimeout(() => { controller.abort(); reject(Error('定时状态请求超时')); }, 8000); })
            ]);
            if (disposed || generation !== lifecycleGeneration) throw Error('请求已过期');
            applySchedules(data, started);
            return data;
        } catch (error) {
            if (!disposed && generation === lifecycleGeneration) { scheduleSynced = false; renderCountdown(); }
            throw error;
        } finally { clearTimeout(timeout); if (activeRequest === controller) activeRequest = null; }
    });
}
function fetchSchedules() {
    return Promise.resolve(null);
}
async function disableSchedule(name, remove = false) {
    return scheduleRequest('?name=' + encodeURIComponent(name) + (remove ? '&remove=1' : ''), {method:'DELETE'});
}
function renderScheduleEditor() {
    if (!draft) return;
    const setting = draft.schedule || (draft.schedule = {enabled:false,times:['09:00']});
    if (els.scheduleEnable) els.scheduleEnable.checked = false;
    if (els.scheduleAdd) els.scheduleAdd.disabled = !setting.enabled;
    if (els.scheduleTimes) els.scheduleTimes.innerHTML = setting.times.map((time,i) =>
        `<div class="mission-time-row"><input class="brain-ros-url-input" type="time" step="60" aria-label="每日时间 ${i+1}" data-time-index="${i}" value="${esc(time)}" ${setting.enabled ? '' : 'disabled'}>
        <button type="button" class="lidar-btn maps-del" data-time-index="${i}" ${setting.enabled ? '' : 'disabled'}>移除</button></div>`).join('');
    if (els.scheduleHint) els.scheduleHint.textContent = setting.enabled
        ? '每天按北京时间发布；至少一个时间且不能重复。保存后生效，关闭网页仍有效；离线或忙碌跳过本次时间点，不补发。'
        : '一次性任务：在任务状态页手动下发。关闭定时后仍保留任务定义，可再次启用。';
}
function renderCountdown() {
    if (!els.countdownText) return;
    const fresh = scheduleSynced && nowMs() - syncedAt < 15000;
    els.countdown?.classList.toggle('is-unsynced', !fresh);
    if (!fresh) {
        els.countdownText.textContent = '状态未同步';
        if (els.countdownTime) els.countdownTime.textContent = '等待后台同步（北京时间）';
        if (els.countdownNames) els.countdownNames.textContent = '定时状态不可确认';
        return;
    }
    const candidates = [];
    for (const record of scheduleStates.values()) {
        if (!record.enabled) continue;
        const slots = record.slots.length ? record.slots : [{next_at:record.next_at}];
        for (const slot of slots) {
            const at = parseScheduleTime(slot.next_at);
            if (Number.isFinite(at)) candidates.push({name:record.name, at});
        }
    }
    const next = Math.min(...candidates.map(c => c.at));
    if (!Number.isFinite(next)) {
        const enabled = [...scheduleStates.values()].some(r => r.enabled);
        els.countdownText.textContent = enabled ? '等待后台计算下次时间' : '暂无定时任务';
        if (els.countdownNames) els.countdownNames.textContent = enabled ? '已启用计划' : '下一任务：无';
        if (els.countdownTime) els.countdownTime.textContent = '每日重复 · 北京时间';
        dueRefreshKey = ''; return;
    }
    const names = [...new Set(candidates.filter(c => c.at === next).map(c => c.name))];
    if (els.countdownNames) els.countdownNames.textContent = `${names.length > 1 ? names.length + ' 个并列任务：' : '下一任务：'}${names.join('、')}`;
    if (els.countdownTime) els.countdownTime.textContent = formatScheduleDate(next);
    const seconds = Math.max(0, Math.ceil((next - (nowMs() + clockOffset)) / 1000));
    els.countdownText.textContent = seconds > 0 ? `剩余 ${String(Math.floor(seconds/3600)).padStart(2,'0')}:${String(Math.floor(seconds/60)%60).padStart(2,'0')}:${String(seconds%60).padStart(2,'0')}` : '等待后台处理';
    const key = String(next) + names.join('|');
    if (!seconds && dueRefreshKey !== key) { dueRefreshKey = key; fetchSchedules(); }
    if (seconds) dueRefreshKey = '';
}
function startSchedulePolling() {
    renderCountdown(); fetchSchedules();
    if (!countdownTimer) countdownTimer = setInterval(renderCountdown, 1000);
}
function cleanupMissionView() {
    cancelMapLoad(); ++mapListGeneration;
    setPlatformRunsPolling(false);
    platformRunDetailAbort?.abort();
    platformRunDetailAbort = null;
    disposed = true; lifecycleGeneration++;
    clearTimeout(pollTimer); clearInterval(countdownTimer); clearInterval(staleTimer);
    pollTimer = countdownTimer = staleTimer = null;
    activeRequest?.abort(); teardownTopics();
}
window.addEventListener('beforeunload', cleanupMissionView);
window.addEventListener('pagehide', cleanupMissionView);
window.addEventListener('pageshow', () => {
    if (initialized && disposed) { disposed = false; startSchedulePolling(); staleTimer = setInterval(renderStatus, 500); applyDesired(); }
    if (initialized && !disposed && els.mgrPanel && !els.mgrPanel.hidden) setPlatformRunsPolling(true);
});
document.addEventListener('visibilitychange', () => {
    if (initialized && !disposed && !document.hidden) {
        renderCountdown(); fetchSchedules();
        if (platformRunsActive) fetchPlatformRuns();
    }
});
window.addEventListener('online', () => { if (initialized && !disposed) fetchSchedules(); });
window.addEventListener('offline', () => { scheduleSynced = false; renderCountdown(); });
window.addEventListener('storage', ev => {
    if (ev.key !== LS_MISSIONS_KEY || disposed || !initialized) return;
    const selected = selectedName, loaded = loadedName;
    loadMissions(); selectedName = selected; loadedName = loaded;
    rebuildMissions(); renderSaved(); renderStatus(); fetchSchedules();
});
