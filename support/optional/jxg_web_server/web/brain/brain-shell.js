import { initCameraView, setCameraViewVisible } from './js/chassis-camera-view.js?v=20261127directions';
import { initLidarView, setLidarViewVisible, setLidarTelemetryVisible } from './js/lidar-view.js?v=2026110802';
import { initMapManager, setMapViewVisible } from './js/map-manager.js?v=2026110913';
import { initSlamView, setSlamViewVisible } from './js/slam-view.js?v=2026110805';
import { initDogView, setDogViewVisible } from './js/dog-view.js?v=2026110803';
import { initVoiceView, setVoiceViewVisible } from './js/voice-view.js?v=2026110924';
import { initPeripheralView, setPeripheralViewVisible } from './js/peripheral-view.js?v=2026111001';
import { initMissionView, setMissionViewVisible, setMissionMgrViewVisible } from './js/mission-view.js?v=20261115tracked';
import { initHelmetView, setHelmetViewVisible } from './js/helmet-view.js?v=2026110916';
import { initYoloViews, setYoloTabVisible } from './js/yolo-view.js?v=20261112b';
import { createAvoidanceMap } from './js/avoidance-map.js?v=20261115tracked';
import { initDebugView, setDebugViewVisible } from './js/debug-view.js?v=2026110801';
import { initRosDebug, onRosDebugTabShown } from './js/ros-debug.js?v=2026110702';
import { initSensorWaves, setSensorWavesVisible, renderSensorWaves, clearSensorWaves } from './js/sensor-waves.js?v=2026110702';
import { setPaused, isPaused } from './js/curves.js?v=2026103102';
import { RosLifecycleClient } from './js/ros-lifecycle.js?v=2026103102';
import { connectRos, disconnectRos, setRosUrl, getStatusSnapshot, addStatusListener, ROS_URL_DEFAULT } from './js/ros-bridge.js?v=2026110701';

export const BRAIN_TABS = ['brain-helmet','brain-mission','brain-mission-mgr','brain-avoidance','brain-maps','brain-slam','brain-dog','brain-voice','brain-peripherals','brain-analysis','brain-deploy','brain-models','brain-debug','brain-rosdebug','brain-telemetry'];
export const VISUAL_VIEWS = ['simulation','camera','lidar','avoidance','maps','gazebo','workbench'];
let initialized = false, activeTab = '', currentView = 'simulation', avoidanceMap;
let gazeboRestoreView;
let gazeboModule;
let mapsRestoreView = 'simulation';   // 退出「地图管理」页签时恢复的视图
let slamRestoreView = 'simulation';   // 退出「SLAM」页签时恢复的视图
/** 默认展示视图: 大脑端无 3D 仿真, 由 main.js 在角色探测后设为 camera */
let defaultView = 'simulation';
export const isSimulationVisible = () => currentView === 'simulation';
export function setDefaultVisualView(view) {
  if (VISUAL_VIEWS.includes(view)) defaultView = view;
}

export function setBrainTab(tab) {
  // 地图管理 / SLAM 都是页签驱动的全屏视图: 进入切到对应视图, 离开恢复之前视图
  const pinned = document.body.classList.contains('workbench');
  if (!pinned) {
    const wasSlam = activeTab === 'brain-slam';
    const gazebo = tab === 'brain-gazebo' && !!document.querySelector('#gz-view');
    document.body.classList.toggle('gazebo-active', gazebo);
    if (gazebo && currentView !== 'gazebo') {
      gazeboRestoreView = currentView === 'maps' ? mapsRestoreView : wasSlam ? slamRestoreView : currentView;
      showUnifiedVisual('gazebo');
    } else if (!gazebo && currentView === 'gazebo') {
      showUnifiedVisual(gazeboRestoreView || defaultView);
    }
    if (tab === 'brain-maps') {
      if (currentView !== 'maps') { mapsRestoreView = currentView; showUnifiedVisual('maps'); }
    } else if (tab === 'brain-slam') {
      if (currentView !== 'lidar') {
        // 从地图页签切过来时, 不要记住 maps 本身
        slamRestoreView = currentView === 'maps' ? (mapsRestoreView || defaultView) : currentView;
        showUnifiedVisual('lidar');
      }
    } else if (wasSlam && currentView === 'lidar' && tab !== 'brain-dog') {
      // 去 dog 页签时保持当前视图（dog 页签本身不驱动视图）
      showUnifiedVisual(slamRestoreView || defaultView);
    } else if (currentView === 'maps') {
      showUnifiedVisual(mapsRestoreView || defaultView);
    }
  }
  activeTab = tab;
  document.querySelectorAll('[data-brain-panel]').forEach(panel => {
    panel.hidden = tab !== 'brain-' + panel.dataset.brainPanel;
  });
  setHelmetViewVisible(tab === 'brain-helmet');
  setYoloTabVisible(tab === 'brain-analysis' ? 'analysis' : (tab === 'brain-deploy' ? 'deploy' : (tab === 'brain-models' ? 'models' : '')));
  setMissionViewVisible(tab === 'brain-mission');
  setMissionMgrViewVisible(tab === 'brain-mission-mgr');
  if (!pinned && tab === 'brain-avoidance') showUnifiedVisual('avoidance');
  setSlamViewVisible(tab === 'brain-slam');
  setDogViewVisible(tab === 'brain-dog');
  setVoiceViewVisible(tab === 'brain-voice');
  setPeripheralViewVisible(tab === 'brain-peripherals');
  setDebugViewVisible(tab === 'brain-debug');
  const telemetry = tab === 'brain-telemetry';
  setLidarTelemetryVisible(telemetry, telemetry);
  setSensorWavesVisible(telemetry);
  if (tab === 'brain-rosdebug') onRosDebugTabShown();
}

export function showUnifiedVisual(view) {
  currentView = VISUAL_VIEWS.includes(view) ? view : defaultView;
  if (currentView === 'gazebo') {
    gazeboModule ??= import('./js/gazebo-view.js?v=atmo2');
    gazeboModule.then(module => module.setVisible(currentView === 'gazebo')).catch(error => {
      document.querySelector('#gz-message').textContent = error.message;
    });
  } else {
    gazeboModule?.then(module => module.setVisible(false));
  }
  const root = document.querySelector('.viewport');
  root.dataset.unifiedVisual = currentView;
  document.querySelector('#unified-visual-select').value = currentView;
  document.querySelectorAll('[data-brain-visual]').forEach(panel => {
    panel.hidden = panel.dataset.brainVisual !== currentView;
  });
  document.body.classList.toggle('brain-visual-active', currentView !== 'simulation');
  // 各视图互不阻塞: 单个模块异常不能中断后面的 setMapViewVisible(地图列表刷新)等
  const safe = (fn) => { try { fn(); } catch (err) { console.warn('[brain] view setter failed', err); } };
  safe(() => setCameraViewVisible(currentView === 'camera'));
  safe(() => setLidarViewVisible(currentView === 'lidar'));
  safe(() => setMapViewVisible(currentView === 'maps'));
  safe(() => avoidanceMap?.setVisible(currentView === 'avoidance'));
  try { if (!['workbench','maps','gazebo'].includes(currentView)) localStorage.setItem('unified_visual_view_v1', currentView); } catch { /* Private browsing. */ }
  window.dispatchEvent(new Event('resize'));
}

export function initBrainShell() {
  if (initialized) return;
  initialized = true;
  initCameraView(); initLidarView(); initMapManager(); initSlamView(); initDogView(); initVoiceView(); initPeripheralView(); initMissionView();
  initHelmetView(); initYoloViews(); initDebugView(); initRosDebug(); initSensorWaves();
  avoidanceMap = createAvoidanceMap(document.querySelector('#brain-visual-avoidance'));
  document.querySelector('#unified-visual-select').addEventListener('change', event => showUnifiedVisual(event.target.value));
  let saved; try { saved = localStorage.getItem('unified_visual_view_v1'); } catch { /* Private browsing. */ }
  // maps 已改为页签驱动, 不再作为持久化的初始视图;
  // 大脑端(simulation 已移除)历史保存的 simulation 也回退到默认视图
  const valid = saved && saved !== 'maps' &&
    (saved !== 'simulation' || defaultView === 'simulation');
  showUnifiedVisual(valid ? saved : defaultView);
  document.querySelector('#brain-sensor-wave-pause').addEventListener('click', event => {
    setPaused(!isPaused()); event.target.textContent = isPaused() ? '继续波形' : '暂停波形';
  });
  document.querySelector('#brain-sensor-wave-clear').addEventListener('click', clearSensorWaves);
  const dataStatus = document.querySelector('#ros-data-status'); // 顶栏数据通道指示灯(与遥测 #ros-status 并列)
  addStatusListener(state => {
    if (dataStatus) {
      const online = state.connectionStatus === 'online';
      // 数据灯:同一 /ws 连接上的 rosbridge 上游状态(rb down 时遥测灯不受影响)
      const rbDown = state.rbStatus === 'down' || state.connectionStatus === 'error';
      dataStatus.textContent = `数据:${online ? '已连接' : rbDown ? '上游断开' : state.connectionStatus === 'connecting' ? '连接中' : '未连接'}`;
      dataStatus.className = 'ros-status ' + (online ? 'ros-online' : 'ros-offline');
    }
  });
  // 连接状态条已移除；生命周期仍保留，用于自动连接/断开 ROS 服务
  const lifecycle = new RosLifecycleClient({
    url: ROS_URL_DEFAULT,
    transport: {status:() => getStatusSnapshot().connectionStatus, connect:connectRos, disconnect:disconnectRos, setUrl:setRosUrl},
    render: () => {},
  });
  lifecycle.start();
  window.addEventListener('pagehide', () => { lifecycle.dispose(); disconnectRos(); });
  window.addEventListener('pageshow', event => {
    if (event.persisted) { lifecycle.disposed = false; lifecycle.start(); }
  });
  // Existing sensor wave renderer is throttled and runs only for the visible brain panel.
  setInterval(() => { if (activeTab === 'brain-telemetry') renderSensorWaves(); }, 100);
  setBrainTab('');
}
