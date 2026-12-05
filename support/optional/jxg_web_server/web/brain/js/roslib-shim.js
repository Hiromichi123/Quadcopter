/**
 * 轻量 rosbridge 协议客户端(纯 ESM,无外部依赖,替代 roslib.min.js)。
 *
 * 传输层复用上层原生桥 js/ros-bridge.js 的单条 /ws 连接:
 *   - 发送:sendOp({op:...}) → C++ web_server 按 "op" 字段分流到内部 rosbridge(127.0.0.1:9090)
 *   - 接收:registerOpListener 收上游原样透传的 publish/service_response 帧
 * 浏览器全程不直连 9090,/ws 断开即全部数据停止。
 *
 * 接口形状与 roslib 对齐(Ros/Topic/Service/ServiceRequest/Message),
 * 现有消费方(mission-view / ros-debug / goto-tuning / avoidance-*)零改动。
 *
 * 注意:版本号 ?v= 必须与 js/main.js 等所有引用上层桥的位置保持一致,
 *       否则浏览器会加载第二份原生桥实例(两条 WebSocket)。
 */
import { sendOp, registerOpListener } from '../../js/ros-bridge.js?v=2026110303';

let _idSeq = 0;
const nextId = (prefix) => `${prefix}:${++_idSeq}`;

/** 所有 Ros 实例共享一个 op 帧入口;按订阅 id / 服务调用 id 分发 */
const rosInstances = new Set();
let hooked = false;
function ensureHook() {
  if (hooked) return;
  hooked = true;
  registerOpListener((frame) => {
    for (const ros of rosInstances) ros._dispatch(frame);
  });
}

export class Message {
  constructor(values) { Object.assign(this, values); }
}

export class ServiceRequest {
  constructor(values) { Object.assign(this, values); }
}

export class Ros {
  constructor() {
    this.isConnected = false;
    this._topicSubs = new Map();   // subscribe id → Topic
    this._serviceCalls = new Map(); // call id → {callback, failedCallback}
    ensureHook();
    rosInstances.add(this);
  }

  _dispatch(frame) {
    if (frame.op === 'publish') {
      // 优先按订阅 id 精确分发;回包缺 id 时按话题名兜底
      if (frame.id && this._topicSubs.has(frame.id)) {
        this._topicSubs.get(frame.id)._emitMessage(frame.msg);
        return;
      }
      for (const topic of this._topicSubs.values()) {
        if (topic.name === frame.topic) topic._emitMessage(frame.msg);
      }
    } else if (frame.op === 'service_response' && frame.id) {
      const call = this._serviceCalls.get(frame.id);
      if (!call) return;
      this._serviceCalls.delete(frame.id);
      if (frame.result === false) {
        call.failedCallback?.(new Error(String(frame.error ?? 'service call failed')));
      } else {
        call.callback(frame.values ?? {});
      }
    }
  }

  /** rosapi 话题列表(话题调试工具用) */
  getTopics(callback, failedCallback) {
    const service = new Service({ ros: this, name: '/rosapi/topics', serviceType: 'rosapi/Topics' });
    service.callService(new ServiceRequest({}),
      (values) => callback({ topics: values.topics || [], types: values.types || [] }),
      failedCallback);
  }

  /** 释放本实例(断开/重建时调用;不影响共享的原生连接) */
  close() {
    rosInstances.delete(this);
    this._topicSubs.clear();
    this._serviceCalls.clear();
    this.isConnected = false;
  }
}

export class Topic {
  constructor({ ros, name, messageType, compression, throttle_rate = 0, queue_length, queue_size, qos }) {
    this.ros = ros;
    this.name = name;
    this.messageType = messageType;
    this.compression = compression;
    this.throttle_rate = throttle_rate;
    this.queue_length = queue_length ?? queue_size ?? 1;
    this.qos = qos;
    this.subscribeId = null;
    this.advertiseId = null;
    this._callbacks = new Set();
  }

  subscribe(callback) {
    this._callbacks.add(callback);
    if (this.subscribeId) return; // 已订阅
    const id = nextId(`sub:${this.name}`);
    this.subscribeId = id;
    this.ros._topicSubs.set(id, this);
    sendOp({
      op: 'subscribe', id, topic: this.name, type: this.messageType,
      throttle_rate: this.throttle_rate, queue_length: this.queue_length,
      ...(this.compression ? { compression: this.compression } : {}),
      ...(this.qos ? { qos: this.qos } : {}),
    });
  }

  _emitMessage(msg) {
    for (const fn of this._callbacks) {
      try { fn(msg); } catch { /* 忽略监听器异常 */ }
    }
  }

  unsubscribe() {
    if (this.subscribeId) {
      sendOp({ op: 'unsubscribe', id: this.subscribeId, topic: this.name });
      this.ros._topicSubs.delete(this.subscribeId);
      this.subscribeId = null;
    }
    this._callbacks.clear();
  }

  advertise() {
    if (this.advertiseId) return;
    this.advertiseId = nextId(`adv:${this.name}`);
    sendOp({ op: 'advertise', id: this.advertiseId, topic: this.name, type: this.messageType });
  }

  unadvertise() {
    if (!this.advertiseId) return;
    sendOp({ op: 'unadvertise', id: this.advertiseId, topic: this.name });
    this.advertiseId = null;
  }

  publish(message) {
    sendOp({
      op: 'publish', topic: this.name,
      ...(this.advertiseId ? { id: this.advertiseId } : {}),
      msg: { ...message },
    });
  }
}

export class Service {
  constructor({ ros, name, serviceType }) {
    this.ros = ros;
    this.name = name;
    this.serviceType = serviceType;
  }

  callService(request, callback, failedCallback) {
    const id = nextId(`svc:${this.name}`);
    this.ros._serviceCalls.set(id, { callback, failedCallback });
    if (!sendOp({ op: 'call_service', id, service: this.name, args: { ...request } })) {
      this.ros._serviceCalls.delete(id);
      failedCallback?.(new Error('连接不可用'));
    }
  }
}

export const ROSLIB = { Ros, Topic, Service, ServiceRequest, Message };
export default ROSLIB;
