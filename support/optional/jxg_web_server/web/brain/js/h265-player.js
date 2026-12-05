/**
 * H.265 视频播放器(WebCodecs)。
 *
 * 链路:板端 web_server /api/camera/h265/ws 二进制推流(Annex-B, MPP 硬编)
 *   消息格式: [u32be pts_ms][u8 flags(bit0=IDR)][Annex-B 访问单元]
 *   IDR 访问单元自带 VPS/SPS/PPS(编码器 header:mode=EACH_IDR), 新客户端
 *   连接后服务端立即补发最近 IDR, 无需等 GOP。
 *
 * 解码: VideoDecoder(Annex-B 模式, 不带 description, 参数集随码流内嵌)
 *   → VideoFrame → canvas 2d drawImage。低延迟: optimizeForLatency + 队列
 *   积压时丢 delta 帧。
 *
 * 用法:
 *   const p = createH265Player({ canvas, onFrame, onFallback });
 *   if (await p.start()) { ... 走 H.265 ... } else { ... 回退 MJPEG ... }
 *   p.stop();
 */

const CODEC = 'hev1.1.6.L93.B0';   // Main profile, Level 3.1 起步即可覆盖 1088x1920@30
const WIDTH = 1088;
const HEIGHT = 1920;

let supportCache = null;
/** 浏览器能力探测(结果缓存): 不支持时调用方直接回退 MJPEG */
export async function h265Supported() {
  if (supportCache !== null) return supportCache;
  try {
    if (!('VideoDecoder' in window)) { supportCache = false; return false; }
    const res = await VideoDecoder.isConfigSupported({
      codec: CODEC, codedWidth: WIDTH, codedHeight: HEIGHT,
    });
    supportCache = !!res.supported;
  } catch {
    supportCache = false;
  }
  return supportCache;
}

export function createH265Player({ canvas, onFrame, onFallback }) {
  let ws = null;
  let decoder = null;
  let ctx = null;
  let desired = false;       // 调用方希望运行中
  let started = false;       // start() 进行中/已成功
  let failCount = 0;
  let retryTimer = null;
  let opened = false;        // 本次 WS 是否成功握手
  let firstFrameResolve = null;

  function cleanupTransport() {
    if (retryTimer) { clearTimeout(retryTimer); retryTimer = null; }
    if (ws) {
      ws.onopen = ws.onmessage = ws.onerror = ws.onclose = null;
      try { ws.close(); } catch {}
      ws = null;
    }
    if (decoder) {
      try { if (decoder.state !== 'closed') decoder.close(); } catch {}
      decoder = null;
    }
    opened = false;
  }

  function ensureDecoder() {
    if (decoder && decoder.state === 'configured') return;
    if (decoder && decoder.state !== 'closed') { try { decoder.close(); } catch {} }
    decoder = new VideoDecoder({
      output: (frame) => {
        try {
          if (canvas.width !== frame.codedWidth || canvas.height !== frame.codedHeight) {
            canvas.width = frame.codedWidth;
            canvas.height = frame.codedHeight;
          }
          if (!ctx) ctx = canvas.getContext('2d');
          ctx.drawImage(frame, 0, 0, canvas.width, canvas.height);
          if (firstFrameResolve) { firstFrameResolve(true); firstFrameResolve = null; }
        } finally {
          frame.close();
        }
      },
      error: (e) => {
        console.warn('[h265] decoder error:', e);
        scheduleReconnect(true);
      },
    });
    decoder.configure({
      codec: CODEC,
      codedWidth: WIDTH,
      codedHeight: HEIGHT,
      optimizeForLatency: true,
      // 无 description → Annex-B, VPS/SPS/PPS 随 IDR 内嵌
    });
  }

  function onMessage(ev) {
    const buf = ev.data;
    if (!(buf instanceof ArrayBuffer) || buf.byteLength < 6) return;
    const bytes = new Uint8Array(buf);
    const dv = new DataView(buf);
    const ptsMs = dv.getUint32(0, false);
    const flags = dv.getUint8(4);
    const isIdr = (flags & 0x01) !== 0;
    const payload = bytes.subarray(5);

    // 低延迟: 解码队列积压时丢 delta 帧追实时(IDR 必喂)
    if (!isIdr && decoder.decodeQueueSize > 2) return;

    try {
      decoder.decode(new EncodedVideoChunk({
        type: isIdr ? 'key' : 'delta',
        timestamp: ptsMs * 1000,  // μs
        data: payload,
      }));
    } catch (e) {
      console.warn('[h265] decode() throw:', e);
      scheduleReconnect(true);
      return;
    }
    if (onFrame) onFrame({ bytes: buf.byteLength, idr: isIdr });
  }

  function connect() {
    cleanupTransport();
    ensureDecoder();
    const url = `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/api/camera/h265/ws`;
    ws = new WebSocket(url);
    ws.binaryType = 'arraybuffer';
    ws.onopen = () => { opened = true; };
    ws.onmessage = onMessage;
    ws.onerror = () => {};
    ws.onclose = (ev) => {
      const wasOpened = opened;
      opened = false;
      if (!desired) return;
      // 503(编码器未就绪)/401 或从未握手 → 直接回退 MJPEG, 不重试骚扰
      if (!wasOpened) {
        failCount++;
        if (failCount >= 2) { giveUp(); return; }
      }
      scheduleReconnect(false);
    };
  }

  function scheduleReconnect(resetDecoder) {
    if (!desired || retryTimer) return;
    if (resetDecoder && decoder && decoder.state === 'configured') {
      try { decoder.reset(); } catch {}
    }
    const delay = Math.min(8000, 1000 * 2 ** Math.max(0, failCount - 1));
    retryTimer = setTimeout(() => {
      retryTimer = null;
      if (desired) connect();
    }, delay);
  }

  function giveUp() {
    desired = false;
    started = false;
    cleanupTransport();
    if (firstFrameResolve) { firstFrameResolve(false); firstFrameResolve = null; }
    if (onFallback) onFallback();
  }

  return {
    /** 探测能力并启动; 返回 Promise<boolean> —— 首个解码帧成功渲染才算 true */
    async start() {
      if (started) return true;
      if (!(await h265Supported())) return false;
      started = true;
      desired = true;
      failCount = 0;
      connect();
      // 等首帧渲染(最多 3s), 超时视为失败交给回退逻辑
      const ok = await new Promise((resolve) => {
        firstFrameResolve = resolve;
        setTimeout(() => {
          if (firstFrameResolve) { firstFrameResolve = null; resolve(false); }
        }, 3000);
      });
      if (!ok) {
        if (desired) giveUp();
        return false;
      }
      return true;
    },
    stop() {
      desired = false;
      started = false;
      cleanupTransport();
      if (firstFrameResolve) { firstFrameResolve(false); firstFrameResolve = null; }
    },
    get active() { return desired && !!ws; },
  };
}
