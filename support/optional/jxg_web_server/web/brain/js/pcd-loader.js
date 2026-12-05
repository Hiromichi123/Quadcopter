/** Binary PCD decoding shared by synchronous callers and the progressive viewer. */
const HEADER_LIMIT = 16384;
const BATCH_POINTS = 8192;
const yieldTask = () => new Promise(resolve => setTimeout(resolve, 0));

function checkAbort(signal) {
  if (signal?.aborted) throw new DOMException('地图加载已取消', 'AbortError');
}

function headerOf(bytes) {
  const text = new TextDecoder('latin1').decode(bytes.subarray(0, HEADER_LIMIT));
  const data = /^[ \t]*DATA[ \t]+([^\r\n]+)\r?\n/im.exec(text);
  if (!data) {
    if (bytes.length >= HEADER_LIMIT) throw new Error('pcd 文件头过长或缺少 DATA 行');
    return null;
  }
  if (data[1].trim().toLowerCase() !== 'binary') throw new Error('只支持 DATA binary 的 pcd');
  const field = key => {
    const m = new RegExp(`^[ \\t]*${key}[ \\t]+([^\\r\\n]+)`, 'im').exec(text.slice(0, data.index));
    return m ? m[1].trim().split(/\s+/) : [];
  };
  const names = field('FIELDS'), sizes = field('SIZE').map(Number), types = field('TYPE');
  const counts = field('COUNT').length ? field('COUNT').map(Number) : names.map(() => 1);
  const count = Number((field('POINTS').length ? field('POINTS') : field('WIDTH'))[0]);
  if (!Number.isSafeInteger(count) || count <= 0) throw new Error('pcd 点数无效');
  if (!names.length || sizes.length !== names.length || types.length !== names.length || counts.length !== names.length) {
    throw new Error('pcd 头缺少或不匹配 FIELDS/SIZE/TYPE/COUNT');
  }
  const fields = {};
  let step = 0;
  for (let i = 0; i < names.length; i++) {
    if (!Number.isSafeInteger(counts[i]) || counts[i] <= 0 ||
        !((types[i] === 'F' && [4, 8].includes(sizes[i])) ||
          (['U', 'I'].includes(types[i]) && [1, 2, 4].includes(sizes[i])))) {
      throw new Error('pcd 字段类型或尺寸无效');
    }
    fields[names[i]] = { offset: step, type: types[i], size: sizes[i] };
    step += sizes[i] * counts[i];
  }
  if (!Number.isSafeInteger(step) || step <= 0 || step > HEADER_LIMIT || !Number.isSafeInteger(step * count)) {
    throw new Error('pcd 点记录尺寸无效');
  }
  for (const key of ['x', 'y', 'z']) if (!fields[key]) throw new Error(`pcd 里没有 ${key} 字段`);
  for (const key of ['rgb', 'rgba']) if (fields[key] && fields[key].size !== 4) throw new Error('pcd RGB 字段必须为4字节');
  return { fields, step, count, bodyStart: data.index + data[0].length, hasRgb: !!(fields.rgb || fields.rgba) };
}

function decode(bytes, header, count) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, count * header.step);
  const read = (base, field) => {
    if (!field) return 0;
    const offset = base + field.offset;
    if (field.type === 'F') return field.size === 8 ? view.getFloat64(offset, true) : view.getFloat32(offset, true);
    const method = `${field.type === 'U' ? 'getUint' : 'getInt'}${field.size * 8}`;
    return view[method](offset, true);
  };
  const positions = new Float32Array(count * 3), intensity = new Float32Array(count);
  const rgb = new Float32Array(count).fill(NaN);
  const f = header.fields;
  let valid = 0, colored = 0;
  for (let i = 0; i < count; i++) {
    const base = i * header.step;
    const x = read(base, f.x), y = read(base, f.y), z = read(base, f.z);
    if (!Number.isFinite(x + y + z)) continue;
    positions.set([x, y, z], valid * 3);
    intensity[valid] = read(base, f.intensity);
    const colorField = f.rgb || f.rgba;
    if (colorField) {
      // PCL also stores packed RGB as uint32. Keep the same float bit representation.
      const color = colorField.type === 'F' ? read(base, colorField)
        : view.getFloat32(base + colorField.offset, true);
      if (Number.isFinite(color)) { rgb[valid] = color; colored++; }
    }
    valid++;
  }
  return { positions: positions.subarray(0, valid * 3), intensity: intensity.subarray(0, valid),
    rgb: rgb.subarray(0, valid), count: valid, colored };
}

export function parsePCDBinary(buffer) {
  const bytes = new Uint8Array(buffer), header = headerOf(bytes);
  if (!header) throw new Error('文件头里没有完整 DATA 行');
  if (bytes.length - header.bodyStart !== header.count * header.step) throw new Error('pcd 数据长度与声明点数不符（文件被截断？）');
  const result = decode(bytes.subarray(header.bodyStart), header, header.count);
  if (!result.count) throw new Error('pcd 里没有一个有效点');
  return result;
}

/** Delivers bounded batches before EOF; no full-file buffer when streams are available. */
export async function loadPCDProgressive(response, { signal, onHeader = () => {}, onBatch = () => {},
  onProgress = () => {}, yieldControl = yieldTask } = {}) {
  let reader = null, finished = false;
  let pending = new Uint8Array(0), header = null, received = 0, processed = 0, valid = 0, colored = 0;
  const totalBytes = Number(response.headers?.get('Content-Length')) || 0;
  const cancel = () => { if (reader) void reader.cancel().catch(() => {}); };
  const consume = async chunk => {
    checkAbort(signal);
    received += chunk.length;
    // Only concatenate a bounded header or the partial final point of the previous read.
    if (pending.length) {
      const joined = new Uint8Array(pending.length + chunk.length);
      joined.set(pending); joined.set(chunk, pending.length); chunk = joined;
    }
    if (!header) {
      header = headerOf(chunk);
      if (!header) { pending = chunk; return; }
      onHeader(header);
      chunk = chunk.subarray(header.bodyStart);
    }
    let offset = 0;
    while (chunk.length - offset >= header.step && processed < header.count) {
      checkAbort(signal);
      const count = Math.min(BATCH_POINTS, Math.floor((chunk.length - offset) / header.step), header.count - processed);
      const batch = decode(chunk.subarray(offset, offset + count * header.step), header, count);
      offset += count * header.step;
      processed += count; valid += batch.count; colored += batch.colored;
      if (batch.count) await onBatch(batch);
      checkAbort(signal);
      onProgress({ received, totalBytes, processed, totalPoints: header.count, count: valid, colored });
      await yieldControl();
    }
    pending = chunk.slice(offset);
    if (processed === header.count && pending.length) throw new Error('pcd 数据长度超过声明点数');
  };
  try {
    checkAbort(signal);
    if (response.body?.getReader) {
      reader = response.body.getReader();
      signal?.addEventListener('abort', cancel, { once: true });
      checkAbort(signal);
      while (true) {
        const { done, value } = await reader.read();
        checkAbort(signal);
        if (done) break;
        await consume(value);
      }
    } else {
      const bytes = new Uint8Array(await response.arrayBuffer());
      for (let offset = 0; offset < bytes.length; offset += 128 * 1024) await consume(bytes.subarray(offset, offset + 128 * 1024));
    }
    checkAbort(signal);
    if (!header || processed !== header.count || pending.length) throw new Error('pcd 数据不完整（文件被截断？）');
    if (!valid) throw new Error('pcd 里没有一个有效点');
    finished = true;
    return { count: valid, colored };
  } finally {
    signal?.removeEventListener('abort', cancel);
    if (reader) {
      if (!finished) await reader.cancel().catch(() => {});
      reader.releaseLock();
    }
  }
}
