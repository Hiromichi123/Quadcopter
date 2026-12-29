import { download } from './gazebo-presets.js?v=atmo2';

// Store unmodified PNGs and metadata in a portable tar, without extra packages.
function archive(files) {
  const chunks = [], encoder = new TextEncoder();
  for (const [name,blob] of files) {
    const header = new Uint8Array(512);
    const put = (offset,text) => header.set(encoder.encode(text),offset);
    put(0,name);
    put(100,'0000644');
    put(108,'0000000');
    put(116,'0000000');
    put(124,blob.size.toString(8).padStart(11,'0'));
    put(136,'00000000000');
    put(148,'        ');
    put(156,'0');
    put(257,'ustar');
    put(263,'00');
    const checksum = header.reduce((n,x) => n+x,0);
    put(148,checksum.toString(8).padStart(6,'0')+'\0 ');
    chunks.push(header,blob,new Uint8Array((512 - blob.size % 512) % 512));
  }
  return new Blob([...chunks,new Uint8Array(1024)],{type:'application/x-tar'});
}

function png(canvas) {
  return new Promise((resolve,reject) => canvas.toBlob(blob => {
    if (blob) resolve(blob);
    else reject(Error('无法生成 PNG'));
  },'image/png'));
}

export async function collect(scene, presets, key, session, batch) {
  presets.stop();
  const {name,current,mount} = presets.snapshot();
  const items = batch ? presets.selected() : [[name,current]];
  if (!items.length) throw Error('请在多场景测试中勾选预设。');
  if (items.length > 12) throw Error('单次同帧采集最多 12 组，请分批勾选。');
  const canvas = document.createElement('canvas');
  const details = {world:session.label, source:session.source, lastReportedSimTime:session.stats?.time,
    camera:key, mountedOn:key === '@front' ? scene.selected?.name : undefined,
    mount:key === '@front' ? mount : undefined, hdr:scene.lighting.hdr, frames:[]};
  const files = [];
  // Do not yield to SSE pose updates between exposures. toBlob snapshots at call time.
  try {
    for (const [label,settings] of items) {
      const file = 'frame-' + String(files.length+1).padStart(2,'0') + '.png';
      scene.lighting.apply(settings);
      const optics = scene.capture(key,canvas);
      details.frames.push({file,label,settings,optics});
      files.push(png(canvas).then(blob => [file,blob]));
    }
  } finally {
    scene.lighting.apply(current);
  }
  const frames = await Promise.all(files);
  if (batch) {
    frames.push(['manifest.json',new Blob([JSON.stringify(details,null,2)])]);
    download(archive(frames),'lighting-'+Date.now()+'.tar');
  } else download(frames[0][1],'camera-'+Date.now()+'.png');
  return frames.length - Number(batch);
}
