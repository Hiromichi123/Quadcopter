import {responseDefaults} from './gazebo-photometry.js?v=atmo2';
const el = id => document.getElementById('gz-' + id);
const key = 'jxg.gazebo.lighting.v1';
const base = {...responseDefaults,azimuth:128, elevation:37, temperature:5500, sun:5.2, sky:1.45, clouds:20,
  haze:13, occlusion:.9, bounce:.8, softness:1.4, ev:0, glare:.24, vignette:.13, resolution:2048,
  reflections:.75, pendants:100, lamp:0, lampX:0, lampY:-1, lampZ:3};
const warehousePreset = '仓库侧窗与吊灯';
const presets = {
  '晴天侧光':base,
  '场馆 · 均匀顶光':{azimuth:104,elevation:48,temperature:5150,sun:1.25,sky:1.1,clouds:38,haze:2,pendants:105,softness:2,occlusion:1.1,reflections:.72,glare:.09,vignette:.07,ev:-.05},
  '场馆 · 窗边斜光':{azimuth:95,elevation:27,temperature:4650,sun:5.7,sky:1.28,clouds:7,haze:6,pendants:38,softness:1.65,reflections:1.15,ev:-.32,glare:.20},
  '场馆 · 局部弱光':{sun:0,sky:.14,temperature:4100,haze:3,pendants:12,reflections:.48,ev:-.5,lamp:12,lampX:1,lampY:1,lampZ:2.45,glare:.10},
  '场馆 · 流云日光':{azimuth:95,elevation:30,temperature:5100,sun:8.5,sky:1.14,clouds:46,haze:6,pendants:45,
    reflections:1,softness:1.65,occlusion:1.05,glare:.25,ev:-.08,weather:95,period:12,
    uneven:22,ledTemp:4350,gloss:32,autoEV:1.7,shutterMs:6,readoutMs:7,noise:18},
  '场馆 · 冷暖混光':{azimuth:105,elevation:28,temperature:6650,sun:4.4,sky:1.55,clouds:36,haze:4,pendants:82,
    softness:1.8,glare:.21,reflections:1.15,weather:35,period:35,uneven:68,ledTemp:3250,
    gloss:62,autoEV:1.25,shutterMs:8,readoutMs:9,noise:25},
  '场馆 · 夜间高感':{sun:0,sky:.08,clouds:72,haze:5,temperature:3600,pendants:9,reflections:.42,glare:.32,
    vignette:.25,ev:-.45,lamp:4,lampX:1.4,lampY:1.4,lampZ:2.7,uneven:82,ledTemp:3800,gloss:43,
    autoEV:2.2,shutterMs:11,readoutMs:14,noise:65},
  '正午强光':{azimuth:235,elevation:79,temperature:6200,sun:8.4,sky:1.9,clouds:5,haze:7,softness:.8,glare:.3},
  '落日逆光':{azimuth:14,elevation:5,temperature:2950,sun:8,sky:.65,clouds:10,haze:21,glare:.8,softness:2,ev:-.3},
  '阴天漫射':{azimuth:270,elevation:50,temperature:7000,sun:2.8,sky:2.15,clouds:96,haze:28,softness:3.5,glare:.06},
  '浓雾低对比':{azimuth:40,elevation:27,temperature:6400,sun:2,sky:1.85,clouds:90,haze:91,softness:3,glare:.35},
  '蓝调弱光':{pendants:0,azimuth:310,elevation:12,temperature:9000,sun:.35,sky:.26,clouds:19,haze:23,bounce:.5,ev:-.3,glare:.18,vignette:.27},
  '室内局部照明':{pendants:0,temperature:3400,sun:0,sky:.28,clouds:100,haze:4,lamp:46,lampX:.8,lampY:-.6,lampZ:2.7,glare:.25,vignette:.23},
  [warehousePreset]:{azimuth:114,elevation:26,temperature:5250,sun:6.2,sky:1.4,bounce:1.3,clouds:14,haze:8,softness:1.1,glare:.32,ev:-.2},
};
const builtin = new Map(Object.entries(presets).map(([name,c]) => [name,{...base,...c}]));
const sunFields = [
  ['azimuth','方位角 °',0,360,1],['elevation','高度角 °',1,89,1],['temperature','色温 K',2000,10000,50],
  ['sun','直射光',0,15,.05],['sky','天空光',0,6,.05],['bounce','地面反射',0,2,.05],
  ['clouds','云量 %',0,100,1],['haze','雾浓度 %',0,100,1],['softness','阴影柔度',.5,4,.1],
  ['occlusion','环境遮蔽',0,1.5,.05],['ev','曝光 EV',-5,5,.1],['glare','眩光',0,1,.01],['vignette','暗角',0,1,.01],
];
const lampFields = [['lamp','强度 cd',0,500,1], ...['X','Y','Z'].map(a => ['lamp'+a,a+' / m',-50,50,.1])];
const pendantFields = [['pendants','顶灯 %',0,200,1],['reflections','材质反射',0,2,.05]];
const environmentFields = [
  ['weather','云影变化 %',0,100,1],['period','过渡秒数',4,180,1],['seed','随机种子',1,65535,1],
  ['ledTemp','顶灯色温 K',2500,8500,50],['uneven','灯组差异 %',0,100,1],['gloss','地垫光泽 %',0,100,1],
];
const responseFields = [
  ['autoEV','测光 ±EV',0,4,.05],['shutterMs','快门 ms',0,40,.5],
  ['readoutMs','读出 ms',0,30,.5],['noise','噪声 %',0,100,1],
];
const frontFields = [
  ['x','前移 m',-3,3,.01],['y','左移 m',-3,3,.01],['z','上移 m',-3,3,.01],
  ['pitch','下俯 °',-90,90,1],['yaw','左偏 °',-180,180,1],['fov','水平视场 °',25,140,1],
];
const front = {x:.26,y:0,z:.04,pitch:4,yaw:0,fov:90};

function sliders(container, fields, change) {
  const controls = [];
  for (const [id,title,min,max,step] of fields) {
    const row = document.createElement('div');
    row.className = 'gz-slider';
    row.textContent = title;
    const [slider, number] = ['range','number'].map(type => {
      const input = Object.assign(document.createElement('input'),{type,min,max,step});
      input.setAttribute('aria-label',title + (type === 'number' ? ' 数值' : ''));
      row.append(input);
      return input;
    });
    slider.id = 'gz-param-' + id;
    slider.oninput = () => {
      number.value = slider.value;
      change(id,slider.valueAsNumber);
    };
    number.onchange = () => {
      if (number.value !== '') slider.value = number.value;
      slider.oninput();
    };
    controls.push(c => slider.value = number.value = c[id]);
    el(container).append(row);
  }
  return c => controls.forEach(fn => fn(c));
}

function validate(values,fields) {
  const result = {};
  for (const [id,title,min,max] of fields) {
    const value = values?.[id];
    if (!Number.isFinite(value) || value < min || value > max) throw Error('请检查参数 ' + title);
    result[id] = value;
  }
  return result;
}
function config(values) {
  const c = validate({...responseDefaults,pendants:100,reflections:.75,...values},
    [...sunFields,...lampFields,...pendantFields,...environmentFields,...responseFields]);
  if (!Number.isInteger(c.seed)) throw Error('随机种子应为整数');
  if (![0,512,1024,2048,4096].includes(values.resolution)) throw Error('阴影精度无效');
  return {...c,resolution:values.resolution};
}

export function download(blob,name) {
  const link = document.createElement('a');
  link.href = URL.createObjectURL(blob);
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href),30000);
}

export function setupPresets(scene) {
  let custom = new Map(), checked = new Set([...builtin.keys()].slice(0,12)), name = builtin.keys().next().value;
  let outside, venue;
  let current = {...base}, mount = {...front}, cycle;
  function options() {
    const values=new Map([...builtin,...custom]);
    // 2026 windows face along X instead of Y. Sliders remain in world axes.
    if (venue==='.hall26') for (const title of ['场馆 · 窗边斜光','场馆 · 流云日光','场馆 · 冷暖混光']) {
      const profile=values.get(title);
      values.set(title,{...profile,azimuth:(450-profile.azimuth)%360});
    }
    return values;
  }
  function note(text='',error=false) {
    el('light-note').hidden = !text;
    el('light-note').textContent = text;
    el('light-note').classList.toggle('is-error',error);
  }
  function snapshot() {
    return {version:1,name,current,mount,custom:[...custom],checked:[...checked],seconds:Number(el('interval').value)};
  }
  function persist() {
    try {
      if (outside) {
        localStorage.setItem(key+venue,JSON.stringify({name,current}));
        if (!options().has(outside.name)) outside = {name:builtin.keys().next().value,current:{...base}};
      }
      localStorage.setItem(key,JSON.stringify({...snapshot(),...outside}));
    }
    catch { note('浏览器未允许保存，请导出 JSON。',true); }
  }
  function restore(data) {
    if (data.version !== 1 || !Array.isArray(data.custom) || data.custom.length > 64 ||
        !Array.isArray(data.checked) || !Number.isInteger(data.seconds) || data.seconds < 1 || data.seconds > 600)
      throw Error('配置格式无效');
    const loaded = new Map();
    for (const [title,settings] of data.custom) {
      if (typeof title !== 'string' || !title.trim() || title.length > 32 || builtin.has(title) || loaded.has(title))
        throw Error('预设名称无效或重复');
      loaded.set(title,config(settings));
    }
    const has = x => builtin.has(x) || loaded.has(x);
    if (!has(data.name) || !data.checked.every(has)) throw Error('配置含未知预设');
    const next = config(data.current), position = validate(data.mount,frontFields);
    custom = loaded;
    name = data.name;
    checked = new Set(data.checked);
    current = next;
    mount = position;
    el('interval').value = data.seconds;
  }
  function stop() {
    clearInterval(cycle);
    cycle = null;
    el('cycle').textContent = '循环预览';
  }
  function change(id,value) {
    stop();
    current[id] = value;
    apply();
  }
  const environment=sliders('environment-fields',environmentFields,change);
  const response=sliders('response-fields',responseFields,change);
  el('new-seed').onclick=()=>change('seed',1+(current.seed+Math.floor(Math.random()*65534))%65535);
  const pendant = sliders('pendant-fields',pendantFields,change);
  const sun = sliders('light-fields',sunFields,change);
  const lamp = sliders('lamp-fields',lampFields,change);
  const camera = sliders('mount-fields',frontFields,(id,value) => {
    mount[id] = value;
    scene.setMount(mount);
    persist();
  });
  function apply() {
    scene.lighting.apply(current);
    el('view').dispatchEvent(new Event('lightchange'));
    const dirty = Object.entries(options().get(name)).some(([k,v]) => v !== current[k]);
    el('light-mode').textContent = (dirty ? '已调整 · ' : '') + (scene.lighting.hdr ? 'HDR / ACES' : 'SDR / ACES');
    el('light-summary').textContent = '太阳 ' + current.azimuth + '° / ' + current.elevation +
      '°　' + current.temperature + ' K　' + current.ev.toFixed(1) + ' EV';
    el('light-summary').style.setProperty('--swatch','#'+scene.lighting.sun.color.getHexString());
    sun(current);
    pendant(current);
    environment(current);
    response(current);
    lamp(current);
    camera(mount);
    scene.setMount(mount);
    el('resolution').value = current.resolution;
    el('remove').disabled = !custom.has(name);
    el('preset').value = name;
    persist();
  }
  function list() {
    const items = [...options().keys()];
    el('preset').replaceChildren(...items.map(x => new Option(x,x)));
    el('checklist').replaceChildren(...items.map(x => {
      const label = document.createElement('label');
      const box = Object.assign(document.createElement('input'),{type:'checkbox',checked:checked.has(x)});
      box.onchange = () => {
        stop();
        if (box.checked) checked.add(x);
        else checked.delete(x);
        persist();
      };
      label.append(box,x);
      return label;
    }));
  }
  function choose(x) {
    name = x;
    current = {...options().get(x)};
    el('preset-name').value = custom.has(name) ? name : '';
    note();
    apply();
  }
  function advance(delta,names=[...options().keys()]) {
    const i = names.indexOf(name);
    choose(names[i<0 ? 0 : (i+names.length+delta)%names.length]);
  }
  el('resolution').onchange = () => change('resolution',Number(el('resolution').value));
  el('preset').onchange = () => {stop(); choose(el('preset').value);};
  el('revert').onclick = () => {stop(); choose(name);};
  el('prev').onclick = () => {stop(); advance(-1);};
  el('next').onclick = () => {stop(); advance(1);};
  el('save').onclick = () => {
    const title = el('preset-name').value.trim();
    if (!title || builtin.has(title)) return note('请填写一个不同于内置预设的名称。',true);
    if (custom.has(title) && !confirm('覆盖自定义预设「'+title+'」？')) return;
    if (!custom.has(title) && custom.size >= 64) return note('最多保存 64 个自定义预设。',true);
    stop();
    custom.set(title,{...current});
    checked.add(title);
    list();
    choose(title);
    note('已保存到本机浏览器。');
  };
  el('remove').onclick = () => {
    if (!custom.has(name) || !confirm('删除预设「'+name+'」？')) return;
    stop();
    custom.delete(name);
    checked.delete(name);
    list();
    choose(builtin.keys().next().value);
  };
  el('interval').onchange = () => {
    stop();
    el('interval').value = Math.max(1,Math.min(600,Math.round(Number(el('interval').value)||5)));
    persist();
  };
  const selected = () => [...options()].filter(([x]) => checked.has(x));
  el('cycle').onclick = () => {
    if (cycle) return stop();
    const items = selected().map(([x])=>x);
    if (items.length < 2) return note('请至少勾选两个预设。',true);
    choose(items[0]);
    el('cycle').textContent = '停止循环';
    cycle = setInterval(() => advance(1,items),1000*Number(el('interval').value));
  };
  el('export').onclick = () => download(new Blob([JSON.stringify(snapshot(),null,2)],{type:'application/json'}),'gazebo-lighting.json');
  el('import').onclick = () => el('json').click();
  el('json').onchange = async event => {
    const file = event.target.files[0];
    if (!file) return;
    event.target.value = '';
    try {
      if (file.size > 128*1024) throw Error('配置文件过大');
      const data = JSON.parse(await file.text());
      if (!confirm('导入将替换本机的光照预设和机头相机设置，继续？')) return;
      stop();
      restore(data);
      list();
      apply();
      el('preset-name').value = custom.has(name) ? name : '';
      note('已导入光照配置。');
    } catch (err) { note('导入失败，'+err.message,true); }
  };
  try {
    const raw = localStorage.getItem(key);
    if (raw) restore(JSON.parse(raw));
  } catch { note('无法读取上次配置，已使用默认光照。',true); }
  list();
  apply();
  el('preset-name').value = custom.has(name) ? name : '';
  function setWarehouse(warehouse) {
    const hall=scene.models.has('cart_A')?'.hall26':'.hall';
    const next=warehouse?'.warehouse':scene.field?hall:null;
    el('pendant-fields').hidden = !next;
    el('environment').hidden = !scene.field;
    el('param-reflections').parentElement.hidden = !scene.field;
    if (next===venue) return;
    if (outside) {
      ({name,current}=outside);
      outside=null;
    }
    venue=next;
    stop();
    if (venue) {
      outside = {name,current};
      name = warehouse ? warehousePreset : '场馆 · 流云日光';
      current = {...options().get(name)};
      try {
        const last = JSON.parse(localStorage.getItem(key+venue));
        if (last && options().has(last.name)) {
          current = config(last.current);
          name = last.name;
        }
      } catch { note('已恢复默认场景光照。'); }
    }
    el('preset-name').value = custom.has(name) ? name : '';
    apply();
  }
  return {stop,selected,snapshot,note,setWarehouse};
}
