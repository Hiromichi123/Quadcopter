// All times are Gazebo simulation seconds. No frame counters or wall-clock RNG.
export const responseDefaults = {
  weather:0, period:24, seed:2027, uneven:0, ledTemp:5100, gloss:0,
  autoEV:0, shutterMs:0, readoutMs:0, noise:0,
};

export function sample(seed, index) {
  let s = (seed + Math.imul(index + 1, 0x9e3779b9)) >>> 0;
  s = Math.imul(s ^ (s >>> 16), 0x21f0aaad);
  s = Math.imul(s ^ (s >>> 15), 0x735a2d97);
  return ((s ^ (s >>> 15)) >>> 0) / 4294967296;
}

export function atmosphere(c, seconds) {
  const base=c.clouds/100, strength=c.weather/100;
  if (!strength) return {cover:base, sky:c.sky, drift:0, temperature:c.temperature};
  const phase=seconds/c.period, step=Math.floor(phase);
  // A continuous series of clear and overcast intervals. A new seed changes
  // both the passage times and the optical density of successive clouds.
  const knot=i=>(.73+.27*sample(c.seed,i+97)) * ((i+c.seed)%2 ? 1 : -1);
  const t=phase-step, w=t*t*(3-2*t);
  const delta=knot(step)*(1-w)+knot(step+1)*w;
  const cover=base+strength*delta*(delta>0 ? 1-base : base);
  return {cover, drift:strength*(phase+sample(c.seed,3)*10),
    sky:c.sky*(1-.36*(cover-base)), temperature:Math.min(10000,Math.max(2000,c.temperature+900*(cover-base)))};
}

// The meter operates on log luminance, before clipping, filmic mapping and sRGB.
// In bright transitions shorten exposure faster than opening up in the dark.
export function adaptEV(previous, target, dt, limit) {
  const goal=Math.max(-limit,Math.min(limit,target));
  if (previous==null || dt<0 || dt>1) return goal;
  const tau=goal<previous ? .18 : .58;
  return previous+(goal-previous)*-Math.expm1(-dt/tau);
}
