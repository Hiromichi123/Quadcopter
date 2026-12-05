/** Hide points without camera RGB; preserve geometry and genuine gray/black colors. */
export function applyRgbFilter(geometry, rgb, count, mode, BufferAttribute) {
  if (!geometry) return 0;
  if (mode !== 'rgb') {
    geometry.setIndex(null);
    geometry.setDrawRange(0, count);
    return count;
  }
  let index = geometry.getIndex();
  if (!index || index.array.length < count) {
    let capacity = 128;
    while (capacity < count) capacity *= 2;
    index = new BufferAttribute(new Uint32Array(capacity), 1);
    geometry.setIndex(index);
  }
  let visible = 0;
  for (let i = 0; i < count; i++) {
    if (Number.isFinite(rgb[i])) index.array[visible++] = i;
  }
  index.needsUpdate = true;
  geometry.setDrawRange(0, visible);
  return visible;
}
