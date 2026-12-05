// Grow CPU buffers on demand. There is no application point-count ceiling.
export function growPointArrays(buffers, oldCapacity, required) {
  const capacity = Math.max(required, Math.ceil(oldCapacity*1.5));
  const arrays = {};
  for (const [name, previous] of Object.entries(buffers)) {
    const stride = previous.length/oldCapacity;
    const next = new previous.constructor(capacity*stride);
    if (name === 'rgb') next.fill(NaN);
    next.set(previous);
    arrays[name] = next;
  }
  return {capacity, arrays};
}
