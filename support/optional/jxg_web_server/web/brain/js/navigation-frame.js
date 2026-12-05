export function validOrigin(o) {
    return o && ['startup_navigation', 'slam_world'].includes(o.frame) &&
        ['x', 'y', 'z', 'yaw'].every(k => typeof o[k] === 'number' && Number.isFinite(o[k]));
}
export function worldToNavigation(p, o) {
    if (!validOrigin(o)) throw Error('缺少有效导航原点');
    const c=Math.cos(o.yaw), s=Math.sin(o.yaw), dx=p.x-o.x, dy=p.y-o.y;
    return {x:c*dx+s*dy, y:-s*dx+c*dy, z:p.z-o.z};
}
export function navigationToWorld(p, o) {
    if (!validOrigin(o)) throw Error('缺少有效导航原点');
    const c=Math.cos(o.yaw), s=Math.sin(o.yaw);
    return {x:o.x+c*p.x-s*p.y, y:o.y+s*p.x+c*p.y, z:o.z+p.z};
}
