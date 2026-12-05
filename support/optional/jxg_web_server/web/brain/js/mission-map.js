/** Task map: point clouds are reference geometry; picking uses only the world z=0 plane. */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
export { parsePcd } from './pcd-parse.js?v=2026103102';

// Fixed cycle, with numbered labels as the primary identity (colors repeat, numbers never do).
export const WAYPOINT_COLORS = ['#3987e5', '#d95926', '#199e70', '#c98500',
    '#d55181', '#008300', '#9085e9', '#e66767'];
const RGB_LINEAR = Float32Array.from({ length: 256 }, (_, i) => {
    const c = i / 255;
    return c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4;
});
const packed = new Float32Array(1), packedBits = new Uint32Array(packed.buffer);

export function pickGround(ray, target) {
    // An exactly parallel ray lying in the plane is ambiguous too: do not pick its origin.
    if (Math.abs(ray.direction.z) < 1e-8) return null;
    const hit = ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), target);
    return hit && [hit.x, hit.y, hit.z].every(Number.isFinite) ? hit : null;
}

export function createMissionMap({ canvas, onPick, onHint }) {
    const hint = text => { if (onHint) onHint(text); };
    const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x060b12);
    const camera = new THREE.PerspectiveCamera(55, 1, 0.05, 5000);
    camera.position.set(4, -4, 4);
    camera.up.set(0, 0, 1);
    const controls = new OrbitControls(camera, canvas);
    controls.enableDamping = true;
    controls.dampingFactor = 0.12;
    controls.mouseButtons = { LEFT: THREE.MOUSE.ROTATE, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.PAN };
    const pointsMat = new THREE.PointsMaterial({
        size: 0.05, sizeAttenuation: true, vertexColors: true, toneMapped: false,
    });
    const cloudGroup = new THREE.Group(), markerGroup = new THREE.Group();
    scene.add(cloudGroup, markerGroup);
    let bbox = null, count = 0, framed = false, waypoints = [];
    let grid = null;
    const axes = new THREE.AxesHelper(1);
    scene.add(axes);

    function render() { resizeLabels(); renderer.render(scene, camera); }
    controls.addEventListener('change', render);
    controls.addEventListener('start', () => { if (count) framed = true; });

    function resizeLabels() {
        const distance = camera.position.distanceTo(controls.target);
        const height = Math.max(1, canvas.clientHeight || canvas.parentElement?.clientHeight || 1);
        const unit = 2 * distance * Math.tan(camera.fov * Math.PI / 360) / height;
        for (const child of markerGroup.children) {
            if (child.isSprite) child.scale.set(unit * 80, unit * 52, 1);
        }
    }

    function resize() {
        if (!canvas.parentElement) return;
        const w = Math.max(1, canvas.parentElement.clientWidth), h = Math.max(1, canvas.parentElement.clientHeight);
        renderer.setSize(w, h, false);
        camera.aspect = w / h;
        camera.updateProjectionMatrix();
        resizeLabels(); render();
    }

    function disposeGroup(group) {
        const geometries = new Set(), materials = new Set(), textures = new Set();
        group.traverse(object => {
            if (object.geometry) geometries.add(object.geometry);
            for (const material of Array.isArray(object.material) ? object.material : [object.material]) {
                if (!material || material === pointsMat) continue;
                materials.add(material);
                if (material.map) textures.add(material.map);
            }
        });
        group.clear();
        for (const geometry of geometries) geometry.dispose();
        for (const texture of textures) texture.dispose();
        for (const material of materials) material.dispose();
    }

    function updateGrid() {
        if (grid) { scene.remove(grid); grid.geometry.dispose(); grid.material.dispose(); }
        const size = bbox?.getSize(new THREE.Vector3()) || new THREE.Vector3(20, 20, 0);
        const center = bbox?.getCenter(new THREE.Vector3()) || new THREE.Vector3();
        const width = Math.max(20, Math.ceil(Math.max(size.x, size.y) * 1.5 / 10) * 10);
        // Keep subdivision count bounded even for widely separated map outliers.
        grid = new THREE.GridHelper(width, Math.min(200, Math.round(width)), 0x2a4458, 0x18262f);
        grid.rotation.x = Math.PI / 2;
        grid.position.set(center.x, center.y, 0.002);
        grid.material.transparent = true; grid.material.opacity = 0.35; grid.material.depthWrite = false;
        scene.add(grid);
    }

    /** Clear only reference cloud, never the task's markers. */
    function clearCloud() {
        disposeGroup(cloudGroup);
        bbox = null; count = 0; framed = false;
        updateGrid(); render();
    }
    function clear() {
        clearCloud(); waypoints = []; disposeGroup(markerGroup); render();
    }
    function beginCloud() { clearCloud(); }

    function frameCloud() {
        if (!bbox) return;
        const box = bbox.clone();
        // The editing plane and current path must remain in view, even for an elevated cloud.
        for (const w of waypoints) box.expandByPoint(new THREE.Vector3(w.x, w.y, 0));
        box.expandByPoint(new THREE.Vector3(box.min.x, box.min.y, 0));
        const size = box.getSize(new THREE.Vector3()), center = box.getCenter(new THREE.Vector3());
        const diag = Math.max(2, size.length());
        pointsMat.size = Math.min(0.2, Math.max(0.01, diag / 320));
        controls.target.copy(center);
        camera.position.set(center.x - diag * 0.45, center.y - diag * 0.55, center.z + diag * 0.6);
        camera.near = Math.max(0.001, diag / 2000); camera.far = Math.max(5000, diag * 20);
        camera.updateProjectionMatrix(); controls.update(); resizeLabels(); render();
    }

    function addCloudBatch(cloud) {
        if (!cloud?.count) return;
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute('position', new THREE.BufferAttribute(cloud.positions, 3));
        const colors = new Float32Array(cloud.count * 3);
        for (let i = 0; i < cloud.count; i++) {
            const offset = i * 3;
            if (cloud.colors) colors.set(cloud.colors.subarray(offset, offset + 3), offset);
            else if (cloud.rgb && Number.isFinite(cloud.rgb[i])) {
                packed[0] = cloud.rgb[i]; const bits = packedBits[0];
                colors[offset] = RGB_LINEAR[(bits >> 16) & 255];
                colors[offset + 1] = RGB_LINEAR[(bits >> 8) & 255];
                colors[offset + 2] = RGB_LINEAR[bits & 255];
            } else {
                // Stable range across batches, avoiding chunk-dependent color bands.
                const t = Math.min(1, Math.max(0, (cloud.positions[offset + 2] + 2) / 5));
                colors[offset] = 0.25 + 0.75 * t;
                colors[offset + 1] = 0.45 + 0.35 * (1 - Math.abs(t - 0.5) * 2);
                colors[offset + 2] = 0.95 - 0.85 * t;
            }
        }
        geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
        geometry.computeBoundingBox(); geometry.computeBoundingSphere();
        if (bbox) bbox.union(geometry.boundingBox); else bbox = geometry.boundingBox.clone();
        cloudGroup.add(new THREE.Points(geometry, pointsMat)); count += cloud.count;
        if (!framed) { frameCloud(); framed = true; }
        render();
    }
    function finishCloud() {
        updateGrid(); frameCloud(); setWaypoints(waypoints);
    }
    function setCloud(cloud) { beginCloud(); addCloudBatch(cloud); finishCloud(); }

    function labelTexture(index, step, color) {
        const surface = document.createElement('canvas');
        surface.width = 240; surface.height = 156;
        const ctx = surface.getContext('2d');
        ctx.fillStyle = '#060b12'; ctx.strokeStyle = color; ctx.lineWidth = 10;
        ctx.beginPath(); ctx.roundRect(7, 7, 226, 142, 26); ctx.fill(); ctx.stroke();
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle'; ctx.fillStyle = '#ffffff';
        ctx.font = 'bold 64px sans-serif'; ctx.fillText(String(index), 120, 62);
        ctx.font = '24px sans-serif'; ctx.fillText(`步骤 ${step}`, 120, 120);
        const texture = new THREE.CanvasTexture(surface);
        texture.colorSpace = THREE.SRGBColorSpace;
        return texture;
    }

    function setWaypoints(list) {
        waypoints = Array.isArray(list) ? list.filter(w => Number.isFinite(w.x) && Number.isFinite(w.y)) : [];
        disposeGroup(markerGroup);
        const diag = bbox ? bbox.getSize(new THREE.Vector3()).length() : 10;
        const radius = Math.min(0.2, Math.max(0.04, diag / 200));
        const positions = [], colors = [];
        waypoints.forEach((w, i) => {
            const hex = WAYPOINT_COLORS[i % WAYPOINT_COLORS.length], color = new THREE.Color(hex);
            const marker = new THREE.Mesh(new THREE.SphereGeometry(radius, 12, 10),
                new THREE.MeshBasicMaterial({ color: hex, depthTest: false, depthWrite: false, toneMapped: false }));
            marker.position.set(w.x, w.y, 0); marker.renderOrder = 10;
            markerGroup.add(marker);
            const sprite = new THREE.Sprite(new THREE.SpriteMaterial({
                map: labelTexture(i + 1, w.stepIndex ?? i + 1, hex), depthTest: false, depthWrite: false, toneMapped: false,
            }));
            sprite.position.set(w.x, w.y, radius * 2); sprite.center.set(0.5, 0);
            sprite.renderOrder = 11; markerGroup.add(sprite);
            positions.push(w.x, w.y, 0); colors.push(color.r, color.g, color.b);
        });
        if (waypoints.length > 1) {
            const geometry = new THREE.BufferGeometry();
            geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
            geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
            const path = new THREE.Line(geometry, new THREE.LineBasicMaterial({
                vertexColors: true, depthTest: false, depthWrite: false, toneMapped: false,
            }));
            path.renderOrder = 9; markerGroup.add(path);
        }
        resizeLabels(); render();
    }

    let down = null;
    canvas.addEventListener('pointerdown', event => {
        if (!event.isPrimary || event.button !== 0) { down = null; return; }
        down = { id: event.pointerId, x: event.clientX, y: event.clientY, time: Date.now() };
    });
    const cancelPick = () => { down = null; };
    canvas.addEventListener('pointercancel', cancelPick);
    canvas.addEventListener('pointerleave', cancelPick);
    canvas.addEventListener('pointerup', event => {
        const start = down; down = null;
        if (!start || !event.isPrimary || event.button !== 0 || start.id !== event.pointerId ||
            Math.hypot(event.clientX - start.x, event.clientY - start.y) > 6 || Date.now() - start.time > 600) return;
        const rect = canvas.getBoundingClientRect();
        if (!rect.width || !rect.height) return;
        const ndc = new THREE.Vector2((event.clientX - rect.left) / rect.width * 2 - 1,
            -(event.clientY - rect.top) / rect.height * 2 + 1);
        const ray = new THREE.Raycaster(); ray.setFromCamera(ndc, camera);
        const point = pickGround(ray.ray, new THREE.Vector3());
        if (!point) { hint('视线未与 z=0 平面相交，请调整俯视角度'); return; }
        hint(`平面航点 (${point.x.toFixed(2)}, ${point.y.toFixed(2)}, 0) · 点云仅供参考`);
        if (onPick) onPick(point.x, point.y, 0);
    });

    updateGrid();
    if (typeof ResizeObserver !== 'undefined' && canvas.parentElement) new ResizeObserver(resize).observe(canvas.parentElement);
    return { beginCloud, addCloudBatch, finishCloud, clearCloud, setCloud, setWaypoints, resize, clear, render };
}
