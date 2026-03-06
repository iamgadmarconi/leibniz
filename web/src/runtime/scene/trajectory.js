import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";

// Optional: place satellite.glb in public/textures/ for a custom spacecraft mesh; otherwise the octahedron placeholder is used.
const SATELLITE_PATH = "/textures/satellite.glb";
const MODEL_SIZE = 0.6;
const SC_BASE_RADIUS = 0.001;
const SC_TARGET_PX = 12;

let modelTemplate = null;
const dir = new THREE.Vector3();
const forward = new THREE.Vector3(0, 0, 1);

export class TrajectoryRenderer {
  constructor() {
    this.line = null;
    this.marker = null;
    this.times = null;
    this.positions = null;
    this.posAttr = null;
    this.lastOverwriteIdx = -1;
    this.model = null;
    this.fallback = null;
    this.loadModel();
  }

  loadModel() {
    if (modelTemplate) return;
    new GLTFLoader().load(
      SATELLITE_PATH,
      (gltf) => {
        const raw = gltf.scene;
        const box = new THREE.Box3().setFromObject(raw);
        const center = box.getCenter(new THREE.Vector3());
        const size = box.getSize(new THREE.Vector3());
        const maxDim = Math.max(size.x, size.y, size.z) || 1;

        raw.position.sub(center);
        const wrapper = new THREE.Group();
        wrapper.add(raw);
        wrapper.scale.setScalar(MODEL_SIZE / maxDim);

        modelTemplate = wrapper;
        this.attachModel();
      },
      undefined,
      () => {
        // Model optional: fallback octahedron is already added in setData()
        if (import.meta.env?.DEV) {
          console.debug("Satellite model not loaded (using placeholder). Add public/textures/satellite.glb for a custom mesh.");
        }
      },
    );
  }

  attachModel() {
    if (!this.marker || !modelTemplate || this.model) return;
    this.model = modelTemplate.clone();
    this.marker.add(this.model);
    if (this.fallback) this.fallback.visible = false;
  }

  setData(times, states, sceneScale, toScene) {
    this.dispose();

    this.times = times;
    this.positions = states.map((s) => toScene(s[0], s[1], s[2], sceneScale));

    const n = this.positions.length;
    const vertices = new Float32Array((n + 1) * 3);
    for (let i = 0; i < n; i++) {
      vertices[i * 3] = this.positions[i][0];
      vertices[i * 3 + 1] = this.positions[i][1];
      vertices[i * 3 + 2] = this.positions[i][2];
    }

    const geometry = new THREE.BufferGeometry();
    const attr = new THREE.BufferAttribute(vertices, 3);
    attr.setUsage(THREE.DynamicDrawUsage);
    geometry.setAttribute("position", attr);
    geometry.setDrawRange(0, 0);
    this.posAttr = attr;
    this.lastOverwriteIdx = -1;

    this.line = new THREE.Line(
      geometry,
      new THREE.LineBasicMaterial({ color: 0x44ffff, linewidth: 2 }),
    );

    this.marker = new THREE.Group();
    this.marker.userData = { bodyId: "spacecraft", radiusKm: 100 };

    const hitGeom = new THREE.SphereGeometry(SC_BASE_RADIUS * 2.5, 8, 8);
    const hitMat = new THREE.MeshBasicMaterial({
      transparent: true,
      opacity: 0,
      depthWrite: false,
    });
    this.marker.add(new THREE.Mesh(hitGeom, hitMat));

    this.fallback = new THREE.Mesh(
      new THREE.OctahedronGeometry(SC_BASE_RADIUS, 1),
      new THREE.MeshBasicMaterial({ color: 0x44ffff }),
    );
    this.marker.add(this.fallback);

    const ringGeom = new THREE.RingGeometry(SC_BASE_RADIUS * 1.4, SC_BASE_RADIUS * 1.75, 32);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0x44ffff,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.45,
    });
    this.ring = new THREE.Mesh(ringGeom, ringMat);
    this.ring.lookAt(0, 0, 1);
    this.marker.add(this.ring);

    this.model = null;
    this.attachModel();
  }

  setTime(t) {
    if (!this.times || !this.positions || !this.posAttr) return;

    const n = this.times.length;
    if (n === 0) return;

    const fidx = this.getTimeFraction(t);
    const iidx = Math.floor(fidx);
    const frac = fidx - iidx;

    if (this.lastOverwriteIdx >= 0 && this.lastOverwriteIdx < n) {
      const orig = this.positions[this.lastOverwriteIdx];
      this.posAttr.setXYZ(this.lastOverwriteIdx, orig[0], orig[1], orig[2]);
    }

    const clampedNext = Math.min(iidx + 1, n - 1);
    const a = this.positions[Math.min(iidx, n - 1)];
    const b = this.positions[clampedNext];
    const cx = a[0] + (b[0] - a[0]) * frac;
    const cy = a[1] + (b[1] - a[1]) * frac;
    const cz = a[2] + (b[2] - a[2]) * frac;

    const writeIdx = Math.min(iidx + 1, n);
    this.posAttr.setXYZ(writeIdx, cx, cy, cz);
    this.lastOverwriteIdx = writeIdx;
    this.posAttr.needsUpdate = true;

    this.line.geometry.setDrawRange(0, Math.min(iidx + 2, n + 1));

    this.marker.position.set(cx, cy, cz);

    dir.set(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    if (dir.lengthSq() > 1e-20) {
      dir.normalize();
      this.marker.quaternion.setFromUnitVectors(forward, dir);
    }
  }

  getTimeFraction(t) {
    const times = this.times;
    if (t <= times[0]) return 0;
    if (t >= times[times.length - 1]) return times.length - 1;
    let lo = 0;
    let hi = times.length - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (times[mid] <= t) lo = mid;
      else hi = mid;
    }
    return lo + (t - times[lo]) / (times[hi] - times[lo]);
  }

  scaleToCamera(camera, canvasHeight) {
    if (!this.marker) return;
    const dist = camera.position.distanceTo(this.marker.position);
    if (dist < 1e-10) return;
    const halfH = Math.tan(THREE.MathUtils.degToRad(camera.fov / 2));
    const pixelsPerUnit = canvasHeight / (2 * dist * halfH);
    const desiredWorld = SC_TARGET_PX / pixelsPerUnit;
    this.marker.scale.setScalar(desiredWorld / SC_BASE_RADIUS);
  }

  addToScene(scene) {
    if (this.line) scene.add(this.line);
    if (this.marker) scene.add(this.marker);
  }

  removeFromScene(scene) {
    if (this.line) scene.remove(this.line);
    if (this.marker) scene.remove(this.marker);
  }

  dispose() {
    if (this.line) {
      this.line.geometry.dispose();
      this.line.material.dispose();
      this.line = null;
    }
    if (this.marker) {
      this.marker.traverse((child) => {
        if (child.geometry) child.geometry.dispose();
        if (child.material) child.material.dispose();
      });
      this.fallback = null;
      this.ring = null;
      this.marker = null;
      this.model = null;
    }
    this.times = null;
    this.positions = null;
    this.posAttr = null;
    this.lastOverwriteIdx = -1;
  }

  rebuildVertices(states, sceneScale, toScene) {
    if (!this.line) return;
    this.positions = states.map((s) => toScene(s[0], s[1], s[2], sceneScale));
    const n = this.positions.length;
    for (let i = 0; i < n; i++) {
      this.posAttr.setXYZ(i, this.positions[i][0], this.positions[i][1], this.positions[i][2]);
    }
    this.lastOverwriteIdx = -1;
    this.posAttr.needsUpdate = true;
    this.line.geometry.setDrawRange(0, 0);
  }
}
