import * as THREE from "three";
import { OBJLoader } from "three/examples/jsm/loaders/OBJLoader.js";

const SATELLITE_PATH = "assets/satellite.obj";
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
    this.burnMarkers = null;
  }

  loadModel() {
    if (modelTemplate) return;
    new OBJLoader().load(
      SATELLITE_PATH,
      (obj) => {
        const box = new THREE.Box3().setFromObject(obj);
        const center = box.getCenter(new THREE.Vector3());
        const size = box.getSize(new THREE.Vector3());
        const maxDim = Math.max(size.x, size.y, size.z) || 1;

        obj.position.sub(center);
        const wrapper = new THREE.Group();
        wrapper.add(obj);
        wrapper.scale.setScalar(SC_BASE_RADIUS / maxDim);

        modelTemplate = wrapper;
        this.attachModel();
      },
      undefined,
      () => {
        if (import.meta.env?.DEV) {
          console.debug("Satellite model not loaded (using placeholder). Add assets/satellite.obj for a custom mesh.");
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

  setManeuvers(maneuvers, sceneScale, toScene) {
    this.disposeBurnMarkers();
    if (!maneuvers || maneuvers.length === 0 || !this.times || !this.positions) return;

    this.burnMarkers = new THREE.Group();
    const coneGeom = new THREE.ConeGeometry(SC_BASE_RADIUS * 0.8, SC_BASE_RADIUS * 2.5, 8);
    coneGeom.rotateX(Math.PI / 2);

    for (const m of maneuvers) {
      const fidx = this.getTimeFraction(m.epoch);
      const iidx = Math.floor(fidx);
      const frac = fidx - iidx;
      const n = this.positions.length;
      const ai = Math.min(iidx, n - 1);
      const bi = Math.min(iidx + 1, n - 1);
      const a = this.positions[ai];
      const b = this.positions[bi];
      const px = a[0] + (b[0] - a[0]) * frac;
      const py = a[1] + (b[1] - a[1]) * frac;
      const pz = a[2] + (b[2] - a[2]) * frac;

      const marker = new THREE.Group();
      marker.position.set(px, py, pz);
      marker.userData.burnEpoch = m.epoch;
      marker.visible = false;

      const cone = new THREE.Mesh(
        coneGeom,
        new THREE.MeshBasicMaterial({ color: 0xff8800 }),
      );

      // Orient cone along trajectory tangent (velocity direction) at burn epoch.
      // This is frame-independent — always points prograde regardless of how
      // the delta-v was specified (inertial, LVLH, VNB).
      const tangent = new THREE.Vector3(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
      if (tangent.lengthSq() > 1e-20) {
        tangent.normalize();
        cone.quaternion.setFromUnitVectors(forward, tangent);
      }
      marker.add(cone);

      const ringGeom = new THREE.RingGeometry(SC_BASE_RADIUS * 1.2, SC_BASE_RADIUS * 1.5, 16);
      const ring = new THREE.Mesh(ringGeom, new THREE.MeshBasicMaterial({
        color: 0xff8800,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.4,
      }));
      ring.lookAt(tangent.lengthSq() > 1e-20 ? tangent : new THREE.Vector3(0, 0, 1));
      marker.add(ring);

      this.burnMarkers.add(marker);
    }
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

    // Show burn markers only at and after their maneuver epoch
    if (this.burnMarkers) {
      for (const bm of this.burnMarkers.children) {
        bm.visible = t >= bm.userData.burnEpoch;
      }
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
    if (this.burnMarkers) {
      for (const bm of this.burnMarkers.children) {
        const d = camera.position.distanceTo(bm.position);
        if (d < 1e-10) continue;
        const px = canvasHeight / (2 * d * halfH);
        bm.scale.setScalar((SC_TARGET_PX / px) / SC_BASE_RADIUS);
      }
    }
  }

  addToScene(scene) {
    if (this.line) scene.add(this.line);
    if (this.marker) scene.add(this.marker);
    if (this.burnMarkers) scene.add(this.burnMarkers);
  }

  removeFromScene(scene) {
    if (this.line) scene.remove(this.line);
    if (this.marker) scene.remove(this.marker);
    if (this.burnMarkers) scene.remove(this.burnMarkers);
  }

  disposeBurnMarkers() {
    if (this.burnMarkers) {
      this.burnMarkers.traverse((child) => {
        if (child.geometry) child.geometry.dispose();
        if (child.material) child.material.dispose();
      });
      this.burnMarkers = null;
    }
  }

  dispose() {
    this.disposeBurnMarkers();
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

