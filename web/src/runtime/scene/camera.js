import { Vector3 } from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";

export class CameraController {
  constructor(camera, domElement, scene, { onFocusChange } = {}) {
    this.camera = camera;
    this.scene = scene;
    this.controls = new OrbitControls(camera, domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 0.0001;
    this.controls.maxDistance = 80000;

    this._onFocusChange = onFocusChange || null;
    this.currentFocus = null;
    this._transitioning = false;
    this._transitionStart = 0;
    this._transitionDuration = 1.0;
    this._startTarget = new Vector3();
    this._endTarget = new Vector3();
    this._startPosition = new Vector3();
    this._endPosition = new Vector3();
  }

  focusBody(bodyName, position, radius) {
    const changed = this.currentFocus !== bodyName;
    this.currentFocus = bodyName;
    this._transitioning = true;
    if (changed && this._onFocusChange) this._onFocusChange(bodyName);
    this._transitionStart = performance.now() / 1000;

    this._startTarget.copy(this.controls.target);
    this._startPosition.copy(this.camera.position);

    this._endTarget.set(position.x, position.y, position.z);

    const viewDist = Math.max(radius * 3, 0.002);
    const dir = new Vector3()
      .copy(this.camera.position)
      .sub(this.controls.target);
    if (dir.length() < 0.001) dir.set(1, 0.5, 1);
    dir.normalize().multiplyScalar(viewDist);
    this._endPosition.copy(this._endTarget).add(dir);
  }

  clearFocus() {
    const changed = this.currentFocus !== null;
    this.currentFocus = null;
    this._transitioning = false;
    if (changed && this._onFocusChange) this._onFocusChange(null);
  }

  trackBody(position) {
    if (this._transitioning) return;
    const dx = position.x - this.controls.target.x;
    const dy = position.y - this.controls.target.y;
    const dz = position.z - this.controls.target.z;
    if (dx === 0 && dy === 0 && dz === 0) return;
    this.controls.target.set(position.x, position.y, position.z);
    this.camera.position.x += dx;
    this.camera.position.y += dy;
    this.camera.position.z += dz;
  }

  update() {
    if (this._transitioning) {
      const now = performance.now() / 1000;
      const elapsed = now - this._transitionStart;
      let t = Math.min(elapsed / this._transitionDuration, 1);
      t = t * t * (3 - 2 * t);

      this.controls.target.lerpVectors(this._startTarget, this._endTarget, t);
      this.camera.position.lerpVectors(this._startPosition, this._endPosition, t);

      if (t >= 1) {
        this._transitioning = false;
      }
    }
    this.controls.update();

    const dist = this.camera.position.distanceTo(this.controls.target);
    this.camera.near = Math.max(dist * 0.001, 0.000001);
    this.camera.far = Math.max(dist * 10000, 100000);
    this.camera.updateProjectionMatrix();
  }
}
