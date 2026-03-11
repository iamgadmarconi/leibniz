import * as THREE from "three";

const HUD_STYLES = {
  panel: `
    position: absolute;
    pointer-events: none;
    font-family: 'SF Mono', 'Cascadia Code', 'Fira Code', monospace;
    font-size: 12px;
    color: #e0e0e6;
    background: rgba(15, 17, 23, 0.75);
    border: 1px solid rgba(108, 140, 255, 0.25);
    border-radius: 6px;
    padding: 8px 12px;
    backdrop-filter: blur(4px);
    line-height: 1.6;
  `,
  label: `
    position: absolute;
    pointer-events: none;
    font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
    font-size: 11px;
    color: #c0c4d8;
    text-shadow: 0 0 4px rgba(0,0,0,0.9);
    white-space: nowrap;
    transform: translate(-50%, -100%);
    padding: 2px 6px;
  `,
};

export class HUD {
  constructor(container) {
    this.container = container;
    this.labels = {};
    this.projVec = new THREE.Vector3();

    this.timePanel = this.createPanel("top: 10px; right: 10px;");
    this.bodyPanel = this.createPanel("bottom: 10px; left: 10px;");
    this.telemetryPanel = this.createPanel("bottom: 10px; right: 10px;");

    container.appendChild(this.timePanel);
    container.appendChild(this.bodyPanel);
    container.appendChild(this.telemetryPanel);
  }

  createPanel(positionStyle) {
    const el = document.createElement("div");
    el.style.cssText = HUD_STYLES.panel + positionStyle;
    return el;
  }

  update(data) {
    const {
      epoch = "",
      elapsed = 0,
      focusedBody = "—",
      scPosition = null,
      scVelocity = null,
      bodyDistances = {},
    } = data;

    this.timePanel.innerHTML = [
      `<span style="color:#8b8fa3">EPOCH</span> ${epoch}`,
      `<span style="color:#8b8fa3">T+</span> ${elapsed.toFixed(1)} s`,
    ].join("<br>");

    const sunDist = bodyDistances.sun != null ? bodyDistances.sun.toFixed(1) : "—";
    const scDist = bodyDistances._spacecraft != null ? bodyDistances._spacecraft.toFixed(1) : "—";
    this.bodyPanel.innerHTML = [
      `<span style="color:#6c8cff">${focusedBody.toUpperCase()}</span>`,
      `<span style="color:#8b8fa3">Sun dist</span> ${sunDist} km`,
      `<span style="color:#8b8fa3">SC dist</span> ${scDist} km`,
    ].join("<br>");

    if (scPosition && scVelocity) {
      const posMag = Math.sqrt(scPosition[0] ** 2 + scPosition[1] ** 2 + scPosition[2] ** 2);
      const velMag = Math.sqrt(scVelocity[0] ** 2 + scVelocity[1] ** 2 + scVelocity[2] ** 2);
      this.telemetryPanel.innerHTML = [
        `<span style="color:#8b8fa3">|r|</span> ${posMag.toFixed(2)} km`,
        `<span style="color:#8b8fa3">|v|</span> ${velMag.toFixed(4)} km/s`,
      ].join("<br>");
    } else {
      this.telemetryPanel.innerHTML = "";
    }
  }

  createLabel(key, text = key) {
    const el = document.createElement("div");
    el.style.cssText = HUD_STYLES.label;
    el.textContent = text;
    this.container.appendChild(el);
    this.labels[key] = el;
    return el;
  }

  updateLabels(bodyPositions, camera, renderer, options = {}) {
    const { getDisplayName } = options;
    const { clientWidth: width, clientHeight: height } = renderer.domElement;

    for (const [name, pos] of Object.entries(bodyPositions)) {
      let el = this.labels[name];
      if (!el) el = this.createLabel(name, getDisplayName ? getDisplayName(name) : name);

      this.projVec.set(pos.x, pos.y, pos.z).project(camera);

      const behindCamera = this.projVec.z > 1;
      const sx = (this.projVec.x * 0.5 + 0.5) * width;
      const sy = (-this.projVec.y * 0.5 + 0.5) * height;

      if (behindCamera || sx < -50 || sx > width + 50 || sy < -50 || sy > height + 50) {
        el.style.display = "none";
      } else {
        el.style.display = "";
        el.style.left = `${sx}px`;
        el.style.top = `${sy - 10}px`;
      }
      if (getDisplayName) el.textContent = getDisplayName(name);
    }
  }

  removeLabels(names) {
    for (const name of names || []) {
      const el = this.labels[name];
      if (!el) continue;
      el.remove();
      delete this.labels[name];
    }
  }

  removeAllLabels() {
    for (const el of Object.values(this.labels)) {
      el.remove();
    }
    this.labels = {};
  }
}
