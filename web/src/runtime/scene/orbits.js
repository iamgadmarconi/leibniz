import { BufferAttribute, BufferGeometry, DynamicDrawUsage, Line, LineBasicMaterial } from "three";
import { orbitColors } from "./colors.js";

export function clearOrbitLines(scene, existingLines) {
  if (!existingLines) return;
  for (const key of Object.keys(existingLines)) {
    scene.remove(existingLines[key]);
    existingLines[key].geometry.dispose();
    existingLines[key].material.dispose();
  }
}

export function createOrbitLine(scene, bodyId, positions, sceneScale, toScene) {
  if (!positions || positions.length === 0) return null;
  const scaled = positions.map((p) => toScene(p[0], p[1], p[2], sceneScale));
  const n = scaled.length;
  const vertices = new Float32Array((n + 1) * 3);
  for (let i = 0; i < n; i++) {
    vertices[i * 3] = scaled[i][0];
    vertices[i * 3 + 1] = scaled[i][1];
    vertices[i * 3 + 2] = scaled[i][2];
  }
  const geometry = new BufferGeometry();
  const attr = new BufferAttribute(vertices, 3);
  attr.setUsage(DynamicDrawUsage);
  geometry.setAttribute("position", attr);
  geometry.setDrawRange(0, 0);
  const color = orbitColors[bodyId] || 0x666688;
  const material = new LineBasicMaterial({ color, opacity: 0.6, transparent: true });
  const line = new Line(geometry, material);
  line.userData.vertexCount = n;
  line.userData.srcPositions = scaled;
  line.userData.lastOverwriteIdx = -1;
  scene.add(line);
  return line;
}

export function createOrbitLines(scene, bodyEphemeris, sceneScale, existingLines, toScene) {
  clearOrbitLines(scene, existingLines);

  const newLines = {};
  for (const [bodyId, positions] of Object.entries(bodyEphemeris)) {
    const line = createOrbitLine(scene, bodyId, positions, sceneScale, toScene);
    if (line) newLines[bodyId] = line;
  }

  return newLines;
}

export function updateOrbitTrails(orbitLines, fractionalIndex) {
  for (const line of Object.values(orbitLines)) {
    const src = line.userData.srcPositions;
    const n = line.userData.vertexCount;
    if (!src || n === 0) continue;

    const attr = line.geometry.getAttribute("position");
    const prevIdx = line.userData.lastOverwriteIdx;

    if (prevIdx >= 0 && prevIdx < n) {
      const p = src[prevIdx];
      attr.setXYZ(prevIdx, p[0], p[1], p[2]);
    }

    const iidx = Math.min(Math.floor(fractionalIndex), n - 1);
    const frac = fractionalIndex - Math.floor(fractionalIndex);
    const clampedNext = Math.min(iidx + 1, n - 1);
    const a = src[iidx];
    const b = src[clampedNext];

    const cx = a[0] + (b[0] - a[0]) * frac;
    const cy = a[1] + (b[1] - a[1]) * frac;
    const cz = a[2] + (b[2] - a[2]) * frac;

    const writeIdx = Math.min(iidx + 1, n);
    attr.setXYZ(writeIdx, cx, cy, cz);
    line.userData.lastOverwriteIdx = writeIdx;
    attr.needsUpdate = true;

    line.geometry.setDrawRange(0, Math.min(iidx + 2, n + 1));
  }
}
