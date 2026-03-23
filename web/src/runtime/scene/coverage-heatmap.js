/**
 * coverage-heatmap.js
 *
 * Renders a coverage heatmap overlay on a celestial body's surface using a
 * CanvasTexture mapped onto a transparent sphere slightly above the body.
 *
 * The heatmap visualises per-cell metrics from the coverage grid (passes,
 * revisit time, dwell time, max gap).
 */

import {
  CanvasTexture,
  FrontSide,
  Mesh,
  MeshBasicMaterial,
  SphereGeometry,
} from "three";

// ── Colormaps ──────────────────────────────────────────────────────────────

/**
 * Viridis-inspired 5-stop colormap.
 * Each stop: [r, g, b] in 0-255.
 */
const VIRIDIS_STOPS = [
  [68, 1, 84],     // 0.0 — dark purple
  [59, 82, 139],   // 0.25
  [33, 145, 140],  // 0.5 — teal
  [94, 201, 98],   // 0.75
  [253, 231, 37],  // 1.0 — yellow
];

/**
 * Diverging "gap" colormap (low = good/green, high = bad/red).
 */
const GAP_STOPS = [
  [26, 152, 80],   // 0.0 — green
  [166, 217, 106], // 0.25
  [255, 255, 191], // 0.5 — yellow
  [253, 174, 97],  // 0.75
  [215, 48, 39],   // 1.0 — red
];

function lerpColor(stops, t) {
  t = Math.max(0, Math.min(1, t));
  const n = stops.length - 1;
  const idx = t * n;
  const lo = Math.floor(idx);
  const hi = Math.min(lo + 1, n);
  const f = idx - lo;
  return [
    Math.round(stops[lo][0] + (stops[hi][0] - stops[lo][0]) * f),
    Math.round(stops[lo][1] + (stops[hi][1] - stops[lo][1]) * f),
    Math.round(stops[lo][2] + (stops[hi][2] - stops[lo][2]) * f),
  ];
}

/** Metric display configuration. */
const METRIC_CONFIG = {
  num_passes:    { label: "Passes",         colormap: VIRIDIS_STOPS, invert: false },
  total_dwell_s: { label: "Dwell time (s)", colormap: VIRIDIS_STOPS, invert: false },
  mean_revisit_s:{ label: "Mean revisit",   colormap: GAP_STOPS,     invert: false },
  max_gap_s:     { label: "Max gap (s)",    colormap: GAP_STOPS,     invert: false },
};

// ── Canvas texture builder ─────────────────────────────────────────────────

/**
 * Build a heatmap canvas from coverage grid data and a selected metric.
 *
 * The grid is row-major: lat outer (south-to-north), lon inner (west-to-east).
 * Three.js UV v=0 is at bottom of texture, which maps to south pole — so the
 * grid's row order already matches texture y from bottom to top.
 *
 * @param {object} gridResult - CoverageGridResult from the API
 * @param {string} metric - One of 'num_passes', 'total_dwell_s', 'mean_revisit_s', 'max_gap_s'
 * @returns {{ canvas: HTMLCanvasElement, min: number, max: number }}
 */
function buildHeatmapCanvas(gridResult, metric) {
  const { n_lat, n_lon } = gridResult;
  const values = gridResult[metric];
  const passes = gridResult.num_passes;
  const conf = METRIC_CONFIG[metric] || METRIC_CONFIG.num_passes;

  // Compute min/max over covered cells only
  let min = Infinity;
  let max = -Infinity;
  for (let i = 0; i < values.length; i++) {
    if (passes[i] === 0) continue;
    const v = values[i];
    if (v < min) min = v;
    if (v > max) max = v;
  }
  if (!Number.isFinite(min)) { min = 0; max = 1; }
  if (max <= min) max = min + 1;

  const canvas = document.createElement("canvas");
  canvas.width = n_lon;
  canvas.height = n_lat;
  const ctx = canvas.getContext("2d");
  const imgData = ctx.createImageData(n_lon, n_lat);
  const data = imgData.data;

  for (let row = 0; row < n_lat; row++) {
    for (let col = 0; col < n_lon; col++) {
      // Grid is row-major south-to-north, texture y=0 is top of canvas.
      // Flip so south is at bottom (texture v=0).
      const gridIdx = row * n_lon + col;
      const canvasRow = n_lat - 1 - row;
      const pixIdx = (canvasRow * n_lon + col) * 4;

      if (passes[gridIdx] === 0) {
        // Uncovered — fully transparent
        data[pixIdx] = 0;
        data[pixIdx + 1] = 0;
        data[pixIdx + 2] = 0;
        data[pixIdx + 3] = 0;
      } else {
        let t = (values[gridIdx] - min) / (max - min);
        if (conf.invert) t = 1 - t;
        const [r, g, b] = lerpColor(conf.colormap, t);
        data[pixIdx] = r;
        data[pixIdx + 1] = g;
        data[pixIdx + 2] = b;
        data[pixIdx + 3] = 180; // semi-transparent
      }
    }
  }

  ctx.putImageData(imgData, 0, 0);
  return { canvas, min, max };
}

// ── Legend builder ──────────────────────────────────────────────────────────

/**
 * Build a color legend canvas element for the heatmap.
 *
 * @param {string} metric
 * @param {number} min
 * @param {number} max
 * @returns {HTMLCanvasElement}
 */
export function buildLegendCanvas(metric, min, max) {
  const conf = METRIC_CONFIG[metric] || METRIC_CONFIG.num_passes;
  const dpr =
    typeof window !== "undefined" ? Math.min(window.devicePixelRatio || 1, 2) : 1;
  // High backing-store resolution so the legend stays sharp when CSS scales to full panel width
  const scale = 4 * dpr;
  const width = Math.round(200 * scale);
  const height = Math.round(24 * scale);
  const barH = Math.round(14 * scale);
  const textY = Math.round(15 * scale);
  const pad = Math.max(2, Math.round(2 * scale));

  const canvas = document.createElement("canvas");
  canvas.width = width;
  canvas.height = height;
  const ctx = canvas.getContext("2d");
  if (!ctx) return canvas;

  // Gradient bar (1px columns at native resolution)
  for (let x = 0; x < width; x++) {
    let t = width > 1 ? x / (width - 1) : 0;
    if (conf.invert) t = 1 - t;
    const [r, g, b] = lerpColor(conf.colormap, t);
    ctx.fillStyle = `rgb(${r},${g},${b})`;
    ctx.fillRect(x, 0, 1, barH);
  }

  const fontPx = Math.round(10 * scale);
  ctx.fillStyle = "#e0e0e6";
  ctx.font = `${fontPx}px ui-monospace, monospace`;
  ctx.textBaseline = "top";
  ctx.textAlign = "left";
  ctx.fillText(formatValue(min, metric), pad, textY);
  ctx.textAlign = "center";
  ctx.fillText(conf.label, width / 2, textY);
  ctx.textAlign = "right";
  ctx.fillText(formatValue(max, metric), width - pad, textY);

  return canvas;
}

function formatValue(v, metric) {
  if (metric === "num_passes") return String(Math.round(v));
  if (v < 60) return `${v.toFixed(0)}s`;
  if (v < 3600) return `${(v / 60).toFixed(1)}m`;
  return `${(v / 3600).toFixed(1)}h`;
}

// ── Public API ─────────────────────────────────────────────────────────────

/**
 * Create a heatmap overlay attached to a body mesh.
 *
 * @param {THREE.Mesh} bodyMesh
 * @param {number} bodyRadiusKm
 * @param {number} sceneScale
 * @returns {{ setData, setMetric, setVisible, getLegend, dispose }}
 */
export function createHeatmapOverlay(bodyMesh, bodyRadiusKm, sceneScale) {
  // Sphere slightly above surface (above footprint overlay at 1.001)
  const R = bodyRadiusKm * sceneScale * 1.002;
  const geometry = new SphereGeometry(R, 128, 64);
  const material = new MeshBasicMaterial({
    transparent: true,
    opacity: 1.0, // pixel alpha in texture handles blending
    depthWrite: false,
    side: FrontSide,
  });

  const mesh = new Mesh(geometry, material);
  mesh.name = "coverage-heatmap";
  mesh.renderOrder = 0;

  let gridData = null;
  let currentMetric = "num_passes";
  let legendCanvas = null;
  let visible = false;

  function updateTexture() {
    if (!gridData) return;
    const { canvas, min, max } = buildHeatmapCanvas(gridData, currentMetric);
    if (material.map) material.map.dispose();
    const texture = new CanvasTexture(canvas);
    material.map = texture;
    material.needsUpdate = true;
    legendCanvas = buildLegendCanvas(currentMetric, min, max);
  }

  function setData(result, metric) {
    gridData = result;
    if (metric) currentMetric = metric;
    updateTexture();
    if (!mesh.parent) bodyMesh.add(mesh);
    mesh.visible = visible;
  }

  function setMetric(metric) {
    if (metric === currentMetric && legendCanvas) return;
    currentMetric = metric;
    updateTexture();
  }

  function setVisible(v) {
    visible = v;
    mesh.visible = v;
  }

  function getLegend() {
    return legendCanvas;
  }

  function dispose() {
    bodyMesh.remove(mesh);
    geometry.dispose();
    if (material.map) material.map.dispose();
    material.dispose();
  }

  // Start hidden
  mesh.visible = false;
  bodyMesh.add(mesh);

  return { setData, setMetric, setVisible, getLegend, dispose };
}
