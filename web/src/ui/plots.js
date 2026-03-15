const DEFAULT_PLOT_LAYOUT = {
  paper_bgcolor: "#1a1d27",
  plot_bgcolor: "#1a1d27",
  font: { color: "#e0e0e6", size: 11 },
  margin: { l: 50, r: 20, t: 10, b: 40 },
  dragmode: "zoom",
  xaxis: { gridcolor: "#2a2d3a", zerolinecolor: "#2a2d3a" },
  yaxis: { gridcolor: "#2a2d3a", zerolinecolor: "#2a2d3a" },
};

const DEFAULT_PLOT_CONFIG = { responsive: true, displayModeBar: false, scrollZoom: true };
const DEFAULT_BASE_STATE_NAMES = ["x", "y", "z", "vx", "vy", "vz"];
const GROUND_TRACK_TEXTURES = {
  sun: "assets/sun/sun.jpg",
  mercury: "assets/mercury/mercury.jpg",
  venus: "assets/venus/venus_surface.jpg",
  earth: "assets/earth/earth_daymap.jpg",
  moon: "assets/earth/satellites/moon.jpg",
  mars: "assets/mars/mars.jpg",
  jupiter: "assets/jupiter/jupiter.jpg",
  saturn: "assets/saturn/saturn.jpg",
  uranus: "assets/uranus/uranus.jpg",
  neptune: "assets/neptune/neptune.jpg",
  pluto: "assets/pluto/pluto.jpg",
};
const GROUND_TRACK_NIGHT_TEXTURES = {
  earth: "assets/earth/earth_nightmap.jpg",
};
const BACKDROP_BLEND_WIDTH = 512;
const BACKDROP_BLEND_HEIGHT = 256;
const TWILIGHT_HALF_BAND_DEG = 8;

const textureImagePromiseCache = new Map();
const blendedBackdropPromiseCache = new Map();
const blendedBackdropSourceCache = new Map();
const blendCanvas = typeof document !== "undefined" ? document.createElement("canvas") : null;
const blendCtx = blendCanvas ? blendCanvas.getContext("2d", { willReadFrequently: true }) : null;
if (blendCanvas) {
  blendCanvas.width = BACKDROP_BLEND_WIDTH;
  blendCanvas.height = BACKDROP_BLEND_HEIGHT;
}

function normalizeFrameType(frameType) {
  if (!frameType) return "body_inertial";
  return frameType;
}

function getGroundTrackFrameMode(frameType) {
  const normalized = normalizeFrameType(frameType);
  if (normalized === "body_fixed_rotating") return "body_fixed";
  if (normalized === "body_orbital_rotating") return "orbital_rotating";
  if (normalized === "cr3bp_rotating") return "orbital_rotating";
  return "inertial";
}

function getRequiredElement(root, id) {
  const el = root.getElementById(id);
  if (!el) throw new Error(`Missing required element #${id}`);
  return el;
}

function findGraphDiv(el) {
  if (!el) return null;
  let node = el;
  while (node) {
    if (node.classList?.contains("js-plotly-plot") && node._fullLayout) return node;
    node = node.parentElement;
  }
  return null;
}

function attachMiddleMousePan(root, plotly) {
  const plotArea = root.querySelector(".secondary-panel .plot-area");
  if (!plotArea) return;

  let panState = null;

  function onMouseDown(e) {
    if (e.button !== 1) return;
    const gd = findGraphDiv(e.target);
    if (!gd || !plotArea.contains(gd)) return;
    e.preventDefault();
    e.stopPropagation();
    const layout = gd._fullLayout;
    if (!layout?.xaxis?.range || !layout?.yaxis?.range) return;
    panState = {
      gd,
      startX: e.clientX,
      startY: e.clientY,
      xRange: [layout.xaxis.range[0], layout.xaxis.range[1]],
      yRange: [layout.yaxis.range[0], layout.yaxis.range[1]],
    };
    document.addEventListener("mousemove", onMouseMove, { passive: false, capture: true });
    document.addEventListener("mouseup", onMouseUp, { capture: true });
  }

  function onMouseMove(e) {
    if (!panState) return;
    e.preventDefault();
    e.stopPropagation();
    const { gd, startX, startY, xRange, yRange } = panState;
    const layout = gd._fullLayout;
    const size = layout?._size;
    if (!size) return;

    const plotW = size.w - (size.l || 0) - (size.r || 0);
    const plotH = size.h - (size.t || 0) - (size.b || 0);
    if (plotW <= 0 || plotH <= 0) return;

    const dx = e.clientX - startX;
    const dy = e.clientY - startY;

    const xSpan = xRange[1] - xRange[0];
    const ySpan = yRange[1] - yRange[0];
    const xDelta = (-dx / plotW) * xSpan;
    const yDelta = (dy / plotH) * ySpan;

    panState.startX = e.clientX;
    panState.startY = e.clientY;
    panState.xRange = [xRange[0] + xDelta, xRange[1] + xDelta];
    panState.yRange = [yRange[0] + yDelta, yRange[1] + yDelta];

    plotly.relayout(gd, {
      "xaxis.range": panState.xRange,
      "yaxis.range": panState.yRange,
    });
  }

  function onMouseUp(e) {
    if (panState) {
      e.preventDefault();
      e.stopPropagation();
    }
    panState = null;
    document.removeEventListener("mousemove", onMouseMove, { capture: true });
    document.removeEventListener("mouseup", onMouseUp, { capture: true });
  }

  plotArea.addEventListener("mousedown", onMouseDown, { passive: false, capture: true });
}

function getOptionalElement(root, id) {
  return root.getElementById(id);
}

function getStateLabels(dim, baseStateNames) {
  return Array.from({ length: dim }, (_, idx) => baseStateNames[idx] || `y[${idx}]`);
}

function getDefaultPhaseYIndex(dim) {
  if (dim <= 1) return 0;
  return dim > 3 ? 3 : 1;
}

function parseAxisIndex(value, fallback, dim) {
  const idx = parseInt(value, 10);
  if (Number.isNaN(idx)) return fallback;
  return Math.max(0, Math.min(dim - 1, idx));
}

function findNearestTimeIndex(times, t) {
  if (!times || times.length === 0) return 0;
  const lastIdx = times.length - 1;
  if (t <= times[0]) return 0;
  if (t >= times[lastIdx]) return lastIdx;

  let lo = 0;
  let hi = lastIdx;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid;
  }
  return Math.abs(times[lo] - t) <= Math.abs(times[hi] - t) ? lo : hi;
}

function clampAngleDeg(angle) {
  if (!Number.isFinite(angle)) return 0;
  let wrapped = angle;
  while (wrapped > 180) wrapped -= 360;
  while (wrapped < -180) wrapped += 360;
  return wrapped;
}

function vecComponent(sample, component) {
  const x = sample[0] ?? 0;
  const y = sample[1] ?? 0;
  const z = sample[2] ?? 0;
  if (component === "ax") return x;
  if (component === "ay") return y;
  if (component === "az") return z;
  return Math.hypot(x, y, z);
}

function componentAxisLabel(component) {
  if (component === "ax") return "ax";
  if (component === "ay") return "ay";
  if (component === "az") return "az";
  return "|a|";
}

const BODY_RADIUS_KM = {
  sun: 696340,
  mercury: 2439.7,
  venus: 6051.8,
  earth: 6371,
  moon: 1737.4,
  mars: 3389.5,
  jupiter: 69911,
  saturn: 58232,
  uranus: 25362,
  neptune: 24622,
  pluto: 1188.3,
};

function formatTimeSeconds(t) {
  if (!Number.isFinite(t) || t < 0) return null;
  if (t < 60) return t.toFixed(2) + " s";
  if (t < 3600) return (t / 60).toFixed(2) + " min";
  if (t < 86400) return (t / 3600).toFixed(2) + " h";
  const d = Math.floor(t / 86400);
  const h = Math.floor((t % 86400) / 3600);
  const m = Math.floor((t % 3600) / 60);
  if (d > 0) return `${d}d ${h}h ${m}m`;
  return `${h}h ${m}m`;
}

function isPointInSunlight(lonDeg, latDeg, subsolarLonDeg, subsolarLatDeg) {
  const toRad = (deg) => (deg * Math.PI) / 180;
  const slat = Math.sin(toRad(latDeg));
  const clat = Math.cos(toRad(latDeg));
  const sslat = Math.sin(toRad(subsolarLatDeg));
  const cslat = Math.cos(toRad(subsolarLatDeg));
  const dlon = toRad(subsolarLonDeg - lonDeg);
  const cosSep = slat * sslat + clat * cslat * Math.cos(dlon);
  return cosSep > 0;
}

function buildGroundTrack(states, bodyRadiusKm) {
  const markerLon = [];
  const markerLat = [];
  const markerAlt = [];
  const lineLon = [];
  const lineLat = [];
  const lineIndexMap = [];
  const R = typeof bodyRadiusKm === "number" && bodyRadiusKm > 0 ? bodyRadiusKm : null;

  if (!Array.isArray(states) || states.length === 0) {
    return { markerLon, markerLat, markerAlt, lineLon, lineLat, lineIndexMap };
  }

  let prevLon = null;
  for (const row of states) {
    if (!Array.isArray(row) || row.length < 3) continue;
    const x = row[0];
    const y = row[1];
    const z = row[2];
    const rho = Math.hypot(x, y);
    const lon = clampAngleDeg((Math.atan2(y, x) * 180) / Math.PI);
    const lat = (Math.atan2(z, rho) * 180) / Math.PI;
    const r = Math.hypot(x, y, z);
    if (R != null && r > 0 && r !== R) {
      markerAlt.push(r - R);
    } else if (R != null) {
      markerAlt.push(0);
    }

    markerLon.push(lon);
    markerLat.push(lat);

    if (prevLon != null && Math.abs(lon - prevLon) > 180) {
      lineLon.push(null);
      lineLat.push(null);
    }
    lineLon.push(lon);
    lineLat.push(lat);
    lineIndexMap.push(lineLon.length - 1);
    prevLon = lon;
  }

  return { markerLon, markerLat, markerAlt, lineLon, lineLat, lineIndexMap };
}

function resolveBackdropSource(source) {
  if (!source) return "";
  const raw = Array.isArray(source) ? source[0] : source;
  if (!raw) return "";
  if (typeof window === "undefined") return raw;
  try {
    return new URL(raw, window.location.href).href;
  } catch {
    return raw;
  }
}

function getBackdropSourceCandidates(source) {
  const arr = Array.isArray(source) ? source : [source];
  return arr.filter(Boolean).map((s) => {
    if (typeof window === "undefined") return s;
    try {
      return new URL(s, window.location.href).href;
    } catch {
      return s;
    }
  });
}

function clamp01(v) {
  return Math.max(0, Math.min(1, v));
}

function smoothstep(edge0, edge1, x) {
  if (edge1 <= edge0) return x < edge0 ? 0 : 1;
  const t = clamp01((x - edge0) / (edge1 - edge0));
  return t * t * (3 - 2 * t);
}

function angularDistanceDeg(lonA, latA, lonB, latB) {
  const r = Math.PI / 180;
  const p1 = latA * r;
  const p2 = latB * r;
  const dLon = (lonA - lonB) * r;
  const c = Math.sin(p1) * Math.sin(p2) + Math.cos(p1) * Math.cos(p2) * Math.cos(dLon);
  return (Math.acos(Math.max(-1, Math.min(1, c))) * 180) / Math.PI;
}

function loadTextureImage(source) {
  if (!source) return Promise.resolve(null);
  if (textureImagePromiseCache.has(source)) return textureImagePromiseCache.get(source);

  const promise = new Promise((resolve) => {
    const img = new Image();
    img.decoding = "async";
    img.onload = () => resolve(img);
    img.onerror = () => resolve(null);
    img.src = source;
  });

  textureImagePromiseCache.set(source, promise);
  return promise;
}

function getAssetLabel(source) {
  if (!source) return "texture";
  const normalized = String(source).replace(/\\/g, "/");
  const parts = normalized.split("/");
  return parts[parts.length - 1] || normalized;
}

export async function preloadPlotAssets({ onProgress } = {}) {
  const sources = [
    ...Object.values(GROUND_TRACK_TEXTURES),
    ...Object.values(GROUND_TRACK_NIGHT_TEXTURES),
  ]
    .flatMap((source) => getBackdropSourceCandidates(source))
    .filter(Boolean);
  const uniqueSources = [...new Set(sources)];
  const total = uniqueSources.length;
  let completed = 0;

  if (total === 0) {
    onProgress?.({ completed: 0, total: 0, label: "textures" });
    return [];
  }

  return Promise.all(uniqueSources.map(async (source) => {
    const image = await loadTextureImage(source);
    completed += 1;
    onProgress?.({ completed, total, label: getAssetLabel(source) });
    return image;
  }));
}

async function loadTextureImageWithFallback(sources) {
  const candidates = Array.isArray(sources) ? sources : [sources];
  const resolved = candidates.flatMap((s) => getBackdropSourceCandidates(s));
  for (const src of resolved) {
    const img = await loadTextureImage(src);
    if (img) return img;
  }
  return null;
}

async function buildBlendedBackdropSource(referenceBody, idx, subsolarLon, subsolarLat) {
  if (!blendCanvas || !blendCtx) return "";
  const dayCandidates = getBackdropSourceCandidates(GROUND_TRACK_TEXTURES[referenceBody]);
  const nightCandidates = getBackdropSourceCandidates(GROUND_TRACK_NIGHT_TEXTURES[referenceBody]);
  if (!dayCandidates.length || !nightCandidates.length) return dayCandidates[0] || "";

  const dayImg = await loadTextureImageWithFallback(dayCandidates);
  const nightImg = await loadTextureImageWithFallback(nightCandidates);
  if (!dayImg || !nightImg) return dayCandidates[0] || "";

  const w = blendCanvas.width;
  const h = blendCanvas.height;
  blendCtx.clearRect(0, 0, w, h);
  blendCtx.drawImage(dayImg, 0, 0, w, h);
  const dayData = blendCtx.getImageData(0, 0, w, h);

  blendCtx.clearRect(0, 0, w, h);
  blendCtx.drawImage(nightImg, 0, 0, w, h);
  const nightData = blendCtx.getImageData(0, 0, w, h);

  const out = blendCtx.createImageData(w, h);
  for (let y = 0; y < h; y += 1) {
    const lat = 90 - (y / (h - 1)) * 180;
    for (let x = 0; x < w; x += 1) {
      const lon = (x / (w - 1)) * 360 - 180;
      const gamma = angularDistanceDeg(lon, lat, subsolarLon, subsolarLat);
      const nightMix = smoothstep(90 - TWILIGHT_HALF_BAND_DEG, 90 + TWILIGHT_HALF_BAND_DEG, gamma);
      const i = (y * w + x) * 4;
      out.data[i] = Math.round(dayData.data[i] * (1 - nightMix) + nightData.data[i] * nightMix);
      out.data[i + 1] = Math.round(dayData.data[i + 1] * (1 - nightMix) + nightData.data[i + 1] * nightMix);
      out.data[i + 2] = Math.round(dayData.data[i + 2] * (1 - nightMix) + nightData.data[i + 2] * nightMix);
      out.data[i + 3] = 255;
    }
  }
  blendCtx.putImageData(out, 0, 0);
  const dataUrl = blendCanvas.toDataURL("image/jpeg", 0.9);
  blendedBackdropSourceCache.set(`${referenceBody}:${idx}`, dataUrl);
  return dataUrl;
}

function getGroundTrackBackdropImage(referenceBody, overrideSource = null) {
  const key = typeof referenceBody === "string" ? referenceBody.toLowerCase() : "";
  const source = overrideSource || resolveBackdropSource(GROUND_TRACK_TEXTURES[key]);
  if (!source) return [];

  return [
    {
      source,
      xref: "x",
      yref: "y",
      x: -180,
      y: 90,
      sizex: 360,
      sizey: 180,
      xanchor: "left",
      yanchor: "top",
      sizing: "stretch",
      layer: "below",
      opacity: 0.85,
    },
  ];
}

export function createPlotController(config) {
  const {
    root = typeof document !== "undefined" ? document : null,
    plotly = typeof globalThis !== "undefined" ? globalThis.Plotly : null,
    plotLayout = DEFAULT_PLOT_LAYOUT,
    plotConfig = DEFAULT_PLOT_CONFIG,
    baseStateNames = DEFAULT_BASE_STATE_NAMES,
  } = config || {};

  if (!root) {
    throw new Error("createPlotController requires a root document");
  }
  if (!plotly) {
    throw new Error("createPlotController requires Plotly");
  }

  const timeseriesEl = getRequiredElement(root, "timeseries");
  const phaseEl = getRequiredElement(root, "phase");
  const groundTrackEl = getRequiredElement(root, "groundtrack");
  const groundTrackPlotEl = getOptionalElement(root, "groundtrackPlot") || groundTrackEl;
  const groundTrackMetaEl = getOptionalElement(root, "groundtrackMeta");
  const workflowPanelEl = getOptionalElement(root, "workflowpanel");
  const workflowPanelPlotEl = getOptionalElement(root, "workflowpanelPlot") || workflowPanelEl;
  const workflowPanelMetaEl = getOptionalElement(root, "workflowpanelMeta");
  const workflowAxisControlsEl = getOptionalElement(root, "workflowAxisControls");
  const workflowTransferPlotViewEl = getOptionalElement(root, "workflowTransferPlotView");
  const perturbationsPlotEl = getOptionalElement(root, "perturbationsPlot");
  const pertTermSelectEl = getOptionalElement(root, "pertTermSelect");
  const pertComponentSelectEl = getOptionalElement(root, "pertComponentSelect");
  const perturbationAxisControlsEl = getOptionalElement(root, "perturbationAxisControls");
  const hasPerturbationsPanel = Boolean(
    perturbationsPlotEl && pertTermSelectEl && pertComponentSelectEl && perturbationAxisControlsEl,
  );
  const diagPanelEl = getRequiredElement(root, "diagPanel");
  const phaseXSelectEl = getRequiredElement(root, "phaseXSelect");
  const phaseYSelectEl = getRequiredElement(root, "phaseYSelect");
  const phaseAxisControlsEl = getRequiredElement(root, "phaseAxisControls");
  let latestResult = null;
  let latestFrameType = "body_inertial";
  let latestReferenceBody = "earth";
  let latestTrack = {
    times: [],
    markerLon: [],
    markerLat: [],
    markerAlt: [],
    lineLon: [],
    lineLat: [],
    lineIndexMap: [],
    terminatorLon: [],
    terminatorLat: [],
    subsolarLon: [],
    subsolarLat: [],
  };
  let latestCurrentTime = null;
  let lastBackdropUpdateMs = 0;
  let latestWorkflowPlot = null;
  let workflowPointClickHandler = null;
  let workflowPointClickListener = null;
  let activeSecondaryTab = "timeseries";

  if (!hasPerturbationsPanel) {
    root.querySelectorAll('.secondary-panel .tabs button[data-tab="perturbations"]').forEach((btn) => {
      btn.style.display = "none";
    });
  }

  attachMiddleMousePan(root, plotly);

  function syncWorkflowAxisControls(payload = latestWorkflowPlot) {
    if (!workflowAxisControlsEl || !workflowTransferPlotViewEl) return;
    const controls = payload?.workflowControls;
    const shouldShow = activeSecondaryTab === "workflowpanel" && controls?.type === "transfer-plot-view";
    workflowAxisControlsEl.style.display = shouldShow ? "flex" : "none";
    if (shouldShow && Array.isArray(controls?.options)) {
      workflowTransferPlotViewEl.innerHTML = "";
      for (const option of controls.options) {
        const opt = root.createElement("option");
        opt.value = String(option?.value || "");
        opt.textContent = String(option?.label || option?.value || "");
        opt.selected = String(option?.value || "") === String(controls?.value || "");
        workflowTransferPlotViewEl.appendChild(opt);
      }
      workflowTransferPlotViewEl.value = String(controls?.value || workflowTransferPlotViewEl.value || "");
    }
  }

  function getSubsolarAtIndex(idx) {
    const n = Math.min(latestTrack.subsolarLon.length, latestTrack.subsolarLat.length);
    if (n === 0) return null;
    const clamped = Math.max(0, Math.min(idx, n - 1));
    const lon = latestTrack.subsolarLon[clamped];
    const lat = latestTrack.subsolarLat[clamped];
    if (!Number.isFinite(lon) || !Number.isFinite(lat)) return null;
    return { lon, lat };
  }

  function updateGroundTrackBackdrop(referenceBody, idx, force = false) {
    const bodyKey = typeof referenceBody === "string" ? referenceBody.toLowerCase() : "";
    if (!GROUND_TRACK_NIGHT_TEXTURES[bodyKey]) return;
    const subsolar = getSubsolarAtIndex(idx);
    if (!subsolar) return;

    const now = typeof performance !== "undefined" ? performance.now() : Date.now();
    if (!force && now - lastBackdropUpdateMs < 140) return;
    lastBackdropUpdateMs = now;

    const cacheKey = `${bodyKey}:${idx}`;
    const cachedSource = blendedBackdropSourceCache.get(cacheKey);
    if (cachedSource) {
      plotly.relayout(groundTrackPlotEl.id, {
        images: getGroundTrackBackdropImage(bodyKey, cachedSource),
      });
      return;
    }

    if (blendedBackdropPromiseCache.has(cacheKey)) return;
    const promise = buildBlendedBackdropSource(bodyKey, idx, subsolar.lon, subsolar.lat)
      .then((source) => {
        blendedBackdropPromiseCache.delete(cacheKey);
        if (!source) return;
        const currentTimes = latestTrack.times || [];
        if (currentTimes.length === 0) return;
        const activeTime = latestCurrentTime == null ? currentTimes[0] : latestCurrentTime;
        const currentIdx = findNearestTimeIndex(currentTimes, activeTime);
        if (currentIdx !== idx) return;
        plotly.relayout(groundTrackPlotEl.id, {
          images: getGroundTrackBackdropImage(bodyKey, source),
        });
      })
      .catch(() => {
        blendedBackdropPromiseCache.delete(cacheKey);
      });
    blendedBackdropPromiseCache.set(cacheKey, promise);
  }

  function getTerminatorAtIndex(terminator, idx) {
    const lonSeries = Array.isArray(terminator?.lon) ? terminator.lon : [];
    const latSeries = Array.isArray(terminator?.lat) ? terminator.lat : [];
    if (lonSeries.length === 0 || latSeries.length === 0) {
      return { lon: [], lat: [] };
    }
    const clamped = Math.max(0, Math.min(idx, Math.min(lonSeries.length, latSeries.length) - 1));
    const lon = Array.isArray(lonSeries[clamped]) ? lonSeries[clamped] : [];
    const lat = Array.isArray(latSeries[clamped]) ? latSeries[clamped] : [];
    return { lon, lat };
  }

  function populatePhaseAxisSelectors(dim) {
    const labels = getStateLabels(dim, baseStateNames);
    const prevX = parseAxisIndex(phaseXSelectEl.value, 0, Math.max(1, dim));
    const prevY = parseAxisIndex(phaseYSelectEl.value, getDefaultPhaseYIndex(dim), Math.max(1, dim));

    phaseXSelectEl.innerHTML = "";
    phaseYSelectEl.innerHTML = "";

    for (const [idx, label] of labels.entries()) {
      const xOpt = root.createElement("option");
      xOpt.value = String(idx);
      xOpt.textContent = label;
      phaseXSelectEl.appendChild(xOpt);

      const yOpt = root.createElement("option");
      yOpt.value = String(idx);
      yOpt.textContent = label;
      phaseYSelectEl.appendChild(yOpt);
    }

    if (dim === 0) {
      phaseXSelectEl.disabled = true;
      phaseYSelectEl.disabled = true;
      return;
    }

    phaseXSelectEl.disabled = false;
    phaseYSelectEl.disabled = dim < 2;
    phaseXSelectEl.value = String(Math.min(prevX, dim - 1));
    phaseYSelectEl.value = String(Math.min(prevY, dim - 1));
  }

  function renderPhasePlot(result) {
    const states = result && result.states;
    if (!states || states.length === 0 || !states[0] || states[0].length === 0) return;

    const dim = states[0].length;
    const labels = getStateLabels(dim, baseStateNames);
    const cols = (idx) => states.map((row) => row[idx]);
    const xIdx = parseAxisIndex(phaseXSelectEl.value, 0, dim);
    const yIdx = parseAxisIndex(phaseYSelectEl.value, getDefaultPhaseYIndex(dim), dim);

    plotly.react(
      phaseEl.id,
      [
        {
          x: cols(xIdx),
          y: cols(yIdx),
          mode: "lines",
          line: { color: "#4cdf8b", width: 1.5 },
          hovertemplate: `${labels[xIdx]}: %{x}<br>${labels[yIdx]}: %{y}<extra></extra>`,
        },
      ],
      {
        ...plotLayout,
        xaxis: { ...plotLayout.xaxis, title: labels[xIdx] },
        yaxis: { ...plotLayout.yaxis, title: labels[yIdx] },
      },
      plotConfig,
    );
  }

  function parseAccelerationDiagnostics(result) {
    const diag = result?.acceleration_diagnostics;
    if (!diag) return null;
    if (!Array.isArray(diag.sample_times) || !Array.isArray(diag.term_ids)) return null;
    if (!diag.values_by_term || typeof diag.values_by_term !== "object") return null;
    return diag;
  }

  function populatePerturbationTermSelect(diag) {
    if (!hasPerturbationsPanel) return;
    const nextTermIds = Array.isArray(diag?.term_ids) ? diag.term_ids : [];
    const previous = new Set(
      Array.from(pertTermSelectEl.selectedOptions || []).map((opt) => opt.value),
    );

    pertTermSelectEl.innerHTML = "";
    for (const termId of nextTermIds) {
      const option = root.createElement("option");
      option.value = termId;
      option.textContent = termId;
      option.selected = previous.has(termId);
      pertTermSelectEl.appendChild(option);
    }

    if (pertTermSelectEl.selectedOptions.length === 0 && pertTermSelectEl.options.length > 0) {
      pertTermSelectEl.options[0].selected = true;
    }
  }

  function selectedPerturbationTerms(diag) {
    if (!hasPerturbationsPanel) return [];
    const selected = Array.from(pertTermSelectEl.selectedOptions || []).map((opt) => opt.value);
    if (selected.length > 0) return selected;
    const termIds = Array.isArray(diag?.term_ids) ? diag.term_ids : [];
    return termIds.slice(0, 1);
  }

  function renderPerturbationPlot(result) {
    if (!hasPerturbationsPanel) return;
    const diag = parseAccelerationDiagnostics(result);
    if (!diag) {
      pertTermSelectEl.innerHTML = "";
      plotly.react(
        perturbationsPlotEl.id,
        [],
        {
          ...plotLayout,
          xaxis: { ...plotLayout.xaxis, title: "Time (s)" },
          yaxis: { ...plotLayout.yaxis, title: "Acceleration" },
          annotations: [
            {
              xref: "paper",
              yref: "paper",
              x: 0.5,
              y: 0.5,
              showarrow: false,
              font: { color: "#8b8fa3", size: 12 },
              text: "Enable acceleration diagnostics to view per-term traces.",
            },
          ],
        },
        plotConfig,
      );
      return;
    }

    populatePerturbationTermSelect(diag);
    const terms = selectedPerturbationTerms(diag);
    const component = pertComponentSelectEl.value || "norm";
    const sampleTimes = diag.sample_times;
    const traces = [];

    for (const termId of terms) {
      const samples = Array.isArray(diag.values_by_term?.[termId]) ? diag.values_by_term[termId] : [];
      traces.push({
        x: sampleTimes,
        y: samples.map((sample) => vecComponent(sample, component)),
        name: termId,
        mode: "lines",
      });
    }

    plotly.react(
      perturbationsPlotEl.id,
      traces,
      {
        ...plotLayout,
        margin: { ...plotLayout.margin, l: 70 },
        xaxis: { ...plotLayout.xaxis, title: "Time (s)" },
        yaxis: {
          ...plotLayout.yaxis,
          title: {
            text: `${componentAxisLabel(component)} (${diag.units || "model units"})`,
            standoff: 16,
          },
          automargin: true,
        },
        legend: { font: { color: "#8b8fa3" } },
        showlegend: true,
      },
      plotConfig,
    );
  }

  function renderResults(result, context = {}) {
    latestResult = result;
    latestFrameType = context.frameType || latestFrameType;
    latestReferenceBody = context.referenceBody || latestReferenceBody;

    diagPanelEl.innerHTML = `
    <span>Accepted: <b>${result.diagnostics.accepted_steps}</b></span>
    <span>Rejected: <b>${result.diagnostics.rejected_steps}</b></span>
    <span>Wall time: <b>${result.diagnostics.wall_time_ms.toFixed(2)} ms</b></span>
    <span>Points: <b>${result.times.length}</b></span>
  `;

    const states = result.states;
    const hasStateRows = Array.isArray(states) && states.length > 0 && Array.isArray(states[0]);
    const dim = hasStateRows ? states[0].length : 0;
    const cols = (idx) => states.map((row) => row[idx]);
    const stateLabels = getStateLabels(dim, baseStateNames);
    const traces = [];
    if (hasStateRows) {
      for (let idx = 0; idx < Math.min(dim, 6); idx += 1) {
        traces.push({
          x: result.times,
          y: cols(idx),
          name: stateLabels[idx],
          mode: "lines",
        });
      }
    }

    plotly.react(
      timeseriesEl.id,
      traces,
      {
        ...plotLayout,
        xaxis: { ...plotLayout.xaxis, title: "Time (s)" },
        yaxis: { ...plotLayout.yaxis, title: "State" },
        legend: { font: { color: "#8b8fa3" } },
        showlegend: true,
      },
      plotConfig,
    );

    populatePhaseAxisSelectors(dim);
    renderPhasePlot(result);
    if (hasPerturbationsPanel) {
      renderPerturbationPlot(result);
    }
    renderGroundTrack(result, {
      frameType: latestFrameType,
      referenceBody: latestReferenceBody,
      currentTime: result.times && result.times.length > 0 ? result.times[0] : null,
    });
  }

  function renderGroundTrack(result, context) {
    const frameType = context?.frameType || latestFrameType;
    const referenceBody = context?.referenceBody || latestReferenceBody;
    const currentTime = context?.currentTime;
    const states = result && result.states;
    const times = Array.isArray(result?.times) ? result.times : [];
    const terminator = result?.ground_track_terminator;
    const bodyRadiusKm = BODY_RADIUS_KM[(referenceBody || "").toLowerCase()];
    const { markerLon, markerLat, markerAlt, lineLon, lineLat, lineIndexMap } = buildGroundTrack(
      states,
      bodyRadiusKm,
    );

    latestTrack = {
      times,
      markerLon,
      markerLat,
      markerAlt,
      lineLon,
      lineLat,
      lineIndexMap,
      terminatorLon: Array.isArray(terminator?.lon) ? terminator.lon : [],
      terminatorLat: Array.isArray(terminator?.lat) ? terminator.lat : [],
      subsolarLon: Array.isArray(terminator?.subsolar_lon) ? terminator.subsolar_lon : [],
      subsolarLat: Array.isArray(terminator?.subsolar_lat) ? terminator.subsolar_lat : [],
    };
    const activeTime = currentTime != null ? currentTime : latestCurrentTime;
    const idx = activeTime == null ? 0 : findNearestTimeIndex(times, activeTime);
    const hasMarker = markerLon.length > 0 && markerLat.length > 0;
    const markerX = hasMarker ? markerLon[Math.max(0, Math.min(idx, markerLon.length - 1))] : null;
    const markerY = hasMarker ? markerLat[Math.max(0, Math.min(idx, markerLat.length - 1))] : null;
    const lineEnd = lineIndexMap.length > 0
      ? lineIndexMap[Math.max(0, Math.min(idx, lineIndexMap.length - 1))] + 1
      : lineLon.length;
    const visibleLineLon = lineLon.slice(0, lineEnd);
    const visibleLineLat = lineLat.slice(0, lineEnd);
    const terminatorNow = getTerminatorAtIndex(terminator, idx);
    const frameMode = getGroundTrackFrameMode(frameType);
    const refLabel = referenceBody || "body";
    const backdropImages = getGroundTrackBackdropImage(referenceBody);
    const annotations = [];
    if (frameMode === "inertial") {
      annotations.push({
        xref: "paper",
        yref: "paper",
        x: 0.01,
        y: 1.08,
        showarrow: false,
        align: "left",
        font: { color: "#8b8fa3", size: 10 },
        text: `Inertial frame selected. Switch to Body-Fixed Rotating (${refLabel}) for true ground track.`,
      });
    } else if (frameMode === "orbital_rotating") {
      annotations.push({
        xref: "paper",
        yref: "paper",
        x: 0.01,
        y: 1.08,
        showarrow: false,
        align: "left",
        font: { color: "#8b8fa3", size: 10 },
        text: `Orbital rotating frame (Sun-locked). Use Body-Fixed Rotating (${refLabel}) for surface-fixed track.`,
      });
    }

    plotly.react(
      groundTrackPlotEl.id,
      [
        {
          x: visibleLineLon,
          y: visibleLineLat,
          mode: "lines",
          line: { color: "#44ffff", width: 1.5 },
          hovertemplate: "Lon: %{x:.3f} deg<br>Lat: %{y:.3f} deg<extra></extra>",
        },
        {
          x: markerX == null ? [] : [markerX],
          y: markerY == null ? [] : [markerY],
          mode: "markers",
          marker: { color: "#ffcc66", size: 8 },
          hovertemplate: "SC<br>Lon: %{x:.3f} deg<br>Lat: %{y:.3f} deg<extra></extra>",
        },
        {
          x: terminatorNow.lon,
          y: terminatorNow.lat,
          mode: "lines",
          line: { color: "rgba(255,255,255,0.55)", width: 1.2, dash: "dot" },
          hoverinfo: "skip",
        },
      ],
      {
        ...plotLayout,
        xaxis: {
          ...plotLayout.xaxis,
          title: "Longitude (deg)",
          range: [-180, 180],
          dtick: 30,
          autorange: false,
          scaleanchor: "y",
          scaleratio: 1,
        },
        yaxis: {
          ...plotLayout.yaxis,
          title: "Latitude (deg)",
          range: [-90, 90],
          dtick: 30,
          autorange: false,
        },
        showlegend: false,
        images: backdropImages,
        annotations,
      },
      plotConfig,
    );
    updateGroundTrackBackdrop(referenceBody, idx, true);
    if (groundTrackMetaEl) {
      const lon = hasMarker ? markerX : null;
      const lat = hasMarker ? markerY : null;
      const t = activeTime != null ? activeTime : (times[idx] ?? null);
      const rows = [];
      if (referenceBody) rows.push(["Reference", String(referenceBody)]);
      rows.push(["Frame", getGroundTrackFrameMode(frameType)]);
      if (times.length > 0) rows.push(["Point", `${idx + 1} of ${times.length}`]);
      if (t != null && Number.isFinite(t)) {
        rows.push(["Time", t.toFixed(2) + " s"]);
        const fmt = formatTimeSeconds(t);
        if (fmt && fmt !== t.toFixed(2) + " s") rows.push(["Elapsed", fmt]);
      }
      if (lon != null && lat != null && Number.isFinite(lon) && Number.isFinite(lat)) {
        rows.push(["Lon", lon.toFixed(3) + "°"]);
        rows.push(["Lat", lat.toFixed(3) + "°"]);
      }
      const alt = Array.isArray(markerAlt) && idx < markerAlt.length ? markerAlt[idx] : null;
      if (alt != null && Number.isFinite(alt)) rows.push(["Altitude", alt.toFixed(1) + " km"]);
      const subsolar = getSubsolarAtIndex(idx);
      if (subsolar) {
        rows.push(["Subsolar", `${subsolar.lon.toFixed(1)}°, ${subsolar.lat.toFixed(1)}°`]);
        if (lon != null && lat != null)
          rows.push(["Illumination", isPointInSunlight(lon, lat, subsolar.lon, subsolar.lat) ? "Day" : "Night"]);
      }
      if (rows.length === 0) {
        groundTrackMetaEl.innerHTML = '<div class="workflow-meta-empty">No result.</div>';
      } else {
        groundTrackMetaEl.innerHTML =
          '<div class="workflow-meta-title">Ground Track</div>' +
          '<table class="workflow-meta-table">' +
          rows.map(([l, v]) => `<tr><td class="workflow-meta-label">${l}</td><td class="workflow-meta-value">${v}</td></tr>`).join("") +
          "</table>";
      }
    }
  }

  function updateGroundTrackMarker(t) {
    if (!latestTrack.times || latestTrack.times.length === 0) return;
    if (!latestTrack.markerLon || latestTrack.markerLon.length === 0) return;
    latestCurrentTime = t;
    const idx = findNearestTimeIndex(latestTrack.times, t);
    const clamped = Math.max(0, Math.min(idx, latestTrack.markerLon.length - 1));
    const lon = latestTrack.markerLon[clamped];
    const lat = latestTrack.markerLat[clamped];
    if (!Number.isFinite(lon) || !Number.isFinite(lat)) return;
    const termClamped = Math.max(
      0,
      Math.min(
        idx,
        Math.min(latestTrack.terminatorLon.length, latestTrack.terminatorLat.length) - 1,
      ),
    );
    const termLon = Array.isArray(latestTrack.terminatorLon[termClamped])
      ? latestTrack.terminatorLon[termClamped]
      : [];
    const termLat = Array.isArray(latestTrack.terminatorLat[termClamped])
      ? latestTrack.terminatorLat[termClamped]
      : [];

    const lineEnd = latestTrack.lineIndexMap.length > 0
      ? latestTrack.lineIndexMap[Math.max(0, Math.min(idx, latestTrack.lineIndexMap.length - 1))] + 1
      : latestTrack.lineLon.length;
    const visibleLineLon = latestTrack.lineLon.slice(0, lineEnd);
    const visibleLineLat = latestTrack.lineLat.slice(0, lineEnd);

    plotly.restyle(
      groundTrackPlotEl.id,
      {
        x: [visibleLineLon],
        y: [visibleLineLat],
      },
      [0],
    );
    plotly.restyle(
      groundTrackPlotEl.id,
      {
        x: [[lon]],
        y: [[lat]],
      },
      [1],
    );
    plotly.restyle(
      groundTrackPlotEl.id,
      {
        x: [termLon],
        y: [termLat],
      },
      [2],
    );
    updateGroundTrackBackdrop(latestReferenceBody, idx);
    if (groundTrackMetaEl) {
      const t = latestTrack.times[idx];
      const rows = [];
      if (latestReferenceBody) rows.push(["Reference", String(latestReferenceBody)]);
      rows.push(["Frame", getGroundTrackFrameMode(latestFrameType)]);
      const n = latestTrack.times?.length ?? 0;
      if (n > 0) rows.push(["Point", `${idx + 1} of ${n}`]);
      if (t != null && Number.isFinite(t)) {
        rows.push(["Time", t.toFixed(2) + " s"]);
        const fmt = formatTimeSeconds(t);
        if (fmt && fmt !== t.toFixed(2) + " s") rows.push(["Elapsed", fmt]);
      }
      rows.push(["Lon", lon.toFixed(3) + "°"]);
      rows.push(["Lat", lat.toFixed(3) + "°"]);
      const alt = latestTrack.markerAlt?.[idx];
      if (alt != null && Number.isFinite(alt)) rows.push(["Altitude", alt.toFixed(1) + " km"]);
      const subsolar = getSubsolarAtIndex(idx);
      if (subsolar) {
        rows.push(["Subsolar", `${subsolar.lon.toFixed(1)}°, ${subsolar.lat.toFixed(1)}°`]);
        rows.push(["Illumination", isPointInSunlight(lon, lat, subsolar.lon, subsolar.lat) ? "Day" : "Night"]);
      }
      groundTrackMetaEl.innerHTML =
        '<div class="workflow-meta-title">Ground Track</div>' +
        '<table class="workflow-meta-table">' +
        rows.map(([l, v]) => `<tr><td class="workflow-meta-label">${l}</td><td class="workflow-meta-value">${v}</td></tr>`).join("") +
        "</table>";
    }
  }

  function bindPhaseAxisHandlers(getLastResult) {
    if (typeof getLastResult !== "function") {
      throw new Error("bindPhaseAxisHandlers requires getLastResult");
    }

    phaseXSelectEl.onchange = () => {
      const result = getLastResult();
      if (result) renderPhasePlot(result);
    };
    phaseYSelectEl.onchange = () => {
      const result = getLastResult();
      if (result) renderPhasePlot(result);
    };
    if (hasPerturbationsPanel) {
      pertTermSelectEl.onchange = () => {
        const result = getLastResult();
        if (result) renderPerturbationPlot(result);
      };
      pertComponentSelectEl.onchange = () => {
        const result = getLastResult();
        if (result) renderPerturbationPlot(result);
      };
    }

    root.querySelectorAll(".secondary-panel .tabs button[data-tab]").forEach((btn) => {
      btn.onclick = () => {
        const tab = btn.dataset.tab;
        activeSecondaryTab = tab;
        if (tab === "perturbations" && !hasPerturbationsPanel) {
          return;
        }

        root.querySelectorAll(".secondary-panel .tabs button[data-tab]").forEach((peerBtn) => {
          peerBtn.classList.remove("active");
        });
        btn.classList.add("active");

        root.querySelectorAll(".secondary-panel .plot-area > div").forEach((plotDiv) => {
          plotDiv.style.display = plotDiv.id === tab ? "" : "none";
        });
        phaseAxisControlsEl.style.display = tab === "phase" ? "flex" : "none";
        syncWorkflowAxisControls();
        if (hasPerturbationsPanel) {
          perturbationAxisControlsEl.style.display = tab === "perturbations" ? "flex" : "none";
        }

        const result = getLastResult();
        if (result) {
          if (tab === "phase") renderPhasePlot(result);
          if (tab === "perturbations" && hasPerturbationsPanel) renderPerturbationPlot(result);
          if (tab === "workflowpanel" && latestWorkflowPlot) renderWorkflowPanel(latestWorkflowPlot);
          if (tab === "groundtrack") {
            renderGroundTrack(result, {
              frameType: latestFrameType,
              referenceBody: latestReferenceBody,
              currentTime: latestCurrentTime,
            });
          }
          const target = tab === "perturbations" && hasPerturbationsPanel
            ? perturbationsPlotEl
            : tab === "workflowpanel"
              ? workflowPanelPlotEl
              : tab === "groundtrack"
                ? groundTrackPlotEl
                : root.getElementById(tab);
          if (target) {
            requestAnimationFrame(() => {
              plotly.Plots.resize(target);
            });
          }
        }
      };
    });
  }

  function renderWorkflowPanel(payload) {
    if (!workflowPanelPlotEl) return;
    latestWorkflowPlot = payload || null;
    syncWorkflowAxisControls(payload);
    const xLabel = String(payload?.xLabel || "x");
    const yLabel = String(payload?.yLabel || "y");
    const title = String(payload?.title || "Workflow plot");
    const extraLayout = { ...(payload?.layout || {}) };
    delete extraLayout.xaxis;
    delete extraLayout.yaxis;
    const payloadTraces = Array.isArray(payload?.traces) ? payload.traces : [];
    const tracesFromPayload = payloadTraces
      .map((trace, idx) => {
        if (Array.isArray(trace?.x) && Array.isArray(trace?.y)) {
          const normalized = {
            ...trace,
            name: String(trace?.name || `Trace ${idx + 1}`),
          };
          if (!normalized.type) normalized.type = "scatter";
          if (normalized.type === "scatter" && !normalized.hovertemplate) {
            normalized.hovertemplate = `${normalized.name}<br>${xLabel}: %{x}<br>${yLabel}: %{y}<extra></extra>`;
          }
          return normalized;
        }
        const points = Array.isArray(trace?.points) ? trace.points : [];
        const validPoints = points.filter((p) => Array.isArray(p) && Number.isFinite(p[0]) && Number.isFinite(p[1]));
        const x = validPoints.map((p) => p[0]);
        const y = validPoints.map((p) => p[1]);
        if (x.length === 0 || y.length === 0 || x.length !== y.length) return null;
        const color = String(trace?.color || "#ff9f43");
        const size = Number.isFinite(Number(trace?.size)) ? Number(trace.size) : 4;
        const opacity = Number.isFinite(Number(trace?.opacity)) ? Number(trace.opacity) : 0.85;
        const mode = typeof trace?.mode === "string" ? trace.mode : "markers";
        const symbol = typeof trace?.symbol === "string" ? trace.symbol : "circle";
        const name = String(trace?.name || `Trace ${idx + 1}`);
        return {
          x,
          y,
          mode,
          name,
          marker: { color, size, opacity, symbol },
          line: { color, width: 1.2 },
          hovertemplate: `${name}<br>${xLabel}: %{x}<br>${yLabel}: %{y}<extra></extra>`,
        };
      })
      .filter(Boolean);
    const points = Array.isArray(payload?.points) ? payload.points : [];
    const validPoints = points.filter((p) => Array.isArray(p) && Number.isFinite(p[0]) && Number.isFinite(p[1]));
    const fallbackX = validPoints.map((p) => p[0]);
    const fallbackY = validPoints.map((p) => p[1]);
    const fallbackTraces = fallbackX.length === fallbackY.length && fallbackX.length > 0
      ? [
          {
            x: fallbackX,
            y: fallbackY,
            mode: "markers",
            marker: { color: "#ff9f43", size: 4, opacity: 0.85 },
            hovertemplate: `${xLabel}: %{x}<br>${yLabel}: %{y}<extra></extra>`,
          },
        ]
      : [];
    const traces = tracesFromPayload.length > 0 ? tracesFromPayload : fallbackTraces;
    const annotations = traces.length > 0
      ? []
      : [
          {
            xref: "paper",
            yref: "paper",
            x: 0.5,
            y: 0.5,
            showarrow: false,
            font: { color: "#8b8fa3", size: 12 },
            text: "No workflow data to display.",
          },
        ];
    plotly.react(
      workflowPanelPlotEl.id,
      traces,
      {
        ...plotLayout,
        autosize: true,
        xaxis: {
          ...plotLayout.xaxis,
          title: { text: xLabel, standoff: 14 },
          automargin: true,
          ...(payload?.layout?.xaxis || {}),
        },
        yaxis: {
          ...plotLayout.yaxis,
          title: { text: yLabel, standoff: 14 },
          automargin: true,
          ...(payload?.layout?.yaxis || {}),
        },
        title: {
          text: title,
          font: { color: "#8b8fa3", size: 12 },
          y: 0.98,
          yanchor: "top",
          x: 0.5,
          xanchor: "center",
        },
        margin: {
          ...plotLayout.margin,
          t: Math.max(Number(plotLayout.margin?.t || 0), 40),
          r: 20,
          b: 38,
        },
        annotations,
        showlegend: typeof payload?.showLegend === "boolean" ? payload.showLegend : tracesFromPayload.length > 1,
        ...extraLayout,
      },
      { ...plotConfig, ...(payload?.config || {}) },
    );
    requestAnimationFrame(() => {
      plotly.Plots.resize(workflowPanelPlotEl);
    });
    attachWorkflowPointClickListener();
    if (workflowPanelMetaEl) {
      if (typeof payload?.metaHtml === "string" && payload.metaHtml.trim()) {
        workflowPanelMetaEl.innerHTML = payload.metaHtml;
        return;
      }
      const rows = Array.isArray(payload?.coefficients) ? payload.coefficients : [];
      if (rows.length === 0) {
        workflowPanelMetaEl.innerHTML = '<div class="workflow-meta-empty">No coefficient table available.</div>';
      } else {
        const tableRows = rows
          .map(
            (row) =>
              `<tr><td class="workflow-coeff-term">${String(row.term || "")}</td><td class="workflow-coeff-value">${String(row.value || "")}</td></tr>`,
          )
          .join("");
        workflowPanelMetaEl.innerHTML = `
          <div class="workflow-meta-title">Center manifold coefficients</div>
          <table class="workflow-coeff-table">
            <thead><tr><th>Term</th><th>Value</th></tr></thead>
            <tbody>${tableRows}</tbody>
          </table>
        `;
      }
    }
  }

  function activateWorkflowTab() {
    const btn = root.querySelector('.secondary-panel .tabs button[data-tab="workflowpanel"]');
    if (btn) btn.click();
  }

  function attachWorkflowPointClickListener() {
    if (!workflowPanelPlotEl) return;
    if (typeof workflowPanelPlotEl.on !== "function") return;
    if (workflowPointClickListener && typeof workflowPanelPlotEl.removeListener === "function") {
      workflowPanelPlotEl.removeListener("plotly_click", workflowPointClickListener);
      workflowPointClickListener = null;
    }
    if (!workflowPointClickHandler) return;
    workflowPointClickListener = (eventData) => {
      const point = eventData?.points?.[0];
      if (!point) return;
      workflowPointClickHandler({
        x: point.x,
        y: point.y,
        traceType: point?.data?.type,
        traceName: point?.data?.name,
        customdata: point?.customdata,
        curveNumber: point?.curveNumber,
        pointNumber: point?.pointNumber,
        eventData,
      });
    };
    workflowPanelPlotEl.on("plotly_click", workflowPointClickListener);
  }

  function bindWorkflowPointClick(handler) {
    workflowPointClickHandler = typeof handler === "function" ? handler : null;
    attachWorkflowPointClickListener();
  }

  return {
    renderResults,
    renderPhasePlot,
    renderGroundTrack,
    updateGroundTrackMarker,
    populatePhaseAxisSelectors,
    bindPhaseAxisHandlers,
    renderWorkflowPanel,
    activateWorkflowTab,
    bindWorkflowPointClick,
  };
}

export {
  DEFAULT_BASE_STATE_NAMES,
  DEFAULT_PLOT_CONFIG,
  DEFAULT_PLOT_LAYOUT,
};

