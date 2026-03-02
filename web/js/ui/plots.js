const DEFAULT_PLOT_LAYOUT = {
  paper_bgcolor: "#1a1d27",
  plot_bgcolor: "#1a1d27",
  font: { color: "#e0e0e6", size: 11 },
  margin: { l: 50, r: 20, t: 10, b: 40 },
  xaxis: { gridcolor: "#2a2d3a", zerolinecolor: "#2a2d3a" },
  yaxis: { gridcolor: "#2a2d3a", zerolinecolor: "#2a2d3a" },
};

const DEFAULT_PLOT_CONFIG = { responsive: true, displayModeBar: false };
const DEFAULT_BASE_STATE_NAMES = ["x", "y", "z", "vx", "vy", "vz"];
const GROUND_TRACK_TEXTURES = {
  sun: "textures/sun.jpg",
  mercury: "textures/mercury.jpg",
  venus: "textures/venus.jpg",
  earth: "textures/earth.jpg",
  moon: "textures/moon.jpg",
  mars: "textures/mars.jpg",
};

function normalizeFrameType(frameType) {
  if (!frameType) return "body_inertial";
  if (frameType === "body_rotating") return "body_orbital_rotating";
  return frameType;
}

function getGroundTrackFrameMode(frameType) {
  const normalized = normalizeFrameType(frameType);
  if (normalized === "body_fixed_rotating") return "body_fixed";
  if (normalized === "body_orbital_rotating") return "orbital_rotating";
  return "inertial";
}

function getRequiredElement(root, id) {
  const el = root.getElementById(id);
  if (!el) throw new Error(`Missing required element #${id}`);
  return el;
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

function buildGroundTrack(states) {
  const markerLon = [];
  const markerLat = [];
  const lineLon = [];
  const lineLat = [];

  if (!Array.isArray(states) || states.length === 0) {
    return { markerLon, markerLat, lineLon, lineLat };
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

    markerLon.push(lon);
    markerLat.push(lat);

    if (prevLon != null && Math.abs(lon - prevLon) > 180) {
      lineLon.push(null);
      lineLat.push(null);
    }
    lineLon.push(lon);
    lineLat.push(lat);
    prevLon = lon;
  }

  return { markerLon, markerLat, lineLon, lineLat };
}

function getGroundTrackBackdropImage(referenceBody) {
  const key = typeof referenceBody === "string" ? referenceBody.toLowerCase() : "";
  const source = GROUND_TRACK_TEXTURES[key];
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
  const diagPanelEl = getRequiredElement(root, "diagPanel");
  const phaseXSelectEl = getRequiredElement(root, "phaseXSelect");
  const phaseYSelectEl = getRequiredElement(root, "phaseYSelect");
  const phaseAxisControlsEl = getRequiredElement(root, "phaseAxisControls");
  let latestResult = null;
  let latestFrameType = "body_inertial";
  let latestReferenceBody = "earth";
  let latestTrack = { times: [], markerLon: [], markerLat: [] };
  let latestCurrentTime = null;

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
    const dim = states[0].length;
    const cols = (idx) => states.map((row) => row[idx]);
    const stateLabels = getStateLabels(dim, baseStateNames);
    const traces = [];
    for (let idx = 0; idx < Math.min(dim, 6); idx += 1) {
      traces.push({
        x: result.times,
        y: cols(idx),
        name: stateLabels[idx],
        mode: "lines",
      });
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
    const { markerLon, markerLat, lineLon, lineLat } = buildGroundTrack(states);

    latestTrack = { times, markerLon, markerLat };
    const activeTime = currentTime != null ? currentTime : latestCurrentTime;
    const idx = activeTime == null ? 0 : findNearestTimeIndex(times, activeTime);
    const hasMarker = markerLon.length > 0 && markerLat.length > 0;
    const markerX = hasMarker ? markerLon[Math.max(0, Math.min(idx, markerLon.length - 1))] : null;
    const markerY = hasMarker ? markerLat[Math.max(0, Math.min(idx, markerLat.length - 1))] : null;
    const frameMode = getGroundTrackFrameMode(frameType);
    const refLabel = referenceBody || "body";
    const backdropImages = frameMode === "body_fixed"
      ? getGroundTrackBackdropImage(referenceBody)
      : [];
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
      groundTrackEl.id,
      [
        {
          x: lineLon,
          y: lineLat,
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
      ],
      {
        ...plotLayout,
        xaxis: {
          ...plotLayout.xaxis,
          title: "Longitude (deg)",
          range: [-180, 180],
          dtick: 30,
        },
        yaxis: {
          ...plotLayout.yaxis,
          title: "Latitude (deg)",
          range: [-90, 90],
          dtick: 30,
        },
        showlegend: false,
        images: backdropImages,
        annotations,
      },
      plotConfig,
    );
  }

  function updateGroundTrackMarker(t) {
    if (!latestTrack.times || latestTrack.times.length === 0) return;
    if (!latestTrack.markerLon || latestTrack.markerLon.length === 0) return;
    latestCurrentTime = t;
    const idx = findNearestTimeIndex(latestTrack.times, t);
    const clamped = Math.max(0, Math.min(idx, latestTrack.markerLon.length - 1));
    const lon = latestTrack.markerLon[clamped];
    const lat = latestTrack.markerLat[clamped];

    plotly.restyle(
      groundTrackEl.id,
      {
        x: [[lon]],
        y: [[lat]],
      },
      [1],
    );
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

    root.querySelectorAll(".secondary-panel .tabs button[data-tab]").forEach((btn) => {
      btn.onclick = () => {
        root.querySelectorAll(".secondary-panel .tabs button[data-tab]").forEach((peerBtn) => {
          peerBtn.classList.remove("active");
        });
        btn.classList.add("active");

        const tab = btn.dataset.tab;
        root.querySelectorAll(".secondary-panel .plot-area > div").forEach((plotDiv) => {
          plotDiv.style.display = plotDiv.id === tab ? "" : "none";
        });
        phaseAxisControlsEl.style.display = tab === "phase" ? "flex" : "none";

        const result = getLastResult();
        if (result) {
          if (tab === "phase") renderPhasePlot(result);
          if (tab === "groundtrack") {
            renderGroundTrack(result, {
              frameType: latestFrameType,
              referenceBody: latestReferenceBody,
              currentTime: latestCurrentTime,
            });
          }
          const target = root.getElementById(tab);
          if (target) plotly.Plots.resize(target);
        }
      };
    });
  }

  return {
    renderResults,
    renderPhasePlot,
    renderGroundTrack,
    updateGroundTrackMarker,
    populatePhaseAxisSelectors,
    bindPhaseAxisHandlers,
  };
}

export {
  DEFAULT_BASE_STATE_NAMES,
  DEFAULT_PLOT_CONFIG,
  DEFAULT_PLOT_LAYOUT,
};
