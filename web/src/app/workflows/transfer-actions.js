import flatpickr from "flatpickr";

const DEFAULT_PORKCHOP_GRID_SIZE = 31;
const MILLIS_PER_DAY = 86400 * 1000;
const RANGE_DELIMITER = " to ";
const TRANSFER_PLOT_VIEWS = {
  C3_POLIASTRO: "c3_poliastro",
  C3_HEATMAP_TOF: "c3_heatmap_tof_contours",
  C3_CONTOURS_TOF: "c3_contours_tof_contours",
  C3_CONTOURS_VINF: "c3_contours_vinf_contours",
};

/** Poliastro-style fixed contour levels (km²/s²) */
const PORKCHOP_LEVELS = {
  c3: { start: 0, end: 45, size: 45 / 29 },
};

const TOF_MARGIN_FRAC = 0.05;
const VINF_MARGIN_FRAC = 0.05;
const N_TOF_LEVELS = 5;
const N_VINF_LEVELS = 5;

/** Compute contour levels from grid: min - margin to max + margin */
function computeDataLevels(grid, nLevels, marginFrac, floor = 0) {
  const flat = Array.isArray(grid) ? grid.flat() : [];
  const finite = flat.filter((v) => typeof v === "number" && Number.isFinite(v));
  if (finite.length === 0) {
    const start = floor;
    const end = floor + 1;
    const size = (end - start) / Math.max(nLevels - 1, 1);
    return { start, end, size };
  }
  const vmin = Math.min(...finite);
  const vmax = Math.max(...finite);
  const span = Math.max(vmax - vmin, 1e-9);
  const margin = Math.max(span * marginFrac, 1);
  const start = Math.max(floor, vmin - margin);
  const end = vmax + margin;
  const size = Math.max((end - start) / (nLevels - 1), 1e-9);
  return { start, end, size };
}

function summarizeTransfer(data) {
  const tofDays = Number(data?.tof_seconds) / 86400;
  const depVinfinity = Number(data?.v_inf_departure_mag);
  const arrVinfinity = Number(data?.v_inf_arrival_mag);
  const solver = String(data?.solver || "lambert");
  const parts = [
    Number.isFinite(tofDays) ? `${tofDays.toFixed(1)} d` : null,
    Number.isFinite(depVinfinity) ? `v_inf,dep ${depVinfinity.toFixed(3)} km/s` : null,
    Number.isFinite(arrVinfinity) ? `v_inf,arr ${arrVinfinity.toFixed(3)} km/s` : null,
    solver,
  ].filter(Boolean);
  return parts.join(" | ");
}

function escapeHtml(value) {
  return String(value ?? "")
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#39;");
}

function formatMetric(value, digits = 3, suffix = "") {
  const numeric = Number(value);
  if (!Number.isFinite(numeric)) return "n/a";
  return `${numeric.toFixed(digits)}${suffix}`;
}

function isDateOnly(value) {
  return /^\d{4}-\d{2}-\d{2}$/.test(String(value || "").trim());
}

function parseUtcMillis(value) {
  const raw = String(value || "").trim();
  if (!raw) return Number.NaN;
  const normalized = isDateOnly(raw)
    ? `${raw}T00:00:00Z`
    : /(?:Z|[+-]\d{2}:\d{2})$/i.test(raw)
      ? raw
      : `${raw}Z`;
  return Date.parse(normalized);
}

function toIsoUtc(value) {
  const millis = parseUtcMillis(value);
  if (!Number.isFinite(millis)) return "";
  return new Date(millis).toISOString().slice(0, 19);
}

function isoToDateInput(value) {
  const iso = toIsoUtc(value);
  return iso ? iso.slice(0, 10) : "";
}

function midpointIso(startValue, endValue) {
  const startMs = parseUtcMillis(startValue);
  const endMs = parseUtcMillis(endValue);
  if (!Number.isFinite(startMs) || !Number.isFinite(endMs)) return "";
  return new Date((startMs + endMs) * 0.5).toISOString().slice(0, 19);
}

function normalizeEpochPair(pair) {
  return {
    departure_epoch: toIsoUtc(pair?.departure_epoch),
    arrival_epoch: toIsoUtc(pair?.arrival_epoch),
  };
}

function parseRangeInputValue(rawValue) {
  const parts = String(rawValue || "")
    .split(RANGE_DELIMITER)
    .map((part) => part.trim())
    .filter(Boolean);
  return {
    start: parts[0] || "",
    end: parts[1] || "",
  };
}

function formatRangeLabel(start, end) {
  if (!start || !end) return "";
  return `${start}${RANGE_DELIMITER}${end}`;
}

function createRangePicker(inputEl, defaultStart, defaultEnd) {
  if (!inputEl) return null;
  const opts = {
    mode: "range",
    dateFormat: "Y-m-d",
    allowInput: false,
    clickOpens: true,
    disableMobile: true,
  };
  if (defaultStart && defaultEnd) {
    opts.defaultDate = [defaultStart, defaultEnd];
  }
  return flatpickr(inputEl, opts);
}

function readRangeFromPicker(picker, inputEl) {
  const selectedDates = Array.isArray(picker?.selectedDates) ? picker.selectedDates : [];
  if (selectedDates.length >= 2 && typeof picker?.formatDate === "function") {
    return {
      start: picker.formatDate(selectedDates[0], "Y-m-d"),
      end: picker.formatDate(selectedDates[1], "Y-m-d"),
    };
  }
  return parseRangeInputValue(inputEl?.value);
}

function setPickerRange(picker, inputEl, start, end) {
  const nextValue = [start, end].filter(Boolean);
  if (picker) {
    picker.setDate(nextValue, false, "Y-m-d");
  } else if (inputEl) {
    inputEl.value = formatRangeLabel(start, end);
  }
}

function getDefaultSearchRanges() {
  const year = new Date().getUTCFullYear();
  return {
    departure_start: `${year}-01-01`,
    departure_end: `${year}-12-31`,
    arrival_start: `${year}-06-30`,
    arrival_end: `${year + 1}-12-31`,
  };
}

export { getDefaultSearchRanges };

function buildPorkchopRequest(requestPayload, searchRanges) {
  const depStartMs = parseUtcMillis(searchRanges.departure_start);
  const depEndMs = parseUtcMillis(searchRanges.departure_end);
  const arrStartMs = parseUtcMillis(searchRanges.arrival_start);
  const arrEndMs = parseUtcMillis(searchRanges.arrival_end);
  return {
    departure_body: requestPayload.departure_body,
    arrival_body: requestPayload.arrival_body,
    departure_epoch: midpointIso(searchRanges.departure_start, searchRanges.departure_end),
    arrival_epoch: midpointIso(searchRanges.arrival_start, searchRanges.arrival_end),
    central_body: requestPayload.central_body,
    prograde: requestPayload.prograde !== false,
    path: requestPayload.path,
    branch: requestPayload.branch,
    revolutions: requestPayload.revolutions,
    departure_window_days: Math.max(0, (depEndMs - depStartMs) / (2 * MILLIS_PER_DAY)),
    arrival_window_days: Math.max(0, (arrEndMs - arrStartMs) / (2 * MILLIS_PER_DAY)),
    grid_size: DEFAULT_PORKCHOP_GRID_SIZE,
  };
}

function buildPorkchopMetaHtml(porkchopData, lambertData, searchRanges) {
  const bestDepartureEpoch = porkchopData?.best_departure_epoch
    ? escapeHtml(porkchopData.best_departure_epoch)
    : "n/a";
  const bestArrivalEpoch = porkchopData?.best_arrival_epoch
    ? escapeHtml(porkchopData.best_arrival_epoch)
    : "n/a";
  const rows = [
    ["Bodies", `${escapeHtml(lambertData?.departure_body || "")} → ${escapeHtml(lambertData?.arrival_body || "")}`],
    ["Departure range", escapeHtml(formatRangeLabel(searchRanges?.departure_start, searchRanges?.departure_end) || "n/a")],
    ["Arrival range", escapeHtml(formatRangeLabel(searchRanges?.arrival_start, searchRanges?.arrival_end) || "n/a")],
    ["Selected departure", escapeHtml(lambertData?.departure_epoch || "n/a")],
    ["Selected arrival", escapeHtml(lambertData?.arrival_epoch || "n/a")],
    ["Direction", lambertData?.prograde === false ? "retrograde" : "prograde"],
    ["C3 departure", formatMetric(lambertData?.c3_departure, 3, " km²/s²")],
    ["v∞ arrival", formatMetric(lambertData?.v_inf_arrival_mag, 3, " km/s")],
    ["Feasible points", `${Number(porkchopData?.feasible_count || 0)} / ${(Number(porkchopData?.grid_size || 0) || 0) ** 2}`],
    ["Best C3", formatMetric(porkchopData?.best_c3_departure, 3, " km²/s²")],
    ["Best departure", bestDepartureEpoch],
    ["Best arrival", bestArrivalEpoch],
    ["Best TOF", formatMetric(porkchopData?.best_tof_days, 1, " d")],
  ];
  const tbody = rows
    .map(([label, value]) => `<tr><td class="workflow-meta-label">${label}</td><td class="workflow-meta-value">${value}</td></tr>`)
    .join("");
  return `
    <div class="workflow-meta-title">Lambert porkchop</div>
    <table class="workflow-meta-table">
      <tbody>${tbody}</tbody>
    </table>
  `;
}

function normalizeTransferPlotView(value) {
  if (value === TRANSFER_PLOT_VIEWS.C3_POLIASTRO) return TRANSFER_PLOT_VIEWS.C3_POLIASTRO;
  if (value === TRANSFER_PLOT_VIEWS.C3_HEATMAP_TOF) return TRANSFER_PLOT_VIEWS.C3_HEATMAP_TOF;
  if (value === TRANSFER_PLOT_VIEWS.C3_CONTOURS_TOF) return TRANSFER_PLOT_VIEWS.C3_CONTOURS_TOF;
  if (value === TRANSFER_PLOT_VIEWS.C3_CONTOURS_VINF) return TRANSFER_PLOT_VIEWS.C3_CONTOURS_VINF;
  return TRANSFER_PLOT_VIEWS.C3_POLIASTRO;
}

function buildTransferPlotViewLabel(value) {
  switch (normalizeTransferPlotView(value)) {
    case TRANSFER_PLOT_VIEWS.C3_POLIASTRO:
      return "C3 + TOF + v_inf (Poliastro)";
    case TRANSFER_PLOT_VIEWS.C3_CONTOURS_TOF:
      return "C3 contours + TOF contours";
    case TRANSFER_PLOT_VIEWS.C3_CONTOURS_VINF:
      return "C3 contours + arrival v_inf contours";
    case TRANSFER_PLOT_VIEWS.C3_HEATMAP_TOF:
    default:
      return "C3 heatmap + TOF contours";
  }
}

function createC3HeatmapTrace(departureEpochs, arrivalEpochs, c3Grid, customdata, options = {}) {
  return {
    type: "heatmap",
    name: "Departure C3",
    x: departureEpochs,
    y: arrivalEpochs,
    z: c3Grid,
    customdata,
    zmin: options.zmin ?? 0,
    zmax: options.zmax ?? 45,
    colorscale: options.colorscale || "Viridis",
    colorbar: {
      title: { text: options.colorbarLabel ?? "km²/s²", side: "right" },
      tickfont: { color: "#8b8fa3", size: 10 },
      titlefont: { color: "#8b8fa3", size: 10 },
    },
    hovertemplate: [
      "Departure: %{x}",
      "Arrival: %{y}",
      "C3: %{z:.3f} km²/s²",
      "TOF: %{customdata[0]:.1f} d",
      "v_inf,arr: %{customdata[1]:.3f} km/s<extra></extra>",
    ].join("<br>"),
  };
}

function createC3ContourTrace(departureEpochs, arrivalEpochs, c3Grid, customdata, options = {}) {
  const line = { width: options.lineWidth ?? 1.25, color: options.lineColor ?? "black" };
  if (options.lineDash) line.dash = options.lineDash;
  const levels = options.contours ?? PORKCHOP_LEVELS.c3;
  return {
    type: "contour",
    name: "Departure C3",
    x: departureEpochs,
    y: arrivalEpochs,
    z: c3Grid,
    customdata,
    connectgaps: false,
    autocontour: false,
    contours: {
      ...levels,
      coloring: options.coloring || "lines",
      showlabels: true,
      labelfont: { color: options.labelColor ?? "#e0e0e6", size: 10 },
    },
    colorscale: options.colorscale || "Viridis",
    line,
    showscale: Boolean(options.showscale),
    colorbar: options.showscale
      ? {
          title: { text: options.colorbarLabel ?? "km²/s²", side: "right" },
          tickfont: { color: "#8b8fa3", size: 10 },
          titlefont: { color: "#8b8fa3", size: 10 },
        }
      : undefined,
    hovertemplate: [
      "Departure: %{x}",
      "Arrival: %{y}",
      "C3: %{z:.3f} km²/s²",
      "TOF: %{customdata[0]:.1f} d",
      "v_inf,arr: %{customdata[1]:.3f} km/s<extra></extra>",
    ].join("<br>"),
  };
}

function createTofContourTrace(departureEpochs, arrivalEpochs, tofGrid, customdata, options = {}) {
  const line = {
    width: options.lineWidth ?? 3.5,
    color: options.lineColor ?? "red",
    dash: options.lineDash ?? "dash",
  };
  const levels = options.contours ?? computeDataLevels(tofGrid, N_TOF_LEVELS, TOF_MARGIN_FRAC, 0);
  return {
    type: "contour",
    name: "TOF contours",
    x: departureEpochs,
    y: arrivalEpochs,
    z: tofGrid,
    customdata,
    connectgaps: false,
    autocontour: false,
    contours: {
      ...levels,
      coloring: options.coloring || "lines",
      showlabels: true,
      labelfont: { color: options.labelColor ?? "red", size: 12 },
    },
    colorscale: options.colorscale || "Turbo",
    line,
    showscale: Boolean(options.showscale),
    colorbar: options.showscale
      ? {
          title: { text: "TOF (days)", side: "right" },
          tickfont: { color: "#8b8fa3", size: 10 },
          titlefont: { color: "#8b8fa3", size: 10 },
        }
      : undefined,
    hovertemplate: [
      "Departure: %{x}",
      "Arrival: %{y}",
      "TOF: %{z:.1f} d",
      "C3: %{customdata[4]:.3f} km²/s²",
      "v_inf,arr: %{customdata[1]:.3f} km/s<extra></extra>",
    ].join("<br>"),
  };
}

function createArrivalVinfContourTrace(departureEpochs, arrivalEpochs, arrivalVinfGrid, customdata, options = {}) {
  const line = {
    width: options.lineWidth ?? 2,
    color: options.lineColor ?? "navy",
    dash: options.lineDash,
  };
  const levels = options.contours ?? computeDataLevels(arrivalVinfGrid, N_VINF_LEVELS, VINF_MARGIN_FRAC, 0);
  return {
    type: "contour",
    name: "Arrival v_inf contours",
    x: departureEpochs,
    y: arrivalEpochs,
    z: arrivalVinfGrid,
    customdata,
    connectgaps: false,
    autocontour: false,
    contours: {
      ...levels,
      coloring: options.coloring || "lines",
      showlabels: true,
      labelfont: { color: options.labelColor ?? "navy", size: 12 },
    },
    colorscale: options.colorscale || "Portland",
    line,
    showscale: Boolean(options.showscale),
    colorbar: options.showscale
      ? {
          title: { text: "v_inf,arr (km/s)", side: "right" },
          tickfont: { color: "#8b8fa3", size: 10 },
          titlefont: { color: "#8b8fa3", size: 10 },
        }
      : undefined,
    hovertemplate: [
      "Departure: %{x}",
      "Arrival: %{y}",
      "v_inf,arr: %{z:.3f} km/s",
      "TOF: %{customdata[0]:.1f} d",
      "C3: %{customdata[4]:.3f} km²/s²<extra></extra>",
    ].join("<br>"),
  };
}

function createC3FilledContourTrace(departureEpochs, arrivalEpochs, c3Grid, customdata, options = {}) {
  const levels = options.contours ?? PORKCHOP_LEVELS.c3;
  return {
    type: "contour",
    name: "Departure C3",
    x: departureEpochs,
    y: arrivalEpochs,
    z: c3Grid,
    customdata,
    connectgaps: false,
    autocontour: false,
    contours: {
      ...levels,
      coloring: "fill",
      showlabels: true,
      labelfont: { color: "black", size: 10 },
    },
    colorscale: options.colorscale || "Viridis",
    line: { width: 1, color: "black" },
    showscale: Boolean(options.showscale),
    colorbar: options.showscale
      ? {
          title: { text: options.colorbarLabel ?? "km2 / s2", side: "right" },
          tickfont: { color: "#8b8fa3", size: 10 },
          titlefont: { color: "#8b8fa3", size: 10 },
        }
      : undefined,
    hovertemplate: [
      "Departure: %{x}",
      "Arrival: %{y}",
      "C3: %{z:.3f} km²/s²",
      "TOF: %{customdata[0]:.1f} d",
      "v_inf,arr: %{customdata[1]:.3f} km/s<extra></extra>",
    ].join("<br>"),
  };
}

function buildPorkchopPlotPayload(porkchopData, lambertData, searchRanges, plotView) {
  const departureEpochs = Array.isArray(porkchopData?.departure_epochs) ? porkchopData.departure_epochs : [];
  const arrivalEpochs = Array.isArray(porkchopData?.arrival_epochs) ? porkchopData.arrival_epochs : [];
  const c3Grid = Array.isArray(porkchopData?.c3_departure_grid) ? porkchopData.c3_departure_grid : [];
  const tofGrid = Array.isArray(porkchopData?.tof_days_grid) ? porkchopData.tof_days_grid : [];
  const arrivalVinfGrid = Array.isArray(porkchopData?.v_inf_arrival_grid) ? porkchopData.v_inf_arrival_grid : [];
  const resolvedView = normalizeTransferPlotView(plotView);
  const customdata = c3Grid.map((row, rowIdx) =>
    (Array.isArray(row) ? row : []).map((_value, colIdx) => [
      tofGrid?.[rowIdx]?.[colIdx] ?? null,
      arrivalVinfGrid?.[rowIdx]?.[colIdx] ?? null,
      departureEpochs[colIdx] ?? null,
      arrivalEpochs[rowIdx] ?? null,
      c3Grid?.[rowIdx]?.[colIdx] ?? null,
    ]));
  const tofLevels = computeDataLevels(tofGrid, N_TOF_LEVELS, TOF_MARGIN_FRAC, 0);
  const vinfLevels = computeDataLevels(arrivalVinfGrid, N_VINF_LEVELS, VINF_MARGIN_FRAC, 0);

  const traces = [];
  const poliastroOpts = { colorbarLabel: "km2 / s2" };
  if (resolvedView === TRANSFER_PLOT_VIEWS.C3_POLIASTRO) {
    traces.push(
      createC3FilledContourTrace(departureEpochs, arrivalEpochs, c3Grid, customdata, {
        showscale: true,
        ...poliastroOpts,
      }),
      createTofContourTrace(departureEpochs, arrivalEpochs, tofGrid, customdata, {
        showscale: false,
        contours: tofLevels,
      }),
      createArrivalVinfContourTrace(departureEpochs, arrivalEpochs, arrivalVinfGrid, customdata, {
        showscale: false,
        contours: vinfLevels,
      }),
    );
  } else if (resolvedView === TRANSFER_PLOT_VIEWS.C3_CONTOURS_TOF) {
    traces.push(
      createC3ContourTrace(departureEpochs, arrivalEpochs, c3Grid, customdata, { showscale: true }),
      createTofContourTrace(departureEpochs, arrivalEpochs, tofGrid, customdata, {
        showscale: false,
        lineColor: "#ffcc66",
        lineDash: "dash",
        contours: tofLevels,
      }),
    );
  } else if (resolvedView === TRANSFER_PLOT_VIEWS.C3_CONTOURS_VINF) {
    traces.push(
      createC3ContourTrace(departureEpochs, arrivalEpochs, c3Grid, customdata, { showscale: true }),
      createArrivalVinfContourTrace(departureEpochs, arrivalEpochs, arrivalVinfGrid, customdata, {
        showscale: false,
        lineColor: "#44ffff",
        lineDash: "dot",
        contours: vinfLevels,
      }),
    );
  } else {
    traces.push(
      createC3HeatmapTrace(departureEpochs, arrivalEpochs, c3Grid, customdata),
      createTofContourTrace(departureEpochs, arrivalEpochs, tofGrid, customdata, {
        showscale: false,
        lineColor: "#ffffff",
        lineDash: "dash",
        contours: tofLevels,
      }),
    );
  }
  traces.push(
    {
      type: "scatter",
      name: "Selected transfer",
      x: [String(lambertData?.departure_epoch || "")],
      y: [String(lambertData?.arrival_epoch || "")],
      customdata: [[lambertData?.departure_epoch || null, lambertData?.arrival_epoch || null, "lambert-selected-transfer"]],
      mode: "markers",
      marker: {
        color: "#ffcc66",
        size: 10,
        symbol: "x",
        line: { color: "#1a1d27", width: 1 },
      },
      hovertemplate: [
        "Selected transfer",
        "Departure: %{x}",
        "Arrival: %{y}",
        `C3: ${formatMetric(lambertData?.c3_departure, 3, " km²/s²")}`,
        `v_inf,arr: ${formatMetric(lambertData?.v_inf_arrival_mag, 3, " km/s")}<extra></extra>`,
      ].join("<br>"),
    },
  );

  if (porkchopData?.best_departure_epoch && porkchopData?.best_arrival_epoch) {
    traces.push({
      type: "scatter",
      name: "Best C3",
      x: [porkchopData.best_departure_epoch],
      y: [porkchopData.best_arrival_epoch],
      customdata: [[porkchopData.best_departure_epoch, porkchopData.best_arrival_epoch, "lambert-best-point"]],
      mode: "markers",
      marker: {
        color: "#ff5f6d",
        size: 9,
        symbol: "diamond",
        line: { color: "#ffffff", width: 1 },
      },
      hovertemplate: [
        "Best C3 point",
        "Departure: %{x}",
        "Arrival: %{y}",
        `C3: ${formatMetric(porkchopData?.best_c3_departure, 3, " km²/s²")}`,
        `TOF: ${formatMetric(porkchopData?.best_tof_days, 1, " d")}<extra></extra>`,
      ].join("<br>"),
    });
  }

  const usePoliastroLabels = resolvedView === TRANSFER_PLOT_VIEWS.C3_POLIASTRO;
  return {
    title: `${buildTransferPlotViewLabel(resolvedView)} (${lambertData?.departure_body || "dep"} -> ${lambertData?.arrival_body || "arr"})`,
    xLabel: usePoliastroLabels ? "Launch date" : "Departure epoch (UTC)",
    yLabel: usePoliastroLabels ? "Arrival date" : "Arrival epoch (UTC)",
    traces,
    showLegend: true,
    metaHtml: buildPorkchopMetaHtml(porkchopData, lambertData, searchRanges),
    workflowControls: {
      type: "transfer-plot-view",
      value: resolvedView,
      options: [
        { value: TRANSFER_PLOT_VIEWS.C3_POLIASTRO, label: "C3 + TOF + v_inf (Poliastro)" },
        { value: TRANSFER_PLOT_VIEWS.C3_HEATMAP_TOF, label: "C3 heatmap + TOF" },
        { value: TRANSFER_PLOT_VIEWS.C3_CONTOURS_TOF, label: "C3 contours + TOF" },
        { value: TRANSFER_PLOT_VIEWS.C3_CONTOURS_VINF, label: "C3 contours + v_inf,arr" },
      ],
    },
    layout: {
      xaxis: { type: "date", tickformat: "%Y-%m-%d" },
      yaxis: { type: "date", tickformat: "%Y-%m-%d" },
    },
  };
}

export function createTransferActions(config) {
  const {
    workflowTransferDepartureBodyEl,
    workflowTransferArrivalBodyEl,
    workflowTransferDepartureRangeEl,
    workflowTransferArrivalRangeEl,
    workflowTransferSelectedDepartureEpochEl,
    workflowTransferSelectedArrivalEpochEl,
    workflowTransferPlotViewEl,
    workflowTransferProgradeEl,
    workflowTransferPathEl,
    workflowTransferBranchEl,
    workflowTransferRevolutionsEl,
    workflowTransferSamplesEl,
    workflowTransferStatusEl,
    workflowTransferSummaryEl,
    workflowTransferComputeBtn,
    workflowTransferSeedBtn,
    workflowTransferRunBtn,
    appendWorkflowLog,
    setMiniStatus,
    artifactLibraryController,
    fetchLambertPorkchop,
    fetchLambertTransfer,
    getSimulationController,
    getEpochInputElement,
    plotController,
  } = config || {};

  const defaults = getDefaultSearchRanges();
  const departureRangePicker = createRangePicker(
    workflowTransferDepartureRangeEl,
    defaults.departure_start,
    defaults.departure_end,
  );
  const arrivalRangePicker = createRangePicker(
    workflowTransferArrivalRangeEl,
    defaults.arrival_start,
    defaults.arrival_end,
  );
  setPickerRange(
    departureRangePicker,
    workflowTransferDepartureRangeEl,
    defaults.departure_start,
    defaults.departure_end,
  );
  setPickerRange(
    arrivalRangePicker,
    workflowTransferArrivalRangeEl,
    defaults.arrival_start,
    defaults.arrival_end,
  );
  let transferComputing = false;
  let latestTransferArtifactId = null;
  let latestPorkchopData = null;
  let latestSearchRanges = null;
  let selectedEpochPair = null;
  let currentPlotView = normalizeTransferPlotView(workflowTransferPlotViewEl?.value);

  function setButtonsDisabled(disabled) {
    if (workflowTransferComputeBtn) workflowTransferComputeBtn.disabled = disabled;
    if (workflowTransferSeedBtn) workflowTransferSeedBtn.disabled = disabled;
    if (workflowTransferRunBtn) workflowTransferRunBtn.disabled = disabled;
  }

  function syncSelectedEpochDisplays() {
    if (workflowTransferSelectedDepartureEpochEl) {
      workflowTransferSelectedDepartureEpochEl.value = String(selectedEpochPair?.departure_epoch || "");
    }
    if (workflowTransferSelectedArrivalEpochEl) {
      workflowTransferSelectedArrivalEpochEl.value = String(selectedEpochPair?.arrival_epoch || "");
    }
  }

  function setSelectedEpochPair(nextPair) {
    const normalized = normalizeEpochPair(nextPair || {});
    selectedEpochPair = normalized.departure_epoch && normalized.arrival_epoch ? normalized : null;
    syncSelectedEpochDisplays();
    return selectedEpochPair;
  }

  function getCurrentPlotView() {
    currentPlotView = normalizeTransferPlotView(workflowTransferPlotViewEl?.value || currentPlotView);
    return currentPlotView;
  }

  function setSearchRanges(searchRanges) {
    if (!searchRanges) return;
    setPickerRange(
      departureRangePicker,
      workflowTransferDepartureRangeEl,
      searchRanges.departure_start,
      searchRanges.departure_end,
    );
    setPickerRange(
      arrivalRangePicker,
      workflowTransferArrivalRangeEl,
      searchRanges.arrival_start,
      searchRanges.arrival_end,
    );
  }

  function renderSummary(data) {
    if (!workflowTransferSummaryEl) return;
    if (!data) {
      workflowTransferSummaryEl.textContent = "";
      return;
    }
    workflowTransferSummaryEl.textContent = summarizeTransfer(data);
  }

  function renderCurrentWorkflowPlot(lambertData, porkchopData = latestPorkchopData, searchRanges = latestSearchRanges) {
    if (!plotController || !porkchopData || !lambertData || !searchRanges) return;
    plotController.renderWorkflowPanel(
      buildPorkchopPlotPayload(porkchopData, lambertData, searchRanges, getCurrentPlotView()),
    );
    plotController.activateWorkflowTab();
  }

  function buildSearchRanges() {
    const departureRange = readRangeFromPicker(departureRangePicker, workflowTransferDepartureRangeEl);
    const arrivalRange = readRangeFromPicker(arrivalRangePicker, workflowTransferArrivalRangeEl);
    const departureStart = String(departureRange.start || "").trim();
    const departureEnd = String(departureRange.end || "").trim();
    const arrivalStart = String(arrivalRange.start || "").trim();
    const arrivalEnd = String(arrivalRange.end || "").trim();
    if (!departureStart || !departureEnd || !arrivalStart || !arrivalEnd) {
      throw new Error("Select both departure and arrival date ranges.");
    }
    const departureStartMs = parseUtcMillis(departureStart);
    const departureEndMs = parseUtcMillis(departureEnd);
    const arrivalStartMs = parseUtcMillis(arrivalStart);
    const arrivalEndMs = parseUtcMillis(arrivalEnd);
    if (!Number.isFinite(departureStartMs) || !Number.isFinite(departureEndMs)) {
      throw new Error("Departure range is invalid.");
    }
    if (!Number.isFinite(arrivalStartMs) || !Number.isFinite(arrivalEndMs)) {
      throw new Error("Arrival range is invalid.");
    }
    if (departureStartMs > departureEndMs) {
      throw new Error("Departure range end must be on or after the start date.");
    }
    if (arrivalStartMs > arrivalEndMs) {
      throw new Error("Arrival range end must be on or after the start date.");
    }
    return {
      departure_start: departureStart,
      departure_end: departureEnd,
      arrival_start: arrivalStart,
      arrival_end: arrivalEnd,
    };
  }

  function defaultSelectedEpochPair(searchRanges) {
    return normalizeEpochPair({
      departure_epoch: midpointIso(searchRanges.departure_start, searchRanges.departure_end),
      arrival_epoch: midpointIso(searchRanges.arrival_start, searchRanges.arrival_end),
    });
  }

  function buildRequest(epochPairOverride = null) {
    const epochPair = normalizeEpochPair(epochPairOverride || selectedEpochPair || defaultSelectedEpochPair(buildSearchRanges()));
    return {
      departure_body: String(workflowTransferDepartureBodyEl?.value || "").trim().toLowerCase(),
      arrival_body: String(workflowTransferArrivalBodyEl?.value || "").trim().toLowerCase(),
      departure_epoch: epochPair.departure_epoch,
      arrival_epoch: epochPair.arrival_epoch,
      central_body: "sun",
      prograde: String(workflowTransferProgradeEl?.value || "true").trim().toLowerCase() !== "false",
      path: String(workflowTransferPathEl?.value || "short").trim().toLowerCase(),
      branch: String(workflowTransferBranchEl?.value || "right").trim().toLowerCase(),
      revolutions: Math.max(0, Number.parseInt(String(workflowTransferRevolutionsEl?.value || "0"), 10) || 0),
      n_samples: Math.max(50, Number.parseInt(String(workflowTransferSamplesEl?.value || "400"), 10) || 400),
    };
  }

  function getLatestTransferPayload() {
    const latestId = latestTransferArtifactId;
    if (latestId) {
      const payload = artifactLibraryController.getPayloadById(latestId);
      if (payload) return payload;
    }
    const candidates = artifactLibraryController
      .getArtifacts()
      .filter((item) => item.type === "transfer_arc")
      .sort((a, b) => Number(b.createdAt || 0) - Number(a.createdAt || 0));
    for (const item of candidates) {
      const payload = artifactLibraryController.getPayloadById(item.id);
      if (payload) {
        latestTransferArtifactId = item.id;
        if (payload?.porkchop) latestPorkchopData = payload.porkchop;
        if (payload?.search_ranges) {
          latestSearchRanges = payload.search_ranges;
          setSearchRanges(payload.search_ranges);
        }
        if (payload?.departure_epoch && payload?.arrival_epoch) {
          setSelectedEpochPair(payload);
        }
        return payload;
      }
    }
    return null;
  }

  async function computeLambertTransferArtifact({
    requestOverride = null,
    artifactId = null,
    porkchopDataOverride = undefined,
    searchRangesOverride = null,
  } = {}) {
    transferComputing = true;
    setButtonsDisabled(true);
    try {
      const searchRanges = searchRangesOverride || buildSearchRanges();
      latestSearchRanges = searchRanges;
      setSearchRanges(searchRanges);
      const normalizedOverride = requestOverride && typeof requestOverride === "object"
        ? normalizeEpochPair(requestOverride)
        : null;
      const sanitizedRequestOverride = requestOverride && typeof requestOverride === "object"
        ? {
            ...requestOverride,
            ...(normalizedOverride?.departure_epoch ? { departure_epoch: normalizedOverride.departure_epoch } : {}),
            ...(normalizedOverride?.arrival_epoch ? { arrival_epoch: normalizedOverride.arrival_epoch } : {}),
          }
        : null;
      const requestPayload = {
        ...buildRequest(normalizedOverride),
        ...(sanitizedRequestOverride || {}),
      };
      if (!requestPayload.departure_body || !requestPayload.arrival_body) {
        throw new Error("Select both departure and arrival bodies.");
      }
      if (!requestPayload.departure_epoch || !requestPayload.arrival_epoch) {
        throw new Error("Choose a valid departure and arrival epoch pair.");
      }
      setSelectedEpochPair(requestPayload);
      const reusingPorkchop = porkchopDataOverride !== undefined;
      setMiniStatus(
        workflowTransferStatusEl,
        reusingPorkchop
          ? "Resolving Lambert transfer for selected porkchop point..."
          : "Searching ranges and solving Lambert transfer...",
      );
      appendWorkflowLog(
        `Lambert: ${requestPayload.departure_body} -> ${requestPayload.arrival_body} @ ${requestPayload.departure_epoch} -> ${requestPayload.arrival_epoch}`,
      );
      const [transferResult, porkchopResult] = await Promise.allSettled([
        fetchLambertTransfer(requestPayload),
        porkchopDataOverride !== undefined
          ? Promise.resolve(porkchopDataOverride)
          : typeof fetchLambertPorkchop === "function"
            ? fetchLambertPorkchop(buildPorkchopRequest(requestPayload, searchRanges))
            : Promise.resolve(null),
      ]);
      if (transferResult.status !== "fulfilled") {
        throw transferResult.reason;
      }
      const data = {
        ...transferResult.value,
        search_ranges: searchRanges,
      };
      const porkchopData = porkchopResult.status === "fulfilled" ? porkchopResult.value : null;
      if (porkchopData) {
        data.porkchop = porkchopData;
        latestPorkchopData = porkchopData;
      }
      latestTransferArtifactId = artifactLibraryController.registerArtifact({
        id: artifactId || latestTransferArtifactId,
        type: "transfer_arc",
        label: `${requestPayload.departure_body} -> ${requestPayload.arrival_body}`,
        params: requestPayload,
        payload: data,
        summary: summarizeTransfer(data),
        visible: true,
      });
      renderSummary(data);
      if (porkchopData && plotController) {
        renderCurrentWorkflowPlot(data, porkchopData, searchRanges);
        setMiniStatus(
          workflowTransferStatusEl,
          reusingPorkchop
            ? "Lambert transfer updated from clicked porkchop point."
            : "Lambert transfer solved. Porkchop plot updated.",
        );
      } else {
        const porkchopError = porkchopResult.status === "rejected"
          ? (porkchopResult.reason instanceof Error ? porkchopResult.reason.message : String(porkchopResult.reason))
          : "";
        if (porkchopError) {
          appendWorkflowLog(`Lambert porkchop preview unavailable: ${porkchopError}`);
        }
        setMiniStatus(workflowTransferStatusEl, "Lambert transfer solved.");
      }
      return data;
    } finally {
      transferComputing = false;
      setButtonsDisabled(false);
    }
  }

  async function onWorkflowPointClick(point) {
    if (transferComputing) return false;
    if (!latestPorkchopData) return false;
    const traceType = String(point?.traceType || "");
    if (traceType !== "heatmap" && traceType !== "contour") return false;
    const departureEpoch = toIsoUtc(point?.customdata?.[2] ?? point?.x);
    const arrivalEpoch = toIsoUtc(point?.customdata?.[3] ?? point?.y);
    if (!departureEpoch || !arrivalEpoch) return false;
    await computeLambertTransferArtifact({
      requestOverride: {
        departure_epoch: departureEpoch,
        arrival_epoch: arrivalEpoch,
      },
      artifactId: latestTransferArtifactId,
      porkchopDataOverride: latestPorkchopData,
      searchRangesOverride: latestSearchRanges,
    });
    return true;
  }

  async function seedLambertTransferToSimulation({ runAfterSeed = false } = {}) {
    if (transferComputing) return null;
    const payload = getLatestTransferPayload();
    if (!payload) {
      throw new Error("Solve a Lambert transfer first.");
    }
    const simulationController = getSimulationController();
    if (!simulationController) {
      throw new Error("Simulation controller is unavailable.");
    }

    const dynTypeEl = document.getElementById("dynType");
    const modelSelectEl = document.getElementById("modelSelect");
    const stateTypeEl = document.getElementById("stateType");
    const epochInputEl = getEpochInputElement?.() ?? document.getElementById("epochInput");
    const y0El = document.getElementById("y0Input");
    const t0El = document.getElementById("t0");
    const tfEl = document.getElementById("tf");
    const nptsEl = document.getElementById("npts");

    const departureEpoch =
      payload.departure_epoch ??
      (latestTransferArtifactId && artifactLibraryController.getArtifactById(latestTransferArtifactId)?.params?.departure_epoch) ??
      "";

    if (epochInputEl) {
      epochInputEl.value = String(departureEpoch);
      epochInputEl.dispatchEvent(new Event("input", { bubbles: true }));
      epochInputEl.dispatchEvent(new Event("change", { bubbles: true }));
    }

    if (dynTypeEl && dynTypeEl.value !== "builtin") {
      dynTypeEl.value = "builtin";
      dynTypeEl.dispatchEvent(new Event("change", { bubbles: true }));
    }
    if (modelSelectEl && modelSelectEl.value !== "two_body") {
      modelSelectEl.value = "two_body";
      modelSelectEl.dispatchEvent(new Event("change", { bubbles: true }));
    }
    if (stateTypeEl && stateTypeEl.value !== "cartesian") {
      stateTypeEl.value = "cartesian";
      stateTypeEl.dispatchEvent(new Event("change", { bubbles: true }));
    }
    if (t0El) t0El.value = "0";
    if (tfEl && Number.isFinite(Number(payload.tof_seconds))) tfEl.value = String(payload.tof_seconds);
    if (nptsEl && Array.isArray(payload.times) && payload.times.length > 1) nptsEl.value = String(payload.times.length);
    if (y0El && Array.isArray(payload.states?.[0])) {
      y0El.value = payload.states[0].map((value) => Number(value).toPrecision(16)).join(", ");
    }

    const centralBodyEl = document.getElementById("centralBody");
    if (centralBodyEl && centralBodyEl.value !== "sun") {
      centralBodyEl.value = "sun";
      centralBodyEl.dispatchEvent(new Event("change", { bubbles: true }));
    }
    simulationController.ensureBodyChipSelected("sun");
    simulationController.ensureBodyChipSelected(String(payload.departure_body || ""));
    simulationController.ensureBodyChipSelected(String(payload.arrival_body || ""));

    setMiniStatus(
      workflowTransferStatusEl,
      runAfterSeed
        ? "Lambert state seeded. Running Sun-centered two-body propagation..."
        : "Lambert state seeded into a Sun-centered two-body simulation.",
    );
    if (runAfterSeed) {
      await simulationController.runSim();
    }
    return payload;
  }

  syncSelectedEpochDisplays();
  workflowTransferPlotViewEl?.addEventListener("change", () => {
    currentPlotView = normalizeTransferPlotView(workflowTransferPlotViewEl.value);
    const payload = getLatestTransferPayload();
    if (payload) {
      renderCurrentWorkflowPlot(payload, payload?.porkchop, payload?.search_ranges);
    }
  });

  return {
    buildLambertTransferRequest: buildRequest,
    buildLambertSearchRanges: buildSearchRanges,
    computeLambertTransferArtifact,
    getLatestTransferPayload,
    isoToDateInput,
    onWorkflowPointClick,
    renderTransferSummary: renderSummary,
    seedLambertTransferToSimulation,
    setSearchRanges,
    setSelectedEpochPair,
  };
}
