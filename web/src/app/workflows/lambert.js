import flatpickr from "flatpickr";
import { escapeHtml } from "../utils.js";
import { formatEpoch, formatEpochArray } from "../../data/epoch-utils.js";
import { normalizeBodyEphemeris } from "../../data/normalize.js";
import { getBodyDisplayName, inferLambertCentralBody } from "../../features/simulation-form/body-systems.js";
import {
  N_TOF_LEVELS,
  N_VINF_LEVELS,
  PORKCHOP_LEVELS,
  RANGE_DELIMITER,
  TOF_MARGIN_FRAC,
  TRANSFER_PLOT_VIEWS,
  VINF_MARGIN_FRAC,
} from "./lambert-workflow-constants.js";

const DEFAULT_PORKCHOP_DEPARTURE_GRID_SIZE = 501;
const DEFAULT_PORKCHOP_ARRIVAL_GRID_SIZE = 501;
const PORKCHOP_GRID_MIN = 61;
const PORKCHOP_GRID_MAX = 501;
const MILLIS_PER_DAY = 86400 * 1000;

function clampPorkchopGridSize(value, fallback) {
  const n = Math.round(Number(value));
  if (!Number.isFinite(n)) return fallback;
  return Math.min(PORKCHOP_GRID_MAX, Math.max(PORKCHOP_GRID_MIN, n));
}

/** Total porkchop cells; supports legacy responses that only had `grid_size`. */
function porkchopTotalCells(porkchopData) {
  const nd = Number(porkchopData?.departure_grid_size);
  const na = Number(porkchopData?.arrival_grid_size);
  if (Number.isFinite(nd) && Number.isFinite(na) && nd > 0 && na > 0) {
    return nd * na;
  }
  const legacy = Number(porkchopData?.grid_size);
  if (Number.isFinite(legacy) && legacy > 0) return legacy * legacy;
  return 0;
}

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
    departure_grid_size: clampPorkchopGridSize(
      requestPayload.departure_grid_size,
      DEFAULT_PORKCHOP_DEPARTURE_GRID_SIZE,
    ),
    arrival_grid_size: clampPorkchopGridSize(
      requestPayload.arrival_grid_size,
      DEFAULT_PORKCHOP_ARRIVAL_GRID_SIZE,
    ),
  };
}

function buildPorkchopMetaHtml(porkchopData, lambertData, searchRanges) {
  const bestDepartureEpoch = formatEpoch(porkchopData?.best_departure_epoch)
    ? escapeHtml(formatEpoch(porkchopData.best_departure_epoch))
    : "n/a";
  const bestArrivalEpoch = formatEpoch(porkchopData?.best_arrival_epoch)
    ? escapeHtml(formatEpoch(porkchopData.best_arrival_epoch))
    : "n/a";
  const rows = [
    ["Bodies", `${escapeHtml(lambertData?.departure_body || "")} → ${escapeHtml(lambertData?.arrival_body || "")}`],
    ["Central (Lambert)", escapeHtml(String(lambertData?.central_body || "sun"))],
    ["Departure range", escapeHtml(formatRangeLabel(searchRanges?.departure_start, searchRanges?.departure_end) || "n/a")],
    ["Arrival range", escapeHtml(formatRangeLabel(searchRanges?.arrival_start, searchRanges?.arrival_end) || "n/a")],
    ["Selected departure", escapeHtml(formatEpoch(lambertData?.departure_epoch, "n/a"))],
    ["Selected arrival", escapeHtml(formatEpoch(lambertData?.arrival_epoch, "n/a"))],
    ["Direction", lambertData?.prograde === false ? "retrograde" : "prograde"],
    ["C3 departure", formatMetric(lambertData?.c3_departure, 3, " km²/s²")],
    ["v∞ arrival", formatMetric(lambertData?.v_inf_arrival_mag, 3, " km/s")],
    [
      "Feasible points",
      `${Number(porkchopData?.feasible_count || 0)} / ${porkchopTotalCells(porkchopData)}`,
    ],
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
  if (value === TRANSFER_PLOT_VIEWS.C3_GRADIENT) return TRANSFER_PLOT_VIEWS.C3_GRADIENT;
  if (value === TRANSFER_PLOT_VIEWS.C3_HEATMAP_TOF) return TRANSFER_PLOT_VIEWS.C3_HEATMAP_TOF;
  if (value === TRANSFER_PLOT_VIEWS.C3_CONTOURS_TOF) return TRANSFER_PLOT_VIEWS.C3_CONTOURS_TOF;
  if (value === TRANSFER_PLOT_VIEWS.C3_CONTOURS_VINF) return TRANSFER_PLOT_VIEWS.C3_CONTOURS_VINF;
  return TRANSFER_PLOT_VIEWS.C3_GRADIENT;
}

function buildTransferPlotViewLabel(value) {
  switch (normalizeTransferPlotView(value)) {
    case TRANSFER_PLOT_VIEWS.C3_GRADIENT:
      return "C3 + TOF + v_inf gradient";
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
  const departureEpochs = Array.isArray(porkchopData?.departure_epochs) ? formatEpochArray(porkchopData.departure_epochs) : [];
  const arrivalEpochs = Array.isArray(porkchopData?.arrival_epochs) ? formatEpochArray(porkchopData.arrival_epochs) : [];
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
  const gradientOpts = { colorbarLabel: "km2 / s2" };
  if (resolvedView === TRANSFER_PLOT_VIEWS.C3_GRADIENT) {
    traces.push(
      createC3FilledContourTrace(departureEpochs, arrivalEpochs, c3Grid, customdata, {
        showscale: true,
        ...gradientOpts,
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
      x: [formatEpoch(lambertData?.departure_epoch)],
      y: [formatEpoch(lambertData?.arrival_epoch)],
      customdata: [[formatEpoch(lambertData?.departure_epoch) || null, formatEpoch(lambertData?.arrival_epoch) || null, "lambert-selected-transfer"]],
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

  if (formatEpoch(porkchopData?.best_departure_epoch) && formatEpoch(porkchopData?.best_arrival_epoch)) {
    traces.push({
      type: "scatter",
      name: "Best C3",
      x: [formatEpoch(porkchopData.best_departure_epoch)],
      y: [formatEpoch(porkchopData.best_arrival_epoch)],
      customdata: [[formatEpoch(porkchopData.best_departure_epoch), formatEpoch(porkchopData.best_arrival_epoch), "lambert-best-point"]],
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

  const useGradientLabels = resolvedView === TRANSFER_PLOT_VIEWS.C3_GRADIENT;
  return {
    title: `${buildTransferPlotViewLabel(resolvedView)} (${lambertData?.departure_body || "dep"} -> ${lambertData?.arrival_body || "arr"})`,
    xLabel: useGradientLabels ? "Launch date" : "Departure epoch (UTC)",
    yLabel: useGradientLabels ? "Arrival date" : "Arrival epoch (UTC)",
    traces,
    showLegend: true,
    metaHtml: buildPorkchopMetaHtml(porkchopData, lambertData, searchRanges),
    workflowControls: {
      type: "transfer-plot-view",
      value: resolvedView,
      options: [
        { value: TRANSFER_PLOT_VIEWS.C3_GRADIENT, label: "C3 + TOF + v_inf gradient" },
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

export function createLambertWorkflow(ctx) {
  const workflowTransferDepartureBodyEl = ctx.els.workflowTransferDepartureBodyEl;
  const workflowTransferArrivalBodyEl = ctx.els.workflowTransferArrivalBodyEl;
  const workflowTransferDepartureRangeEl = ctx.els.workflowTransferDepartureRangeEl;
  const workflowTransferArrivalRangeEl = ctx.els.workflowTransferArrivalRangeEl;
  const workflowTransferSelectedDepartureEpochEl = ctx.els.workflowTransferSelectedDepartureEpochEl;
  const workflowTransferSelectedArrivalEpochEl = ctx.els.workflowTransferSelectedArrivalEpochEl;
  const workflowTransferPlotViewEl = ctx.els.workflowTransferPlotViewEl;
  const workflowTransferProgradeEl = ctx.els.workflowTransferProgradeEl;
  const workflowTransferPathEl = ctx.els.workflowTransferPathEl;
  const workflowTransferBranchEl = ctx.els.workflowTransferBranchEl;
  const workflowTransferRevolutionsEl = ctx.els.workflowTransferRevolutionsEl;
  const workflowTransferSamplesEl = ctx.els.workflowTransferSamplesEl;
  const workflowTransferPorkchopDepGridEl = ctx.els.workflowTransferPorkchopDepGridEl;
  const workflowTransferPorkchopArrGridEl = ctx.els.workflowTransferPorkchopArrGridEl;
  const workflowTransferStatusEl = ctx.els.workflowTransferStatusEl;
  const workflowTransferSummaryEl = ctx.els.workflowTransferSummaryEl;
  const workflowTransferComputeBtn = ctx.els.workflowTransferComputeBtn;
  const workflowTransferSeedBtn = ctx.els.workflowTransferSeedBtn;
  const workflowTransferRunBtn = ctx.els.workflowTransferRunBtn;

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
  // Monotonic generation — prevents overlapping computes from clobbering UI.
  let computeTransferGeneration = 0;
  let latestTransferArtifactId = null;
  let latestPorkchopData = null;
  let latestSearchRanges = null;
  let selectedEpochPair = null;
  let currentPlotView = normalizeTransferPlotView(workflowTransferPlotViewEl?.value);
  let lambertBodyCatalog = [];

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

  function setBodyCatalog(bodies) {
    lambertBodyCatalog = Array.isArray(bodies) ? [...bodies] : [];
    const selectEls = [workflowTransferDepartureBodyEl, workflowTransferArrivalBodyEl];
    for (const selectEl of selectEls) {
      if (!selectEl) continue;
      selectEl.innerHTML = "";
      for (const body of bodies) {
        if (!body?.id) continue;
        const option = document.createElement("option");
        option.value = body.id;
        option.textContent = getBodyDisplayName(body, bodies);
        selectEl.appendChild(option);
      }
    }
    if (workflowTransferDepartureBodyEl) workflowTransferDepartureBodyEl.value = "earth";
    if (workflowTransferArrivalBodyEl) workflowTransferArrivalBodyEl.value = "mars";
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

  async function renderCurrentWorkflowPlot(lambertData, porkchopData = latestPorkchopData, searchRanges = latestSearchRanges) {
    if (!ctx.plot || !porkchopData || !lambertData || !searchRanges) return;
    const payload = buildPorkchopPlotPayload(porkchopData, lambertData, searchRanges, getCurrentPlotView());
    await ctx.plot.renderWorkflowPanel(payload);
    ctx.plot.activateWorkflowTab();
    if (typeof ctx.plot.resizeWorkflowPanel === "function") {
      await ctx.plot.resizeWorkflowPanel();
    }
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
    const dep = String(workflowTransferDepartureBodyEl?.value || "").trim().toLowerCase();
    const arr = String(workflowTransferArrivalBodyEl?.value || "").trim().toLowerCase();
    return {
      departure_body: dep,
      arrival_body: arr,
      departure_epoch: epochPair.departure_epoch,
      arrival_epoch: epochPair.arrival_epoch,
      central_body: inferLambertCentralBody(dep, arr, lambertBodyCatalog),
      prograde: String(workflowTransferProgradeEl?.value || "true").trim().toLowerCase() !== "false",
      path: String(workflowTransferPathEl?.value || "short").trim().toLowerCase(),
      branch: String(workflowTransferBranchEl?.value || "right").trim().toLowerCase(),
      revolutions: Math.max(0, Number.parseInt(String(workflowTransferRevolutionsEl?.value || "0"), 10) || 0),
      n_samples: Math.max(50, Number.parseInt(String(workflowTransferSamplesEl?.value || "400"), 10) || 400),
      departure_grid_size: clampPorkchopGridSize(
        workflowTransferPorkchopDepGridEl?.value,
        DEFAULT_PORKCHOP_DEPARTURE_GRID_SIZE,
      ),
      arrival_grid_size: clampPorkchopGridSize(
        workflowTransferPorkchopArrGridEl?.value,
        DEFAULT_PORKCHOP_ARRIVAL_GRID_SIZE,
      ),
    };
  }

  function getLatestTransferPayload() {
    const latestId = latestTransferArtifactId;
    if (latestId) {
      const payload = ctx.artifacts.getPayloadById(latestId);
      if (payload) return payload;
    }
    const candidates = ctx.artifacts
      .getArtifacts()
      .filter((item) => item.type === "transfer_arc")
      .sort((a, b) => Number(b.createdAt || 0) - Number(a.createdAt || 0));
    for (const item of candidates) {
      const payload = ctx.artifacts.getPayloadById(item.id);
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
    const startedAt = ++computeTransferGeneration;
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
      ctx.setMiniStatus(
        workflowTransferStatusEl,
        reusingPorkchop
          ? "Resolving Lambert transfer for selected porkchop point..."
          : "Searching ranges and solving Lambert transfer...",
      );
      const [transferResult, porkchopResult] = await Promise.allSettled([
        ctx.api.fetchLambertTransfer(requestPayload),
        porkchopDataOverride !== undefined
          ? Promise.resolve(porkchopDataOverride)
          : typeof ctx.api.fetchLambertPorkchop === "function"
            ? ctx.api.fetchLambertPorkchop(buildPorkchopRequest(requestPayload, searchRanges))
            : Promise.resolve(null),
      ]);
      if (transferResult.status !== "fulfilled") {
        throw transferResult.reason;
      }
      if (startedAt !== computeTransferGeneration) return transferResult.value;
      const data = {
        ...transferResult.value,
        search_ranges: searchRanges,
      };
      const porkchopData = porkchopResult.status === "fulfilled" ? porkchopResult.value : null;
      if (porkchopData) {
        data.porkchop = porkchopData;
        latestPorkchopData = porkchopData;
      }
      latestTransferArtifactId = ctx.artifacts.registerArtifact({
        id: artifactId || latestTransferArtifactId,
        type: "transfer_arc",
        label: `${requestPayload.departure_body} -> ${requestPayload.arrival_body}`,
        params: requestPayload,
        payload: data,
        summary: summarizeTransfer(data),
        visible: true,
      });
      renderSummary(data);
      if (porkchopData && ctx.plot) {
        await renderCurrentWorkflowPlot(data, porkchopData, searchRanges);
        ctx.setMiniStatus(
          workflowTransferStatusEl,
          reusingPorkchop
            ? "Lambert transfer updated from clicked porkchop point."
            : "Lambert transfer solved. Porkchop plot updated.",
          "ok",
        );
      } else {
        ctx.setMiniStatus(workflowTransferStatusEl, "Lambert transfer solved.", "ok");
      }
      return data;
    } finally {
      if (startedAt === computeTransferGeneration) {
        transferComputing = false;
        setButtonsDisabled(false);
      }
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
    const simulationController = ctx.getSimulationController();
    if (!simulationController) {
      throw new Error("Simulation controller is unavailable.");
    }

    const departureEpoch =
      formatEpoch(payload.departure_epoch) ??
      (latestTransferArtifactId && ctx.artifacts.getArtifactById(latestTransferArtifactId)?.params?.departure_epoch) ??
      "";

    ctx.form.setEpoch(departureEpoch);

    const central = String(payload.central_body || "sun").trim().toLowerCase() || "sun";
    const tofSec = Number(payload.tof_seconds);
    const nptsFromArc = Array.isArray(payload.trajectory?.times)
      ? Math.max(2, payload.trajectory.times.length)
      : 400;
    ctx.form.setSimulationFields({
      dynType: "builtin",
      modelSelect: "two_body",
      stateType: "cartesian",
      t0: "0",
      tf: Number.isFinite(tofSec) ? String(tofSec) : undefined,
      npts: String(nptsFromArc),
      centralBody: central,
    });

    if (Array.isArray(payload.trajectory?.states?.[0])) {
      ctx.form.setInitialState(payload.trajectory.states[0].map((value) => Number(value).toPrecision(16)).join(", "));
    }

    if (central === "sun") {
      simulationController.ensureBodyChipSelected("sun");
    }
    simulationController.ensureBodyChipSelected(central);
    simulationController.ensureBodyChipSelected(String(payload.departure_body || ""));
    simulationController.ensureBodyChipSelected(String(payload.arrival_body || ""));

    const centralLabel = getBodyDisplayName(central, lambertBodyCatalog) || central;
    ctx.setMiniStatus(
      workflowTransferStatusEl,
      runAfterSeed
        ? `Rendering ${centralLabel}-centered Lambert arc (Kepler samples, same pattern as MGA propagate)...`
        : `Lambert state seeded into a ${centralLabel}-centered two-body simulation.`,
      runAfterSeed ? false : "ok",
    );
    if (runAfterSeed) {
      const traj = payload.trajectory;
      if (!Array.isArray(traj?.times) || !Array.isArray(traj?.states) || traj.states.length < 2) {
        throw new Error("Lambert transfer has no trajectory to render. Recompute the transfer.");
      }
      const bodyEphem = normalizeBodyEphemeris(payload.body_ephemeris);
      const epochStr = formatEpoch(payload.departure_epoch) ?? departureEpoch ?? "";
      await ctx.scene.handleSimulationResult(
        {
          trajectories: [{ times: traj.times, states: traj.states, name: "spacecraft" }],
          body_ephemeris: bodyEphem,
        },
        epochStr,
        central,
      );
      if (traj.times.length > 1) {
        ctx.scene.setupPlaybackUI(traj.times);
        ctx.scene.addSpacecraftFocusButton();
      }
      ctx.setMiniStatus(
        workflowTransferStatusEl,
        `Lambert arc rendered (${centralLabel}-centered Kepler samples).`,
        "ok",
      );
    }
    return payload;
  }

  syncSelectedEpochDisplays();
  workflowTransferPlotViewEl?.addEventListener("change", () => {
    currentPlotView = normalizeTransferPlotView(workflowTransferPlotViewEl.value);
    const payload = getLatestTransferPayload();
    if (payload) {
      void renderCurrentWorkflowPlot(payload, payload?.porkchop, payload?.search_ranges);
    }
  });

  return {
    actions: {
      buildLambertTransferRequest: buildRequest,
      buildLambertSearchRanges: buildSearchRanges,
      computeLambertTransferArtifact,
      getLatestTransferPayload,
      isoToDateInput,
      onWorkflowPointClick,
      renderTransferSummary: renderSummary,
      seedLambertTransferToSimulation,
      setSelectedEpochPair,
    },
    setBodyCatalog,
    setSearchRanges,
  };
}
