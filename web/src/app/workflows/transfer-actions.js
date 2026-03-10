import flatpickr from "flatpickr";

const DEFAULT_PORKCHOP_GRID_SIZE = 31;
const MILLIS_PER_DAY = 86400 * 1000;
const RANGE_DELIMITER = " to ";
const TRANSFER_PLOT_VIEWS = {
  C3_HEATMAP: "c3_heatmap",
  TOF_CONTOUR: "tof_contour",
};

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

function createRangePicker(inputEl) {
  if (!inputEl) return null;
  return flatpickr(inputEl, {
    mode: "range",
    dateFormat: "Y-m-d",
    allowInput: false,
    clickOpens: true,
    disableMobile: true,
  });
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
  return `
    <div class="workflow-meta-title">Lambert porkchop</div>
    <div class="workflow-meta-empty">
      Bodies: ${escapeHtml(lambertData?.departure_body || "")} &rarr; ${escapeHtml(lambertData?.arrival_body || "")}<br />
      Search departure range: ${escapeHtml(formatRangeLabel(searchRanges?.departure_start, searchRanges?.departure_end) || "n/a")}<br />
      Search arrival range: ${escapeHtml(formatRangeLabel(searchRanges?.arrival_start, searchRanges?.arrival_end) || "n/a")}<br />
      Selected departure: ${escapeHtml(lambertData?.departure_epoch || "n/a")}<br />
      Selected arrival: ${escapeHtml(lambertData?.arrival_epoch || "n/a")}<br />
      Selected C3: ${formatMetric(lambertData?.c3_departure, 3, " km²/s²")}<br />
      Selected v<sub>&infin;</sub>,arr: ${formatMetric(lambertData?.v_inf_arrival_mag, 3, " km/s")}<br />
      Feasible grid points: ${Number(porkchopData?.feasible_count || 0)} / ${(Number(porkchopData?.grid_size || 0) || 0) ** 2}<br />
      Best C3: ${formatMetric(porkchopData?.best_c3_departure, 3, " km²/s²")}<br />
      Best departure: ${bestDepartureEpoch}<br />
      Best arrival: ${bestArrivalEpoch}<br />
      Best TOF: ${formatMetric(porkchopData?.best_tof_days, 1, " d")}
    </div>
  `;
}

function normalizeTransferPlotView(value) {
  return value === TRANSFER_PLOT_VIEWS.TOF_CONTOUR
    ? TRANSFER_PLOT_VIEWS.TOF_CONTOUR
    : TRANSFER_PLOT_VIEWS.C3_HEATMAP;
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
      "lambert-porkchop-cell",
    ]));
  const traces = [];
  if (resolvedView === TRANSFER_PLOT_VIEWS.TOF_CONTOUR) {
    traces.push({
      type: "contour",
      name: "TOF contours",
      x: departureEpochs,
      y: arrivalEpochs,
      z: tofGrid,
      customdata,
      colorscale: "Turbo",
      connectgaps: false,
      line: { width: 1.2 },
      contours: {
        coloring: "lines",
        showlabels: true,
        labelfont: { color: "#e0e0e6", size: 10 },
      },
      colorbar: {
        title: { text: "TOF (days)", side: "right" },
        tickfont: { color: "#8b8fa3", size: 10 },
        titlefont: { color: "#8b8fa3", size: 10 },
      },
      hovertemplate: [
        "Departure: %{x}",
        "Arrival: %{y}",
        "TOF: %{z:.1f} d",
        "v_inf,arr: %{customdata[1]:.3f} km/s<extra></extra>",
      ].join("<br>"),
    });
  } else {
    traces.push({
      type: "heatmap",
      name: "Departure C3",
      x: departureEpochs,
      y: arrivalEpochs,
      z: c3Grid,
      customdata,
      colorscale: "Viridis",
      colorbar: {
        title: { text: "C3 (km²/s²)", side: "right" },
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
    });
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

  return {
    title: resolvedView === TRANSFER_PLOT_VIEWS.TOF_CONTOUR
      ? `Lambert TOF Contours (${lambertData?.departure_body || "dep"} -> ${lambertData?.arrival_body || "arr"})`
      : `Lambert Porkchop (${lambertData?.departure_body || "dep"} -> ${lambertData?.arrival_body || "arr"})`,
    xLabel: "Departure epoch (UTC)",
    yLabel: "Arrival epoch (UTC)",
    traces,
    showLegend: true,
    metaHtml: buildPorkchopMetaHtml(porkchopData, lambertData, searchRanges),
    workflowControls: {
      type: "transfer-plot-view",
      value: resolvedView,
      options: [
        { value: TRANSFER_PLOT_VIEWS.C3_HEATMAP, label: "C3 heatmap" },
        { value: TRANSFER_PLOT_VIEWS.TOF_CONTOUR, label: "TOF contours" },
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
    plotController,
  } = config || {};

  const departureRangePicker = createRangePicker(workflowTransferDepartureRangeEl);
  const arrivalRangePicker = createRangePicker(workflowTransferArrivalRangeEl);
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
    const traceName = String(point?.traceName || "");
    if (traceType !== "heatmap" && traceType !== "contour") return false;
    if (traceName !== "Departure C3" && traceName !== "TOF contours") return false;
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
    const epochInputEl = document.getElementById("epochInput");
    const y0El = document.getElementById("y0Input");
    const t0El = document.getElementById("t0");
    const tfEl = document.getElementById("tf");
    const nptsEl = document.getElementById("npts");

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
    if (epochInputEl) epochInputEl.value = String(payload.departure_epoch || "");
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
