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

const DEFAULT_PORKCHOP_WINDOW_DAYS = 120;
const DEFAULT_PORKCHOP_GRID_SIZE = 31;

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

function buildPorkchopRequest(requestPayload) {
  return {
    departure_body: requestPayload.departure_body,
    arrival_body: requestPayload.arrival_body,
    departure_epoch: requestPayload.departure_epoch,
    arrival_epoch: requestPayload.arrival_epoch,
    central_body: requestPayload.central_body,
    path: requestPayload.path,
    branch: requestPayload.branch,
    revolutions: requestPayload.revolutions,
    departure_window_days: DEFAULT_PORKCHOP_WINDOW_DAYS,
    arrival_window_days: DEFAULT_PORKCHOP_WINDOW_DAYS,
    grid_size: DEFAULT_PORKCHOP_GRID_SIZE,
  };
}

function buildPorkchopMetaHtml(porkchopData, lambertData) {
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

function buildPorkchopPlotPayload(porkchopData, lambertData) {
  const departureEpochs = Array.isArray(porkchopData?.departure_epochs) ? porkchopData.departure_epochs : [];
  const arrivalEpochs = Array.isArray(porkchopData?.arrival_epochs) ? porkchopData.arrival_epochs : [];
  const c3Grid = Array.isArray(porkchopData?.c3_departure_grid) ? porkchopData.c3_departure_grid : [];
  const tofGrid = Array.isArray(porkchopData?.tof_days_grid) ? porkchopData.tof_days_grid : [];
  const arrivalVinfGrid = Array.isArray(porkchopData?.v_inf_arrival_grid) ? porkchopData.v_inf_arrival_grid : [];
  const customdata = c3Grid.map((row, rowIdx) =>
    (Array.isArray(row) ? row : []).map((_value, colIdx) => [
      tofGrid?.[rowIdx]?.[colIdx] ?? null,
      arrivalVinfGrid?.[rowIdx]?.[colIdx] ?? null,
    ]));
  const traces = [
    {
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
    },
    {
      type: "scatter",
      name: "Selected transfer",
      x: [String(lambertData?.departure_epoch || "")],
      y: [String(lambertData?.arrival_epoch || "")],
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
  ];

  if (porkchopData?.best_departure_epoch && porkchopData?.best_arrival_epoch) {
    traces.push({
      type: "scatter",
      name: "Best C3",
      x: [porkchopData.best_departure_epoch],
      y: [porkchopData.best_arrival_epoch],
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
    title: `Lambert Porkchop (${lambertData?.departure_body || "dep"} -> ${lambertData?.arrival_body || "arr"})`,
    xLabel: "Departure epoch (UTC)",
    yLabel: "Arrival epoch (UTC)",
    traces,
    showLegend: true,
    metaHtml: buildPorkchopMetaHtml(porkchopData, lambertData),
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
    workflowTransferDepartureEpochEl,
    workflowTransferArrivalEpochEl,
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

  let transferComputing = false;
  let latestTransferArtifactId = null;

  function setButtonsDisabled(disabled) {
    if (workflowTransferComputeBtn) workflowTransferComputeBtn.disabled = disabled;
    if (workflowTransferSeedBtn) workflowTransferSeedBtn.disabled = disabled;
    if (workflowTransferRunBtn) workflowTransferRunBtn.disabled = disabled;
  }

  function renderSummary(data) {
    if (!workflowTransferSummaryEl) return;
    if (!data) {
      workflowTransferSummaryEl.textContent = "";
      return;
    }
    workflowTransferSummaryEl.textContent = summarizeTransfer(data);
  }

  function buildRequest() {
    return {
      departure_body: String(workflowTransferDepartureBodyEl?.value || "").trim().toLowerCase(),
      arrival_body: String(workflowTransferArrivalBodyEl?.value || "").trim().toLowerCase(),
      departure_epoch: String(workflowTransferDepartureEpochEl?.value || "").trim(),
      arrival_epoch: String(workflowTransferArrivalEpochEl?.value || "").trim(),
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
        return payload;
      }
    }
    return null;
  }

  async function computeLambertTransferArtifact({ requestOverride = null, artifactId = null } = {}) {
    transferComputing = true;
    setButtonsDisabled(true);
    try {
      const requestPayload = {
        ...buildRequest(),
        ...(requestOverride && typeof requestOverride === "object" ? requestOverride : {}),
      };
      if (!requestPayload.departure_body || !requestPayload.arrival_body) {
        throw new Error("Select both departure and arrival bodies.");
      }
      if (!requestPayload.departure_epoch || !requestPayload.arrival_epoch) {
        throw new Error("Enter both departure and arrival epochs.");
      }
      setMiniStatus(workflowTransferStatusEl, "Solving Lambert transfer and generating porkchop...");
      appendWorkflowLog(`Lambert: ${requestPayload.departure_body} -> ${requestPayload.arrival_body}`);
      const [transferResult, porkchopResult] = await Promise.allSettled([
        fetchLambertTransfer(requestPayload),
        typeof fetchLambertPorkchop === "function"
          ? fetchLambertPorkchop(buildPorkchopRequest(requestPayload))
          : Promise.resolve(null),
      ]);
      if (transferResult.status !== "fulfilled") {
        throw transferResult.reason;
      }
      const data = transferResult.value;
      latestTransferArtifactId = artifactLibraryController.registerArtifact({
        id: artifactId,
        type: "transfer_arc",
        label: `${requestPayload.departure_body} -> ${requestPayload.arrival_body}`,
        params: requestPayload,
        payload: data,
        summary: summarizeTransfer(data),
        visible: true,
      });
      renderSummary(data);
      if (porkchopResult.status === "fulfilled" && porkchopResult.value && plotController) {
        plotController.renderWorkflowPanel(buildPorkchopPlotPayload(porkchopResult.value, data));
        plotController.activateWorkflowTab();
        setMiniStatus(workflowTransferStatusEl, "Lambert transfer solved. Porkchop plot updated.");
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
    if (modelSelectEl && modelSelectEl.value !== "nbody") {
      modelSelectEl.value = "nbody";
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

    setMiniStatus(workflowTransferStatusEl, runAfterSeed ? "Lambert state seeded. Running n-body propagation..." : "Lambert state seeded into simulation.");
    if (runAfterSeed) {
      await simulationController.runSim();
    }
    return payload;
  }

  return {
    buildLambertTransferRequest: buildRequest,
    computeLambertTransferArtifact,
    seedLambertTransferToSimulation,
    getLatestTransferPayload,
    renderTransferSummary: renderSummary,
  };
}
