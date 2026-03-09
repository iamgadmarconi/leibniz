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
    fetchLambertTransfer,
    getSimulationController,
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
      setMiniStatus(workflowTransferStatusEl, "Solving Lambert transfer...");
      appendWorkflowLog(`Lambert: ${requestPayload.departure_body} -> ${requestPayload.arrival_body}`);
      const data = await fetchLambertTransfer(requestPayload);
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
      setMiniStatus(workflowTransferStatusEl, "Lambert transfer solved.");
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
