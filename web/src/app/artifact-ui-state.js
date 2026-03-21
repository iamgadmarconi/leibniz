/**
 * Set status on a mini-status element.
 * @param {HTMLElement} el
 * @param {string} text
 * @param {boolean|string} typeOrError - true/"error", "ok", "info", or false/""
 */
export function setMiniStatus(el, text, typeOrError = false) {
  if (!el) return;
  const type = typeOrError === true ? "error"
    : typeOrError === false ? ""
    : String(typeOrError);
  const icons = { ok: "✓", error: "✗", info: "ℹ" };
  const icon = icons[type] || "";
  el.textContent = icon ? `${icon}  ${text}` : (text || "");
  el.className = "mini-status" + (type ? ` mini-status--${type}` : "");
  el.style.color = "";
}

function setArtifactState(el, text, isActive = false) {
  if (!el) return;
  el.textContent = text;
  el.classList.toggle("active", isActive);
}

/** Derive the standard status text for an artifact slot. */
function slotStatusText(computing, hasData, visible, { computingLabel = "Computing...", readyLabel = "Computed", notReadyLabel = "Not computed", visibleLabel = "Visible" } = {}) {
  if (computing) return computingLabel;
  if (hasData) return visible ? visibleLabel : readyLabel;
  return notReadyLabel;
}

/**
 * Update the standard set of artifact slot buttons (compute, show, hide, refresh, clear).
 * Each button is disabled based on the slot's computing/hasData/visible state.
 * `computeExtra` allows additional disable conditions for the compute button.
 * `refreshExtra` allows additional disable conditions for the refresh button.
 */
function updateSlotButtons({ computeBtn, showBtn, hideBtn, refreshBtn, clearBtn }, { computing, hasData, visible, computeExtra = false, refreshExtra = false }) {
  if (computeBtn) computeBtn.disabled = computing || computeExtra;
  if (showBtn) showBtn.disabled = computing || !hasData || visible;
  if (hideBtn) hideBtn.disabled = computing || !visible;
  if (refreshBtn) refreshBtn.disabled = computing || !hasData || refreshExtra;
  if (clearBtn) clearBtn.disabled = computing || !hasData;
}

export function createArtifactUISync({ els, state, overlays, librationController, artifactLibraryController }) {
  function setIcStatus(text, isError = false) {
    if (!els.cr3bpIcStatusEl) return;
    els.cr3bpIcStatusEl.textContent = text || "";
    els.cr3bpIcStatusEl.style.color = isError ? "var(--danger)" : "var(--muted)";
  }

  function updateArtifactStates() {
    const s = overlays.getState();

    // --- IC (non-standard: generate/refresh/clear, no show/hide) ---
    setArtifactState(
      els.workflowArtifactIcStateEl,
      state.icGenerating ? "Generating..." : (state.icGenerated ? "Generated" : "Not generated"),
      state.icGenerating || state.icGenerated,
    );
    if (els.workflowArtifactIcGenerateBtn) els.workflowArtifactIcGenerateBtn.disabled = state.icGenerating;
    if (els.workflowArtifactIcRefreshBtn) els.workflowArtifactIcRefreshBtn.disabled = state.icGenerating || !state.icGenerated;
    if (els.workflowArtifactIcClearBtn) els.workflowArtifactIcClearBtn.disabled = state.icGenerating || !state.icGenerated;

    // --- Libration (non-standard: show/hide/refresh/clear, no compute) ---
    setArtifactState(
      els.workflowArtifactLibrationStateEl,
      librationController.isLoading() ? "Loading..." : (librationController.isVisible() ? "Visible" : "Hidden"),
      librationController.isLoading() || librationController.isVisible(),
    );
    const libBusy = librationController.isLoading();
    const libVis = librationController.isVisible();
    if (els.workflowArtifactLibrationShowBtn) els.workflowArtifactLibrationShowBtn.disabled = libBusy || libVis;
    if (els.workflowArtifactLibrationHideBtn) els.workflowArtifactLibrationHideBtn.disabled = libBusy || !libVis;
    if (els.workflowArtifactLibrationRefreshBtn) els.workflowArtifactLibrationRefreshBtn.disabled = libBusy || !libVis;
    if (els.workflowArtifactLibrationClearBtn) els.workflowArtifactLibrationClearBtn.disabled = libBusy || !libVis;

    // --- Shared data flags ---
    const hasFamily = Array.isArray(s.orbitFamilyData?.trajectories) && s.orbitFamilyData.trajectories.length > 0;
    const hasOrbit = Array.isArray(s.orbitData?.states) && s.orbitData.states.length > 1;
    const hasOrbitSeed = s.orbitData?.seed_request && typeof s.orbitData.seed_request === "object";

    // --- Orbit ---
    setArtifactState(els.workflowArtifactOrbitStateEl, slotStatusText(state.orbitComputing, hasOrbit, s.orbitVisible), state.orbitComputing || hasOrbit);
    updateSlotButtons(
      { computeBtn: els.workflowArtifactOrbitComputeBtn, showBtn: els.workflowArtifactOrbitShowBtn, hideBtn: els.workflowArtifactOrbitHideBtn, refreshBtn: els.workflowArtifactOrbitRefreshBtn, clearBtn: els.workflowArtifactOrbitClearBtn },
      { computing: state.orbitComputing, hasData: hasOrbit, visible: s.orbitVisible },
    );

    // --- Family ---
    setArtifactState(els.workflowArtifactFamilyStateEl, slotStatusText(state.familyGenerating, hasFamily, s.orbitFamilyVisible, { computingLabel: "Generating...", readyLabel: "Generated", notReadyLabel: "Not generated" }), state.familyGenerating || hasFamily);
    updateSlotButtons(
      { computeBtn: els.workflowArtifactFamilyGenerateBtn, showBtn: els.workflowArtifactFamilyShowBtn, hideBtn: els.workflowArtifactFamilyHideBtn, refreshBtn: els.workflowArtifactFamilyRefreshBtn, clearBtn: els.workflowArtifactFamilyClearBtn },
      { computing: state.familyGenerating, hasData: hasFamily, visible: s.orbitFamilyVisible, computeExtra: !hasOrbit, refreshExtra: !hasOrbit },
    );

    // --- Manifold ---
    setArtifactState(els.workflowArtifactManifoldStateEl, slotStatusText(state.manifoldComputing, hasManifold(), s.manifoldVisible), state.manifoldComputing || hasManifold());
    updateSlotButtons(
      { computeBtn: els.workflowArtifactManifoldComputeBtn, showBtn: els.workflowArtifactManifoldShowBtn, hideBtn: els.workflowArtifactManifoldHideBtn, refreshBtn: els.workflowArtifactManifoldRefreshBtn, clearBtn: els.workflowArtifactManifoldClearBtn },
      { computing: state.manifoldComputing, hasData: hasManifold(), visible: s.manifoldVisible, computeExtra: !hasOrbitSeed, refreshExtra: !hasOrbitSeed },
    );

    // --- Center (non-standard: compute/refresh/clear, no show/hide) ---
    const hasCenter = Array.isArray(s.centerData?.seed_state) && s.centerData.seed_state.length === 6;
    setArtifactState(els.workflowArtifactCenterStateEl, slotStatusText(state.centerComputing, hasCenter, false), state.centerComputing || hasCenter);
    if (els.workflowArtifactCenterComputeBtn) els.workflowArtifactCenterComputeBtn.disabled = state.centerComputing;
    if (els.workflowArtifactCenterRefreshBtn) els.workflowArtifactCenterRefreshBtn.disabled = state.centerComputing || !hasCenter;
    if (els.workflowArtifactCenterClearBtn) els.workflowArtifactCenterClearBtn.disabled = state.centerComputing || !hasCenter;

    // --- Poincare (extra: poincareLiftInProgress) ---
    const hasPoincare = Array.isArray(s.poincareData?.points) && s.poincareData.points.length > 0;
    const poincareBusy = state.poincareComputing || state.poincareLiftInProgress;
    const poincareStatusText = state.poincareComputing
      ? "Computing..."
      : (state.poincareLiftInProgress ? "Lifting..." : slotStatusText(false, hasPoincare, s.poincareVisible));
    setArtifactState(els.workflowArtifactPoincareStateEl, poincareStatusText, poincareBusy || hasPoincare);
    updateSlotButtons(
      { computeBtn: els.workflowArtifactPoincareComputeBtn, showBtn: els.workflowArtifactPoincareShowBtn, hideBtn: els.workflowArtifactPoincareHideBtn, refreshBtn: els.workflowArtifactPoincareRefreshBtn, clearBtn: els.workflowArtifactPoincareClearBtn },
      { computing: poincareBusy, hasData: hasPoincare, visible: s.poincareVisible },
    );

    // --- Heteroclinic (extra: canComputeHeteroclinic) ---
    const hd = s.heteroclinicData;
    const hasHeteroclinic =
      (Array.isArray(hd?.points_src) && hd.points_src.length > 0) ||
      (Array.isArray(hd?.points_tgt) && hd.points_tgt.length > 0) ||
      (Array.isArray(hd?.connections) && hd.connections.length > 0);
    const canComputeHeteroclinic = artifactLibraryController.getManifoldArtifactOptions().length >= 2;
    setArtifactState(els.workflowArtifactHeteroclinicStateEl, slotStatusText(state.heteroclinicComputing, hasHeteroclinic, s.heteroclinicVisible), state.heteroclinicComputing || hasHeteroclinic);
    updateSlotButtons(
      { computeBtn: els.workflowArtifactHeteroclinicComputeBtn, showBtn: els.workflowArtifactHeteroclinicShowBtn, hideBtn: els.workflowArtifactHeteroclinicHideBtn, refreshBtn: els.workflowArtifactHeteroclinicRefreshBtn, clearBtn: els.workflowArtifactHeteroclinicClearBtn },
      { computing: state.heteroclinicComputing, hasData: hasHeteroclinic, visible: s.heteroclinicVisible, computeExtra: !canComputeHeteroclinic },
    );
    const heteroStatusText = String(els.workflowArtifactHeteroclinicStatusEl?.textContent || "");
    if (!state.heteroclinicComputing && !hasHeteroclinic && !canComputeHeteroclinic) {
      setMiniStatus(els.workflowArtifactHeteroclinicStatusEl, "Create at least two manifold artifacts first.");
    } else if (!state.heteroclinicComputing && canComputeHeteroclinic && heteroStatusText.startsWith("Create at least two manifold artifacts")) {
      setMiniStatus(els.workflowArtifactHeteroclinicStatusEl, "");
    }

    function hasManifold() {
      return Array.isArray(s.manifoldData?.trajectories) && s.manifoldData.trajectories.length > 0;
    }
  }

  return { updateArtifactStates, setIcStatus };
}
