export function setMiniStatus(el, text, isError = false) {
  if (!el) return;
  el.textContent = text || "";
  el.style.color = isError ? "var(--danger)" : "var(--muted)";
}

function setArtifactState(el, text, isActive = false) {
  if (!el) return;
  el.textContent = text;
  el.classList.toggle("active", isActive);
}

export function createArtifactUISync({ els, state, overlays, librationController, artifactLibraryController }) {
  function setIcStatus(text, isError = false) {
    if (!els.cr3bpIcStatusEl) return;
    els.cr3bpIcStatusEl.textContent = text || "";
    els.cr3bpIcStatusEl.style.color = isError ? "var(--danger)" : "var(--muted)";
  }

  function updateArtifactStates() {
    const s = overlays.getState();

    setArtifactState(
      els.workflowArtifactIcStateEl,
      state.icGenerating ? "Generating..." : (state.icGenerated ? "Generated" : "Not generated"),
      state.icGenerating || state.icGenerated,
    );
    setArtifactState(
      els.workflowArtifactLibrationStateEl,
      librationController.isLoading() ? "Loading..." : (librationController.isVisible() ? "Visible" : "Hidden"),
      librationController.isLoading() || librationController.isVisible(),
    );

    if (els.workflowArtifactIcGenerateBtn) els.workflowArtifactIcGenerateBtn.disabled = state.icGenerating;
    if (els.workflowArtifactIcRefreshBtn) els.workflowArtifactIcRefreshBtn.disabled = state.icGenerating || !state.icGenerated;
    if (els.workflowArtifactIcClearBtn) els.workflowArtifactIcClearBtn.disabled = state.icGenerating || !state.icGenerated;
    if (els.workflowArtifactLibrationShowBtn) els.workflowArtifactLibrationShowBtn.disabled = librationController.isLoading() || librationController.isVisible();
    if (els.workflowArtifactLibrationHideBtn) els.workflowArtifactLibrationHideBtn.disabled = librationController.isLoading() || !librationController.isVisible();
    if (els.workflowArtifactLibrationRefreshBtn) els.workflowArtifactLibrationRefreshBtn.disabled = librationController.isLoading() || !librationController.isVisible();
    if (els.workflowArtifactLibrationClearBtn) els.workflowArtifactLibrationClearBtn.disabled = librationController.isLoading() || !librationController.isVisible();

    const hasFamily = Array.isArray(s.orbitFamilyData?.trajectories) && s.orbitFamilyData.trajectories.length > 0;
    const hasOrbit = Array.isArray(s.orbitData?.states) && s.orbitData.states.length > 1;
    const hasOrbitSeed = s.orbitData?.seed_request && typeof s.orbitData.seed_request === "object";

    setArtifactState(
      els.workflowArtifactOrbitStateEl,
      state.orbitComputing
        ? "Computing..."
        : (hasOrbit ? (s.orbitVisible ? "Visible" : "Computed") : "Not computed"),
      state.orbitComputing || hasOrbit,
    );
    if (els.workflowArtifactOrbitComputeBtn) els.workflowArtifactOrbitComputeBtn.disabled = state.orbitComputing;
    if (els.workflowArtifactOrbitShowBtn) els.workflowArtifactOrbitShowBtn.disabled = state.orbitComputing || !hasOrbit || s.orbitVisible;
    if (els.workflowArtifactOrbitHideBtn) els.workflowArtifactOrbitHideBtn.disabled = state.orbitComputing || !s.orbitVisible;
    if (els.workflowArtifactOrbitRefreshBtn) els.workflowArtifactOrbitRefreshBtn.disabled = state.orbitComputing || !hasOrbit;
    if (els.workflowArtifactOrbitClearBtn) els.workflowArtifactOrbitClearBtn.disabled = state.orbitComputing || !hasOrbit;

    setArtifactState(
      els.workflowArtifactFamilyStateEl,
      state.familyGenerating
        ? "Generating..."
        : (hasFamily ? (s.orbitFamilyVisible ? "Visible" : "Generated") : "Not generated"),
      state.familyGenerating || hasFamily,
    );
    if (els.workflowArtifactFamilyGenerateBtn) els.workflowArtifactFamilyGenerateBtn.disabled = state.familyGenerating || !hasOrbit;
    if (els.workflowArtifactFamilyShowBtn) els.workflowArtifactFamilyShowBtn.disabled = state.familyGenerating || !hasFamily || s.orbitFamilyVisible;
    if (els.workflowArtifactFamilyHideBtn) els.workflowArtifactFamilyHideBtn.disabled = state.familyGenerating || !s.orbitFamilyVisible;
    if (els.workflowArtifactFamilyRefreshBtn) els.workflowArtifactFamilyRefreshBtn.disabled = state.familyGenerating || !hasFamily || !hasOrbit;
    if (els.workflowArtifactFamilyClearBtn) els.workflowArtifactFamilyClearBtn.disabled = state.familyGenerating || !hasFamily;

    const hasManifold = Array.isArray(s.manifoldData?.trajectories) && s.manifoldData.trajectories.length > 0;
    setArtifactState(
      els.workflowArtifactManifoldStateEl,
      state.manifoldComputing
        ? "Computing..."
        : (hasManifold ? (s.manifoldVisible ? "Visible" : "Computed") : "Not computed"),
      state.manifoldComputing || hasManifold,
    );
    if (els.workflowArtifactManifoldComputeBtn) els.workflowArtifactManifoldComputeBtn.disabled = state.manifoldComputing || !hasOrbitSeed;
    if (els.workflowArtifactManifoldShowBtn) els.workflowArtifactManifoldShowBtn.disabled = state.manifoldComputing || !hasManifold || s.manifoldVisible;
    if (els.workflowArtifactManifoldHideBtn) els.workflowArtifactManifoldHideBtn.disabled = state.manifoldComputing || !s.manifoldVisible;
    if (els.workflowArtifactManifoldRefreshBtn) els.workflowArtifactManifoldRefreshBtn.disabled = state.manifoldComputing || !hasManifold || !hasOrbitSeed;
    if (els.workflowArtifactManifoldClearBtn) els.workflowArtifactManifoldClearBtn.disabled = state.manifoldComputing || !hasManifold;

    const hasCenter = Array.isArray(s.centerData?.seed_state) && s.centerData.seed_state.length === 6;
    setArtifactState(
      els.workflowArtifactCenterStateEl,
      state.centerComputing ? "Computing..." : (hasCenter ? "Computed" : "Not computed"),
      state.centerComputing || hasCenter,
    );
    if (els.workflowArtifactCenterComputeBtn) els.workflowArtifactCenterComputeBtn.disabled = state.centerComputing;
    if (els.workflowArtifactCenterRefreshBtn) els.workflowArtifactCenterRefreshBtn.disabled = state.centerComputing || !hasCenter;
    if (els.workflowArtifactCenterClearBtn) els.workflowArtifactCenterClearBtn.disabled = state.centerComputing || !hasCenter;

    const hasPoincare = Array.isArray(s.poincareData?.points) && s.poincareData.points.length > 0;
    setArtifactState(
      els.workflowArtifactPoincareStateEl,
      state.poincareComputing
        ? "Computing..."
        : (state.poincareLiftInProgress
          ? "Lifting..."
          : (hasPoincare ? (s.poincareVisible ? "Visible" : "Computed") : "Not computed")),
      state.poincareComputing || state.poincareLiftInProgress || hasPoincare,
    );
    if (els.workflowArtifactPoincareComputeBtn) {
      els.workflowArtifactPoincareComputeBtn.disabled = state.poincareComputing || state.poincareLiftInProgress;
    }
    if (els.workflowArtifactPoincareShowBtn) {
      els.workflowArtifactPoincareShowBtn.disabled =
        state.poincareComputing || state.poincareLiftInProgress || !hasPoincare || s.poincareVisible;
    }
    if (els.workflowArtifactPoincareHideBtn) {
      els.workflowArtifactPoincareHideBtn.disabled = state.poincareComputing || state.poincareLiftInProgress || !s.poincareVisible;
    }
    if (els.workflowArtifactPoincareRefreshBtn) {
      els.workflowArtifactPoincareRefreshBtn.disabled = state.poincareComputing || state.poincareLiftInProgress || !hasPoincare;
    }
    if (els.workflowArtifactPoincareClearBtn) {
      els.workflowArtifactPoincareClearBtn.disabled = state.poincareComputing || state.poincareLiftInProgress || !hasPoincare;
    }

    const hd = s.heteroclinicData;
    const hasHeteroclinic =
      (Array.isArray(hd?.points_src) && hd.points_src.length > 0) ||
      (Array.isArray(hd?.points_tgt) && hd.points_tgt.length > 0) ||
      (Array.isArray(hd?.connections) && hd.connections.length > 0);
    const manifoldCount = artifactLibraryController.getManifoldArtifactOptions().length;
    const canComputeHeteroclinic = manifoldCount >= 2;
    setArtifactState(
      els.workflowArtifactHeteroclinicStateEl,
      state.heteroclinicComputing
        ? "Computing..."
        : (hasHeteroclinic ? (s.heteroclinicVisible ? "Visible" : "Computed") : "Not computed"),
      state.heteroclinicComputing || hasHeteroclinic,
    );
    if (els.workflowArtifactHeteroclinicComputeBtn) {
      els.workflowArtifactHeteroclinicComputeBtn.disabled = state.heteroclinicComputing || !canComputeHeteroclinic;
    }
    if (els.workflowArtifactHeteroclinicShowBtn) {
      els.workflowArtifactHeteroclinicShowBtn.disabled = state.heteroclinicComputing || !hasHeteroclinic || s.heteroclinicVisible;
    }
    if (els.workflowArtifactHeteroclinicHideBtn) {
      els.workflowArtifactHeteroclinicHideBtn.disabled = state.heteroclinicComputing || !s.heteroclinicVisible;
    }
    if (els.workflowArtifactHeteroclinicRefreshBtn) {
      els.workflowArtifactHeteroclinicRefreshBtn.disabled = state.heteroclinicComputing || !hasHeteroclinic;
    }
    if (els.workflowArtifactHeteroclinicClearBtn) {
      els.workflowArtifactHeteroclinicClearBtn.disabled = state.heteroclinicComputing || !hasHeteroclinic;
    }
    const heteroStatusText = String(els.workflowArtifactHeteroclinicStatusEl?.textContent || "");
    if (!state.heteroclinicComputing && !hasHeteroclinic && !canComputeHeteroclinic) {
      setMiniStatus(els.workflowArtifactHeteroclinicStatusEl, "Create at least two manifold artifacts first.");
    } else if (!state.heteroclinicComputing && canComputeHeteroclinic && heteroStatusText.startsWith("Create at least two manifold artifacts")) {
      setMiniStatus(els.workflowArtifactHeteroclinicStatusEl, "");
    }
  }

  return { updateArtifactStates, setIcStatus };
}
