/**
 * Bind all workflow artifact button event listeners.
 * Extracted from bootstrap to keep the orchestrator lean.
 */
export function bindArtifactButtons(config) {
  const {
    elements,
    actions,
    overlays,
    librationController,
    artifactLibraryController,
    appendWorkflowLog,
    setMiniStatus,
    updateArtifactStates,
    runIcGeneration,
    setIcStatus,
  } = config;

  const {
    workflowArtifactIcGenerateBtn,
    workflowArtifactIcRefreshBtn,
    workflowArtifactIcClearBtn,
    workflowArtifactLibrationShowBtn,
    workflowArtifactLibrationHideBtn,
    workflowArtifactLibrationRefreshBtn,
    workflowArtifactLibrationClearBtn,
    workflowArtifactFamilyGenerateBtn,
    workflowArtifactFamilyShowBtn,
    workflowArtifactFamilyHideBtn,
    workflowArtifactFamilyRefreshBtn,
    workflowArtifactFamilyClearBtn,
    workflowArtifactOrbitComputeBtn,
    workflowArtifactOrbitShowBtn,
    workflowArtifactOrbitHideBtn,
    workflowArtifactOrbitRefreshBtn,
    workflowArtifactOrbitClearBtn,
    workflowArtifactManifoldComputeBtn,
    workflowArtifactManifoldShowBtn,
    workflowArtifactManifoldHideBtn,
    workflowArtifactManifoldRefreshBtn,
    workflowArtifactManifoldClearBtn,
    workflowArtifactCenterComputeBtn,
    workflowArtifactCenterRefreshBtn,
    workflowArtifactCenterClearBtn,
    workflowArtifactPoincareComputeBtn,
    workflowArtifactPoincareShowBtn,
    workflowArtifactPoincareHideBtn,
    workflowArtifactPoincareRefreshBtn,
    workflowArtifactPoincareClearBtn,
    workflowArtifactHeteroclinicComputeBtn,
    workflowArtifactHeteroclinicShowBtn,
    workflowArtifactHeteroclinicHideBtn,
    workflowArtifactHeteroclinicRefreshBtn,
    workflowArtifactHeteroclinicClearBtn,
    workflowArtifactFamilyStatusEl,
    workflowArtifactOrbitStatusEl,
    workflowArtifactManifoldStatusEl,
    workflowArtifactCenterStatusEl,
    workflowArtifactPoincareStatusEl,
    workflowArtifactHeteroclinicStatusEl,
    workflowLogStreamEl,
    workflowLogClearBtn,
  } = elements;

  const {
    generateOrbitFamilyArtifact,
    computeOrbitArtifact,
    computeManifoldArtifact,
    computeCenterManifoldArtifact,
    computePoincareMapArtifact,
    computeHeteroclinicWorkflow,
  } = actions;

  function catchAndStatus(statusEl, label, promise) {
    return promise.catch((error) => {
      const msg = error instanceof Error ? error.message : String(error);
      if (label) appendWorkflowLog(`${label} error: ${msg}`);
      setMiniStatus(statusEl, msg, true);
    });
  }

  // IC buttons
  if (workflowArtifactIcGenerateBtn) {
    workflowArtifactIcGenerateBtn.addEventListener("click", () => void runIcGeneration().catch(() => {}));
  }
  if (workflowArtifactIcRefreshBtn) {
    workflowArtifactIcRefreshBtn.addEventListener("click", () => void runIcGeneration().catch(() => {}));
  }
  if (workflowArtifactIcClearBtn) {
    workflowArtifactIcClearBtn.addEventListener("click", () => {
      config.clearIcState();
      setIcStatus("");
      updateArtifactStates();
    });
  }

  // Libration buttons
  if (workflowArtifactLibrationShowBtn) {
    workflowArtifactLibrationShowBtn.addEventListener("click", () => {
      void librationController.showCurrentSystem({ artifactIdForSystem: artifactLibraryController.librationArtifactId }).catch((error) => {
        librationController.setStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactLibrationHideBtn) {
    workflowArtifactLibrationHideBtn.addEventListener("click", () => librationController.clearOverlay());
  }
  if (workflowArtifactLibrationRefreshBtn) {
    workflowArtifactLibrationRefreshBtn.addEventListener("click", () => {
      void librationController.showCurrentSystem({
        artifactIdForSystem: artifactLibraryController.librationArtifactId,
        forceRefresh: true,
      }).catch((error) => {
        librationController.setStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactLibrationClearBtn) {
    workflowArtifactLibrationClearBtn.addEventListener("click", () => librationController.clearOverlay());
  }

  // Orbit Family buttons
  if (workflowArtifactFamilyGenerateBtn) {
    workflowArtifactFamilyGenerateBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactFamilyStatusEl, null, generateOrbitFamilyArtifact());
    });
  }
  if (workflowArtifactFamilyShowBtn) {
    workflowArtifactFamilyShowBtn.addEventListener("click", () => overlays.showOrbitFamilyOverlay());
  }
  if (workflowArtifactFamilyHideBtn) {
    workflowArtifactFamilyHideBtn.addEventListener("click", () => overlays.clearOrbitFamilyOverlay());
  }
  if (workflowArtifactFamilyRefreshBtn) {
    workflowArtifactFamilyRefreshBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactFamilyStatusEl, null, generateOrbitFamilyArtifact());
    });
  }
  if (workflowArtifactFamilyClearBtn) {
    workflowArtifactFamilyClearBtn.addEventListener("click", () => overlays.clearOrbitFamilyData());
  }

  // Orbit buttons
  if (workflowArtifactOrbitComputeBtn) {
    workflowArtifactOrbitComputeBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactOrbitStatusEl, null, computeOrbitArtifact());
    });
  }
  if (workflowArtifactOrbitShowBtn) {
    workflowArtifactOrbitShowBtn.addEventListener("click", () => overlays.showOrbitOverlay());
  }
  if (workflowArtifactOrbitHideBtn) {
    workflowArtifactOrbitHideBtn.addEventListener("click", () => overlays.clearOrbitOverlay());
  }
  if (workflowArtifactOrbitRefreshBtn) {
    workflowArtifactOrbitRefreshBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactOrbitStatusEl, null, computeOrbitArtifact());
    });
  }
  if (workflowArtifactOrbitClearBtn) {
    workflowArtifactOrbitClearBtn.addEventListener("click", () => overlays.clearOrbitData());
  }

  // Manifold buttons
  if (workflowArtifactManifoldComputeBtn) {
    workflowArtifactManifoldComputeBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactManifoldStatusEl, null, computeManifoldArtifact());
    });
  }
  if (workflowArtifactManifoldShowBtn) {
    workflowArtifactManifoldShowBtn.addEventListener("click", () => overlays.showManifoldOverlay());
  }
  if (workflowArtifactManifoldHideBtn) {
    workflowArtifactManifoldHideBtn.addEventListener("click", () => overlays.clearManifoldOverlay());
  }
  if (workflowArtifactManifoldRefreshBtn) {
    workflowArtifactManifoldRefreshBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactManifoldStatusEl, null, computeManifoldArtifact());
    });
  }
  if (workflowArtifactManifoldClearBtn) {
    workflowArtifactManifoldClearBtn.addEventListener("click", () => overlays.clearManifoldData());
  }

  // Center Manifold buttons
  if (workflowArtifactCenterComputeBtn) {
    workflowArtifactCenterComputeBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactCenterStatusEl, "Center Manifold", computeCenterManifoldArtifact());
    });
  }
  if (workflowArtifactCenterRefreshBtn) {
    workflowArtifactCenterRefreshBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactCenterStatusEl, "Center Manifold", computeCenterManifoldArtifact());
    });
  }
  if (workflowArtifactCenterClearBtn) {
    workflowArtifactCenterClearBtn.addEventListener("click", () => {
      overlays.setCenterData(null);
      setMiniStatus(workflowArtifactCenterStatusEl, "");
      updateArtifactStates();
    });
  }

  // Poincare Map buttons
  if (workflowArtifactPoincareComputeBtn) {
    workflowArtifactPoincareComputeBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactPoincareStatusEl, "Poincare Map", computePoincareMapArtifact());
    });
  }
  if (workflowArtifactPoincareShowBtn) {
    workflowArtifactPoincareShowBtn.addEventListener("click", () => overlays.showPoincareMapPanel());
  }
  if (workflowArtifactPoincareHideBtn) {
    workflowArtifactPoincareHideBtn.addEventListener("click", () => overlays.hidePoincareMapPanel());
  }
  if (workflowArtifactPoincareRefreshBtn) {
    workflowArtifactPoincareRefreshBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactPoincareStatusEl, "Poincare Map", computePoincareMapArtifact());
    });
  }
  if (workflowArtifactPoincareClearBtn) {
    workflowArtifactPoincareClearBtn.addEventListener("click", () => overlays.clearPoincareMapData());
  }

  // Heteroclinic buttons
  if (workflowArtifactHeteroclinicComputeBtn) {
    workflowArtifactHeteroclinicComputeBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactHeteroclinicStatusEl, "Heteroclinic", computeHeteroclinicWorkflow());
    });
  }
  if (workflowArtifactHeteroclinicShowBtn) {
    workflowArtifactHeteroclinicShowBtn.addEventListener("click", () => overlays.showHeteroclinicMapPanel());
  }
  if (workflowArtifactHeteroclinicHideBtn) {
    workflowArtifactHeteroclinicHideBtn.addEventListener("click", () => overlays.hideHeteroclinicMapPanel());
  }
  if (workflowArtifactHeteroclinicRefreshBtn) {
    workflowArtifactHeteroclinicRefreshBtn.addEventListener("click", () => {
      void catchAndStatus(workflowArtifactHeteroclinicStatusEl, "Heteroclinic", computeHeteroclinicWorkflow());
    });
  }
  if (workflowArtifactHeteroclinicClearBtn) {
    workflowArtifactHeteroclinicClearBtn.addEventListener("click", () => overlays.clearHeteroclinicData());
  }

  // Log clear
  if (workflowLogClearBtn) {
    workflowLogClearBtn.addEventListener("click", () => {
      if (workflowLogStreamEl) workflowLogStreamEl.innerHTML = "";
    });
  }
}
