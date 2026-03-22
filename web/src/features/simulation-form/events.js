function bindManeuverScripting(ctx) {
  ctx.onManeuverInit?.(ctx.root);

  const objectivePanel = ctx.root.getElementById("objectivePanel");
  if (objectivePanel) {
    ctx.onObjectivePanelRender?.(objectivePanel);
    ctx.onObjectiveStateSubscribe?.(() => ctx.onObjectivePanelRender?.(objectivePanel));
  }
}

function bindNonPerturbationToggles(ctx) {
  const optional = ctx.elements.optional;

  // Diagnostics toggle — delegated to PropagatorController if available
  if (ctx.controllers?.propagator) {
    ctx.controllers.propagator.bindEvents();
  } else if (optional.accelDiagnosticsEnabled && optional.accelDiagnosticsParams) {
    const syncAccelDiagnostics = () => {
      optional.accelDiagnosticsParams.style.display =
        optional.accelDiagnosticsEnabled.checked ? "block" : "none";
    };
    optional.accelDiagnosticsEnabled.onchange = syncAccelDiagnostics;
    syncAccelDiagnostics();
  }

  // Perturbation toggles are now handled per-body in the perturbations controller.
  // Only ephemeris extras and ground station toggles remain here.
  if (optional.renderAsteroids) {
    optional.renderAsteroids.onchange = () => {
      ctx.setExtraToggleState?.("render", optional.renderAsteroids.checked);
      void ctx.refreshEphemerisPreview?.();
    };
  }
  if (optional.renderComets) {
    optional.renderComets.onchange = () => {
      ctx.setExtraToggleState?.("renderComets", optional.renderComets.checked);
      void ctx.refreshEphemerisPreview?.();
    };
  }
  if (optional.includeAsteroidPhysics) {
    optional.includeAsteroidPhysics.onchange = () => {
      ctx.setExtraToggleState?.("includePhysics", optional.includeAsteroidPhysics.checked);
    };
  }
  if (optional.includeCometPhysics) {
    optional.includeCometPhysics.onchange = () => {
      ctx.setExtraToggleState?.("includeCometPhysics", optional.includeCometPhysics.checked);
    };
  }
  if (optional.groundStationsEnabled) {
    optional.groundStationsEnabled.onchange = () => {
      ctx.setExtraToggleState?.("groundStations", optional.groundStationsEnabled.checked);
      ctx.syncGroundStationsTab?.();
      ctx.notifyGroundStationsChanged?.();
    };
    ctx.setExtraToggleState?.("groundStations", optional.groundStationsEnabled.checked);
    ctx.syncGroundStationsTab?.({ activateTab: false });
  }
}

function bindPresetButtons(ctx) {
  const presetContainer =
    ctx.elements.required.presetBtnContainer
    || ctx.root.querySelector('[data-role="presetBtnContainer"]');
  if (!presetContainer) return;
  presetContainer.addEventListener("click", (event) => {
    const button = event.target.closest("button[data-preset]");
    if (!button) return;
    const preset = button.getAttribute("data-preset");
    if (preset) {
      ctx.applyPreset(preset);
    }
  });
}

export function bindSimulationEvents(ctx) {
  const required = ctx.elements.required;
  const optional = ctx.elements.optional;

  required.dynType.onchange = () => ctx.toggleDynType();
  required.modelSelect.onchange = () => ctx.onModelChange();
  required.stateType.onchange = () => ctx.toggleStateType();
  required.centralBody.onchange = () => ctx.onCentralBodyChange();

  if (optional.cr3bpFamily) {
    optional.cr3bpFamily.onchange = () => {
      ctx.syncCr3bpIcControls();
      ctx.setCr3bpIcStatus("");
    };
  }
  if (optional.cr3bpGenerateBtn) {
    optional.cr3bpGenerateBtn.onclick = () => {
      void ctx.generateCr3bpInitialState();
    };
  }

  required.focusSelect.onchange = () => {
    if (required.focusSelect.value) {
      ctx.focusOnBody(required.focusSelect.value);
    }
  };

  if (optional.addObjectBtn) {
    optional.addObjectBtn.onclick = () => ctx.onAddObjectClick?.();
  }

  if (optional.nbodySelectAllBtn) {
    optional.nbodySelectAllBtn.onclick = () => ctx.selectAllBodies?.();
  }
  if (optional.nbodyDeselectAllBtn) {
    optional.nbodyDeselectAllBtn.onclick = () => ctx.deselectAllBodies?.();
  }
  if (optional.nbodySearchInput) {
    optional.nbodySearchInput.oninput = () => ctx.setNbodyFilter?.(optional.nbodySearchInput.value);
  }
  if (optional.nbodyPresetMajorBtn) {
    optional.nbodyPresetMajorBtn.onclick = () => ctx.applyNbodyPreset?.("major");
  }
  if (optional.nbodyPresetInnerBtn) {
    optional.nbodyPresetInnerBtn.onclick = () => ctx.applyNbodyPreset?.("inner");
  }
  if (optional.nbodyPresetOuterBtn) {
    optional.nbodyPresetOuterBtn.onclick = () => ctx.applyNbodyPreset?.("outer");
  }
  if (optional.nbodyPresetSolarBtn) {
    optional.nbodyPresetSolarBtn.onclick = () => ctx.applyNbodyPreset?.("solar");
  }
  if (optional.nbodyAddAsteroidsBtn) {
    optional.nbodyAddAsteroidsBtn.onclick = () => ctx.applyNbodyPreset?.("addAsteroids");
  }

  required.runBtn.onclick = () => {
    void ctx.runSim();
  };

  bindPresetButtons(ctx);
  bindNonPerturbationToggles(ctx);
  bindManeuverScripting(ctx);
}
