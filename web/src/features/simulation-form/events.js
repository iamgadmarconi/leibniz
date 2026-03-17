import { initManeuverUI } from "../../app/maneuver-ui.js";
import { renderObjectivePanel } from "../../app/objective-ui.js";
import { subscribe as subscribeObjective } from "../../app/objective-state.js";

function bindManeuverScripting(ctx) {
  initManeuverUI(ctx.root);

  const objectivePanel = ctx.root.getElementById("objectivePanel");
  if (objectivePanel) {
    renderObjectivePanel(objectivePanel);
    subscribeObjective(() => renderObjectivePanel(objectivePanel));
  }
}

function bindPerturbationToggles(ctx) {
  const optional = ctx.elements.optional;

  function wire(checkbox, panel) {
    if (!checkbox || !panel) return;
    checkbox.onchange = () => {
      panel.style.display = checkbox.checked ? "block" : "none";
    };
  }

  wire(optional.gravityEnabled, optional.gravityParams);
  wire(optional.dragEnabled, optional.dragParams);
  wire(optional.srpEnabled, optional.srpParams);

  if (optional.dragAtmosphere && optional.dragSpaceWeather) {
    const syncDragAtmosphere = () => {
      optional.dragSpaceWeather.style.display =
        optional.dragAtmosphere.value === "nrlmsis21" ? "block" : "none";
    };
    optional.dragAtmosphere.onchange = syncDragAtmosphere;
    syncDragAtmosphere();
  }

  if (optional.accelDiagnosticsEnabled && optional.accelDiagnosticsParams) {
    const syncAccelDiagnostics = () => {
      optional.accelDiagnosticsParams.style.display =
        optional.accelDiagnosticsEnabled.checked ? "block" : "none";
    };
    optional.accelDiagnosticsEnabled.onchange = syncAccelDiagnostics;
    syncAccelDiagnostics();
  }

  if (optional.renderAsteroids) {
    optional.renderAsteroids.onchange = () => {
      ctx.setAsteroidTogglePreference?.("render", optional.renderAsteroids.checked);
      void ctx.refreshEphemerisPreview?.();
    };
  }
  if (optional.renderComets) {
    optional.renderComets.onchange = () => {
      ctx.setAsteroidTogglePreference?.("renderComets", optional.renderComets.checked);
      void ctx.refreshEphemerisPreview?.();
    };
  }
  if (optional.includeAsteroidPhysics) {
    optional.includeAsteroidPhysics.onchange = () => {
      ctx.setAsteroidTogglePreference?.("includePhysics", optional.includeAsteroidPhysics.checked);
    };
  }
  if (optional.includeCometPhysics) {
    optional.includeCometPhysics.onchange = () => {
      ctx.setAsteroidTogglePreference?.("includeCometPhysics", optional.includeCometPhysics.checked);
    };
  }
  if (optional.groundStationsEnabled) {
    optional.groundStationsEnabled.onchange = () => {
      ctx.setAsteroidTogglePreference?.("groundStations", optional.groundStationsEnabled.checked);
      ctx.syncGroundStationsTab?.();
      void ctx.refreshEphemerisPreview?.();
    };
  }
}

function bindPresetButtons(ctx) {
  const presetContainer = ctx.elements.required.presetBtnContainer;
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
  bindPerturbationToggles(ctx);
  bindManeuverScripting(ctx);
}
