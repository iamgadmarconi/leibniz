/**
 * Declarative artifact button binding.
 * Replaces the 252-line repetitive addEventListener block with a slot-driven approach.
 */
import { errorMessage, swallow } from "../errors.js";

export function bindArtifactButtons(ctx, actions) {
  function catchAndStatus(statusEl, label, promise) {
    return promise.catch((error) => {
      const msg = errorMessage(error);
      if (label) ctx.logger.append(`${label} error: ${msg}`);
      ctx.setMiniStatus(statusEl, msg, true);
    });
  }

  function bindSlot({ prefix, compute, show, hide, clear, computeSuffix = "ComputeBtn" }) {
    const computeBtn = ctx.els[`workflowArtifact${prefix}${computeSuffix}`];
    const showBtn = ctx.els[`workflowArtifact${prefix}ShowBtn`];
    const hideBtn = ctx.els[`workflowArtifact${prefix}HideBtn`];
    const refreshBtn = ctx.els[`workflowArtifact${prefix}RefreshBtn`];
    const clearBtn = ctx.els[`workflowArtifact${prefix}ClearBtn`];
    const statusEl = ctx.els[`workflowArtifact${prefix}StatusEl`];

    if (computeBtn && compute) {
      computeBtn.addEventListener("click", () => void catchAndStatus(statusEl, null, compute()));
    }
    if (showBtn && show) {
      showBtn.addEventListener("click", () => ctx.overlays[show]());
    }
    if (hideBtn && hide) {
      hideBtn.addEventListener("click", () => ctx.overlays[hide]());
    }
    if (refreshBtn && compute) {
      refreshBtn.addEventListener("click", () => void catchAndStatus(statusEl, null, compute()));
    }
    if (clearBtn && clear) {
      clearBtn.addEventListener("click", () => ctx.overlays[clear]());
    }
  }

  // Standard slots with compute/show/hide/refresh/clear
  const SLOTS = [
    { prefix: "Orbit", compute: actions.computeOrbitArtifact, show: "showOrbitOverlay", hide: "clearOrbitOverlay", clear: "clearOrbitData" },
    { prefix: "Family", compute: actions.generateOrbitFamilyArtifact, show: "showOrbitFamilyOverlay", hide: "clearOrbitFamilyOverlay", clear: "clearOrbitFamilyData", computeSuffix: "GenerateBtn" },
    { prefix: "Manifold", compute: actions.computeManifoldArtifact, show: "showManifoldOverlay", hide: "clearManifoldOverlay", clear: "clearManifoldData" },
    { prefix: "Poincare", compute: actions.computePoincareMapArtifact, show: "showPoincareMapPanel", hide: "hidePoincareMapPanel", clear: "clearPoincareMapData" },
    { prefix: "Heteroclinic", compute: actions.computeHeteroclinicWorkflow, show: "showHeteroclinicMapPanel", hide: "hideHeteroclinicMapPanel", clear: "clearHeteroclinicData" },
  ];

  for (const slot of SLOTS) bindSlot(slot);

  // Center manifold — compute/refresh/clear only (no show/hide)
  bindCenterButtons(ctx, actions);

  // IC — generate/refresh/clear (no show/hide)
  bindIcButtons(ctx, actions);

  // Libration — show/hide/refresh/clear (no compute)
  bindLibrationButtons(ctx);

  // Log clear
  bindLogClear(ctx);
}

function bindCenterButtons(ctx, actions) {
  const statusEl = ctx.els.workflowArtifactCenterStatusEl;

  function catchCenter(promise) {
    return promise.catch((error) => {
      const msg = error instanceof Error ? error.message : String(error);
      ctx.logger.append(`Center Manifold error: ${msg}`);
      ctx.setMiniStatus(statusEl, msg, true);
    });
  }

  if (ctx.els.workflowArtifactCenterComputeBtn) {
    ctx.els.workflowArtifactCenterComputeBtn.addEventListener("click", () => {
      void catchCenter(actions.computeCenterManifoldArtifact());
    });
  }
  if (ctx.els.workflowArtifactCenterRefreshBtn) {
    ctx.els.workflowArtifactCenterRefreshBtn.addEventListener("click", () => {
      void catchCenter(actions.computeCenterManifoldArtifact());
    });
  }
  if (ctx.els.workflowArtifactCenterClearBtn) {
    ctx.els.workflowArtifactCenterClearBtn.addEventListener("click", () => {
      ctx.overlays.setCenterData(null);
      ctx.setMiniStatus(statusEl, "");
      ctx.updateArtifactStates();
    });
  }
}

function bindIcButtons(ctx, actions) {
  const { runIcGeneration } = actions;

  if (ctx.els.workflowArtifactIcGenerateBtn) {
    ctx.els.workflowArtifactIcGenerateBtn.addEventListener("click", () => void runIcGeneration().catch(swallow));
  }
  if (ctx.els.workflowArtifactIcRefreshBtn) {
    ctx.els.workflowArtifactIcRefreshBtn.addEventListener("click", () => void runIcGeneration().catch(swallow));
  }
  if (ctx.els.workflowArtifactIcClearBtn) {
    ctx.els.workflowArtifactIcClearBtn.addEventListener("click", () => {
      ctx.state.icGenerated = false;
      ctx.setIcStatus("");
      ctx.updateArtifactStates();
    });
  }
}

function bindLibrationButtons(ctx) {
  const lc = ctx.librationController;
  const getLibId = () => ctx.artifacts.librationArtifactId;

  if (ctx.els.workflowArtifactLibrationShowBtn) {
    ctx.els.workflowArtifactLibrationShowBtn.addEventListener("click", () => {
      void lc.showCurrentSystem({ artifactIdForSystem: getLibId() }).catch((error) => {
        lc.setStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (ctx.els.workflowArtifactLibrationHideBtn) {
    ctx.els.workflowArtifactLibrationHideBtn.addEventListener("click", () => lc.clearOverlay());
  }
  if (ctx.els.workflowArtifactLibrationRefreshBtn) {
    ctx.els.workflowArtifactLibrationRefreshBtn.addEventListener("click", () => {
      void lc.showCurrentSystem({ artifactIdForSystem: getLibId(), forceRefresh: true }).catch((error) => {
        lc.setStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (ctx.els.workflowArtifactLibrationClearBtn) {
    ctx.els.workflowArtifactLibrationClearBtn.addEventListener("click", () => lc.clearOverlay());
  }
}

function bindLogClear(ctx) {
  if (ctx.els.workflowLogClearBtn) {
    ctx.els.workflowLogClearBtn.addEventListener("click", () => {
      if (ctx.els.workflowLogStreamEl) ctx.els.workflowLogStreamEl.innerHTML = "";
    });
  }
}
