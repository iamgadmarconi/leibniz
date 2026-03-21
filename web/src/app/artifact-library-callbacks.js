import { setMiniStatus } from "./artifact-ui-state.js";
import { ARTIFACT_TYPES } from "./types.js";

const T = ARTIFACT_TYPES;

function artifactOverlayKey(type, id) {
  return `${type}:${id}`;
}

/**
 * Build the callback handlers passed to createArtifactLibraryController.
 * Uses a handler-registry pattern: each artifact type registers its own
 * show/hide/refresh handlers, eliminating the if/else dispatch chains.
 */
export function buildArtifactLibraryCallbacks(ctx) {
  const { getActions, getRunIcGeneration, getOpenWorkflowArtifactPanel } = ctx;

  function syncLibrationArtifactContext(systemId) {
    const normalized = String(systemId || "").trim();
    if (!normalized) return;
    ctx.form.setCentralBody(normalized);
    const simulationController = ctx.getSimulationController();
    const systemSpec = simulationController?.getCr3bpSystemSpec?.(normalized);
    const primary = typeof systemSpec?.primary === "string" ? systemSpec.primary : "";
    if (primary) ctx.form.setFrameBody(primary);
  }

  function refreshOverlayFlagsFromLibrary() {
    ctx.overlays.refreshFlagsFromLibrary();
    ctx.librationController.setVisible(ctx.artifacts.isAnyVisible(T.LIBRATION_POINTS));
  }

  function syncOrbitSeedToWorkflow(seedRequest) {
    if (!seedRequest || typeof seedRequest !== "object") return;
    if (ctx.els.workflowOrbitFamilyEl && typeof seedRequest.family === "string") {
      ctx.els.workflowOrbitFamilyEl.value = String(seedRequest.family).toLowerCase();
    }
    if (ctx.els.workflowOrbitLibrationPointEl && seedRequest.libration_point != null) {
      ctx.els.workflowOrbitLibrationPointEl.value = String(seedRequest.libration_point);
    }
    if (ctx.els.workflowOrbitZenithEl && typeof seedRequest.zenith === "string") {
      ctx.els.workflowOrbitZenithEl.value = String(seedRequest.zenith).toLowerCase();
    }
    const numFields = [
      ["workflowOrbitAmplitudeXEl", "amplitude_x"],
      ["workflowOrbitAmplitudeYEl", "amplitude_y"],
      ["workflowOrbitAmplitudeZEl", "amplitude_z"],
      ["workflowOrbitTargetJacobiEl", "target_jacobi"],
      ["workflowOrbitPhiEl", "phi"],
      ["workflowOrbitPsiEl", "psi"],
    ];
    for (const [elKey, param] of numFields) {
      if (ctx.els[elKey] && Number.isFinite(Number(seedRequest[param]))) {
        ctx.els[elKey].value = String(Number(seedRequest[param]));
      }
    }
    ctx.els.workflowOrbitFamilyEl?.dispatchEvent(new Event("change", { bubbles: true }));
  }

  // ── Show handlers (per artifact type) ──────────────────────────────

  const showHandlers = {
    [T.ORBIT_FAMILY](item, payload) {
      ctx.scene.setCr3bpOrbitFamily(payload.trajectories || [], artifactOverlayKey("family", item.id));
      return null;
    },
    [T.ORBIT](item, payload) {
      ctx.scene.setCr3bpOrbit(payload.states || [], artifactOverlayKey("orbit", item.id));
      return null;
    },
    [T.MANIFOLD](item, payload) {
      ctx.scene.setCr3bpManifold(payload.trajectories || [], artifactOverlayKey("manifold", item.id));
      return null;
    },
    async [T.TRANSFER_ARC](item, payload) {
      if (payload?.body_ephemeris && Array.isArray(payload?.times)) {
        await ctx.scene.previewBodyEphemeris(payload.body_ephemeris, payload.times, payload.departure_epoch || "");
      }
      ctx.scene.setTransferArc(payload?.states || [], artifactOverlayKey("transfer", item.id));
      return null;
    },
    async [T.MGADSM_TRAJECTORY](item, payload) {
      if (payload?.body_ephemeris && Array.isArray(payload?.times)) {
        await ctx.scene.previewBodyEphemeris(payload.body_ephemeris, payload.times, payload.launch_epoch_utc || "");
      }
      ctx.scene.setMgadsmTrajectoryArc(payload, artifactOverlayKey("transfer", item.id));
      return { exclusiveType: T.MGADSM_TRAJECTORY };
    },
    async [T.MGADSM_SOLUTION](_item, payload) {
      await getActions().restoreMgadsmSolutionArtifact?.(payload);
      return null;
    },
    async [T.LIBRATION_POINTS](item, payload) {
      const frameController = ctx.getFrameController();
      const systemId = String(item.params?.system || item.label || "").trim();
      syncLibrationArtifactContext(systemId);
      if (ctx.els.modelSelectEl.value !== "cr3bp") {
        ctx.librationController.setStatus("Libration points are available only for CR3BP.", true);
        ctx.updateArtifactStates();
        return null;
      }
      if (ctx.form.getFrameType() !== "cr3bp_rotating") {
        ctx.els.frameSelectEl.value = "cr3bp_rotating";
        if (frameController) await frameController.handleFrameSelectChange();
      }
      const points = Array.isArray(payload.points) ? payload.points : [];
      if (points.length === 0) {
        await ctx.artifacts.refreshArtifactById(item.id);
        return null;
      }
      ctx.scene.setLibrationPoints(points);
      ctx.librationController.setVisible(true);
      ctx.librationController.setStatus(`Displayed ${systemId || item.label} L1-L5 overlay.`);
      return { exclusiveType: T.LIBRATION_POINTS };
    },
    async [T.POINCARE_MAP](item, payload) {
      ctx.overlays.setPoincareData(payload);
      await ctx.overlays.showPoincareMapPanel();
      ctx.overlays.setVisiblePoincareArtifactId(item.id);
      return { exclusiveType: T.POINCARE_MAP };
    },
    async [T.HETEROCLINIC_MAP](_item, payload) {
      ctx.overlays.setHeteroclinicData(payload);
      await ctx.overlays.showHeteroclinicMapPanel();
      return { exclusiveType: T.HETEROCLINIC_MAP };
    },
    async [T.CENTER_MANIFOLD](_item, payload) {
      const cm = payload?.center_manifold || payload;
      ctx.overlays.setCenterData(payload);
      await ctx.plot.renderWorkflowPanel({
        title: `Center manifold coefficients (L${cm.libration_point})`,
        xLabel: "x", yLabel: "y",
        points: [],
        coefficients: cm?.coefficients || [],
      });
      ctx.plot.activateWorkflowTab();
      return null;
    },
    [T.INITIAL_CONDITION](_item, payload) {
      if (!Array.isArray(payload.seed_state)) return null;
      ctx.form.setInitialState(payload.seed_state.map((v) => Number(v).toPrecision(16)).join(", "));
      ctx.state.icGenerated = true;
      ctx.setIcStatus("Artifact seed state loaded into initial conditions.");
      return null;
    },
  };

  // ── Hide handlers (per artifact type) ──────────────────────────────

  const hideHandlers = {
    [T.ORBIT_FAMILY](item) { ctx.scene.clearCr3bpOrbitFamilyOverlay(artifactOverlayKey("family", item.id)); },
    [T.ORBIT](item) { ctx.scene.clearCr3bpOrbitOverlay(artifactOverlayKey("orbit", item.id)); },
    [T.MANIFOLD](item) { ctx.scene.clearCr3bpManifoldOverlay(artifactOverlayKey("manifold", item.id)); },
    [T.TRANSFER_ARC](item) { ctx.scene.clearTransferArcOverlay(artifactOverlayKey("transfer", item.id)); },
    [T.MGADSM_TRAJECTORY](item) { ctx.scene.clearTransferArcOverlay(artifactOverlayKey("transfer", item.id)); },
    [T.LIBRATION_POINTS]() { ctx.librationController.clearOverlay(); },
    [T.POINCARE_MAP](item) {
      if (ctx.overlays.getVisiblePoincareArtifactId() === item.id) {
        void ctx.overlays.hidePoincareMapPanel();
        ctx.overlays.setVisiblePoincareArtifactId(null);
      }
    },
    [T.HETEROCLINIC_MAP]() { void ctx.overlays.hideHeteroclinicMapPanel(); },
    [T.CENTER_MANIFOLD]() {
      void ctx.plot.renderWorkflowPanel({ title: "Workflow plot", xLabel: "x", yLabel: "y", points: [] });
    },
  };

  // ── Refresh handlers (per artifact type) ───────────────────────────

  const refreshHandlers = {
    async [T.ORBIT_FAMILY](item) { await getActions().generateOrbitFamilyArtifact({ requestOverride: item.params, artifactId: item.id }); },
    async [T.ORBIT](item) { await getActions().computeOrbitArtifact({ requestOverride: item.params, artifactId: item.id }); },
    async [T.TRANSFER_ARC](item) { await getActions().computeLambertTransferArtifact({ requestOverride: item.params, artifactId: item.id }); },
    async [T.MGADSM_SOLUTION](item) { await getActions().restoreMgadsmSolutionArtifact?.(ctx.artifacts.getPayloadById(item.id)); },
    async [T.MGADSM_TRAJECTORY](item) {
      const payload = ctx.artifacts.getPayloadById(item.id);
      await getActions().propagateAndRenderMgadsmSolution?.({
        requestOverride: item.params, artifactId: item.id,
        solutionOverride: payload?.solution, sequenceOverride: item.params?.sequence,
      });
    },
    async [T.MANIFOLD](item) { await getActions().computeManifoldArtifact({ requestOverride: item.params, artifactId: item.id }); },
    async [T.CENTER_MANIFOLD](item) { await getActions().computeCenterManifoldArtifact({ requestOverride: item.params, artifactId: item.id }); },
    async [T.POINCARE_MAP](item) { await getActions().computePoincareMapArtifact({ requestOverride: item.params, artifactId: item.id }); },
    async [T.HETEROCLINIC_MAP](item) { await getActions().computeHeteroclinicWorkflow({ requestOverride: item.params, artifactId: item.id }); },
    async [T.LIBRATION_POINTS](item) { await ctx.librationController.showOverlay({ systemOverride: item.params.system, artifactId: item.id }); },
    async [T.INITIAL_CONDITION](item) { await getRunIcGeneration()({ requestOverride: item.params, artifactId: item.id }); },
  };

  // ── Action specs (per artifact type) ───────────────────────────────

  const actionSpecHandlers = {
    [T.MGADSM_SOLUTION](_item, payload) {
      const enabled = !!(payload?.solution && Array.isArray(payload?.sequence));
      return [
        { action: "seed-mgadsm-solution", label: "Seed Simulation", disabled: !enabled },
        { action: "run-mgadsm-solution", label: "Render Trajectory", disabled: !enabled },
      ];
    },
    [T.ORBIT](item, payload) {
      const hasSeedRequest =
        (item?.params?.seed_request && typeof item.params.seed_request === "object")
        || (payload?.seed_request && typeof payload.seed_request === "object");
      return [{ action: "create-manifold", label: "Configure manifold", disabled: !hasSeedRequest }];
    },
  };

  // ── Custom action handlers ─────────────────────────────────────────

  const artifactActionHandlers = {
    async "seed-mgadsm-solution"(_item, payload) {
      const actions = getActions();
      await actions.restoreMgadsmSolutionArtifact?.(payload);
      await actions.seedMgadsmSolutionToSimulation?.({
        solutionOverride: payload?.solution,
        sequenceOverride: payload?.sequence,
      });
    },
    async "run-mgadsm-solution"(_item, payload) {
      const actions = getActions();
      await actions.restoreMgadsmSolutionArtifact?.(payload);
      await actions.propagateAndRenderMgadsmSolution?.({
        solutionOverride: payload?.solution,
        sequenceOverride: payload?.sequence,
      });
    },
    async "create-manifold"(item, payload) {
      const seedRequest = item?.params?.seed_request && typeof item.params.seed_request === "object"
        ? item.params.seed_request
        : payload?.seed_request;
      if (!seedRequest || typeof seedRequest !== "object") {
        throw new Error("Orbit artifact is missing its seed request.");
      }
      syncLibrationArtifactContext(seedRequest.system);
      syncOrbitSeedToWorkflow(seedRequest);
      ctx.overlays.setOrbitData({
        ...(payload && typeof payload === "object" ? payload : {}),
        seed_request: seedRequest,
      });
      setMiniStatus(ctx.els.workflowArtifactOrbitStatusEl, `Loaded orbit artifact ${item.label} into workflow.`);
      setMiniStatus(ctx.els.workflowArtifactManifoldStatusEl, "Adjust manifold options, then click Compute.");
      ctx.updateArtifactStates();
      getOpenWorkflowArtifactPanel?.()?.({ menuGroup: "orbit", tabId: "manifold" });
    },
  };

  // ── Assembled callbacks ────────────────────────────────────────────

  const callbacks = {
    onShowArtifact: async ({ item, payload }) => {
      const handler = showHandlers[item.type];
      return handler ? handler(item, payload) : null;
    },
    onHideArtifact: ({ item }) => {
      const handler = hideHandlers[item.type];
      if (handler) handler(item);
    },
    onRefreshArtifact: async ({ item }) => {
      const handler = refreshHandlers[item.type];
      if (handler) await handler(item);
    },
    onLibraryChanged: () => {
      refreshOverlayFlagsFromLibrary();
      ctx.updateArtifactStates();
    },
  };

  function getArtifactActionSpecs(item, payload) {
    const handler = actionSpecHandlers[item?.type];
    return handler ? handler(item, payload) : [];
  }

  async function onArtifactAction({ action, item, payload }) {
    const handler = artifactActionHandlers[action];
    if (handler) await handler(item, payload);
  }

  return { callbacks, refreshOverlayFlagsFromLibrary, getArtifactActionSpecs, onArtifactAction };
}
