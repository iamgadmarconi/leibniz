import { parsePositiveNumber, parseInteger } from "../workflow-state.js";

export function createManifoldWorkflow(ctx) {
  function resolveManifoldSeedRequest(requestOverride, fallbackSeed) {
    if (requestOverride && typeof requestOverride === "object") {
      if (requestOverride.seed_request && typeof requestOverride.seed_request === "object") {
        return { ...requestOverride.seed_request };
      }
      return { ...requestOverride };
    }
    return { ...fallbackSeed };
  }

  async function computeManifoldArtifact({ requestOverride = null, artifactId = null } = {}) {
    ctx.state.manifoldComputing = true;
    ctx.updateArtifactStates();
    try {
      const activeOrbitSeedRequest = ctx.overlays.getOrbitData()?.seed_request;
      const seedReq = activeOrbitSeedRequest && typeof activeOrbitSeedRequest === "object"
        ? activeOrbitSeedRequest
        : ctx.form.buildOrbitSeedRequest();
      const hasOverride = requestOverride && typeof requestOverride === "object" && Object.keys(requestOverride).length > 0;
      if (!hasOverride && !ctx.overlays.getOrbitData()?.seed_request) {
        throw new Error("Compute Orbit first; Manifold is based on the current Orbit seed.");
      }
      const baseSeed = resolveManifoldSeedRequest(requestOverride, seedReq);
      if (String(baseSeed.family || "halo").toLowerCase() === "lissajous") {
        throw new Error("Manifold workflow currently supports halo, lyapunov, and vertical seeds.");
      }
      ctx.setMiniStatus(ctx.els.workflowArtifactManifoldStatusEl, "Computing manifold...");
      const stable = String((requestOverride?.stable ?? ctx.els.workflowManifoldStableEl?.value) || "true") !== "false";
      const direction = String((requestOverride?.direction ?? ctx.els.workflowManifoldDirectionEl?.value) || "positive");
      const numTrajectories = parseInteger(requestOverride?.num_trajectories ?? ctx.els.workflowManifoldNumTrajectoriesEl?.value, 50);
      const step = Number.isFinite(Number(requestOverride?.step))
        ? Number(requestOverride.step)
        : (numTrajectories > 0 ? 1 / numTrajectories : 0.02);
      const eigenvectorIndex = parseInteger(requestOverride?.eigenvector_index ?? ctx.els.workflowManifoldEigenvectorIndexEl?.value, 1);
      const displacement = parsePositiveNumber(requestOverride?.displacement ?? ctx.els.workflowManifoldDisplacementEl?.value, 1e-6);

      const integrationFraction =
        Number(requestOverride?.integration_fraction) ||
        Number(ctx.els.workflowManifoldIntegrationFractionEl?.value) ||
        0.75;
      const propagationSteps = Math.max(
        10,
        parseInteger(requestOverride?.propagation_steps ?? ctx.els.workflowManifoldPropagationStepsEl?.value, 2000) || 2000,
      );
      const branchDurationNd = integrationFraction * 2 * Math.PI;
      const dt =
        Number.isFinite(Number(requestOverride?.dt))
          ? Number(requestOverride.dt)
          : (propagationSteps > 0 ? branchDurationNd / propagationSteps : 1e-3);

      const sidebarIntegrator = ctx.form.getIntegratorConfig();
      const method = hasOverride && requestOverride.method != null ? requestOverride.method : sidebarIntegrator.method;
      const order = hasOverride && requestOverride.order != null ? requestOverride.order : sidebarIntegrator.order;

      ctx.logger.append("Manifold: computation requested");
      const requestOverrideExtras = hasOverride && requestOverride && typeof requestOverride === "object"
        ? { ...requestOverride }
        : {};
      delete requestOverrideExtras.seed_request;
      delete requestOverrideExtras.period_nd;
      const requestPayload = {
        ...baseSeed,
        ...requestOverrideExtras,
        stable,
        direction,
        step,
        integration_fraction: integrationFraction,
        eigenvector_index: eigenvectorIndex,
        displacement,
        dt,
        method,
        order,
        propagation_steps: propagationSteps,
      };
      const data = await ctx.api.fetchCr3bpManifold(requestPayload);
      const manifoldData = data?.manifold || data;
      ctx.overlays.setManifoldData(manifoldData);
      if (Array.isArray(manifoldData?.trajectories) && manifoldData.trajectories.length > 0) {
        ctx.overlays.showManifoldOverlay();
        ctx.artifacts.registerArtifact({
          id: artifactId,
          type: "manifold",
          label: `${String(baseSeed.family || "halo").toLowerCase()} L${baseSeed.libration_point ?? 1} ${stable ? "stable" : "unstable"}`,
          params: requestPayload,
          payload: manifoldData,
          summary: `${manifoldData.trajectories.length} branches`,
          visible: true,
        });
        ctx.setMiniStatus(
          ctx.els.workflowArtifactManifoldStatusEl,
          `Computed ${manifoldData.trajectories.length} branches (${Math.round((manifoldData?.success_rate || 0) * 100)}% success).`,
        );
      } else {
        ctx.setMiniStatus(ctx.els.workflowArtifactManifoldStatusEl, "No manifold trajectories returned.", true);
      }
      return data;
    } finally {
      ctx.state.manifoldComputing = false;
      ctx.updateArtifactStates();
    }
  }

  return {
    actions: { computeManifoldArtifact },
  };
}
