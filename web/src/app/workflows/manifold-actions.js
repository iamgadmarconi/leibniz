export function createManifoldActions(config) {
  const {
    workflowArtifactManifoldStatusEl,
    workflowManifoldStableEl,
    workflowManifoldDirectionEl,
    workflowManifoldNumTrajectoriesEl,
    workflowManifoldIntegrationFractionEl,
    workflowManifoldPropagationStepsEl,
    workflowManifoldEigenvectorIndexEl,
    workflowManifoldDisplacementEl,
    parsePositiveNumber,
    parseInteger,
    appendWorkflowLog,
    appendWorkflowLogs,
    updateArtifactStates,
    setMiniStatus,
    buildOrbitSeedRequest,
    getOrbitData,
    setManifoldData,
    setManifoldComputing,
    fetchCr3bpManifold,
    artifactLibraryController,
    clearCr3bpManifoldOverlay,
  } = config || {};

  function resolveManifoldSeedRequest(requestOverride, fallbackSeed) {
    if (requestOverride && typeof requestOverride === "object") {
      if (requestOverride.seed_request && typeof requestOverride.seed_request === "object") {
        return { ...requestOverride.seed_request };
      }
      return { ...requestOverride };
    }
    return { ...fallbackSeed };
  }

  function mapSidebarIntegratorToManifold() {
    const methodEl = document.getElementById("method");
    const value = String(methodEl?.value || "dop853").toLowerCase();
    const adaptive = ["dop853", "rk45"];
    const method = adaptive.includes(value) ? "adaptive" : "fixed";
    const orderMap = { dop853: 8, rk45: 5, rk4: 4, rk6: 6, rk8: 8 };
    const order = orderMap[value] ?? 8;
    return { method, order };
  }

  async function computeManifoldArtifact({ requestOverride = null, artifactId = null } = {}) {
    setManifoldComputing(true);
    updateArtifactStates();
    try {
      const activeOrbitSeedRequest = getOrbitData()?.seed_request;
      const seedReq = activeOrbitSeedRequest && typeof activeOrbitSeedRequest === "object"
        ? activeOrbitSeedRequest
        : buildOrbitSeedRequest();
      const hasOverride = requestOverride && typeof requestOverride === "object" && Object.keys(requestOverride).length > 0;
      if (!hasOverride && !getOrbitData()?.seed_request) {
        throw new Error("Compute Orbit first; Manifold is based on the current Orbit seed.");
      }
      const baseSeed = resolveManifoldSeedRequest(requestOverride, seedReq);
      if (String(baseSeed.family || "halo").toLowerCase() === "lissajous") {
        throw new Error("Manifold workflow currently supports halo, lyapunov, and vertical seeds.");
      }
      setMiniStatus(workflowArtifactManifoldStatusEl, "Computing manifold...");
      const stable = String((requestOverride?.stable ?? workflowManifoldStableEl?.value) || "true") !== "false";
      const direction = String((requestOverride?.direction ?? workflowManifoldDirectionEl?.value) || "positive");
      const numTrajectories = parseInteger(requestOverride?.num_trajectories ?? workflowManifoldNumTrajectoriesEl?.value, 50);
      const step = Number.isFinite(Number(requestOverride?.step))
        ? Number(requestOverride.step)
        : (numTrajectories > 0 ? 1 / numTrajectories : 0.02);
      const eigenvectorIndex = parseInteger(requestOverride?.eigenvector_index ?? workflowManifoldEigenvectorIndexEl?.value, 1);
      const displacement = parsePositiveNumber(requestOverride?.displacement ?? workflowManifoldDisplacementEl?.value, 1e-6);

      const integrationFraction =
        Number(requestOverride?.integration_fraction) ||
        Number(workflowManifoldIntegrationFractionEl?.value) ||
        0.75;
      const propagationSteps = Math.max(
        10,
        parseInteger(requestOverride?.propagation_steps ?? workflowManifoldPropagationStepsEl?.value, 2000) || 2000,
      );
      const branchDurationNd = integrationFraction * 2 * Math.PI;
      const dt =
        Number.isFinite(Number(requestOverride?.dt))
          ? Number(requestOverride.dt)
          : (propagationSteps > 0 ? branchDurationNd / propagationSteps : 1e-3);

      const sidebarIntegrator = mapSidebarIntegratorToManifold();
      const method = hasOverride && requestOverride.method != null ? requestOverride.method : sidebarIntegrator.method;
      const order = hasOverride && requestOverride.order != null ? requestOverride.order : sidebarIntegrator.order;

      appendWorkflowLog("Manifold: computation requested");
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
      const data = await fetchCr3bpManifold(requestPayload);
      setManifoldData(data);
      appendWorkflowLogs(data?.logs);
      if (Array.isArray(data?.trajectories) && data.trajectories.length > 0) {
        clearCr3bpManifoldOverlay("active-manifold");
        artifactLibraryController.registerArtifact({
          id: artifactId,
          type: "manifold",
          label: `${String(baseSeed.family || "halo").toLowerCase()} L${baseSeed.libration_point ?? 1} ${stable ? "stable" : "unstable"}`,
          params: requestPayload,
          payload: data,
          summary: `${data.trajectories.length} branches`,
          visible: true,
        });
        setMiniStatus(
          workflowArtifactManifoldStatusEl,
          `Computed ${data.trajectories.length} branches (${Math.round((data.success_rate || 0) * 100)}% success).`,
        );
      } else {
        setMiniStatus(workflowArtifactManifoldStatusEl, "No manifold trajectories returned.", true);
      }
      return data;
    } finally {
      setManifoldComputing(false);
      updateArtifactStates();
    }
  }

  return {
    computeManifoldArtifact,
  };
}
