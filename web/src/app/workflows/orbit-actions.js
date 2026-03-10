export function createOrbitActions(config) {
  const {
    workflowSessionId,
    centralBodyEl,
    workflowOrbitFamilyEl,
    workflowFamilyTargetParameterEl,
    workflowOrbitTargetJacobiEl,
    workflowFamilyStepSizeEl,
    workflowFamilyMaxMembersEl,
    workflowFamilyPropagationStepsEl,
    workflowArtifactFamilyStatusEl,
    workflowArtifactOrbitStatusEl,
    parsePositiveNumber,
    parseInteger,
    getRequiredElement,
    appendWorkflowLog,
    appendWorkflowLogs,
    updateArtifactStates,
    setMiniStatus,
    setIcStatus,
    buildOrbitSeedRequest,
    getOrbitData,
    setOrbitData,
    setOrbitComputing,
    setFamilyGenerating,
    getLatestIcPeriodNd,
    setLatestIcPeriodNd,
    getSimulationController,
    fetchCr3bpOrbitFamily,
    fetchCr3bpInitialCondition,
    fetchReframe,
    artifactLibraryController,
    clearCr3bpOrbitOverlay,
    clearCr3bpOrbitFamilyOverlay,
    getCurrentReferenceBody,
  } = config || {};

  async function generateOrbitFamilyArtifact({ requestOverride = null, artifactId = null } = {}) {
    setFamilyGenerating(true);
    updateArtifactStates();
    try {
      const seedReq = buildOrbitSeedRequest();
      const hasOverride = requestOverride && typeof requestOverride === "object" && Object.keys(requestOverride).length > 0;
      if (!hasOverride && !getOrbitData()?.seed_request) {
        throw new Error("Compute Orbit first; Orbit Family is based on the current Orbit seed.");
      }
      const baseSeed = hasOverride ? requestOverride : (getOrbitData()?.seed_request || seedReq);
      if (String(baseSeed.family || "halo").toLowerCase() === "lissajous") {
        throw new Error("Orbit-family workflow currently supports halo, lyapunov, and vertical.");
      }
      const familyForTarget = baseSeed.family === "lyapunov" ? baseSeed.amplitude_x : baseSeed.amplitude_z;
      const continuationMode = String(
        requestOverride?.target_axis
        || workflowFamilyTargetParameterEl?.value
        || "amplitude",
      ).toLowerCase();
      const targetAxis = hasOverride && requestOverride?.target_axis != null
        ? String(requestOverride.target_axis)
        : (continuationMode === "amplitude" ? "auto" : "jacobi");
      const explicitTarget = Number(requestOverride?.target_parameter ?? workflowOrbitTargetJacobiEl?.value);
      const target = targetAxis === "jacobi"
        ? (Number.isFinite(explicitTarget) ? explicitTarget : undefined)
        : (Number.isFinite(familyForTarget) ? Number(familyForTarget) + 0.2 : undefined);
      const stepSize = parsePositiveNumber(requestOverride?.step_size ?? workflowFamilyStepSizeEl?.value, 0.01);
      const maxMembers = parseInteger(requestOverride?.max_members ?? workflowFamilyMaxMembersEl?.value, 25);
      const propagationSteps = parseInteger(requestOverride?.propagation_steps ?? workflowFamilyPropagationStepsEl?.value, 800);
      const requestPayload = {
        ...baseSeed,
        ...(requestOverride && typeof requestOverride === "object" ? requestOverride : {}),
        target_axis: targetAxis,
        target_parameter: requestOverride?.target_parameter ?? target,
        step_size: stepSize,
        max_members: maxMembers,
        propagation_steps: propagationSteps,
      };
      setMiniStatus(workflowArtifactFamilyStatusEl, "Generating orbit family...");
      appendWorkflowLog("Orbit Family: generation requested");
      const data = await fetchCr3bpOrbitFamily(requestPayload);
      appendWorkflowLogs(data?.logs);
      if (Array.isArray(data?.trajectories) && data.trajectories.length > 0) {
        clearCr3bpOrbitFamilyOverlay("active-family");
        artifactLibraryController.registerArtifact({
          id: artifactId,
          type: "orbit_family",
          label: `${String(baseSeed.family || "halo").toLowerCase()} L${baseSeed.libration_point ?? 1}`,
          params: requestPayload,
          payload: data,
          summary: `${data.trajectories.length} members`,
          visible: true,
        });
        setMiniStatus(
          workflowArtifactFamilyStatusEl,
          `Generated ${data.trajectories.length} members (${Math.round((data.success_rate || 0) * 100)}% success).`,
        );
        return data;
      }
      setMiniStatus(workflowArtifactFamilyStatusEl, "No family members returned.", true);
      return data;
    } finally {
      setFamilyGenerating(false);
      updateArtifactStates();
    }
  }

  async function computeOrbitArtifact({ requestOverride = null, artifactId = null } = {}) {
    setOrbitComputing(true);
    updateArtifactStates();
    try {
      const tfEl = document.getElementById("tf");
      const orbitSeedReq = {
        ...buildOrbitSeedRequest(),
        ...(requestOverride?.seed_request && typeof requestOverride.seed_request === "object" ? requestOverride.seed_request : {}),
      };
      const ic = await fetchCr3bpInitialCondition(orbitSeedReq);
      if (!Array.isArray(ic?.initial_state) || ic.initial_state.length !== 6) {
        throw new Error("Orbit seed generation failed for selected orbit parameters.");
      }
      const y0 = getRequiredElement("y0Input");
      y0.value = ic.initial_state.map((v) => Number(v).toPrecision(16)).join(", ");
      const explicitPeriod = Number(requestOverride?.period_nd);
      const fallbackTf = Number(tfEl?.value);
      const periodNd = Number.isFinite(explicitPeriod) && explicitPeriod > 0
        ? explicitPeriod
        : (Number.isFinite(Number(ic.period_nd)) && Number(ic.period_nd) > 0
          ? Number(ic.period_nd)
          : (Number.isFinite(getLatestIcPeriodNd()) && getLatestIcPeriodNd() > 0 ? getLatestIcPeriodNd() : fallbackTf));
      if (tfEl && Number.isFinite(periodNd) && periodNd > 0) {
        tfEl.value = Number(periodNd).toPrecision(12);
      }
      setMiniStatus(workflowArtifactOrbitStatusEl, "Computing one-period orbit...");
      appendWorkflowLog("Orbit: one-period propagation requested");
      const sim = getSimulationController();
      await sim.runSim();
      const systemSpec = sim.getCr3bpSystemSpec(orbitSeedReq.system || centralBodyEl.value);
      if (!systemSpec?.primary || !systemSpec?.secondary) {
        throw new Error("Orbit artifact reframe requires a valid CR3BP primary/secondary system.");
      }
      const rotatingReferenceBody = String(systemSpec?.primary || getCurrentReferenceBody() || "earth");
      const reframed = await fetchReframe("cr3bp_rotating", rotatingReferenceBody, {
        primary_body: String(systemSpec.primary),
        secondary_body: String(systemSpec.secondary),
      });
      const states = Array.isArray(reframed?.trajectory_states)
        ? reframed.trajectory_states
          .map((state) => (Array.isArray(state) ? state.slice(0, 3).map((v) => Number(v)) : null))
          .filter((state) => Array.isArray(state) && state.length === 3 && state.every((v) => Number.isFinite(v)))
        : [];
      if (states.length < 2) {
        throw new Error("Simulation did not return enough CR3BP rotating-frame states for orbit artifact.");
      }
      const orbitData = { states, period_nd: periodNd, seed_request: orbitSeedReq };
      setOrbitData(orbitData);
      clearCr3bpOrbitOverlay("active-orbit");
      artifactLibraryController.registerArtifact({
        id: artifactId,
        type: "orbit",
        label: `${String(orbitSeedReq.family || "orbit").toLowerCase()} L${String(orbitSeedReq.libration_point || "1")}`,
        params: { period_nd: periodNd, seed_request: orbitSeedReq },
        payload: orbitData,
        summary: `${states.length} propagated states`,
        visible: true,
      });
      setLatestIcPeriodNd(Number.isFinite(periodNd) ? periodNd : getLatestIcPeriodNd());
      setIcStatus(`Computed one-period ${String(workflowOrbitFamilyEl?.value || "orbit")} seed.`);
      setMiniStatus(workflowArtifactOrbitStatusEl, `Computed one-period orbit (${states.length} states).`);
      return orbitData;
    } finally {
      setOrbitComputing(false);
      updateArtifactStates();
    }
  }

  return {
    computeOrbitArtifact,
    generateOrbitFamilyArtifact,
  };
}
