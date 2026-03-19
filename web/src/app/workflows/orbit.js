import { parsePositiveNumber, parseInteger } from "../workflow-state.js";

export function createOrbitWorkflow(ctx) {
  async function generateOrbitFamilyArtifact({ requestOverride = null, artifactId = null } = {}) {
    ctx.state.familyGenerating = true;
    ctx.updateArtifactStates();
    try {
      const seedReq = ctx.form.buildOrbitSeedRequest();
      const hasOverride = requestOverride && typeof requestOverride === "object" && Object.keys(requestOverride).length > 0;
      if (!hasOverride && !ctx.overlays.getOrbitData()?.seed_request) {
        throw new Error("Compute Orbit first; Orbit Family is based on the current Orbit seed.");
      }
      const baseSeed = hasOverride ? requestOverride : (ctx.overlays.getOrbitData()?.seed_request || seedReq);
      if (String(baseSeed.family || "halo").toLowerCase() === "lissajous") {
        throw new Error("Orbit-family workflow currently supports halo, lyapunov, and vertical.");
      }
      const familyForTarget = baseSeed.family === "lyapunov" ? baseSeed.amplitude_x : baseSeed.amplitude_z;
      const continuationMode = String(
        requestOverride?.target_axis
        || ctx.els.workflowFamilyTargetParameterEl?.value
        || "amplitude",
      ).toLowerCase();
      const targetAxis = hasOverride && requestOverride?.target_axis != null
        ? String(requestOverride.target_axis)
        : (continuationMode === "amplitude" ? "auto" : "jacobi");
      const explicitTarget = Number(requestOverride?.target_parameter ?? ctx.els.workflowOrbitTargetJacobiEl?.value);
      const seedJacobi = ctx.overlays.getOrbitData()?.jacobi;
      const target = targetAxis === "jacobi"
        ? (Number.isFinite(explicitTarget) && Math.abs(explicitTarget - (seedJacobi ?? explicitTarget)) > 1e-6 ? explicitTarget : undefined)
        : (Number.isFinite(familyForTarget) ? Number(familyForTarget) + 0.2 : undefined);
      const stepSize = parsePositiveNumber(requestOverride?.step_size ?? ctx.els.workflowFamilyStepSizeEl?.value, 0.01);
      const maxMembers = parseInteger(requestOverride?.max_members ?? ctx.els.workflowFamilyMaxMembersEl?.value, 25);
      const propagationSteps = parseInteger(requestOverride?.propagation_steps ?? ctx.els.workflowFamilyPropagationStepsEl?.value, 800);
      const requestPayload = {
        ...baseSeed,
        ...(requestOverride && typeof requestOverride === "object" ? requestOverride : {}),
        target_axis: targetAxis,
        target_parameter: requestOverride?.target_parameter ?? target,
        step_size: stepSize,
        max_members: maxMembers,
        propagation_steps: propagationSteps,
      };
      ctx.setMiniStatus(ctx.els.workflowArtifactFamilyStatusEl, "Generating orbit family...");
      ctx.logger.append("Orbit Family: generation requested");
      const data = await ctx.api.fetchCr3bpOrbitFamily(requestPayload);
      const familyData = data?.orbit_family || data;
      if (Array.isArray(familyData?.trajectories) && familyData.trajectories.length > 0) {
        ctx.overlays.setOrbitFamilyData(familyData);
        ctx.overlays.showOrbitFamilyOverlay();
        ctx.artifacts.registerArtifact({
          id: artifactId,
          type: "orbit_family",
          label: `${String(baseSeed.family || "halo").toLowerCase()} L${baseSeed.libration_point ?? 1}`,
          params: requestPayload,
          payload: familyData,
          summary: `${familyData.trajectories.length} members`,
          visible: true,
        });
        ctx.setMiniStatus(
          ctx.els.workflowArtifactFamilyStatusEl,
          `Generated ${familyData.trajectories.length} members (${Math.round((familyData?.success_rate || 0) * 100)}% success).`,
        );
        return data;
      }
      ctx.setMiniStatus(ctx.els.workflowArtifactFamilyStatusEl, "No family members returned.", true);
      return data;
    } finally {
      ctx.state.familyGenerating = false;
      ctx.updateArtifactStates();
    }
  }

  async function computeOrbitArtifact({ requestOverride = null, artifactId = null } = {}) {
    ctx.state.orbitComputing = true;
    ctx.updateArtifactStates();
    try {
      const orbitSeedReq = {
        ...ctx.form.buildOrbitSeedRequest(),
        ...(requestOverride?.seed_request && typeof requestOverride.seed_request === "object" ? requestOverride.seed_request : {}),
      };
      const ic = await ctx.api.fetchCr3bpInitialCondition(orbitSeedReq);
      if (!Array.isArray(ic?.initial_condition?.initial_state) || ic.initial_condition.initial_state.length !== 6) {
        throw new Error("Orbit seed generation failed for selected orbit parameters.");
      }
      const csvString = ic.initial_condition.initial_state.map((v) => Number(v).toPrecision(16)).join(", ");
      ctx.form.setInitialState(csvString);
      const explicitPeriod = Number(requestOverride?.period_nd);
      const fallbackTf = Number(document.getElementById("tf")?.value);
      const periodNd = Number.isFinite(explicitPeriod) && explicitPeriod > 0
        ? explicitPeriod
        : (Number.isFinite(Number(ic.initial_condition?.period_nd)) && Number(ic.initial_condition?.period_nd) > 0
          ? Number(ic.initial_condition?.period_nd)
          : (Number.isFinite(ctx.state.latestIcPeriodNd) && ctx.state.latestIcPeriodNd > 0 ? ctx.state.latestIcPeriodNd : fallbackTf));
      ctx.form.setTimeOfFlight(periodNd);
      ctx.setMiniStatus(ctx.els.workflowArtifactOrbitStatusEl, "Computing one-period orbit...");
      ctx.logger.append("Orbit: one-period propagation requested");
      const sim = ctx.getSimulationController();
      await sim.runSim();
      const systemSpec = sim.getCr3bpSystemSpec(orbitSeedReq.system || ctx.els.centralBodyEl.value);
      if (!systemSpec?.primary || !systemSpec?.secondary) {
        throw new Error("Orbit artifact reframe requires a valid CR3BP primary/secondary system.");
      }
      const rotatingReferenceBody = String(systemSpec?.primary || ctx.state.currentReferenceBody || "earth");
      const reframed = await ctx.api.fetchReframe("cr3bp_rotating", rotatingReferenceBody, {
        primary_body: String(systemSpec.primary),
        secondary_body: String(systemSpec.secondary),
      });
      const states = Array.isArray(reframed?.trajectory_states)
        ? reframed.trajectory_states
          .map((s) => (Array.isArray(s) ? s.slice(0, 3).map((v) => Number(v)) : null))
          .filter((s) => Array.isArray(s) && s.length === 3 && s.every((v) => Number.isFinite(v)))
        : [];
      if (states.length < 2) {
        throw new Error("Simulation did not return enough CR3BP rotating-frame states for orbit artifact.");
      }
      const orbitData = { states, period_nd: periodNd, seed_request: orbitSeedReq };
      ctx.overlays.setOrbitData(orbitData);
      ctx.scene.clearCr3bpOrbitOverlay("active-orbit");
      ctx.artifacts.registerArtifact({
        id: artifactId,
        type: "orbit",
        label: `${String(orbitSeedReq.family || "orbit").toLowerCase()} L${String(orbitSeedReq.libration_point || "1")}`,
        params: { period_nd: periodNd, seed_request: orbitSeedReq },
        payload: orbitData,
        summary: `${states.length} propagated states`,
        visible: true,
      });
      ctx.state.latestIcPeriodNd = Number.isFinite(periodNd) ? periodNd : ctx.state.latestIcPeriodNd;
      ctx.setIcStatus(`Computed one-period ${String(ctx.els.workflowOrbitFamilyEl?.value || "orbit")} seed.`);
      ctx.setMiniStatus(ctx.els.workflowArtifactOrbitStatusEl, `Computed one-period orbit (${states.length} states).`);
      return orbitData;
    } finally {
      ctx.state.orbitComputing = false;
      ctx.updateArtifactStates();
    }
  }

  return {
    actions: { computeOrbitArtifact, generateOrbitFamilyArtifact },
  };
}
