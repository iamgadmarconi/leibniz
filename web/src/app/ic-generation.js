import { setMiniStatus } from "./artifact-ui-state.js";

export function createIcWorkflow(ctx) {
  async function runIcGeneration({ requestOverride = null, artifactId = null } = {}) {
    ctx.state.icGenerating = true;
    ctx.updateArtifactStates();
    try {
      const hasOverride = requestOverride && typeof requestOverride === "object" && Object.keys(requestOverride).length > 0;
      const requestPayload = hasOverride
        ? { ...ctx.form.buildCr3bpSeedRequest(), ...requestOverride, session_id: ctx.sessionId }
        : ctx.form.buildCr3bpSeedRequest();
      let seedState = [];
      if (hasOverride) {
        const icResult = await ctx.api.fetchCr3bpInitialCondition(requestPayload);
        const ic = icResult?.initial_condition || icResult;
        ctx.state.latestIcPeriodNd = Number.isFinite(Number(ic?.period_nd)) ? Number(ic.period_nd) : ctx.state.latestIcPeriodNd;
        seedState = Array.isArray(ic?.initial_state)
          ? ic.initial_state.map((v) => Number(v)).filter((v) => Number.isFinite(v))
          : [];
        if (seedState.length === 6) {
          ctx.form.setInitialState(seedState.map((v) => Number(v).toPrecision(16)).join(", "));
        }
      } else {
        const simulationController = ctx.getSimulationController();
        const icResult = await simulationController.generateCr3bpInitialState({
          cr3bpInitialConditionRequest: (payload) =>
            ctx.api.fetchCr3bpInitialCondition({ ...payload, session_id: ctx.sessionId }),
        });
        const ic2 = icResult?.initial_condition || icResult;
        ctx.state.latestIcPeriodNd = Number.isFinite(Number(ic2?.period_nd)) ? Number(ic2.period_nd) : ctx.state.latestIcPeriodNd;
        const y0El = document.getElementById("y0Input");
        seedState = String(y0El?.value || "")
          .split(",")
          .map((v) => Number(v.trim()))
          .filter((v) => Number.isFinite(v));
      }
      if (seedState.length === 6) {
        ctx.artifacts.registerArtifact({
          id: artifactId,
          type: "initial_condition",
          label: `${String(requestPayload.family || ctx.els.cr3bpFamilyEl?.value || "halo").toLowerCase()} L${String(requestPayload.libration_point || ctx.els.cr3bpLibrationPointEl?.value || "1")}`,
          params: requestPayload,
          payload: { seed_state: seedState },
          summary: `State seed: [${seedState[0].toPrecision(4)}, ...]`,
          visible: true,
        });
      }
    } finally {
      ctx.state.icGenerating = false;
      ctx.updateArtifactStates();
    }
  }

  async function onWorkflowMapPointClick(point) {
    const pd = ctx.overlays.getPoincareData();
    if (!pd || ctx.state.poincareLiftInProgress || ctx.overlays.getWorkflowPanelMode() !== "poincare") return;
    const x = Number(point?.x);
    const y = Number(point?.y);
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    ctx.state.poincareLiftInProgress = true;
    setMiniStatus(ctx.els.workflowArtifactPoincareStatusEl, "Lifting map point to synodic IC...");
    ctx.logger.append(`Poincare Map: clicked point (${x.toPrecision(6)}, ${y.toPrecision(6)})`);
    try {
      const lift = await ctx.api.fetchCr3bpCenterManifoldMapLiftPoint({
        session_id: ctx.sessionId,
        system: pd.system || ctx.els.centralBodyEl.value,
        libration_point: Number(pd.libration_point || ctx.els.workflowCenterLibrationPointEl?.value || 1),
        degree: Number(pd.degree || ctx.els.workflowCenterDegreeEl?.value || 6),
        energy: Number(pd.energy || ctx.els.workflowCenterEnergyEl?.value || 0.7),
        section_coord: String(pd.section_coord || ctx.els.workflowCenterSectionCoordEl?.value || "q3"),
        point: [x, y],
      });
      ctx.logger.appendMany(lift?.logs);
      const seedState = lift?.lift_point?.seed_state ?? lift?.seed_state;
      if (Array.isArray(seedState) && seedState.length === 6) {
        ctx.form.setInitialState(seedState.map((v) => Number(v).toPrecision(16)).join(", "));
        ctx.state.icGenerated = true;
        ctx.setIcStatus("Poincare point lifted to initial state.");
        setMiniStatus(ctx.els.workflowArtifactPoincareStatusEl, "Lifted point to IC. Running propagation...");
        ctx.updateArtifactStates();
        const simulationController = ctx.getSimulationController();
        await simulationController.runSim();
        ctx.logger.append("Propagation completed from lifted Poincare point.");
      } else {
        throw new Error("Lift endpoint returned an invalid synodic state.");
      }
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      ctx.logger.append(`Poincare lift error: ${msg}`);
      setMiniStatus(ctx.els.workflowArtifactPoincareStatusEl, msg, true);
    } finally {
      ctx.state.poincareLiftInProgress = false;
      ctx.updateArtifactStates();
    }
  }

  return { runIcGeneration, onWorkflowMapPointClick };
}
