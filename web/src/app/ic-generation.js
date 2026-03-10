import { getRequiredElement } from "./dom.js";
import { setMiniStatus } from "./artifact-ui-state.js";

export function createIcWorkflow(config) {
  const {
    state,
    logger,
    overlays,
    els,
    setIcStatus,
    updateArtifactStates,
    getSimulationController,
    artifactLibraryController,
    buildCr3bpSeedRequest,
    workflowSessionId,
    fetchCr3bpInitialCondition,
    fetchCr3bpCenterManifoldMapLiftPoint,
  } = config;

  async function runIcGeneration({ requestOverride = null, artifactId = null } = {}) {
    state.icGenerating = true;
    updateArtifactStates();
    try {
      const hasOverride = requestOverride && typeof requestOverride === "object" && Object.keys(requestOverride).length > 0;
      const requestPayload = hasOverride
        ? { ...buildCr3bpSeedRequest(), ...requestOverride, session_id: workflowSessionId }
        : buildCr3bpSeedRequest();
      let seedState = [];
      if (hasOverride) {
        const icResult = await fetchCr3bpInitialCondition(requestPayload);
        state.latestIcPeriodNd = Number.isFinite(Number(icResult?.period_nd)) ? Number(icResult.period_nd) : state.latestIcPeriodNd;
        seedState = Array.isArray(icResult?.initial_state)
          ? icResult.initial_state.map((v) => Number(v)).filter((v) => Number.isFinite(v))
          : [];
        if (seedState.length === 6) {
          const y0 = getRequiredElement("y0Input");
          y0.value = seedState.map((v) => Number(v).toPrecision(16)).join(", ");
        }
      } else {
        const simulationController = getSimulationController();
        const icResult = await simulationController.generateCr3bpInitialState({
          cr3bpInitialConditionRequest: (payload) =>
            fetchCr3bpInitialCondition({ ...payload, session_id: workflowSessionId }),
        });
        state.latestIcPeriodNd = Number.isFinite(Number(icResult?.period_nd)) ? Number(icResult.period_nd) : state.latestIcPeriodNd;
        const y0 = getRequiredElement("y0Input");
        seedState = String(y0.value || "")
          .split(",")
          .map((v) => Number(v.trim()))
          .filter((v) => Number.isFinite(v));
      }
      if (seedState.length === 6) {
        artifactLibraryController.registerArtifact({
          id: artifactId,
          type: "initial_condition",
          label: `${String(requestPayload.family || els.cr3bpFamilyEl?.value || "halo").toLowerCase()} L${String(requestPayload.libration_point || els.cr3bpLibrationPointEl?.value || "1")}`,
          params: requestPayload,
          payload: { seed_state: seedState },
          summary: `State seed: [${seedState[0].toPrecision(4)}, ...]`,
          visible: true,
        });
      }
    } finally {
      state.icGenerating = false;
      updateArtifactStates();
    }
  }

  async function onWorkflowMapPointClick(point) {
    const pd = overlays.getPoincareData();
    if (!pd || state.poincareLiftInProgress || overlays.getWorkflowPanelMode() !== "poincare") return;
    const x = Number(point?.x);
    const y = Number(point?.y);
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    state.poincareLiftInProgress = true;
    setMiniStatus(els.workflowArtifactPoincareStatusEl, "Lifting map point to synodic IC...");
    logger.append(`Poincare Map: clicked point (${x.toPrecision(6)}, ${y.toPrecision(6)})`);
    try {
      const lift = await fetchCr3bpCenterManifoldMapLiftPoint({
        session_id: workflowSessionId,
        system: pd.system || els.centralBodyEl.value,
        libration_point: Number(pd.libration_point || els.workflowCenterLibrationPointEl?.value || 1),
        degree: Number(pd.degree || els.workflowCenterDegreeEl?.value || 6),
        energy: Number(pd.energy || els.workflowCenterEnergyEl?.value || 0.7),
        section_coord: String(pd.section_coord || els.workflowCenterSectionCoordEl?.value || "q3"),
        point: [x, y],
      });
      logger.appendMany(lift?.logs);
      if (Array.isArray(lift?.seed_state) && lift.seed_state.length === 6) {
        const y0 = getRequiredElement("y0Input");
        y0.value = lift.seed_state.map((v) => Number(v).toPrecision(16)).join(", ");
        state.icGenerated = true;
        setIcStatus("Poincare point lifted to initial state.");
        setMiniStatus(els.workflowArtifactPoincareStatusEl, "Lifted point to IC. Running propagation...");
        updateArtifactStates();
        const simulationController = getSimulationController();
        await simulationController.runSim();
        logger.append("Propagation completed from lifted Poincare point.");
      } else {
        throw new Error("Lift endpoint returned an invalid synodic state.");
      }
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      logger.append(`Poincare lift error: ${msg}`);
      setMiniStatus(els.workflowArtifactPoincareStatusEl, msg, true);
    } finally {
      state.poincareLiftInProgress = false;
      updateArtifactStates();
    }
  }

  return { runIcGeneration, onWorkflowMapPointClick };
}
