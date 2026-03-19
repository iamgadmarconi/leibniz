import { parseInteger } from "../workflow-state.js";

export function createCenterWorkflow(ctx) {
  async function computeCenterManifoldArtifact({ requestOverride = null, artifactId = null } = {}) {
    ctx.state.centerComputing = true;
    ctx.updateArtifactStates();
    const degree = parseInteger(requestOverride?.degree ?? ctx.els.workflowCenterDegreeEl?.value, 6);
    const librationPoint = Number((requestOverride?.libration_point ?? ctx.els.workflowCenterLibrationPointEl?.value) || "1");
    const energy = Number(requestOverride?.energy ?? ctx.els.workflowCenterEnergyEl?.value);
    const sectionCoord = String((requestOverride?.section_coord ?? ctx.els.workflowCenterSectionCoordEl?.value) || "q3");
    try {
      ctx.setMiniStatus(ctx.els.workflowArtifactCenterStatusEl, "Computing center manifold...");
      ctx.logger.append(`Center Manifold: compute requested for L${librationPoint}`);
      const requestPayload = {
        session_id: ctx.sessionId,
        system: requestOverride?.system || ctx.els.centralBodyEl.value,
        libration_point: librationPoint,
        degree,
        energy: Number.isFinite(energy) ? energy : 0.7,
        section_coord: sectionCoord,
      };
      const data = await ctx.api.fetchCr3bpCenterManifold(requestPayload);
      ctx.overlays.setCenterData(data);
      ctx.setMiniStatus(
        ctx.els.workflowArtifactCenterStatusEl,
        `Computed degree ${data.center_manifold?.degree ?? degree} center manifold at L${data.center_manifold?.libration_point ?? librationPoint}.`,
      );
      ctx.state.icGenerated = true;
      if (Array.isArray(data.center_manifold?.seed_state) && data.center_manifold.seed_state.length === 6) {
        ctx.form.setInitialState(data.center_manifold.seed_state.map((v) => Number(v).toPrecision(16)).join(", "));
        ctx.setIcStatus("Center manifold seed pushed to initial state.");
      }
      ctx.plot.renderWorkflowPanel({
        title: `Center manifold coefficients (L${librationPoint})`,
        xLabel: "x",
        yLabel: "y",
        points: [],
        coefficients: data?.center_manifold?.coefficients || [],
      });
      ctx.plot.activateWorkflowTab();
      ctx.overlays.setWorkflowPanelMode("center");
      ctx.artifacts.registerArtifact({
        id: artifactId,
        type: "center_manifold",
        label: `L${librationPoint} d${degree}`,
        params: requestPayload,
        payload: data,
        summary: `Degree ${degree}, section ${sectionCoord}`,
        visible: true,
      });
      return data;
    } finally {
      ctx.state.centerComputing = false;
      ctx.updateArtifactStates();
    }
  }

  return {
    actions: { computeCenterManifoldArtifact },
  };
}
