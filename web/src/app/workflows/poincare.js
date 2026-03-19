import { parseInteger } from "../workflow-state.js";
import { setPoincareAxisOptions as setPoincareAxisOptionsFn } from "./form-helpers.js";

export function createPoincareWorkflow(ctx) {
  function setPoincareAxisOptions(validAxes, prefX, prefY) {
    setPoincareAxisOptionsFn(ctx.els.workflowPoincareAxisXEl, ctx.els.workflowPoincareAxisYEl, validAxes, prefX, prefY);
  }

  async function computePoincareMapArtifact({ requestOverride = null, artifactId = null } = {}) {
    ctx.state.poincareComputing = true;
    ctx.updateArtifactStates();
    const degree = parseInteger(requestOverride?.degree ?? ctx.els.workflowCenterDegreeEl?.value, 6);
    const librationPoint = Number((requestOverride?.libration_point ?? ctx.els.workflowCenterLibrationPointEl?.value) || "1");
    const energy = Number(requestOverride?.energy ?? ctx.els.workflowCenterEnergyEl?.value);
    const sectionCoord = String((requestOverride?.section_coord ?? ctx.els.workflowCenterSectionCoordEl?.value) || "q3");
    const axisX = String((requestOverride?.axis_x ?? ctx.els.workflowPoincareAxisXEl?.value) || "q2");
    const axisY = String((requestOverride?.axis_y ?? ctx.els.workflowPoincareAxisYEl?.value) || "p2");
    const seedingStrategy = String((requestOverride?.seeding_strategy ?? ctx.els.workflowPoincareSeedingEl?.value) || "axis_aligned");
    const nSeeds = parseInteger(requestOverride?.n_seeds ?? ctx.els.workflowPoincareNSeedsEl?.value, 20);
    const iterations = parseInteger(requestOverride?.iterations ?? ctx.els.workflowPoincareIterationsEl?.value, 10);
    try {
      ctx.setMiniStatus(ctx.els.workflowArtifactPoincareStatusEl, "Computing Poincare map...");
      ctx.logger.append(`Poincare Map: compute requested for L${librationPoint}`);
      const requestPayload = {
        session_id: ctx.sessionId,
        system: requestOverride?.system || ctx.els.centralBodyEl.value,
        libration_point: librationPoint,
        degree,
        energy: Number.isFinite(energy) ? energy : 0.7,
        section_coord: sectionCoord,
        axis_x: axisX,
        axis_y: axisY,
        seeding_strategy: seedingStrategy,
        n_seeds: nSeeds,
        iterations,
      };
      const data = await ctx.api.fetchCr3bpCenterManifoldMap(requestPayload);
      ctx.overlays.setPoincareData(data);
      setPoincareAxisOptions(data?.manifold_map?.valid_axes, data?.manifold_map?.axis_x, data?.manifold_map?.axis_y);
      if (Array.isArray(data.manifold_map?.points) && data.manifold_map.points.length > 0) {
        ctx.overlays.showPoincareMapPanel();
        const artifactRef = ctx.artifacts.registerArtifact({
          id: artifactId,
          type: "poincare_map",
          label: `L${librationPoint} (${axisX},${axisY})`,
          params: requestPayload,
          payload: data,
          summary: `${data.manifold_map.points.length} map points`,
          visible: true,
        });
        ctx.overlays.setVisiblePoincareArtifactId(artifactRef);
        ctx.setMiniStatus(
          ctx.els.workflowArtifactPoincareStatusEl,
          `Computed ${data.manifold_map.points.length} section points (${axisX}, ${axisY}).`,
        );
      } else {
        ctx.overlays.hidePoincareMapPanel();
        ctx.setMiniStatus(ctx.els.workflowArtifactPoincareStatusEl, "No Poincare points returned.", true);
      }
      return data;
    } finally {
      ctx.state.poincareComputing = false;
      ctx.updateArtifactStates();
    }
  }

  return {
    actions: { computePoincareMapArtifact },
    setPoincareAxisOptions,
  };
}
