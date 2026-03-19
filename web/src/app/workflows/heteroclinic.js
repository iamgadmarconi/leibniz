export function createHeteroclinicWorkflow(ctx) {
  async function computeHeteroclinicWorkflow({ requestOverride = null, artifactId = null } = {}) {
    ctx.state.heteroclinicComputing = true;
    ctx.updateArtifactStates();
    try {
      ctx.setMiniStatus(ctx.els.workflowArtifactHeteroclinicStatusEl, "Computing heteroclinic connections...");
      ctx.logger.append("Heteroclinic: compute requested");
      const hasOverride = requestOverride && typeof requestOverride === "object" && Object.keys(requestOverride).length > 0;
      const requestPayload = hasOverride
        ? { ...requestOverride }
        : ctx.form.buildHeteroclinicRequest();
      const data = await ctx.api.fetchCr3bpHeteroclinicConnections(requestPayload);
      ctx.overlays.setHeteroclinicData(data);
      ctx.overlays.showHeteroclinicMapPanel(data);
      const sourceLabel = `L${Number(requestPayload.source_seed?.libration_point || 1)}`;
      const targetLabel = `L${Number(requestPayload.target_seed?.libration_point || 1)}`;
      const planeCoords = Array.isArray(data?.connection_set?.plane_coords) && data.connection_set?.plane_coords.length === 2
        ? data.connection_set?.plane_coords.join(",")
        : String(requestPayload.section?.plane_coords || "y,z");
      const sectionOffset = Number(data?.connection_set?.section_offset);
      const sectionSummary = Number.isFinite(sectionOffset)
        ? `${String(data?.connection_set?.section_axis || requestPayload.section?.section_axis || "x")}=${sectionOffset}`
        : String(data?.connection_set?.section_axis || requestPayload.section?.section_axis || "x");
      ctx.artifacts.registerArtifact({
        id: artifactId,
        type: "heteroclinic_map",
        label: `${sourceLabel} -> ${targetLabel} (${planeCoords})`,
        params: requestPayload,
        payload: data,
        summary: `${Number(data?.connection_set?.points_src?.length || 0)} / ${Number(data?.connection_set?.points_tgt?.length || 0)} section hits on ${sectionSummary}`,
        visible: true,
      });
      const connectionCount = Number(data?.connection_set?.connection_count || 0);
      const sourceHitCount = Number(data?.connection_set?.points_src?.length || 0);
      const targetHitCount = Number(data?.connection_set?.points_tgt?.length || 0);
      const bestDeltaV = Number(data?.connection_set?.best_delta_v);
      ctx.setMiniStatus(
        ctx.els.workflowArtifactHeteroclinicStatusEl,
        connectionCount > 0
          ? `Found ${connectionCount} connections (best delta-v ${Number.isFinite(bestDeltaV) ? bestDeltaV.toExponential(3) : "n/a"}).`
          : `No connections found; plotted ${sourceHitCount} source and ${targetHitCount} target section hits for inspection.`,
      );
      return data;
    } finally {
      ctx.state.heteroclinicComputing = false;
      ctx.updateArtifactStates();
    }
  }

  return {
    actions: { computeHeteroclinicWorkflow },
  };
}
