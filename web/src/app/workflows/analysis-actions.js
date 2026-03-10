export function createAnalysisActions(config) {
  const {
    workflowSessionId,
    centralBodyEl,
    workflowCenterDegreeEl,
    workflowCenterLibrationPointEl,
    workflowCenterEnergyEl,
    workflowCenterSectionCoordEl,
    workflowPoincareDegreeEl,
    workflowPoincareLibrationPointEl,
    workflowPoincareEnergyEl,
    workflowPoincareSectionCoordEl,
    workflowPoincareAxisXEl,
    workflowPoincareAxisYEl,
    workflowArtifactCenterStatusEl,
    workflowArtifactPoincareStatusEl,
    workflowArtifactHeteroclinicStatusEl,
    parseInteger,
    appendWorkflowLog,
    appendWorkflowLogs,
    updateArtifactStates,
    setMiniStatus,
    setIcStatus,
    getRequiredElement,
    buildHeteroclinicRequest,
    showPoincareMapPanel,
    hidePoincareMapPanel,
    showHeteroclinicMapPanel,
    setPoincareAxisOptions,
    setCenterData,
    setPoincareData,
    setHeteroclinicData,
    setVisiblePoincareArtifactId,
    setWorkflowPanelMode,
    setIcGenerated,
    setCenterComputing,
    setPoincareComputing,
    setHeteroclinicComputing,
    artifactLibraryController,
    plotController,
    fetchCr3bpCenterManifold,
    fetchCr3bpCenterManifoldMap,
    fetchCr3bpHeteroclinicConnections,
  } = config || {};

  async function computeCenterManifoldArtifact({ requestOverride = null, artifactId = null } = {}) {
    setCenterComputing(true);
    updateArtifactStates();
    const degree = parseInteger(requestOverride?.degree ?? workflowCenterDegreeEl?.value, 6);
    const librationPoint = Number((requestOverride?.libration_point ?? workflowCenterLibrationPointEl?.value) || "1");
    const energy = Number(requestOverride?.energy ?? workflowCenterEnergyEl?.value);
    const sectionCoord = String((requestOverride?.section_coord ?? workflowCenterSectionCoordEl?.value) || "q3");
    try {
      setMiniStatus(workflowArtifactCenterStatusEl, "Computing center manifold...");
      appendWorkflowLog(`Center Manifold: compute requested for L${librationPoint}`);
      const requestPayload = {
        session_id: workflowSessionId,
        system: requestOverride?.system || centralBodyEl.value,
        libration_point: librationPoint,
        degree,
        energy: Number.isFinite(energy) ? energy : 0.7,
        section_coord: sectionCoord,
      };
      const data = await fetchCr3bpCenterManifold(requestPayload);
      setCenterData(data);
      appendWorkflowLogs(data?.logs);
      setMiniStatus(
        workflowArtifactCenterStatusEl,
        `Computed degree ${data.degree} center manifold at L${data.libration_point}.`,
      );
      setIcGenerated(true);
      if (Array.isArray(data.seed_state) && data.seed_state.length === 6) {
        const y0 = getRequiredElement("y0Input");
        y0.value = data.seed_state.map((v) => Number(v).toPrecision(16)).join(", ");
        setIcStatus("Center manifold seed pushed to initial state.");
      }
      plotController.renderWorkflowPanel({
        title: `Center manifold coefficients (L${librationPoint})`,
        xLabel: "x",
        yLabel: "y",
        points: [],
        coefficients: data?.coefficients || [],
      });
      plotController.activateWorkflowTab();
      setWorkflowPanelMode("center");
      artifactLibraryController.registerArtifact({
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
      setCenterComputing(false);
      updateArtifactStates();
    }
  }

  async function computePoincareMapArtifact({ requestOverride = null, artifactId = null } = {}) {
    setPoincareComputing(true);
    updateArtifactStates();
    const degree = parseInteger(requestOverride?.degree ?? workflowPoincareDegreeEl?.value, 6);
    const librationPoint = Number((requestOverride?.libration_point ?? workflowPoincareLibrationPointEl?.value) || "1");
    const energy = Number(requestOverride?.energy ?? workflowPoincareEnergyEl?.value);
    const sectionCoord = String((requestOverride?.section_coord ?? workflowPoincareSectionCoordEl?.value) || "q3");
    const axisX = String((requestOverride?.axis_x ?? workflowPoincareAxisXEl?.value) || "q2");
    const axisY = String((requestOverride?.axis_y ?? workflowPoincareAxisYEl?.value) || "p2");
    try {
      setMiniStatus(workflowArtifactPoincareStatusEl, "Computing Poincare map...");
      appendWorkflowLog(`Poincare Map: compute requested for L${librationPoint}`);
      const requestPayload = {
        session_id: workflowSessionId,
        system: requestOverride?.system || centralBodyEl.value,
        libration_point: librationPoint,
        degree,
        energy: Number.isFinite(energy) ? energy : 0.7,
        section_coord: sectionCoord,
        axis_x: axisX,
        axis_y: axisY,
      };
      const data = await fetchCr3bpCenterManifoldMap(requestPayload);
      setPoincareData(data);
      appendWorkflowLogs(data?.logs);
      setPoincareAxisOptions(data?.valid_axes, data?.axis_x, data?.axis_y);
      if (Array.isArray(data.points) && data.points.length > 0) {
        showPoincareMapPanel();
        const artifactRef = artifactLibraryController.registerArtifact({
          id: artifactId,
          type: "poincare_map",
          label: `L${librationPoint} (${axisX},${axisY})`,
          params: requestPayload,
          payload: data,
          summary: `${data.points.length} map points`,
          visible: true,
        });
        setVisiblePoincareArtifactId(artifactRef);
        setMiniStatus(
          workflowArtifactPoincareStatusEl,
          `Computed ${data.points.length} section points (${axisX}, ${axisY}).`,
        );
      } else {
        hidePoincareMapPanel();
        setMiniStatus(workflowArtifactPoincareStatusEl, "No Poincare points returned.", true);
      }
      return data;
    } finally {
      setPoincareComputing(false);
      updateArtifactStates();
    }
  }

  async function computeHeteroclinicWorkflow({ requestOverride = null, artifactId = null } = {}) {
    setHeteroclinicComputing(true);
    updateArtifactStates();
    try {
      setMiniStatus(workflowArtifactHeteroclinicStatusEl, "Computing heteroclinic connections...");
      appendWorkflowLog("Heteroclinic: compute requested");
      const requestPayload = {
        ...buildHeteroclinicRequest(),
        ...(requestOverride && typeof requestOverride === "object" ? requestOverride : {}),
      };
      // #region agent log
      fetch('http://127.0.0.1:7915/ingest/b5286ee8-dc6d-40c5-b0e8-3ace82e0ebaa',{method:'POST',headers:{'Content-Type':'application/json','X-Debug-Session-Id':'3047a5'},body:JSON.stringify({sessionId:'3047a5',runId:'initial',hypothesisId:'H1',location:'web/src/app/workflows/analysis-actions.js:165',message:'heteroclinic request payload',data:{system:requestPayload.system,sourceFamily:requestPayload.source_seed?.family,targetFamily:requestPayload.target_seed?.family,sourceLp:requestPayload.source_seed?.libration_point,targetLp:requestPayload.target_seed?.libration_point,sourceJacobi:requestPayload.source_seed?.target_jacobi ?? null,targetJacobi:requestPayload.target_seed?.target_jacobi ?? null,sourceStable:requestPayload.source_manifold?.stable ?? null,targetStable:requestPayload.target_manifold?.stable ?? null,sourceDirection:requestPayload.source_manifold?.direction ?? null,targetDirection:requestPayload.target_manifold?.direction ?? null,sectionAxis:requestPayload.section?.section_axis,sectionOffset:requestPayload.section?.section_offset ?? null,planeCoords:requestPayload.section?.plane_coords ?? null,direction:requestPayload.section?.direction ?? null,deltaVTol:requestPayload.search?.delta_v_tol ?? null,ballisticTol:requestPayload.search?.ballistic_tol ?? null,eps2d:requestPayload.search?.eps2d ?? null},timestamp:Date.now()})}).catch(()=>{});
      // #endregion
      const data = await fetchCr3bpHeteroclinicConnections(requestPayload);
      // #region agent log
      fetch('http://127.0.0.1:7915/ingest/b5286ee8-dc6d-40c5-b0e8-3ace82e0ebaa',{method:'POST',headers:{'Content-Type':'application/json','X-Debug-Session-Id':'3047a5'},body:JSON.stringify({sessionId:'3047a5',runId:'initial',hypothesisId:'H4',location:'web/src/app/workflows/analysis-actions.js:169',message:'heteroclinic response summary',data:{connectionCount:Number(data?.connection_count||0),ballisticCount:Number(data?.ballistic_count||0),impulsiveCount:Number(data?.impulsive_count||0),bestDeltaV:Number.isFinite(Number(data?.best_delta_v))?Number(data.best_delta_v):null},timestamp:Date.now()})}).catch(()=>{});
      // #endregion
      setHeteroclinicData(data);
      appendWorkflowLogs(data?.logs);
      showHeteroclinicMapPanel(data);
      const sourceLabel = `L${Number(requestPayload.source_seed?.libration_point || 1)}`;
      const targetLabel = `L${Number(requestPayload.target_seed?.libration_point || 1)}`;
      const planeCoords = Array.isArray(data?.plane_coords) && data.plane_coords.length === 2
        ? data.plane_coords.join(",")
        : String(requestPayload.section?.plane_coords || "y,z");
      const sectionOffset = Number(data?.section_offset);
      const sectionSummary = Number.isFinite(sectionOffset)
        ? `${String(data?.section_axis || requestPayload.section?.section_axis || "x")}=${sectionOffset}`
        : String(data?.section_axis || requestPayload.section?.section_axis || "x");
      artifactLibraryController.registerArtifact({
        id: artifactId,
        type: "heteroclinic_map",
        label: `${sourceLabel} -> ${targetLabel} (${planeCoords})`,
        params: requestPayload,
        payload: data,
        summary: `${Number(data?.points_src?.length || 0)} / ${Number(data?.points_tgt?.length || 0)} section hits on ${sectionSummary}`,
        visible: true,
      });
      const bestDeltaV = Number(data?.best_delta_v);
      setMiniStatus(
        workflowArtifactHeteroclinicStatusEl,
        `Found ${Number(data?.connection_count || 0)} connections (best delta-v ${Number.isFinite(bestDeltaV) ? bestDeltaV.toExponential(3) : "n/a"}).`,
      );
      return data;
    } finally {
      setHeteroclinicComputing(false);
      updateArtifactStates();
    }
  }

  return {
    computeCenterManifoldArtifact,
    computePoincareMapArtifact,
    computeHeteroclinicWorkflow,
  };
}
