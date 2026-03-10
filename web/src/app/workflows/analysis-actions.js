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
    workflowPoincareSeedingEl,
    workflowPoincareNSeedsEl,
    workflowPoincareIterationsEl,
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
    const seedingStrategy = String((requestOverride?.seeding_strategy ?? workflowPoincareSeedingEl?.value) || "axis_aligned");
    const nSeeds = parseInteger(requestOverride?.n_seeds ?? workflowPoincareNSeedsEl?.value, 20);
    const iterations = parseInteger(requestOverride?.iterations ?? workflowPoincareIterationsEl?.value, 10);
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
        seeding_strategy: seedingStrategy,
        n_seeds: nSeeds,
        iterations,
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
      const hasOverride = requestOverride && typeof requestOverride === "object" && Object.keys(requestOverride).length > 0;
      const requestPayload = hasOverride
        ? { ...requestOverride }
        : buildHeteroclinicRequest();
      const data = await fetchCr3bpHeteroclinicConnections(requestPayload);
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
      const connectionCount = Number(data?.connection_count || 0);
      const sourceHitCount = Number(data?.points_src?.length || 0);
      const targetHitCount = Number(data?.points_tgt?.length || 0);
      const bestDeltaV = Number(data?.best_delta_v);
      setMiniStatus(
        workflowArtifactHeteroclinicStatusEl,
        connectionCount > 0
          ? `Found ${connectionCount} connections (best delta-v ${Number.isFinite(bestDeltaV) ? bestDeltaV.toExponential(3) : "n/a"}).`
          : `No connections found; plotted ${sourceHitCount} source and ${targetHitCount} target section hits for inspection.`,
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
