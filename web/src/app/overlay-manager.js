/**
 * Manages CR3BP overlay visibility state and scene integration.
 * Encapsulates show/hide/clear logic for orbits, families, manifolds,
 * Poincare maps, and heteroclinic intersections.
 */
export function createOverlayManager(config) {
  const {
    plotController,
    getArtifactLibraryController,
    setMiniStatus,
    scene,
    statusElements,
  } = config;

  const {
    setCr3bpOrbit,
    clearCr3bpOrbitOverlay,
    setCr3bpOrbitFamily,
    clearCr3bpOrbitFamilyOverlay,
    setCr3bpManifold,
    clearCr3bpManifoldOverlay,
  } = scene;

  const {
    orbitStatusEl,
    familyStatusEl,
    manifoldStatusEl,
    poincareStatusEl,
    heteroclinicStatusEl,
  } = statusElements;

  // Mutable overlay state
  let orbitData = null;
  let orbitVisible = false;
  let orbitFamilyData = null;
  let orbitFamilyVisible = false;
  let manifoldData = null;
  let manifoldVisible = false;
  let centerData = null;
  let poincareData = null;
  let poincareVisible = false;
  let heteroclinicData = null;
  let heteroclinicVisible = false;
  let workflowPanelMode = null;
  let visiblePoincareArtifactId = null;

  function formatSectionDescriptor(data) {
    const axis = String(data?.section_axis || "x");
    const offset = Number(data?.section_offset);
    const planeCoords = Array.isArray(data?.plane_coords) ? data.plane_coords : [];
    const planeLabel = planeCoords.length === 2 ? `${planeCoords[0]}-${planeCoords[1]}` : "section";
    const axisLabel = Number.isFinite(offset) ? `${axis} = ${offset}` : axis;
    return `${axisLabel} (${planeLabel})`;
  }

  let onStateChange = () => {};

  // --- Orbit ---
  function showOrbitOverlay(data = orbitData, overlayId = "active-orbit") {
    if (!Array.isArray(data?.states) || data.states.length < 2) return;
    setCr3bpOrbit(data.states, overlayId);
    orbitVisible = true;
    onStateChange();
  }

  function clearOrbitOverlay() {
    clearCr3bpOrbitOverlay("active-orbit");
    orbitVisible = getArtifactLibraryController().isAnyVisible("orbit");
    onStateChange();
  }

  function clearOrbitData() {
    orbitData = null;
    clearOrbitOverlay();
    setMiniStatus(orbitStatusEl, "");
  }

  // --- Orbit Family ---
  function showOrbitFamilyOverlay(data = orbitFamilyData, overlayId = "active-family") {
    if (!data?.trajectories?.length) return;
    setCr3bpOrbitFamily(data.trajectories, overlayId);
    orbitFamilyVisible = true;
    onStateChange();
  }

  function clearOrbitFamilyOverlay() {
    clearCr3bpOrbitFamilyOverlay("active-family");
    orbitFamilyVisible = getArtifactLibraryController().isAnyVisible("orbit_family");
    onStateChange();
  }

  function clearOrbitFamilyData() {
    orbitFamilyData = null;
    clearOrbitFamilyOverlay();
    setMiniStatus(familyStatusEl, "");
  }

  // --- Manifold ---
  function showManifoldOverlay(data = manifoldData, overlayId = "active-manifold") {
    if (!data?.trajectories?.length) return;
    setCr3bpManifold(data.trajectories, overlayId);
    manifoldVisible = true;
    onStateChange();
  }

  function clearManifoldOverlay() {
    clearCr3bpManifoldOverlay("active-manifold");
    manifoldVisible = getArtifactLibraryController().isAnyVisible("manifold");
    onStateChange();
  }

  function clearManifoldData() {
    manifoldData = null;
    clearManifoldOverlay();
    setMiniStatus(manifoldStatusEl, "");
  }

  // --- Poincare Map ---
  function showPoincareMapPanel() {
    if (!poincareData?.points?.length) return;
    plotController.renderWorkflowPanel({
      title: `Poincare Map (${poincareData.section_coord})`,
      xLabel: poincareData.axis_x,
      yLabel: poincareData.axis_y,
      points: poincareData.points,
      coefficients: poincareData.coefficients || [],
    });
    plotController.activateWorkflowTab();
    workflowPanelMode = "poincare";
    poincareVisible = true;
    onStateChange();
  }

  function hidePoincareMapPanel() {
    if (workflowPanelMode === "poincare") {
      plotController.renderWorkflowPanel({
        title: "Workflow plot",
        xLabel: "x",
        yLabel: "y",
        points: [],
      });
      workflowPanelMode = null;
    }
    poincareVisible = false;
    onStateChange();
  }

  function clearPoincareMapData() {
    poincareData = null;
    hidePoincareMapPanel();
    setMiniStatus(poincareStatusEl, "");
  }

  // --- Heteroclinic ---
  function showHeteroclinicMapPanel(data = heteroclinicData) {
    if (!data) return;
    const sourcePoints = Array.isArray(data.points_src) ? data.points_src : [];
    const targetPoints = Array.isArray(data.points_tgt) ? data.points_tgt : [];
    const connectionPoints = Array.isArray(data.connections)
      ? data.connections.map((item) => item?.point2d).filter((p) => Array.isArray(p) && Number.isFinite(p[0]) && Number.isFinite(p[1]))
      : [];
    const labels = Array.isArray(data.labels) ? data.labels : [];
    const xLabel = String(labels[0] || data?.plane_coords?.[0] || "x");
    const yLabel = String(labels[1] || data?.plane_coords?.[1] || "y");
    const bestDeltaV = Number(data?.best_delta_v);
    const sectionDescriptor = formatSectionDescriptor(data);
    const direction = Number(data?.direction);
    const summaryHtml = `
      <div class="workflow-meta-title">Synodic section map</div>
      <div class="workflow-meta-empty">
        Section: ${sectionDescriptor}<br />
        Crossing direction: ${direction === 1 || direction === -1 ? direction : "both"}<br />
        Source section hits: ${sourcePoints.length}<br />
        Target section hits: ${targetPoints.length}<br />
        Candidates: ${Number(data?.connection_count || 0)}<br />
        Ballistic: ${Number(data?.ballistic_count || 0)}<br />
        Impulsive: ${Number(data?.impulsive_count || 0)}<br />
        Best &Delta;v: ${Number.isFinite(bestDeltaV) ? bestDeltaV.toExponential(3) : "n/a"}
      </div>
    `;
    plotController.renderWorkflowPanel({
      title: `Synodic Section Map (${sectionDescriptor})`,
      xLabel,
      yLabel,
      traces: [
        { name: "Source manifold Poincare hits", points: sourcePoints, color: "#58d5ff", size: 3, opacity: 0.45, symbol: "circle" },
        { name: "Target manifold Poincare hits", points: targetPoints, color: "#b083ff", size: 3, opacity: 0.45, symbol: "diamond" },
        { name: "Accepted connections", points: connectionPoints, color: "#ff9f43", size: 5, opacity: 0.95, symbol: "x" },
      ],
      metaHtml: summaryHtml,
      showLegend: true,
    });
    plotController.activateWorkflowTab();
    workflowPanelMode = "heteroclinic";
    heteroclinicVisible = true;
    onStateChange();
  }

  function hideHeteroclinicMapPanel() {
    if (workflowPanelMode === "heteroclinic") {
      plotController.renderWorkflowPanel({
        title: "Workflow plot",
        xLabel: "x",
        yLabel: "y",
        points: [],
      });
      workflowPanelMode = null;
    }
    heteroclinicVisible = false;
    onStateChange();
  }

  function clearHeteroclinicData() {
    heteroclinicData = null;
    hideHeteroclinicMapPanel();
    setMiniStatus(heteroclinicStatusEl, "");
  }

  // --- State accessors ---
  function refreshFlagsFromLibrary() {
    const lib = getArtifactLibraryController();
    orbitVisible = lib.isAnyVisible("orbit");
    orbitFamilyVisible = lib.isAnyVisible("orbit_family");
    manifoldVisible = lib.isAnyVisible("manifold");
    poincareVisible = Boolean(visiblePoincareArtifactId);
  }

  function getState() {
    return {
      orbitData,
      orbitVisible,
      orbitFamilyData,
      orbitFamilyVisible,
      manifoldData,
      manifoldVisible,
      centerData,
      poincareData,
      poincareVisible,
      heteroclinicData,
      heteroclinicVisible,
      workflowPanelMode,
      visiblePoincareArtifactId,
    };
  }

  return {
    // Orbit
    showOrbitOverlay,
    clearOrbitOverlay,
    clearOrbitData,
    getOrbitData: () => orbitData,
    setOrbitData: (d) => { orbitData = d; },
    isOrbitVisible: () => orbitVisible,

    // Orbit Family
    showOrbitFamilyOverlay,
    clearOrbitFamilyOverlay,
    clearOrbitFamilyData,
    getOrbitFamilyData: () => orbitFamilyData,
    setOrbitFamilyData: (d) => { orbitFamilyData = d; },
    isOrbitFamilyVisible: () => orbitFamilyVisible,

    // Manifold
    showManifoldOverlay,
    clearManifoldOverlay,
    clearManifoldData,
    getManifoldData: () => manifoldData,
    setManifoldData: (d) => { manifoldData = d; },
    isManifoldVisible: () => manifoldVisible,

    // Poincare
    showPoincareMapPanel,
    hidePoincareMapPanel,
    clearPoincareMapData,
    getPoincareData: () => poincareData,
    setPoincareData: (d) => { poincareData = d; },
    isPoincareVisible: () => poincareVisible,
    getVisiblePoincareArtifactId: () => visiblePoincareArtifactId,
    setVisiblePoincareArtifactId: (id) => { visiblePoincareArtifactId = id; },

    // Heteroclinic
    showHeteroclinicMapPanel,
    hideHeteroclinicMapPanel,
    clearHeteroclinicData,
    getHeteroclinicData: () => heteroclinicData,
    setHeteroclinicData: (d) => { heteroclinicData = d; },
    isHeteroclinicVisible: () => heteroclinicVisible,

    // Center manifold
    getCenterData: () => centerData,
    setCenterData: (d) => { centerData = d; },

    // State queries
    getWorkflowPanelMode: () => workflowPanelMode,
    setWorkflowPanelMode: (m) => { workflowPanelMode = m; },
    getState,
    refreshFlagsFromLibrary,
    setOnStateChange: (fn) => { onStateChange = fn; },
  };
}
