/**
 * Manages CR3BP overlay visibility state and scene integration.
 * Encapsulates show/hide/clear logic for orbits, families, manifolds,
 * Poincare maps, and heteroclinic intersections.
 */

// ---------------------------------------------------------------------------
// Scene overlay slot factory — shared by orbit, orbitFamily, manifold
// ---------------------------------------------------------------------------

function createSceneOverlaySlot({ defaultOverlayId, setScene, clearScene, statusEl, getLibraryVisible, setMiniStatus, onStateChange }) {
  let data = null;
  let visible = false;

  function show(d = data, overlayId = defaultOverlayId) {
    if (!d) return;
    setScene(d, overlayId);
    visible = true;
    onStateChange();
  }

  function clearOverlay() {
    clearScene(defaultOverlayId);
    visible = getLibraryVisible();
    onStateChange();
  }

  function clearData() {
    data = null;
    clearOverlay();
    setMiniStatus(statusEl, "");
  }

  return {
    show,
    clearOverlay,
    clearData,
    getData: () => data,
    setData: (d) => { data = d; },
    isVisible: () => visible,
    refreshVisible: () => { visible = getLibraryVisible(); },
  };
}

// ---------------------------------------------------------------------------
// Main overlay manager
// ---------------------------------------------------------------------------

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

  let centerData = null;
  let poincareData = null;
  let poincareVisible = false;
  let heteroclinicData = null;
  let heteroclinicVisible = false;
  let workflowPanelMode = null;
  let visiblePoincareArtifactId = null;

  let onStateChange = () => {};

  // --- Scene overlays (orbit, orbitFamily, manifold) ---

  const orbit = createSceneOverlaySlot({
    defaultOverlayId: "active-orbit",
    setScene: (d, id) => { if (Array.isArray(d?.states) && d.states.length >= 2) setCr3bpOrbit(d.states, id); },
    clearScene: (id) => clearCr3bpOrbitOverlay(id),
    statusEl: orbitStatusEl,
    getLibraryVisible: () => getArtifactLibraryController().isAnyVisible("orbit"),
    setMiniStatus,
    onStateChange: () => onStateChange(),
  });

  const orbitFamily = createSceneOverlaySlot({
    defaultOverlayId: "active-family",
    setScene: (d, id) => { if (d?.trajectories?.length) setCr3bpOrbitFamily(d.trajectories, id); },
    clearScene: (id) => clearCr3bpOrbitFamilyOverlay(id),
    statusEl: familyStatusEl,
    getLibraryVisible: () => getArtifactLibraryController().isAnyVisible("orbit_family"),
    setMiniStatus,
    onStateChange: () => onStateChange(),
  });

  const manifold = createSceneOverlaySlot({
    defaultOverlayId: "active-manifold",
    setScene: (d, id) => { if (d?.trajectories?.length) setCr3bpManifold(d.trajectories, id); },
    clearScene: (id) => clearCr3bpManifoldOverlay(id),
    statusEl: manifoldStatusEl,
    getLibraryVisible: () => getArtifactLibraryController().isAnyVisible("manifold"),
    setMiniStatus,
    onStateChange: () => onStateChange(),
  });

  // --- Poincare Map (panel overlay) ---

  function formatSectionDescriptor(data) {
    const axis = String(data?.section_axis || "x");
    const offset = Number(data?.section_offset);
    const planeCoords = Array.isArray(data?.plane_coords) ? data.plane_coords : [];
    const planeLabel = planeCoords.length === 2 ? `${planeCoords[0]}-${planeCoords[1]}` : "section";
    const axisLabel = Number.isFinite(offset) ? `${axis} = ${offset}` : axis;
    return `${axisLabel} (${planeLabel})`;
  }

  async function showPoincareMapPanel() {
    if (!poincareData?.points?.length) return;
    await plotController.renderWorkflowPanel({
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

  async function hidePoincareMapPanel() {
    if (workflowPanelMode === "poincare") {
      await plotController.renderWorkflowPanel({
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

  async function clearPoincareMapData() {
    poincareData = null;
    await hidePoincareMapPanel();
    setMiniStatus(poincareStatusEl, "");
  }

  // --- Heteroclinic (panel overlay) ---

  async function showHeteroclinicMapPanel(data = heteroclinicData) {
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
    await plotController.renderWorkflowPanel({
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

  async function hideHeteroclinicMapPanel() {
    if (workflowPanelMode === "heteroclinic") {
      await plotController.renderWorkflowPanel({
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

  async function clearHeteroclinicData() {
    heteroclinicData = null;
    await hideHeteroclinicMapPanel();
    setMiniStatus(heteroclinicStatusEl, "");
  }

  // --- State accessors ---

  function refreshFlagsFromLibrary() {
    orbit.refreshVisible();
    orbitFamily.refreshVisible();
    manifold.refreshVisible();
    poincareVisible = Boolean(visiblePoincareArtifactId);
  }

  function getState() {
    return {
      orbitData: orbit.getData(),
      orbitVisible: orbit.isVisible(),
      orbitFamilyData: orbitFamily.getData(),
      orbitFamilyVisible: orbitFamily.isVisible(),
      manifoldData: manifold.getData(),
      manifoldVisible: manifold.isVisible(),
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
    showOrbitOverlay: orbit.show,
    clearOrbitOverlay: orbit.clearOverlay,
    clearOrbitData: orbit.clearData,
    getOrbitData: orbit.getData,
    setOrbitData: orbit.setData,
    isOrbitVisible: orbit.isVisible,

    // Orbit Family
    showOrbitFamilyOverlay: orbitFamily.show,
    clearOrbitFamilyOverlay: orbitFamily.clearOverlay,
    clearOrbitFamilyData: orbitFamily.clearData,
    getOrbitFamilyData: orbitFamily.getData,
    setOrbitFamilyData: orbitFamily.setData,
    isOrbitFamilyVisible: orbitFamily.isVisible,

    // Manifold
    showManifoldOverlay: manifold.show,
    clearManifoldOverlay: manifold.clearOverlay,
    clearManifoldData: manifold.clearData,
    getManifoldData: manifold.getData,
    setManifoldData: manifold.setData,
    isManifoldVisible: manifold.isVisible,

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
