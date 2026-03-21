export function createLibrationOverlayController(config) {
  const {
    modelSelectEl,
    centralBodyEl,
    statusEl = null,
    getCurrentFrameType,
    setLibrationPoints,
    clearLibrationPoints,
    getCachedPayloadById,
    registerArtifact,
    appendLog = null,
    updateArtifactStates = null,
    loadPoints,
  } = config || {};

  if (!modelSelectEl || !centralBodyEl) {
    throw new Error("createLibrationOverlayController requires model and central body elements");
  }
  if (typeof getCurrentFrameType !== "function") {
    throw new Error("createLibrationOverlayController requires getCurrentFrameType");
  }
  if (typeof setLibrationPoints !== "function") {
    throw new Error("createLibrationOverlayController requires setLibrationPoints");
  }
  if (typeof clearLibrationPoints !== "function") {
    throw new Error("createLibrationOverlayController requires clearLibrationPoints");
  }
  if (typeof getCachedPayloadById !== "function") {
    throw new Error("createLibrationOverlayController requires getCachedPayloadById");
  }
  if (typeof registerArtifact !== "function") {
    throw new Error("createLibrationOverlayController requires registerArtifact");
  }
  if (typeof loadPoints !== "function") {
    throw new Error("createLibrationOverlayController requires loadPoints");
  }

  let visible = false;
  let loading = false;

  function notifyStateChange() {
    if (typeof updateArtifactStates === "function") {
      updateArtifactStates();
    }
  }

  function setStatus(text, isError = false) {
    if (!statusEl) return;
    const type = isError ? "error" : "";
    const icon = isError ? "✗" : "";
    statusEl.textContent = icon ? `${icon}  ${text}` : (text || "");
    statusEl.className = "mini-status" + (type ? ` mini-status--${type}` : "");
    statusEl.style.color = "";
  }

  function setVisible(nextVisible) {
    visible = Boolean(nextVisible);
  }

  function isVisible() {
    return visible;
  }

  function isLoading() {
    return loading;
  }

  function clearOverlay() {
    clearLibrationPoints();
    visible = false;
    setStatus("");
    notifyStateChange();
  }

  async function showOverlay({ systemOverride = null, artifactId = null, forceRefresh = false } = {}) {
    if (modelSelectEl.value !== "cr3bp") {
      clearOverlay();
      setStatus("Libration points are available only for CR3BP.", true);
      return;
    }

    if (getCurrentFrameType() !== "cr3bp_rotating") {
      setStatus("Switch frame to CR3BP Rotating to display libration points.", true);
      return;
    }

    const systemId = systemOverride || centralBodyEl.value;
    if (!systemId) {
      setStatus("Select a CR3BP system first.", true);
      return;
    }

    if (!forceRefresh) {
      const cached = getCachedPayloadById(artifactId);
      const cachedPoints = Array.isArray(cached?.points) ? cached.points : [];
      if (cachedPoints.length > 0) {
        setLibrationPoints(cachedPoints);
        visible = true;
        setStatus("L1-L5 displayed in CR3BP rotating frame.");
        registerArtifact({
          id: artifactId,
          type: "libration_points",
          label: systemId,
          params: { system: systemId },
          payload: cached,
          summary: `${cachedPoints.length} points`,
          visible: true,
        });
        notifyStateChange();
        return;
      }
    }

    loading = true;
    notifyStateChange();
    try {
      setStatus("Loading libration points...");
      appendLog?.(`Libration: fetching points for ${systemId}`);
      const data = await loadPoints(systemId);
      const points = Array.isArray(data?.points) ? data.points : [];
      setLibrationPoints(points);
      visible = true;
      setStatus("L1-L5 displayed in CR3BP rotating frame.");
      appendLog?.("Libration: displayed L1-L5 overlay");
      registerArtifact({
        id: artifactId,
        type: "libration_points",
        label: systemId,
        params: { system: systemId },
        payload: data,
        summary: `${points.length} points`,
        visible: true,
      });
    } finally {
      loading = false;
      notifyStateChange();
    }
  }

  function showCurrentSystem({ artifactIdForSystem, forceRefresh = false } = {}) {
    const systemId = centralBodyEl.value;
    if (!systemId) return Promise.resolve();
    return showOverlay({
      systemOverride: systemId,
      artifactId: typeof artifactIdForSystem === "function" ? artifactIdForSystem(systemId) : null,
      forceRefresh,
    });
  }

  return {
    clearOverlay,
    isLoading,
    isVisible,
    setStatus,
    setVisible,
    showCurrentSystem,
    showOverlay,
  };
}
