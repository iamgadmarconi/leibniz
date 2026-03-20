/**
 * Pure-ish form helpers for the CR3BP workflow UI.
 * Handles select-option syncing, seed request building, etc.
 */

export function setupWorkflowSubmenus(root = document) {
  const menuHosts = Array.from(root.querySelectorAll("[data-workflow-menu-group]"));
  for (const host of menuHosts) {
    const row = host.closest(".workflow-tool-block, .workflow-artifact-row");
    if (!row) continue;
    const buttons = Array.from(host.querySelectorAll("[data-workflow-menu-tab]"));
    const panels = Array.from(row.querySelectorAll("[data-workflow-menu-panel]"));
    if (buttons.length === 0 || panels.length === 0) continue;
    const setActive = (tabId) => {
      for (const btn of buttons) {
        btn.classList.toggle("active", btn.getAttribute("data-workflow-menu-tab") === tabId);
      }
      for (const panel of panels) {
        panel.classList.toggle("active", panel.getAttribute("data-workflow-menu-panel") === tabId);
      }
    };
    for (const btn of buttons) {
      btn.addEventListener("click", () => setActive(btn.getAttribute("data-workflow-menu-tab")));
    }
    setActive(buttons[0].getAttribute("data-workflow-menu-tab"));
  }
}

export function inferValidAxes(sectionCoord) {
  const key = String(sectionCoord || "").toLowerCase();
  if (key === "q3" || key === "p3") return ["q2", "p2"];
  if (key === "q2" || key === "p2") return ["q3", "p3"];
  return ["q2", "p2"];
}

export function setPoincareAxisOptions(axisXEl, axisYEl, validAxes, preferredX = null, preferredY = null) {
  if (!axisXEl || !axisYEl) return;
  const axes = Array.isArray(validAxes) && validAxes.length >= 2 ? validAxes : ["q2", "p2"];
  const prevX = preferredX || axisXEl.value;
  const prevY = preferredY || axisYEl.value;
  axisXEl.innerHTML = "";
  axisYEl.innerHTML = "";
  for (const axis of axes) {
    const optX = document.createElement("option");
    optX.value = axis;
    optX.textContent = axis;
    axisXEl.appendChild(optX);
    const optY = document.createElement("option");
    optY.value = axis;
    optY.textContent = axis;
    axisYEl.appendChild(optY);
  }
  axisXEl.value = axes.includes(prevX) ? prevX : axes[0];
  axisYEl.value = axes.includes(prevY) ? prevY : (axes[1] || axes[0]);
  if (axisXEl.value === axisYEl.value && axes.length > 1) {
    axisYEl.value = axes.find((x) => x !== axisXEl.value) || axes[0];
  }
}

export function syncOrbitFamilyTargetAxisOptions(familyEl, targetParameterEl) {
  if (!targetParameterEl) return;
  const family = String(familyEl?.value || "halo").toLowerCase();
  const previous = String(targetParameterEl.value || "amplitude").toLowerCase();
  const allowedByFamily = {
    halo: ["amplitude", "jacobi", "advanced"],
    lyapunov: ["amplitude", "jacobi", "advanced"],
    vertical: ["amplitude", "jacobi", "advanced"],
    lissajous: ["amplitude"],
  };
  const allowed = allowedByFamily[family] || ["auto"];
  targetParameterEl.innerHTML = "";
  for (const axis of allowed) {
    const option = document.createElement("option");
    option.value = axis;
    option.textContent = axis.charAt(0).toUpperCase() + axis.slice(1);
    targetParameterEl.appendChild(option);
  }
  targetParameterEl.value = allowed.includes(previous) ? previous : allowed[0];
}

export function syncOrbitSeedParamVisibility(familyEl, fieldEls) {
  const family = String(familyEl?.value || "halo").toLowerCase();
  const setVisible = (el, visible) => {
    if (!el) return;
    el.style.display = visible ? "" : "none";
  };
  const setLabel = (el, labelText) => {
    if (!el) return;
    const label = el.querySelector("label");
    if (label) label.textContent = labelText;
  };
  const continuation = String(fieldEls.targetParameterEl?.value || "amplitude").toLowerCase();
  const isHalo = family === "halo";
  const isLyapunov = family === "lyapunov";
  const isVertical = family === "vertical";
  const isLissajous = family === "lissajous";
  const showTargetJacobi = !isLissajous && (continuation === "jacobi" || continuation === "advanced");
  const showAmplitudeFields = continuation !== "jacobi";
  setLabel(fieldEls.amplitudeX, "Amplitude X");
  setLabel(fieldEls.amplitudeY, "Amplitude Y");
  setLabel(fieldEls.amplitudeZ, "Amplitude Z");
  setLabel(fieldEls.targetJacobi, "Target Jacobi");
  setVisible(fieldEls.zenith, isHalo);
  setVisible(fieldEls.amplitudeX, isLyapunov && showAmplitudeFields);
  setVisible(fieldEls.amplitudeY, isLissajous);
  setVisible(fieldEls.amplitudeZ, (isHalo || isVertical || isLissajous) && showAmplitudeFields);
  setVisible(fieldEls.targetJacobi, showTargetJacobi);
  setVisible(fieldEls.phi, isLissajous);
  setVisible(fieldEls.psi, isLissajous);
}

export function syncHeteroclinicPlaneCoordOptions(sectionAxisEl, planeCoordXEl, planeCoordYEl) {
  if (!sectionAxisEl || !planeCoordXEl || !planeCoordYEl) return;
  const axis = String(sectionAxisEl.value || "x").toLowerCase();
  const candidates = ["x", "y", "z"].filter((item) => item !== axis);
  const prevX = planeCoordXEl.value;
  const prevY = planeCoordYEl.value;
  planeCoordXEl.innerHTML = "";
  planeCoordYEl.innerHTML = "";
  for (const item of candidates) {
    const optionX = document.createElement("option");
    optionX.value = item;
    optionX.textContent = item;
    planeCoordXEl.appendChild(optionX);
    const optionY = document.createElement("option");
    optionY.value = item;
    optionY.textContent = item;
    planeCoordYEl.appendChild(optionY);
  }
  planeCoordXEl.value = candidates.includes(prevX) ? prevX : candidates[0];
  planeCoordYEl.value = candidates.includes(prevY) ? prevY : (candidates[1] || candidates[0]);
  if (planeCoordXEl.value === planeCoordYEl.value && candidates.length > 1) {
    planeCoordYEl.value = candidates.find((item) => item !== planeCoordXEl.value) || candidates[0];
  }
}

/**
 * Build a seed request for orbit IC generation.
 */
export function buildOrbitSeedRequest(config) {
  const {
    workflowSessionId,
    centralBodyEl,
    workflowOrbitFamilyEl,
    workflowOrbitLibrationPointEl,
    workflowOrbitZenithEl,
    workflowOrbitAmplitudeXEl,
    workflowOrbitAmplitudeYEl,
    workflowOrbitAmplitudeZEl,
    workflowOrbitTargetJacobiEl,
    workflowFamilyTargetParameterEl,
    workflowOrbitPhiEl,
    workflowOrbitPsiEl,
    parsePositiveNumber,
  } = config;

  const family = String(workflowOrbitFamilyEl?.value || "halo");
  const librationPoint = Number(workflowOrbitLibrationPointEl?.value || "1");
  const req = {
    session_id: workflowSessionId,
    system: centralBodyEl.value,
    family,
    libration_point: librationPoint,
    zenith: String(workflowOrbitZenithEl?.value || "northern"),
  };
  const amplitudeX = parsePositiveNumber(workflowOrbitAmplitudeXEl?.value, null);
  const amplitudeY = parsePositiveNumber(workflowOrbitAmplitudeYEl?.value, null);
  const amplitudeZ = parsePositiveNumber(workflowOrbitAmplitudeZEl?.value, null);
  const targetJacobiRaw = workflowOrbitTargetJacobiEl?.value;
  const targetJacobi = targetJacobiRaw ? Number(targetJacobiRaw) : NaN;
  const targetParameter = String(workflowFamilyTargetParameterEl?.value || "amplitude").toLowerCase();
  if (amplitudeX != null) req.amplitude_x = amplitudeX;
  if (amplitudeY != null) req.amplitude_y = amplitudeY;
  if (amplitudeZ != null) req.amplitude_z = amplitudeZ;
  if (
    family.toLowerCase() !== "lissajous"
    && (targetParameter === "jacobi" || targetParameter === "advanced")
    && Number.isFinite(targetJacobi) && targetJacobi !== 0
  ) req.target_jacobi = targetJacobi;
  if (family.toLowerCase() === "lissajous") {
    const phi = Number(workflowOrbitPhiEl?.value ?? 0);
    const psi = Number(workflowOrbitPsiEl?.value ?? 0);
    if (Number.isFinite(phi)) req.phi = phi;
    if (Number.isFinite(psi)) req.psi = psi;
  }
  return req;
}

/**
 * Build a heteroclinic search request from the workflow form state.
 */
export function buildHeteroclinicRequest(config) {
  const {
    workflowSessionId,
    centralBodyEl,
    workflowHeteroclinicSourceArtifactEl,
    workflowHeteroclinicTargetArtifactEl,
    workflowHeteroclinicSectionAxisEl,
    workflowHeteroclinicSectionOffsetEl,
    workflowHeteroclinicPlaneCoordXEl,
    workflowHeteroclinicPlaneCoordYEl,
    workflowHeteroclinicDirectionEl,
    workflowHeteroclinicDeltaVTolEl,
    workflowHeteroclinicBallisticTolEl,
    workflowHeteroclinicEps2dEl,
    workflowHeteroclinicWorkersEl,
    parsePositiveNumber,
    parseInteger,
    artifactLibraryController,
  } = config;

  const sourceId = String(workflowHeteroclinicSourceArtifactEl?.value || "");
  const targetId = String(workflowHeteroclinicTargetArtifactEl?.value || "");
  if (!sourceId || !targetId) {
    throw new Error("Select source and target manifold artifacts first.");
  }
  if (sourceId === targetId) {
    throw new Error("Select two distinct manifold artifacts (source and target).");
  }
  const source = artifactLibraryController.getArtifactById(sourceId);
  const target = artifactLibraryController.getArtifactById(targetId);
  if (!source || !target) {
    throw new Error("Selected manifold artifacts are no longer available. Recreate them and retry.");
  }
  const sourceParams = source.params && typeof source.params === "object" ? source.params : {};
  const targetParams = target.params && typeof target.params === "object" ? target.params : {};
  const sourceSystem = String(sourceParams.system || centralBodyEl.value);
  const targetSystem = String(targetParams.system || centralBodyEl.value);
  if (sourceSystem !== targetSystem) {
    throw new Error("Source and target manifolds must belong to the same CR3BP system.");
  }
  const directionRaw = String(workflowHeteroclinicDirectionEl?.value || "both").trim();
  const direction = directionRaw === "1" ? 1 : (directionRaw === "-1" ? -1 : null);
  const sectionOffsetRaw = String(workflowHeteroclinicSectionOffsetEl?.value ?? "").trim();
  const sectionOffsetValue = sectionOffsetRaw === "" ? null : Number(sectionOffsetRaw);
  const workersValue = parseInteger(workflowHeteroclinicWorkersEl?.value, null);
  const buildSeed = (params) => ({
    family: String(params.family || "halo").toLowerCase(),
    libration_point: Number(params.libration_point || 1),
    amplitude_x: Number.isFinite(Number(params.amplitude_x)) ? Number(params.amplitude_x) : null,
    amplitude_z: Number.isFinite(Number(params.amplitude_z)) ? Number(params.amplitude_z) : null,
    zenith: String(params.zenith || "northern").toLowerCase(),
    target_jacobi: Number.isFinite(Number(params.target_jacobi)) ? Number(params.target_jacobi) : null,
  });
  const buildManifold = (params) => ({
    stable: Boolean(params.stable),
    direction: String(params.direction || "positive"),
    step: parsePositiveNumber(params.step, 0.02),
    integration_fraction: parsePositiveNumber(params.integration_fraction, 0.75),
    eigenvector_index: parseInteger(params.eigenvector_index, 1),
    displacement: parsePositiveNumber(params.displacement, 1e-6),
    dt: parsePositiveNumber(params.dt, 1e-3),
    method: String(params.method || "adaptive"),
    order: parseInteger(params.order, 8),
    propagation_steps: parseInteger(params.propagation_steps, 1000),
  });
  return {
    session_id: workflowSessionId,
    system: sourceSystem,
    source_seed: buildSeed(sourceParams),
    target_seed: buildSeed(targetParams),
    source_manifold: buildManifold(sourceParams),
    target_manifold: buildManifold(targetParams),
    section: {
      section_axis: String(workflowHeteroclinicSectionAxisEl?.value || "x"),
      section_offset: Number.isFinite(sectionOffsetValue) ? sectionOffsetValue : null,
      plane_coords: [
        String(workflowHeteroclinicPlaneCoordXEl?.value || "y"),
        String(workflowHeteroclinicPlaneCoordYEl?.value || "z"),
      ],
      direction,
    },
    search: {
      delta_v_tol: parsePositiveNumber(workflowHeteroclinicDeltaVTolEl?.value, 1.0),
      ballistic_tol: parsePositiveNumber(workflowHeteroclinicBallisticTolEl?.value, 1e-8),
      eps2d: parsePositiveNumber(workflowHeteroclinicEps2dEl?.value, 0.1),
      n_workers: workersValue,
    },
    source_artifact_id: sourceId,
    target_artifact_id: targetId,
  };
}

/**
 * Build the CR3BP seed request (sidebar IC section).
 */
export function buildCr3bpSeedRequest(config) {
  const {
    workflowSessionId,
    centralBodyEl,
    cr3bpFamilyEl,
    cr3bpLibrationPointEl,
    cr3bpZenithEl,
    cr3bpAmplitudeXEl,
    cr3bpAmplitudeZEl,
    cr3bpTargetJacobiEl,
    parsePositiveNumber,
  } = config;

  const family = String(cr3bpFamilyEl?.value || "halo");
  const librationPoint = Number(cr3bpLibrationPointEl?.value || "1");
  const req = {
    session_id: workflowSessionId,
    system: centralBodyEl.value,
    family,
    libration_point: librationPoint,
    zenith: String(cr3bpZenithEl?.value || "northern"),
  };
  const amplitudeX = parsePositiveNumber(cr3bpAmplitudeXEl?.value, null);
  const amplitudeZ = parsePositiveNumber(cr3bpAmplitudeZEl?.value, null);
  const targetJacobi = Number(cr3bpTargetJacobiEl?.value);
  if (amplitudeX != null) req.amplitude_x = amplitudeX;
  if (amplitudeZ != null) req.amplitude_z = amplitudeZ;
  if (Number.isFinite(targetJacobi)) req.target_jacobi = targetJacobi;
  return req;
}
