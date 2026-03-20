import { computeCr3bpMu, getBodyDisplayName, getCr3bpSystemSpec } from "./body-systems.js";
import { parsePositiveFloat } from "./parsers.js";

export function isCr3bpMode(ctx) {
  return !!ctx.state.cr3bpMode;
}

export function setCr3bpIcStatus(ctx, text, isError = false) {
  const statusEl = ctx.elements.optional.cr3bpIcStatus;
  if (!statusEl) return;
  statusEl.textContent = text || "";
  statusEl.style.color = isError ? "var(--danger)" : "var(--muted)";
}

export function syncCr3bpIcControls(ctx) {
  const familyEl = ctx.elements.optional.cr3bpFamily;
  if (!familyEl) return;
  const family = familyEl.value;
  const setLabelAndPlaceholder = (inputEl, labelText, placeholderText = "") => {
    if (!inputEl) return;
    const wrapper = inputEl.parentElement;
    const label = wrapper ? wrapper.querySelector("label") : null;
    if (label) label.textContent = labelText;
    inputEl.placeholder = placeholderText;
  };

  if (ctx.elements.optional.cr3bpZenithWrap) {
    ctx.elements.optional.cr3bpZenithWrap.style.display = family === "halo" ? "" : "none";
  }
  if (ctx.elements.optional.cr3bpAmplitudeXWrap) {
    ctx.elements.optional.cr3bpAmplitudeXWrap.style.display = family === "lyapunov" ? "" : "none";
  }
  if (ctx.elements.optional.cr3bpAmplitudeYWrap) {
    ctx.elements.optional.cr3bpAmplitudeYWrap.style.display = family === "lissajous" ? "" : "none";
  }
  if (ctx.elements.optional.cr3bpAmplitudeZWrap) {
    ctx.elements.optional.cr3bpAmplitudeZWrap.style.display = ["halo", "vertical", "lissajous"].includes(family)
      ? ""
      : "none";
  }
  if (ctx.elements.optional.cr3bpPhaseRow) {
    ctx.elements.optional.cr3bpPhaseRow.style.display = family === "lissajous" ? "flex" : "none";
  }
  if (ctx.elements.optional.cr3bpTargetJacobiWrap) {
    ctx.elements.optional.cr3bpTargetJacobiWrap.style.display = family === "lissajous" ? "none" : "";
  }

  if (family === "halo") {
    setLabelAndPlaceholder(
      ctx.elements.optional.cr3bpAmplitudeZ,
      "Amplitude Z",
      "0.2",
    );
  } else if (family === "vertical") {
    setLabelAndPlaceholder(
      ctx.elements.optional.cr3bpAmplitudeZ,
      "Amplitude Z",
      "0.05",
    );
  } else if (family === "lissajous") {
    setLabelAndPlaceholder(
      ctx.elements.optional.cr3bpAmplitudeY,
      "Amplitude Y",
      "0.02",
    );
    setLabelAndPlaceholder(
      ctx.elements.optional.cr3bpAmplitudeZ,
      "Amplitude Z",
      "0.02",
    );
    setLabelAndPlaceholder(
      ctx.elements.optional.cr3bpPhi,
      "phi (rad, optional)",
      "0.0",
    );
    setLabelAndPlaceholder(
      ctx.elements.optional.cr3bpPsi,
      "psi (rad, optional)",
      "0.0",
    );
  } else if (family === "lyapunov") {
    setLabelAndPlaceholder(
      ctx.elements.optional.cr3bpAmplitudeX,
      "Amplitude X",
      "0.01",
    );
  }
}

export function populateCentralBodyAsSystems(ctx) {
  const centralBodyEl = ctx.elements.required.centralBody;
  centralBodyEl.innerHTML = "";
  for (const spec of ctx.cr3bpSystems) {
    const option = ctx.root.createElement("option");
    option.value = spec.id;
    option.textContent = spec.label;
    centralBodyEl.appendChild(option);
  }
  centralBodyEl.value = "earth_moon";
}

function setFocusDefault(focusSelectEl) {
  if (!focusSelectEl) return;
  if (focusSelectEl.querySelector('option[value="earth"]')) {
    focusSelectEl.value = "earth";
  } else if (focusSelectEl.options.length > 0) {
    focusSelectEl.selectedIndex = 0;
  }
}

function populateFocusAsBodyCatalog(ctx) {
  const focusSelectEl = ctx.elements.required.focusSelect;
  focusSelectEl.innerHTML = "";
  const bodies = Array.isArray(ctx.state.bodyCatalog) ? ctx.state.bodyCatalog : [];
  for (const body of bodies) {
    const id = body?.id || body?.name;
    if (!id) continue;
    const option = ctx.root.createElement("option");
    option.value = id;
    option.textContent = getBodyDisplayName(body, bodies);
    focusSelectEl.appendChild(option);
  }
  if (focusSelectEl.options.length === 0) {
    for (const id of Object.keys(ctx.bodyColors || {})) {
      const option = ctx.root.createElement("option");
      option.value = id;
      option.textContent = getBodyDisplayName(id);
      focusSelectEl.appendChild(option);
    }
  }
  setFocusDefault(focusSelectEl);
}

export function syncCr3bpFocusTargets(ctx) {
  const focusSelectEl = ctx.elements.required.focusSelect;
  const spec = getCr3bpSystemSpecForCurrent(ctx, ctx.elements.required.centralBody.value);
  focusSelectEl.innerHTML = "";
  const addOption = (value, label) => {
    const option = ctx.root.createElement("option");
    option.value = value;
    option.textContent = label;
    option.dataset.cr3bpFocusFixed = "1";
    focusSelectEl.appendChild(option);
  };
  addOption("primary", `primary (${getBodyDisplayName(spec.primary, ctx.state.bodyCatalog)})`);
  addOption("secondary", `secondary (${getBodyDisplayName(spec.secondary, ctx.state.bodyCatalog)})`);
  addOption("barycenter", "barycenter");
  addOption("spacecraft", "spacecraft");
  for (const id of ["L1", "L2", "L3", "L4", "L5"]) {
    addOption(id, id.toLowerCase());
  }
  focusSelectEl.value = "primary";
}

export function setCr3bpMode(ctx, enabled) {
  const elements = ctx.elements;
  ctx.state.cr3bpMode = !!enabled;

  // These resolve from the active spacecraft card; absent if no `.sc-card` yet.
  const scStateTypeLabel = elements.required.stateTypeLabel;
  const scStateType = elements.required.stateType;
  const scCartesianLabel = elements.required.cartesianStateLabel;
  const scKeplerian = elements.required.keplerianInputs;
  const scCartesian = elements.required.cartesianInputs;
  const scCr3bpHint = elements.required.cr3bpHint;
  const scY0 = elements.required.y0Input;

  if (ctx.state.cr3bpMode) {
    populateCentralBodyAsSystems(ctx);
    syncCr3bpFocusTargets(ctx);
    elements.required.centralBodyLabel.textContent = "System";
    if (scStateTypeLabel) scStateTypeLabel.textContent = "State Type";
    if (scStateType) {
      scStateType.innerHTML = '<option value="cartesian">Non-dimensional</option>';
      scStateType.value = "cartesian";
    }
    if (scCartesianLabel) {
      scCartesianLabel.textContent = "x, y, z, vx, vy, vz (non-dimensional, rotating frame)";
    }
    if (scKeplerian) scKeplerian.style.display = "none";
    if (scCartesian) scCartesian.style.display = "block";
    if (scCr3bpHint) scCr3bpHint.style.display = "block";
    if (elements.optional.cr3bpIcSection) elements.optional.cr3bpIcSection.style.display = "block";
    const presetBtns =
      elements.required.presetBtns || ctx.root.querySelector('[data-role="presetBtns"]');
    if (presetBtns) presetBtns.style.display = "none";
    const pertSection = elements.optional.perturbationsSection || elements.optional.perturbationsFieldset;
    if (pertSection) pertSection.style.display = "none";
    if (scY0) scY0.value = "0.994, 0, 0, 0, -2.0317326295573368, 0";
    elements.required.t0.value = "0";
    elements.required.tf.value = "11.124";
    elements.required.npts.value = "3000";
    setCr3bpIcStatus(ctx, "");
    syncCr3bpIcControls(ctx);
  } else {
    populateFocusAsBodyCatalog(ctx);
    if (ctx.state.bodyCatalog.length) ctx.populateCentralBodySelect();
    else ctx.populateCentralBodyFallback();
    elements.required.centralBodyLabel.textContent = "Central Body";
    if (scStateTypeLabel) scStateTypeLabel.textContent = "State Type";
    if (scStateType) {
      scStateType.innerHTML = [
        '<option value="cartesian">Cartesian</option>',
        '<option value="keplerian">Keplerian (COE)</option>',
      ].join("");
      scStateType.value = "cartesian";
    }
    if (scCartesianLabel) scCartesianLabel.textContent = "x, y, z, vx, vy, vz (km, km/s)";
    if (scCr3bpHint) scCr3bpHint.style.display = "none";
    if (elements.optional.cr3bpIcSection) elements.optional.cr3bpIcSection.style.display = "none";
    const presetBtns =
      elements.required.presetBtns || ctx.root.querySelector('[data-role="presetBtns"]');
    if (presetBtns) presetBtns.style.display = "";
    const pertSection = elements.optional.perturbationsSection || elements.optional.perturbationsFieldset;
    if (pertSection) pertSection.style.display = "";
    setCr3bpIcStatus(ctx, "");
  }

  if (scStateType) ctx.toggleStateType();
}

export function getCr3bpSystemSpecForCurrent(ctx, systemId) {
  return getCr3bpSystemSpec(systemId, ctx.cr3bpSystems);
}

export function computeCr3bpMuForCurrent(ctx, systemId) {
  return computeCr3bpMu(systemId, ctx.state.bodyCatalog, ctx.bodyMuFallback, ctx.cr3bpSystems);
}

export function updateCr3bpMuDisplay(ctx) {
  const muDisplay = ctx.elements.getOptional("param_mu_computed");
  if (!muDisplay) return;
  const mu = computeCr3bpMuForCurrent(ctx, ctx.elements.required.centralBody.value);
  muDisplay.value = mu.toPrecision(12);
}

export function buildCr3bpInitialConditionRequest(ctx) {
  const familyEl = ctx.elements.optional.cr3bpFamily;
  const lpEl = ctx.elements.optional.cr3bpLibrationPoint;
  if (!familyEl || !lpEl) {
    throw new Error("CR3BP initial condition controls are unavailable");
  }

  const family = familyEl.value;
  const body = {
    system: ctx.elements.required.centralBody.value,
    family,
    libration_point: parseInt(lpEl.value, 10),
  };

  if (family === "halo") {
    body.amplitude_z = parsePositiveFloat(ctx.elements.optional.cr3bpAmplitudeZ?.value, "Amplitude Z");
    body.zenith = (ctx.elements.optional.cr3bpZenith?.value || "northern").toLowerCase();
  } else if (family === "lyapunov") {
    body.amplitude_x = parsePositiveFloat(ctx.elements.optional.cr3bpAmplitudeX?.value, "Amplitude X");
  } else if (family === "vertical") {
    body.amplitude_z = parsePositiveFloat(ctx.elements.optional.cr3bpAmplitudeZ?.value, "Amplitude Z");
  } else if (family === "lissajous") {
    body.amplitude_y = parsePositiveFloat(ctx.elements.optional.cr3bpAmplitudeY?.value, "Amplitude Y");
    body.amplitude_z = parsePositiveFloat(ctx.elements.optional.cr3bpAmplitudeZ?.value, "Amplitude Z");
    body.phi = parseFloat(ctx.elements.optional.cr3bpPhi?.value || "0");
    body.psi = parseFloat(ctx.elements.optional.cr3bpPsi?.value || "0");
  }
  const targetJacobiRaw = ctx.elements.optional.cr3bpTargetJacobi?.value;
  const targetJacobi = targetJacobiRaw ? Number(targetJacobiRaw) : NaN;
  if (family !== "lissajous" && Number.isFinite(targetJacobi) && targetJacobi !== 0) {
    body.target_jacobi = targetJacobi;
  }
  return body;
}

export async function generateCr3bpInitialState(ctx, runOptions = {}) {
  if (!isCr3bpMode(ctx)) return null;

  const requestFn = runOptions.cr3bpInitialConditionRequest || ctx.cr3bpInitialConditionRequest;
  const generateBtnEl = ctx.elements.optional.cr3bpGenerateBtn;
  if (generateBtnEl) {
    generateBtnEl.disabled = true;
    generateBtnEl.textContent = "Generating...";
  }
  setCr3bpIcStatus(ctx, "Generating corrected initial condition...");

  try {
    const payload = buildCr3bpInitialConditionRequest(ctx);
    const result = await requestFn(payload);
    const ic = result.initial_condition || result;
    const values = Array.isArray(ic.initial_state) ? ic.initial_state : [];
    if (values.length !== 6 || values.some((v) => !Number.isFinite(v))) {
      throw new Error("Backend returned an invalid CR3BP initial state");
    }

    ctx.elements.required.y0Input.value = values.map((v) => Number(v).toPrecision(16)).join(", ");
    if (Number.isFinite(ic.period_nd) && ic.period_nd > 0) {
      ctx.elements.required.tf.value = Number(ic.period_nd).toPrecision(12);
      setCr3bpIcStatus(ctx, `Generated (${ic.family.toUpperCase()} L${ic.libration_point}) • tf set to period`);
    } else {
      setCr3bpIcStatus(ctx, `Generated (${ic.family.toUpperCase()} L${ic.libration_point})`);
    }
    ctx.root.dispatchEvent(new CustomEvent("leibniz:cr3bp-ic-generated", { detail: result }));
    return result;
  } catch (error) {
    setCr3bpIcStatus(ctx, error.message, true);
    throw error;
  } finally {
    if (generateBtnEl) {
      generateBtnEl.disabled = false;
      generateBtnEl.textContent = "Generate CR3BP Initial State";
    }
  }
}
