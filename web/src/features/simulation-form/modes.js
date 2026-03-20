import { getBodyDisplayName, getBodyName } from "./body-systems.js";

export function populateModelSelect(ctx) {
  const { root, elements, state } = ctx;
  const modelSelectEl = elements.required.modelSelect;

  modelSelectEl.innerHTML = "";
  for (const model of state.models) {
    const option = root.createElement("option");
    option.value = model.id;
    option.textContent = model.name;
    modelSelectEl.appendChild(option);
  }
}

export function populateCentralBodySelect(ctx) {
  const { root, elements, state } = ctx;
  const centralBodyEl = elements.required.centralBody;

  centralBodyEl.innerHTML = "";
  for (const body of state.bodyCatalog) {
    const id = getBodyName(body);
    if (!id) continue;
    const option = root.createElement("option");
    option.value = id;
    option.textContent = getBodyDisplayName(body, state.bodyCatalog);
    centralBodyEl.appendChild(option);
  }
  if (centralBodyEl.querySelector('option[value="earth"]')) {
    centralBodyEl.value = "earth";
  }
}

export function populateCentralBodyFallback(ctx) {
  const { root, elements, bodyColors } = ctx;
  const centralBodyEl = elements.required.centralBody;

  centralBodyEl.innerHTML = "";
  for (const id of Object.keys(bodyColors)) {
    const option = root.createElement("option");
    option.value = id;
    option.textContent = getBodyDisplayName(id);
    centralBodyEl.appendChild(option);
  }
  if (centralBodyEl.querySelector('option[value="earth"]')) {
    centralBodyEl.value = "earth";
  }
}

export function toggleStateType(ctx) {
  const { elements } = ctx;
  const stateTypeEl = elements.required.stateType;
  const cartesian = elements.required.cartesianInputs;
  const keplerian = elements.required.keplerianInputs;
  if (!stateTypeEl || !cartesian || !keplerian) return;
  const stateType = stateTypeEl.value;
  cartesian.style.display = stateType === "cartesian" ? "block" : "none";
  keplerian.style.display = stateType === "keplerian" ? "block" : "none";
}

export function applyPreset(ctx, key) {
  const { elements, presets } = ctx;
  const preset = presets[key];
  if (!preset) return;

  if (preset.body) elements.required.centralBody.value = preset.body;
  if (preset.stateType) {
    elements.required.stateType.value = preset.stateType;
    toggleStateType(ctx);
  }
  if (preset.coe) {
    elements.required.coe_a.value = String(preset.coe.a);
    elements.required.coe_e.value = String(preset.coe.e);
    elements.required.coe_i.value = String(preset.coe.i);
    elements.required.coe_raan.value = String(preset.coe.raan);
    elements.required.coe_aop.value = String(preset.coe.aop);
    elements.required.coe_ta.value = String(preset.coe.ta);
  }
  if (preset.y0) elements.required.y0Input.value = preset.y0;
  if (preset.t0) elements.required.t0.value = preset.t0;
  if (preset.tf) elements.required.tf.value = preset.tf;
  if (preset.npts) elements.required.npts.value = preset.npts;
}

export function onModelChange(ctx) {
  const { root, elements, state, setCr3bpMode, isCr3bpMode } = ctx;
  const selected = state.models.find((model) => model.id === elements.required.modelSelect.value);
  if (!selected) return;

  elements.required.paramInputs.innerHTML = "";
  const isNbody = selected.id === "nbody";
  elements.required.nbodySection.style.display = isNbody ? "block" : "none";
  elements.required.paramInputs.style.display = isNbody ? "none" : "block";

  if (selected.id === "cr3bp") {
    setCr3bpMode(true);
    return;
  }

  if (isCr3bpMode()) {
    setCr3bpMode(false);
  }

  ctx.syncInitialStateVisibility?.();

  for (const paramName of selected.params || []) {
    if (paramName === "mu" && selected.id === "two_body") {
      continue;
    }

    const label = root.createElement("label");
    label.textContent = paramName;
    const input = root.createElement("input");
    input.type = "number";
    input.id = `param_${paramName}`;
    input.step = "any";
    input.value = "1";
    elements.required.paramInputs.appendChild(label);
    elements.required.paramInputs.appendChild(input);
  }

  const y0 = elements.required.y0Input;
  if (y0) y0.value = "7000, 0, 0, 0, 7.546, 0";
  elements.required.tf.value = "5400";
  elements.required.npts.value = "2000";
}

export function toggleDynType(ctx) {
  const { elements, isCr3bpMode, setCr3bpMode } = ctx;
  const dynType = elements.required.dynType.value;
  const modelId = elements.required.modelSelect.value;
  elements.required.builtinSection.style.display = dynType === "builtin" ? "block" : "none";
  elements.required.customSection.style.display = dynType === "custom" ? "block" : "none";
  const showNbody = dynType === "builtin" && modelId === "nbody";
  elements.required.nbodySection.style.display = showNbody ? "block" : "none";
  elements.required.paramInputs.style.display = dynType === "builtin" && modelId !== "nbody" ? "block" : "none";

  if (dynType !== "builtin" && isCr3bpMode()) {
    setCr3bpMode(false);
  }
  if (dynType === "builtin") {
    onModelChange(ctx);
  }
}
