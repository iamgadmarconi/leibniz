import {
  CR3BP_SYSTEMS as DEFAULT_CR3BP_SYSTEMS,
  bodyColors as DEFAULT_BODY_COLORS,
  bodyMuFallback as DEFAULT_BODY_MU_FALLBACK,
  presets as DEFAULT_PRESETS,
} from "../app/constants.js";

function toTitleCase(name) {
  if (!name) return "";
  return name.charAt(0).toUpperCase() + name.slice(1);
}

function parseCsvNumbers(raw) {
  return raw
    .split(",")
    .map((part) => parseFloat(part.trim()));
}

function parseOptionalCsvNumbers(raw) {
  if (!raw || !raw.trim()) return null;
  const values = parseCsvNumbers(raw).filter((v) => Number.isFinite(v));
  return values.length > 0 ? values : null;
}

function getBodyName(body) {
  if (!body) return "";
  return body.id || body.name || "";
}

function parseOptionalJson(raw) {
  try {
    return JSON.parse(raw);
  } catch {
    return {};
  }
}

function getRequiredElement(root, id) {
  const el = root.getElementById(id);
  if (!el) throw new Error(`Missing required element #${id}`);
  return el;
}

export function createSimulationFormController(config) {
  const {
    root,
    fetchImpl = typeof fetch === "function" ? fetch.bind(globalThis) : null,
    apiBaseUrl = "/api",
    focusOnBody = () => {},
    renderResults = () => {},
    handleSimulationResult = () => {},
    onPlaybackReady = () => {},
    addSpacecraftFocusButton = () => {},
    onSimulationError = ({ error }) => {
      if (typeof window !== "undefined" && typeof window.alert === "function") {
        window.alert(`Simulation failed: ${error.message}`);
      }
    },
    bodyColors = DEFAULT_BODY_COLORS,
    bodyMuFallback = DEFAULT_BODY_MU_FALLBACK,
    cr3bpSystems = DEFAULT_CR3BP_SYSTEMS,
    presets = DEFAULT_PRESETS,
    initialModels = [],
    initialBodyCatalog = [],
  } = config || {};

  if (!root) {
    throw new Error("createSimulationFormController requires a root document");
  }
  if (!fetchImpl) {
    throw new Error("createSimulationFormController requires fetchImpl");
  }

  const dynTypeEl = getRequiredElement(root, "dynType");
  const builtinSectionEl = getRequiredElement(root, "builtinSection");
  const customSectionEl = getRequiredElement(root, "customSection");
  const nbodySectionEl = getRequiredElement(root, "nbodySection");
  const modelSelectEl = getRequiredElement(root, "modelSelect");
  const paramInputsEl = getRequiredElement(root, "paramInputs");
  const centralBodyEl = getRequiredElement(root, "centralBody");
  const centralBodyLabelEl = getRequiredElement(root, "centralBodyLabel");
  const stateTypeLabelEl = getRequiredElement(root, "stateTypeLabel");
  const stateTypeEl = getRequiredElement(root, "stateType");
  const cartesianStateLabelEl = getRequiredElement(root, "cartesianStateLabel");
  const cr3bpHintEl = getRequiredElement(root, "cr3bpHint");
  const presetBtnsEl = getRequiredElement(root, "presetBtns");
  const cartesianInputsEl = getRequiredElement(root, "cartesianInputs");
  const keplerianInputsEl = getRequiredElement(root, "keplerianInputs");
  const y0InputEl = getRequiredElement(root, "y0Input");
  const t0InputEl = getRequiredElement(root, "t0");
  const tfInputEl = getRequiredElement(root, "tf");
  const nptsInputEl = getRequiredElement(root, "npts");
  const eqInputEl = getRequiredElement(root, "eqInput");
  const constInputEl = getRequiredElement(root, "constInput");
  const epochInputEl = getRequiredElement(root, "epochInput");
  const coeAInputEl = getRequiredElement(root, "coe_a");
  const coeEInputEl = getRequiredElement(root, "coe_e");
  const coeIInputEl = getRequiredElement(root, "coe_i");
  const coeRaanInputEl = getRequiredElement(root, "coe_raan");
  const coeAopInputEl = getRequiredElement(root, "coe_aop");
  const coeTaInputEl = getRequiredElement(root, "coe_ta");
  const methodEl = getRequiredElement(root, "method");
  const rtolEl = getRequiredElement(root, "rtol");
  const atolEl = getRequiredElement(root, "atol");
  const accelDiagnosticsEnabledEl = root.getElementById("accelDiagnosticsEnabled");
  const accelDiagnosticsParamsEl = root.getElementById("accelDiagnosticsParams");
  const accelDiagnosticsMaxPointsEl = root.getElementById("accelDiagnosticsMaxPoints");
  const runBtnEl = getRequiredElement(root, "runBtn");
  const bodyGridEl = getRequiredElement(root, "bodyGrid");
  const focusSelectEl = getRequiredElement(root, "focusSelect");

  const pertFieldsetEl = root.getElementById("perturbationsFieldset");
  const gravityEnabledEl = root.getElementById("gravityEnabled");
  const gravityParamsEl = root.getElementById("gravityParams");
  const gravityModelEl = root.getElementById("gravityModel");
  const gravityDegreeEl = root.getElementById("gravityDegree");
  const gravityOrderEl = root.getElementById("gravityOrder");
  const gravityCoeffFileEl = root.getElementById("gravityCoeffFile");
  const dragEnabledEl = root.getElementById("dragEnabled");
  const dragParamsEl = root.getElementById("dragParams");
  const dragAtmosphereEl = root.getElementById("dragAtmosphere");
  const dragCdEl = root.getElementById("dragCd");
  const dragAreaEl = root.getElementById("dragArea");
  const dragMassEl = root.getElementById("dragMass");
  const dragSpaceWeatherEl = root.getElementById("dragSpaceWeather");
  const dragF107El = root.getElementById("dragF107");
  const dragF107aEl = root.getElementById("dragF107a");
  const dragApEl = root.getElementById("dragAp");
  const dragApHistoryEl = root.getElementById("dragApHistory");
  const dragWeatherTimesEl = root.getElementById("dragWeatherTimes");
  const dragF107SeriesEl = root.getElementById("dragF107Series");
  const dragF107aSeriesEl = root.getElementById("dragF107aSeries");
  const dragApSeriesFlatEl = root.getElementById("dragApSeriesFlat");
  const dragAllowFallbackEl = root.getElementById("dragAllowFallback");
  const srpEnabledEl = root.getElementById("srpEnabled");
  const srpParamsEl = root.getElementById("srpParams");
  const srpCrEl = root.getElementById("srpCr");
  const srpAreaEl = root.getElementById("srpArea");
  const srpMassEl = root.getElementById("srpMass");
  const srpEclipseModelEl = root.getElementById("srpEclipseModel");
  const cr3bpIcSectionEl = root.getElementById("cr3bpIcSection");
  const cr3bpFamilyEl = root.getElementById("cr3bpFamily");
  const cr3bpLibrationPointEl = root.getElementById("cr3bpLibrationPoint");
  const cr3bpZenithEl = root.getElementById("cr3bpZenith");
  const cr3bpAmplitudeXEl = root.getElementById("cr3bpAmplitudeX");
  const cr3bpAmplitudeYEl = root.getElementById("cr3bpAmplitudeY");
  const cr3bpAmplitudeZEl = root.getElementById("cr3bpAmplitudeZ");
  const cr3bpPhiEl = root.getElementById("cr3bpPhi");
  const cr3bpPsiEl = root.getElementById("cr3bpPsi");
  const cr3bpGenerateBtnEl = root.getElementById("cr3bpGenerateBtn");
  const cr3bpIcStatusEl = root.getElementById("cr3bpIcStatus");
  const cr3bpZenithWrapEl = root.getElementById("cr3bpZenithWrap");
  const cr3bpAmplitudeXWrapEl = root.getElementById("cr3bpAmplitudeXWrap");
  const cr3bpAmplitudeYWrapEl = root.getElementById("cr3bpAmplitudeYWrap");
  const cr3bpAmplitudeZWrapEl = root.getElementById("cr3bpAmplitudeZWrap");
  const cr3bpPhaseRowEl = root.getElementById("cr3bpPhaseRow");

  let models = Array.isArray(initialModels) ? [...initialModels] : [];
  let bodyCatalog = Array.isArray(initialBodyCatalog) ? [...initialBodyCatalog] : [];
  let cr3bpMode = false;
  let lastResult = null;

  function setModels(nextModels) {
    models = Array.isArray(nextModels) ? [...nextModels] : [];
  }

  function getModels() {
    return [...models];
  }

  function setBodyCatalog(nextBodyCatalog) {
    bodyCatalog = Array.isArray(nextBodyCatalog) ? [...nextBodyCatalog] : [];
  }

  function getBodyCatalog() {
    return [...bodyCatalog];
  }

  function isCr3bpMode() {
    return cr3bpMode;
  }

  function getLastResult() {
    return lastResult;
  }

  function populateModelSelect() {
    modelSelectEl.innerHTML = "";
    for (const model of models) {
      const option = root.createElement("option");
      option.value = model.id;
      option.textContent = model.name;
      modelSelectEl.appendChild(option);
    }
  }

  function populateCentralBodySelect() {
    centralBodyEl.innerHTML = "";
    for (const body of bodyCatalog) {
      const id = getBodyName(body);
      if (!id) continue;
      const option = root.createElement("option");
      option.value = id;
      option.textContent = toTitleCase(id);
      centralBodyEl.appendChild(option);
    }
    if (centralBodyEl.querySelector('option[value="earth"]')) {
      centralBodyEl.value = "earth";
    }
  }

  function populateCentralBodyFallback() {
    centralBodyEl.innerHTML = "";
    for (const id of Object.keys(bodyColors)) {
      const option = root.createElement("option");
      option.value = id;
      option.textContent = toTitleCase(id);
      centralBodyEl.appendChild(option);
    }
    if (centralBodyEl.querySelector('option[value="earth"]')) {
      centralBodyEl.value = "earth";
    }
  }

  function getBodyMu(name) {
    const key = (name || "").toLowerCase();
    const hit = bodyCatalog.find((body) => getBodyName(body) === key);
    if (hit && Number.isFinite(hit.mu)) return hit.mu;
    return bodyMuFallback[key];
  }

  function getCr3bpSystemSpec(systemId) {
    return cr3bpSystems.find((spec) => spec.id === systemId) || cr3bpSystems[0];
  }

  function computeCr3bpMu(systemId) {
    const spec = getCr3bpSystemSpec(systemId);
    const muPrimary = getBodyMu(spec.primary);
    const muSecondary = getBodyMu(spec.secondary);
    return muSecondary / (muPrimary + muSecondary);
  }

  function setCr3bpIcStatus(text, isError = false) {
    if (!cr3bpIcStatusEl) return;
    cr3bpIcStatusEl.textContent = text || "";
    cr3bpIcStatusEl.style.color = isError ? "var(--danger)" : "var(--muted)";
  }

  function parsePositiveFloat(value, label) {
    const parsed = parseFloat(value);
    if (!Number.isFinite(parsed) || parsed <= 0) {
      throw new Error(`${label} must be a positive number`);
    }
    return parsed;
  }

  function syncCr3bpIcControls() {
    if (!cr3bpFamilyEl) return;
    const family = cr3bpFamilyEl.value;
    const setLabelAndPlaceholder = (inputEl, labelText, placeholderText = "") => {
      if (!inputEl) return;
      const wrapper = inputEl.parentElement;
      const label = wrapper ? wrapper.querySelector("label") : null;
      if (label) label.textContent = labelText;
      inputEl.placeholder = placeholderText;
    };
    if (cr3bpZenithWrapEl) {
      cr3bpZenithWrapEl.style.display = family === "halo" ? "" : "none";
    }
    if (cr3bpAmplitudeXWrapEl) {
      cr3bpAmplitudeXWrapEl.style.display = family === "lyapunov" ? "" : "none";
    }
    if (cr3bpAmplitudeYWrapEl) {
      cr3bpAmplitudeYWrapEl.style.display = family === "lissajous" ? "" : "none";
    }
    if (cr3bpAmplitudeZWrapEl) {
      cr3bpAmplitudeZWrapEl.style.display = ["halo", "vertical", "lissajous"].includes(family)
        ? ""
        : "none";
    }
    if (cr3bpPhaseRowEl) {
      cr3bpPhaseRowEl.style.display = family === "lissajous" ? "flex" : "none";
    }
    if (family === "halo") {
      setLabelAndPlaceholder(cr3bpAmplitudeZEl, "Amplitude Z (hiten: amplitude_z)", "0.2");
    } else if (family === "vertical") {
      setLabelAndPlaceholder(
        cr3bpAmplitudeZEl,
        "Amplitude Z (hiten: amplitude_z / amplitude)",
        "0.05",
      );
    } else if (family === "lissajous") {
      setLabelAndPlaceholder(
        cr3bpAmplitudeYEl,
        "Amplitude Y (hiten: amplitude_y / amplitude)",
        "0.02",
      );
      setLabelAndPlaceholder(cr3bpAmplitudeZEl, "Amplitude Z (hiten: amplitude_z)", "0.02");
      setLabelAndPlaceholder(cr3bpPhiEl, "phi (rad, optional)", "0.0");
      setLabelAndPlaceholder(cr3bpPsiEl, "psi (rad, optional)", "0.0");
    } else if (family === "lyapunov") {
      setLabelAndPlaceholder(cr3bpAmplitudeXEl, "Amplitude X (hiten: amplitude_x)", "0.01");
    }
  }

  function buildCr3bpInitialConditionRequest() {
    if (!cr3bpFamilyEl || !cr3bpLibrationPointEl) {
      throw new Error("CR3BP initial condition controls are unavailable");
    }
    const family = cr3bpFamilyEl.value;
    const body = {
      system: centralBodyEl.value,
      family,
      libration_point: parseInt(cr3bpLibrationPointEl.value, 10),
    };
    if (family === "halo") {
      body.amplitude_z = parsePositiveFloat(cr3bpAmplitudeZEl?.value, "Amplitude Z");
      body.zenith = (cr3bpZenithEl?.value || "northern").toLowerCase();
    } else if (family === "lyapunov") {
      body.amplitude_x = parsePositiveFloat(cr3bpAmplitudeXEl?.value, "Amplitude X");
    } else if (family === "vertical") {
      body.amplitude_z = parsePositiveFloat(cr3bpAmplitudeZEl?.value, "Amplitude Z");
    } else if (family === "lissajous") {
      body.amplitude_y = parsePositiveFloat(cr3bpAmplitudeYEl?.value, "Amplitude Y");
      body.amplitude_z = parsePositiveFloat(cr3bpAmplitudeZEl?.value, "Amplitude Z");
      body.phi = parseFloat(cr3bpPhiEl?.value || "0");
      body.psi = parseFloat(cr3bpPsiEl?.value || "0");
    }
    return body;
  }

  function populateCentralBodyAsSystems() {
    centralBodyEl.innerHTML = "";
    for (const spec of cr3bpSystems) {
      const option = root.createElement("option");
      option.value = spec.id;
      option.textContent = spec.label;
      centralBodyEl.appendChild(option);
    }
    centralBodyEl.value = "earth_moon";
  }

  function toggleStateType() {
    const stateType = stateTypeEl.value;
    cartesianInputsEl.style.display = stateType === "cartesian" ? "block" : "none";
    keplerianInputsEl.style.display = stateType === "keplerian" ? "block" : "none";
  }

  function setCr3bpMode(enabled) {
    cr3bpMode = !!enabled;

    if (cr3bpMode) {
      populateCentralBodyAsSystems();
      centralBodyLabelEl.textContent = "System";
      stateTypeLabelEl.textContent = "State Type";
      stateTypeEl.innerHTML = '<option value="cartesian">Non-dimensional</option>';
      stateTypeEl.value = "cartesian";
      cartesianStateLabelEl.textContent = "x, y, z, vx, vy, vz (non-dimensional, rotating frame)";
      keplerianInputsEl.style.display = "none";
      cartesianInputsEl.style.display = "block";
      cr3bpHintEl.style.display = "block";
      if (cr3bpIcSectionEl) cr3bpIcSectionEl.style.display = "block";
      presetBtnsEl.style.display = "none";
      if (pertFieldsetEl) pertFieldsetEl.style.display = "none";
      y0InputEl.value = "0.994, 0, 0, 0, -2.0317326295573368, 0";
      t0InputEl.value = "0";
      tfInputEl.value = "11.124";
      nptsInputEl.value = "3000";
      setCr3bpIcStatus("");
      syncCr3bpIcControls();
    } else {
      if (bodyCatalog.length) populateCentralBodySelect();
      else populateCentralBodyFallback();
      centralBodyLabelEl.textContent = "Central Body";
      stateTypeLabelEl.textContent = "State Type";
      stateTypeEl.innerHTML = [
        '<option value="cartesian">Cartesian</option>',
        '<option value="keplerian">Keplerian (COE)</option>',
      ].join("");
      stateTypeEl.value = "cartesian";
      cartesianStateLabelEl.textContent = "x, y, z, vx, vy, vz (km, km/s)";
      cr3bpHintEl.style.display = "none";
      if (cr3bpIcSectionEl) cr3bpIcSectionEl.style.display = "none";
      presetBtnsEl.style.display = "";
      if (pertFieldsetEl) pertFieldsetEl.style.display = "";
      setCr3bpIcStatus("");
    }

    toggleStateType();
  }

  function onModelChange() {
    const selected = models.find((model) => model.id === modelSelectEl.value);
    if (!selected) return;

    paramInputsEl.innerHTML = "";
    const isNbody = selected.id === "nbody";
    nbodySectionEl.style.display = isNbody ? "block" : "none";
    paramInputsEl.style.display = isNbody ? "none" : "block";

    if (selected.id === "cr3bp") {
      setCr3bpMode(true);
      return;
    }

    if (cr3bpMode) setCr3bpMode(false);

    if (isNbody) {
      applyPreset("leo");
      return;
    }

    for (const paramName of selected.params || []) {
      // mu for two_body is derived from central body, not user-editable
      if (paramName === "mu" && selected.id === "two_body") continue;

      const label = root.createElement("label");
      label.textContent = paramName;
      const input = root.createElement("input");
      input.type = "number";
      input.id = `param_${paramName}`;
      input.step = "any";
      input.value = "1";
      paramInputsEl.appendChild(label);
      paramInputsEl.appendChild(input);
    }

    y0InputEl.value = "7000, 0, 0, 0, 7.546, 0";
    tfInputEl.value = "5400";
    nptsInputEl.value = "2000";
  }

  function toggleDynType() {
    const dynType = dynTypeEl.value;
    const modelId = modelSelectEl.value;
    builtinSectionEl.style.display = dynType === "builtin" ? "block" : "none";
    customSectionEl.style.display = dynType === "custom" ? "block" : "none";
    const showNbody = dynType === "builtin" && modelId === "nbody";
    nbodySectionEl.style.display = showNbody ? "block" : "none";
    paramInputsEl.style.display = dynType === "builtin" && modelId !== "nbody" ? "block" : "none";

    if (dynType !== "builtin" && cr3bpMode) {
      setCr3bpMode(false);
    }
    if (dynType === "builtin") {
      onModelChange();
    }
  }

  function buildBodyGrid() {
    bodyGridEl.innerHTML = "";
    focusSelectEl.innerHTML = "";

    for (const body of bodyCatalog) {
      const id = getBodyName(body);
      if (!id) continue;
      const chip = root.createElement("div");
      chip.className = "body-chip selected";
      chip.dataset.body = id;
      chip.innerHTML = `<span class="dot" style="background:${body.color}"></span>${id}`;
      chip.onclick = () => chip.classList.toggle("selected");
      bodyGridEl.appendChild(chip);
      const option = root.createElement("option");
      option.value = id;
      option.textContent = id;
      focusSelectEl.appendChild(option);
    }

    if (focusSelectEl.querySelector('option[value="earth"]')) {
      focusSelectEl.value = "earth";
    } else if (focusSelectEl.options.length > 0) {
      focusSelectEl.selectedIndex = 0;
    }
  }

  function buildBodyGridFallback() {
    bodyGridEl.innerHTML = "";
    focusSelectEl.innerHTML = "";

    for (const [id, color] of Object.entries(bodyColors)) {
      const chip = root.createElement("div");
      chip.className = "body-chip selected";
      chip.dataset.body = id;
      chip.innerHTML = `<span class="dot" style="background:${color}"></span>${id}`;
      chip.onclick = () => chip.classList.toggle("selected");
      bodyGridEl.appendChild(chip);
      const option = root.createElement("option");
      option.value = id;
      option.textContent = id;
      focusSelectEl.appendChild(option);
    }

    if (focusSelectEl.querySelector('option[value="earth"]')) {
      focusSelectEl.value = "earth";
    } else if (focusSelectEl.options.length > 0) {
      focusSelectEl.selectedIndex = 0;
    }
  }

  function getSelectedBodies() {
    return Array.from(bodyGridEl.querySelectorAll(".body-chip.selected"))
      .map((chip) => chip.dataset.body)
      .filter(Boolean);
  }

  function ensureBodyChipSelected(bodyId) {
    const chip = bodyGridEl.querySelector(`.body-chip[data-body="${bodyId}"]`);
    if (chip) chip.classList.add("selected");
  }

  function applyPreset(key) {
    const preset = presets[key];
    if (!preset) return;

    if (preset.body) centralBodyEl.value = preset.body;
    if (preset.stateType) {
      stateTypeEl.value = preset.stateType;
      toggleStateType();
    }
    if (preset.coe) {
      coeAInputEl.value = String(preset.coe.a);
      coeEInputEl.value = String(preset.coe.e);
      coeIInputEl.value = String(preset.coe.i);
      coeRaanInputEl.value = String(preset.coe.raan);
      coeAopInputEl.value = String(preset.coe.aop);
      coeTaInputEl.value = String(preset.coe.ta);
    }
    if (preset.y0) y0InputEl.value = preset.y0;
    if (preset.t0) t0InputEl.value = preset.t0;
    if (preset.tf) tfInputEl.value = preset.tf;
    if (preset.npts) nptsInputEl.value = preset.npts;
  }

  function updateCr3bpMuDisplay() {
    const muDisplay = root.getElementById("param_mu_computed");
    if (!muDisplay) return;
    const mu = computeCr3bpMu(centralBodyEl.value);
    muDisplay.value = mu.toPrecision(12);
  }

  function buildSimulationPayload() {
    const dynType = dynTypeEl.value;
    const stateType = stateTypeEl.value;
    const centralBody = centralBodyEl.value;
    let dynamics;
    let selectedModel = null;

    if (dynType === "builtin") {
      const modelId = modelSelectEl.value;
      selectedModel = models.find((model) => model.id === modelId);
      if (!selectedModel) {
        throw new Error(`Unknown built-in model "${modelId}"`);
      }

      if (selectedModel.id === "nbody") {
        const selectedBodies = getSelectedBodies();
        if (centralBody && !selectedBodies.includes(centralBody) && !cr3bpMode) {
          selectedBodies.push(centralBody);
        }
        if (!selectedBodies.includes("sun")) {
          selectedBodies.push("sun");
        }
        dynamics = {
          type: "nbody",
          bodies: [...new Set(selectedBodies)],
          epoch: epochInputEl.value,
        };
      } else if (selectedModel.id === "cr3bp") {
        const mu = computeCr3bpMu(centralBody);
        updateCr3bpMuDisplay();
        dynamics = {
          type: "builtin",
          model_id: modelId,
          params: { mu },
          system: centralBody,
        };
      } else {
        const params = {};
        for (const name of selectedModel.params || []) {
          if (name === "mu" && selectedModel.id === "two_body") {
            const mu = getBodyMu(centralBody);
            params.mu = Number.isFinite(mu) ? mu : getBodyMu("earth");
            continue;
          }
          const valueEl = root.getElementById(`param_${name}`);
          params[name] = parseFloat(valueEl ? valueEl.value : "0");
        }
        dynamics = { type: "builtin", model_id: modelId, params };
      }
    } else if (dynType === "custom") {
      const equations = eqInputEl.value
        .split("\n")
        .map((line) => line.trim())
        .filter(Boolean);
      dynamics = {
        type: "custom",
        equations,
        constants: parseOptionalJson(constInputEl.value),
      };
    } else {
      throw new Error(`Unknown dynamics source "${dynType}"`);
    }

    let initialState;
    if (cr3bpMode || stateType === "cartesian") {
      initialState = parseCsvNumbers(y0InputEl.value);
    } else {
      initialState = [
        parseFloat(coeAInputEl.value),
        parseFloat(coeEInputEl.value),
        parseFloat(coeIInputEl.value),
        parseFloat(coeRaanInputEl.value),
        parseFloat(coeAopInputEl.value),
        parseFloat(coeTaInputEl.value),
      ];
    }

    const payload = {
      dynamics,
      initial_state: initialState,
      time_span: [parseFloat(t0InputEl.value), parseFloat(tfInputEl.value)],
      num_points: parseInt(nptsInputEl.value, 10),
      integrator: {
        method: methodEl.value,
        rtol: parseFloat(rtolEl.value),
        atol: parseFloat(atolEl.value),
      },
      central_body: centralBody,
      state_type: stateType,
      epoch: epochInputEl.value,
    };

    if (accelDiagnosticsEnabledEl?.checked) {
      payload.acceleration_diagnostics = {
        enabled: true,
        max_points: Math.max(1, parseInt(accelDiagnosticsMaxPointsEl?.value ?? "4000", 10) || 4000),
      };
    }

    if (!cr3bpMode) {
      const perturbations = {};
      if (gravityEnabledEl && gravityEnabledEl.checked) {
        const gravityOrderRaw = gravityOrderEl ? gravityOrderEl.value.trim() : "";
        perturbations.gravity = {
          enabled: true,
          model: gravityModelEl ? gravityModelEl.value : "zonal",
          degree: parseInt(gravityDegreeEl.value, 10) || 2,
          ...(gravityOrderRaw ? { order: parseInt(gravityOrderRaw, 10) || undefined } : {}),
          ...(gravityCoeffFileEl && gravityCoeffFileEl.value.trim()
            ? { coeff_file: gravityCoeffFileEl.value.trim() }
            : {}),
        };
      }
      if (dragEnabledEl && dragEnabledEl.checked) {
        const atmosphere = dragAtmosphereEl ? dragAtmosphereEl.value : "exponential";
        perturbations.drag = {
          enabled: true,
          atmosphere,
          cd: parseFloat(dragCdEl.value) || 2.2,
          area_m2: parseFloat(dragAreaEl.value) || 10,
          mass_kg: parseFloat(dragMassEl.value) || 1000,
          ...(atmosphere === "nrlmsis2.1"
            ? {
                f107: parseFloat(dragF107El?.value ?? "150") || 150,
                f107a: parseFloat(dragF107aEl?.value ?? "150") || 150,
                ap: parseFloat(dragApEl?.value ?? "4") || 4,
                ...(dragAllowFallbackEl ? { allow_fallback: !!dragAllowFallbackEl.checked } : {}),
                ...(dragApHistoryEl && parseOptionalCsvNumbers(dragApHistoryEl.value)
                  ? { ap_history: parseOptionalCsvNumbers(dragApHistoryEl.value) }
                  : {}),
                ...(dragWeatherTimesEl && parseOptionalCsvNumbers(dragWeatherTimesEl.value)
                  ? { weather_sample_times: parseOptionalCsvNumbers(dragWeatherTimesEl.value) }
                  : {}),
                ...(dragF107SeriesEl && parseOptionalCsvNumbers(dragF107SeriesEl.value)
                  ? { f107_series: parseOptionalCsvNumbers(dragF107SeriesEl.value) }
                  : {}),
                ...(dragF107aSeriesEl && parseOptionalCsvNumbers(dragF107aSeriesEl.value)
                  ? { f107a_series: parseOptionalCsvNumbers(dragF107aSeriesEl.value) }
                  : {}),
                ...(dragApSeriesFlatEl && parseOptionalCsvNumbers(dragApSeriesFlatEl.value)
                  ? { ap_series_flat: parseOptionalCsvNumbers(dragApSeriesFlatEl.value) }
                  : {}),
              }
            : {}),
        };
      }
      if (srpEnabledEl && srpEnabledEl.checked) {
        perturbations.srp = {
          enabled: true,
          cr: parseFloat(srpCrEl.value) || 1.2,
          area_m2: parseFloat(srpAreaEl.value) || 10,
          mass_kg: parseFloat(srpMassEl.value) || 1000,
          eclipse_model: srpEclipseModelEl?.value || "conical",
        };
      }
      if (Object.keys(perturbations).length > 0) {
        payload.perturbations = perturbations;
      }
    }

    return {
      payload,
      context: {
        dynType,
        stateType,
        centralBody,
        selectedModel,
        cr3bpMode,
      },
    };
  }

  async function defaultSimulateRequest(payload) {
    const response = await fetchImpl(`${apiBaseUrl}/simulate`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });

    if (!response.ok) {
      const errBody = await response.json();
      throw new Error(errBody.detail || JSON.stringify(errBody));
    }

    return response.json();
  }

  async function defaultCr3bpInitialConditionRequest(payload) {
    const response = await fetchImpl(`${apiBaseUrl}/cr3bp/initial-conditions`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });

    if (!response.ok) {
      const errBody = await response.json();
      throw new Error(errBody.detail || JSON.stringify(errBody));
    }
    return response.json();
  }

  async function generateCr3bpInitialState(runOptions) {
    if (!cr3bpMode) return null;
    const options = runOptions || {};
    const requestFn = options.cr3bpInitialConditionRequest || defaultCr3bpInitialConditionRequest;

    if (cr3bpGenerateBtnEl) {
      cr3bpGenerateBtnEl.disabled = true;
      cr3bpGenerateBtnEl.textContent = "Generating...";
    }
    setCr3bpIcStatus("Generating corrected initial condition...");

    try {
      const payload = buildCr3bpInitialConditionRequest();
      const result = await requestFn(payload);
      const values = Array.isArray(result.initial_state) ? result.initial_state : [];
      if (values.length !== 6 || values.some((v) => !Number.isFinite(v))) {
        throw new Error("Backend returned an invalid CR3BP initial state");
      }

      y0InputEl.value = values.map((v) => Number(v).toPrecision(16)).join(", ");
      if (Number.isFinite(result.period_nd) && result.period_nd > 0) {
        tfInputEl.value = Number(result.period_nd).toPrecision(12);
        setCr3bpIcStatus(`Generated (${result.family.toUpperCase()} L${result.libration_point}) • tf set to period`);
      } else {
        setCr3bpIcStatus(`Generated (${result.family.toUpperCase()} L${result.libration_point})`);
      }
      return result;
    } catch (error) {
      setCr3bpIcStatus(error.message, true);
      throw error;
    } finally {
      if (cr3bpGenerateBtnEl) {
        cr3bpGenerateBtnEl.disabled = false;
        cr3bpGenerateBtnEl.textContent = "Generate CR3BP Initial State";
      }
    }
  }

  async function runSim(runOptions) {
    const options = runOptions || {};
    const simulateRequest = options.simulateRequest || defaultSimulateRequest;
    runBtnEl.disabled = true;
    runBtnEl.textContent = "Running...";

    try {
      const { payload, context } = buildSimulationPayload();
      const result = await simulateRequest(payload, context);
      lastResult = result;

      renderResults(result, context);

      const focusTarget = context.selectedModel && context.selectedModel.id === "cr3bp"
        ? getCr3bpSystemSpec(context.centralBody).primary
        : context.centralBody;

      handleSimulationResult(result, payload.epoch, focusTarget, context);

      if (result.times && result.times.length > 1) {
        onPlaybackReady(result.times, result, context);
        addSpacecraftFocusButton();
      }

      return result;
    } catch (error) {
      onSimulationError({ error });
      throw error;
    } finally {
      runBtnEl.disabled = false;
      runBtnEl.textContent = "Run Simulation";
    }
  }

  function onCentralBodyChange() {
    const value = centralBodyEl.value;
    if (cr3bpMode) {
      updateCr3bpMuDisplay();
      setCr3bpIcStatus("");
      return;
    }
    if (dynTypeEl.value === "builtin" && modelSelectEl.value === "nbody") {
      ensureBodyChipSelected(value);
    }
  }

  function bindPerturbationToggles() {
    function wire(checkbox, panel) {
      if (!checkbox || !panel) return;
      checkbox.onchange = () => {
        panel.style.display = checkbox.checked ? "block" : "none";
      };
    }
    wire(gravityEnabledEl, gravityParamsEl);
    wire(dragEnabledEl, dragParamsEl);
    wire(srpEnabledEl, srpParamsEl);

    if (dragAtmosphereEl && dragSpaceWeatherEl) {
      const syncDragAtmosphere = () => {
        dragSpaceWeatherEl.style.display =
          dragAtmosphereEl.value === "nrlmsis2.1" ? "block" : "none";
      };
      dragAtmosphereEl.onchange = syncDragAtmosphere;
      syncDragAtmosphere();
    }

    if (accelDiagnosticsEnabledEl && accelDiagnosticsParamsEl) {
      const syncAccelDiagnostics = () => {
        accelDiagnosticsParamsEl.style.display = accelDiagnosticsEnabledEl.checked ? "block" : "none";
      };
      accelDiagnosticsEnabledEl.onchange = syncAccelDiagnostics;
      syncAccelDiagnostics();
    }
  }

  function bindEvents() {
    dynTypeEl.onchange = toggleDynType;
    modelSelectEl.onchange = onModelChange;
    stateTypeEl.onchange = toggleStateType;
    centralBodyEl.onchange = onCentralBodyChange;
    if (cr3bpFamilyEl) {
      cr3bpFamilyEl.onchange = () => {
        syncCr3bpIcControls();
        setCr3bpIcStatus("");
      };
    }
    if (cr3bpGenerateBtnEl) {
      cr3bpGenerateBtnEl.onclick = () => {
        void generateCr3bpInitialState();
      };
    }
    focusSelectEl.onchange = () => {
      if (focusSelectEl.value) {
        focusOnBody(focusSelectEl.value);
      }
    };
    runBtnEl.onclick = () => {
      void runSim();
    };
    bindPerturbationToggles();
  }

  return {
    populateModelSelect,
    populateCentralBodySelect,
    populateCentralBodyFallback,
    populateCentralBodyAsSystems,
    buildBodyGrid,
    buildBodyGridFallback,
    getSelectedBodies,
    ensureBodyChipSelected,
    getCr3bpSystemSpec,
    computeCr3bpMu,
    isCr3bpMode,
    setCr3bpMode,
    onModelChange,
    toggleDynType,
    toggleStateType,
    applyPreset,
    buildSimulationPayload,
    generateCr3bpInitialState,
    runSim,
    bindEvents,
    setModels,
    getModels,
    setBodyCatalog,
    getBodyCatalog,
    getLastResult,
  };
}

export {
  DEFAULT_BODY_COLORS,
  DEFAULT_BODY_MU_FALLBACK,
  DEFAULT_CR3BP_SYSTEMS,
  DEFAULT_PRESETS,
};
