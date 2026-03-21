import { bodyColors as DEFAULT_BODY_COLORS } from "../app/constants.js";

const FRAME_DEFINITIONS = {
  sun_inertial: {
    apiKey: "sun_inertial",
    requiresReferenceBody: false,
    description: "Heliocentric inertial frame (axes fixed).",
    groundTrackMode: "inertial",
  },
  body_inertial: {
    apiKey: "body_inertial",
    requiresReferenceBody: true,
    description: "Body-centered inertial frame (origin at selected body, axes fixed).",
    groundTrackMode: "inertial",
  },
  body_orbital_rotating: {
    apiKey: "body_orbital_rotating",
    requiresReferenceBody: true,
    description: "Body-centered orbital rotating frame (Sun-locked).",
    groundTrackMode: "orbital_rotating",
  },
  body_fixed_rotating: {
    apiKey: "body_fixed_rotating",
    requiresReferenceBody: true,
    description: "Body-centered fixed rotating frame (surface-locked).",
    groundTrackMode: "body_fixed",
  },
  cr3bp_rotating: {
    apiKey: "cr3bp_rotating",
    requiresReferenceBody: true,
    description: "CR3BP synodic rotating frame.",
    groundTrackMode: "orbital_rotating",
  },
  lvlh: {
    apiKey: "lvlh",
    requiresReferenceBody: true,
    description: "LVLH frame: R=radial, S=along-track, W=cross-track (requires trajectory).",
    groundTrackMode: null,
  },
};

function toTitleCase(name) {
  if (!name) return "";
  return name.charAt(0).toUpperCase() + name.slice(1);
}

function getBodyName(body) {
  if (!body) return "";
  return body.id || body.name || "";
}

function getRequiredElement(root, id) {
  const el = root.getElementById(id);
  if (!el) throw new Error(`Missing required element #${id}`);
  return el;
}

export function createFrameControlsController(config) {
  const {
    root,
    setReferenceFrame,
    onFrameApplied = null,
    bodyColors = DEFAULT_BODY_COLORS,
    initialBodyCatalog = [],
  } = config || {};

  if (!root) {
    throw new Error("createFrameControlsController requires a root document");
  }
  if (typeof setReferenceFrame !== "function") {
    throw new Error("createFrameControlsController requires setReferenceFrame");
  }

  const frameSelectEl = getRequiredElement(root, "frameSelect");
  const frameBodyEl = getRequiredElement(root, "frameBody");
  const frameLvlhScEl = getRequiredElement(root, "frameLvlhSc");
  const frameHelpEl = getRequiredElement(root, "frameHelp");
  let bodyCatalog = Array.isArray(initialBodyCatalog) ? [...initialBodyCatalog] : [];
  let availableBodyNames = null;
  let spacecraftNames = [];

  function setBodyCatalog(nextBodyCatalog) {
    bodyCatalog = Array.isArray(nextBodyCatalog) ? [...nextBodyCatalog] : [];
  }

  function getBodyCatalog() {
    return [...bodyCatalog];
  }

  function getFrameBodyNames() {
    const baseNames = bodyCatalog.length > 0
      ? bodyCatalog
        .map(getBodyName)
        .filter(Boolean)
      : Object.keys(bodyColors);
    if (!Array.isArray(availableBodyNames) || availableBodyNames.length === 0) {
      return baseNames;
    }
    const allowed = new Set(baseNames);
    const filtered = availableBodyNames.filter((name) => allowed.has(name));
    return filtered.length > 0 ? filtered : baseNames;
  }

  function firstNonSunReference() {
    const names = getFrameBodyNames();
    return names.find((name) => name.toLowerCase() !== "sun") || names[0] || "sun";
  }

  function resolveFrameDefinition(rawFrameType) {
    return FRAME_DEFINITIONS[rawFrameType] || FRAME_DEFINITIONS.sun_inertial;
  }

  function setFrameHelpText(text) {
    frameHelpEl.textContent = text || "";
    frameHelpEl.title = text || "";
  }

  function getCentralBodyPreference() {
    const el = root.getElementById("centralBody") || document.getElementById("centralBody");
    const v = String(el?.value || "").trim();
    return v || null;
  }

  function populateFrameBodySelect() {
    const previousValue = frameBodyEl.value;
    frameBodyEl.innerHTML = "";
    for (const name of getFrameBodyNames()) {
      const option = root.createElement("option");
      option.value = name;
      option.textContent = toTitleCase(name);
      frameBodyEl.appendChild(option);
    }
    const central = getCentralBodyPreference();
    const centralInList = !!(central && frameBodyEl.querySelector(`option[value="${central}"]`));
    // Scenario tab narrows this list (two-body / n-body). Sync frame reference to central body:
    // setBodyCatalog() triggers a populate before #centralBody is filled, often leaving "sun"
    // selected; the next populate must not preserve that stale choice over central.
    const scenarioFiltered =
      Array.isArray(availableBodyNames) && availableBodyNames.length > 0;

    if (scenarioFiltered && centralInList) {
      frameBodyEl.value = central;
      return;
    }

    if (previousValue && frameBodyEl.querySelector(`option[value="${previousValue}"]`)) {
      frameBodyEl.value = previousValue;
    } else if (centralInList) {
      frameBodyEl.value = central;
    } else if (frameBodyEl.querySelector('option[value="earth"]')) {
      frameBodyEl.value = "earth";
    } else if (frameBodyEl.querySelector('option[value="sun"]')) {
      frameBodyEl.value = firstNonSunReference();
    }
  }

  function setAvailableBodyNames(nextBodyNames) {
    if (!Array.isArray(nextBodyNames) || nextBodyNames.length === 0) {
      availableBodyNames = null;
      return;
    }
    availableBodyNames = [...new Set(
      nextBodyNames
        .map((name) => String(name || "").trim())
        .filter(Boolean),
    )];
  }

  function setSpacecraftNames(names) {
    spacecraftNames = Array.isArray(names) ? [...names] : [];
    populateLvlhScSelect();
  }

  function populateLvlhScSelect() {
    const prev = frameLvlhScEl.value;
    frameLvlhScEl.innerHTML = "";
    for (const name of spacecraftNames) {
      const opt = root.createElement("option");
      opt.value = name;
      opt.textContent = name;
      frameLvlhScEl.appendChild(opt);
    }
    if (prev && frameLvlhScEl.querySelector(`option[value="${prev}"]`)) {
      frameLvlhScEl.value = prev;
    }
  }

  function getLvlhSpacecraftParam() {
    if (frameSelectEl.value !== "lvlh") return {};
    const idx = frameLvlhScEl.selectedIndex;
    return idx >= 0 ? { lvlh_spacecraft: idx } : {};
  }

  function applyFrameUiState(frameDef) {
    frameBodyEl.style.display = frameDef.requiresReferenceBody ? "" : "none";
    const showLvlhSc = frameDef.apiKey === "lvlh" && spacecraftNames.length > 1;
    frameLvlhScEl.style.display = showLvlhSc ? "" : "none";
    setFrameHelpText(frameDef.description);
  }

  function normalizeReferenceForFrame(frameDef, rawReferenceBody) {
    if (!frameDef.requiresReferenceBody) return { referenceBody: "sun", adjusted: false };
    let referenceBody = rawReferenceBody || frameBodyEl.value || "sun";
    if (referenceBody.toLowerCase() !== "sun") {
      return { referenceBody, adjusted: false };
    }
    referenceBody = firstNonSunReference();
    frameBodyEl.value = referenceBody;
    return { referenceBody, adjusted: true };
  }

  async function handleFrameSelectChange() {
    const frameDef = resolveFrameDefinition(frameSelectEl.value);
    applyFrameUiState(frameDef);
    const { referenceBody, adjusted } = normalizeReferenceForFrame(frameDef, frameBodyEl.value);
    if (adjusted) {
      setFrameHelpText(`${frameDef.description} Reference adjusted to ${toTitleCase(referenceBody)}.`);
    }
    const result = await setReferenceFrame(frameDef.apiKey, referenceBody, getLvlhSpacecraftParam());
    if (typeof onFrameApplied === "function") {
      await onFrameApplied({
        frameType: frameDef.apiKey,
        referenceBody,
        frameMeta: frameDef,
        result,
      });
    }
  }

  async function handleFrameBodyChange() {
    const frameDef = resolveFrameDefinition(frameSelectEl.value);
    applyFrameUiState(frameDef);
    const { referenceBody, adjusted } = normalizeReferenceForFrame(frameDef, frameBodyEl.value);
    if (adjusted) {
      setFrameHelpText(`${frameDef.description} Reference adjusted to ${toTitleCase(referenceBody)}.`);
    }
    const result = await setReferenceFrame(frameDef.apiKey, referenceBody, getLvlhSpacecraftParam());
    if (typeof onFrameApplied === "function") {
      await onFrameApplied({
        frameType: frameDef.apiKey,
        referenceBody,
        frameMeta: frameDef,
        result,
      });
    }
  }

  function bindEvents() {
    frameSelectEl.onchange = () => {
      void handleFrameSelectChange();
    };
    frameBodyEl.onchange = () => {
      void handleFrameBodyChange();
    };
    frameLvlhScEl.onchange = () => {
      // Changing the LVLH spacecraft triggers a reframe
      void handleFrameSelectChange();
    };
  }

  applyFrameUiState(resolveFrameDefinition(frameSelectEl.value));

  return {
    setBodyCatalog,
    setAvailableBodyNames,
    setSpacecraftNames,
    getBodyCatalog,
    populateFrameBodySelect,
    handleFrameSelectChange,
    handleFrameBodyChange,
    bindEvents,
    resolveFrameDefinition,
    FRAME_DEFINITIONS,
  };
}

export { DEFAULT_BODY_COLORS };
