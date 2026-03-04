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
    requiresReferenceBody: false,
    description: "CR3BP synodic rotating frame (Hiten-port transform).",
    groundTrackMode: "orbital_rotating",
  },
};

const FRAME_ALIASES = {
  body_rotating: "body_orbital_rotating",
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
  const frameHelpEl = getRequiredElement(root, "frameHelp");
  let bodyCatalog = Array.isArray(initialBodyCatalog) ? [...initialBodyCatalog] : [];

  function setBodyCatalog(nextBodyCatalog) {
    bodyCatalog = Array.isArray(nextBodyCatalog) ? [...nextBodyCatalog] : [];
  }

  function getBodyCatalog() {
    return [...bodyCatalog];
  }

  function getFrameBodyNames() {
    if (bodyCatalog.length > 0) {
      return bodyCatalog
        .map(getBodyName)
        .filter(Boolean);
    }
    return Object.keys(bodyColors);
  }

  function firstNonSunReference() {
    const names = getFrameBodyNames();
    return names.find((name) => name.toLowerCase() !== "sun") || names[0] || "sun";
  }

  function resolveFrameDefinition(rawFrameType) {
    const normalized = FRAME_ALIASES[rawFrameType] || rawFrameType;
    return FRAME_DEFINITIONS[normalized] || FRAME_DEFINITIONS.sun_inertial;
  }

  function setFrameHelpText(text) {
    frameHelpEl.textContent = text || "";
    frameHelpEl.title = text || "";
  }

  function populateFrameBodySelect() {
    frameBodyEl.innerHTML = "";
    for (const name of getFrameBodyNames()) {
      const option = root.createElement("option");
      option.value = name;
      option.textContent = toTitleCase(name);
      frameBodyEl.appendChild(option);
    }
    if (frameBodyEl.querySelector('option[value="earth"]')) {
      frameBodyEl.value = "earth";
    } else if (frameBodyEl.querySelector('option[value="sun"]')) {
      frameBodyEl.value = firstNonSunReference();
    }
  }

  function applyFrameUiState(frameDef) {
    frameBodyEl.style.display = frameDef.requiresReferenceBody ? "" : "none";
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
    const result = await setReferenceFrame(frameDef.apiKey, referenceBody);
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
    const result = await setReferenceFrame(frameDef.apiKey, referenceBody);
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
  }

  applyFrameUiState(resolveFrameDefinition(frameSelectEl.value));

  return {
    setBodyCatalog,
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
