import { bodyColors as DEFAULT_BODY_COLORS } from "../app/constants.js";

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

  async function handleFrameSelectChange() {
    const frameType = frameSelectEl.value;
    frameBodyEl.style.display = frameType === "sun_inertial" ? "none" : "";
    if (frameType === "sun_inertial") {
      const result = await setReferenceFrame("sun_inertial", "sun");
      if (typeof onFrameApplied === "function") {
        await onFrameApplied({
          frameType: "sun_inertial",
          referenceBody: "sun",
          result,
        });
      }
      return;
    }
    let referenceBody = frameBodyEl.value;
    if (referenceBody.toLowerCase() === "sun") {
      referenceBody = firstNonSunReference();
      frameBodyEl.value = referenceBody;
    }
    const result = await setReferenceFrame(frameType, referenceBody);
    if (typeof onFrameApplied === "function") {
      await onFrameApplied({
        frameType,
        referenceBody,
        result,
      });
    }
  }

  async function handleFrameBodyChange() {
    const frameType = frameSelectEl.value;
    let referenceBody = frameBodyEl.value;
    if (frameType !== "sun_inertial" && referenceBody.toLowerCase() === "sun") {
      referenceBody = firstNonSunReference();
      frameBodyEl.value = referenceBody;
    }
    const result = await setReferenceFrame(frameType, referenceBody);
    if (typeof onFrameApplied === "function") {
      await onFrameApplied({
        frameType,
        referenceBody,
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

  return {
    setBodyCatalog,
    getBodyCatalog,
    populateFrameBodySelect,
    handleFrameSelectChange,
    handleFrameBodyChange,
    bindEvents,
  };
}

export { DEFAULT_BODY_COLORS };
