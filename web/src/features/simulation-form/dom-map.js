const REQUIRED_IDS = [
  "dynType",
  "builtinSection",
  "customSection",
  "nbodySection",
  "modelSelect",
  "paramInputs",
  "centralBody",
  "centralBodyLabel",
  "t0",
  "tf",
  "npts",
  "eqInput",
  "constInput",
  "epochInput",
  "method",
  "rtol",
  "atol",
  "runBtn",
  "bodyGrid",
  "focusSelect",
];

// Elements that live inside dynamic spacecraft cards.
// Resolved lazily via the active card's container, not global IDs.
const SPACECRAFT_CARD_IDS = [
  "stateTypeLabel",
  "stateType",
  "cartesianStateLabel",
  "cr3bpHint",
  "presetBtns",
  "presetBtnContainer",
  "cartesianInputs",
  "keplerianInputs",
  "y0Input",
  "coe_a",
  "coe_e",
  "coe_i",
  "coe_raan",
  "coe_aop",
  "coe_ta",
];

const OPTIONAL_IDS = [
  "perturbationsSection",
  "perturbationsFieldset",
  // Per-body perturbation elements are dynamic (managed by perturbations controller)
  "accelDiagnosticsEnabled",
  "accelDiagnosticsParams",
  "accelDiagnosticsMaxPoints",
  "renderAsteroids",
  "renderComets",
  "includeAsteroidPhysics",
  "includeCometPhysics",
  "groundStationsEnabled",
  "groundStationsTabBtn",
  "groundStationsPanelContent",
  "gsStationGrid",
  "cr3bpIcSection",
  "cr3bpFamily",
  "cr3bpLibrationPoint",
  "cr3bpZenith",
  "cr3bpAmplitudeX",
  "cr3bpAmplitudeY",
  "cr3bpAmplitudeZ",
  "cr3bpTargetJacobi",
  "cr3bpPhi",
  "cr3bpPsi",
  "cr3bpGenerateBtn",
  "cr3bpShowLibrationBtn",
  "cr3bpClearLibrationBtn",
  "cr3bpLibrationStatus",
  "cr3bpIcStatus",
  "cr3bpZenithWrap",
  "cr3bpAmplitudeXWrap",
  "cr3bpAmplitudeYWrap",
  "cr3bpAmplitudeZWrap",
  "cr3bpTargetJacobiWrap",
  "cr3bpPhaseRow",
  "nbodySelectAllBtn",
  "nbodyDeselectAllBtn",
  "nbodySearchInput",
  "nbodyPresetMajorBtn",
  "nbodyPresetInnerBtn",
  "nbodyPresetOuterBtn",
  "nbodyPresetSolarBtn",
  "nbodyAddAsteroidsBtn",
  "nbodySelectionSummary",
  "maneuversFieldset",
  "maneuverNodesList",
  "maneuverAddBtn",
  "maneuverClearBtn",
  "maneuversStatus",
  "spacecraftCardList",
  "scAddBtn",
];

function queryByIdOrRole(root, id) {
  return root.getElementById(id) || root.querySelector(`[data-role="${id}"]`);
}

export function getRequiredElement(root, id) {
  const el = queryByIdOrRole(root, id);
  if (!el) {
    throw new Error(`Missing required element #${id}`);
  }
  return el;
}

export function createDomMap(root) {
  if (!root || typeof root.getElementById !== "function") {
    throw new Error("createDomMap requires a root document");
  }

  const required = {};
  for (const id of REQUIRED_IDS) {
    required[id] = getRequiredElement(root, id);
  }

  const optional = {};
  for (const id of OPTIONAL_IDS) {
    optional[id] = queryByIdOrRole(root, id);
  }

  // Spacecraft card elements are inside dynamic cards. Create a Proxy on
  // `required` that lazily resolves them from the first card in the DOM
  // (backward compat for modes.js, cr3bp.js that read elements.required.y0Input etc.)
  const scCardIdSet = new Set(SPACECRAFT_CARD_IDS);
  const requiredProxy = new Proxy(required, {
    get(target, prop) {
      if (typeof prop === "string" && scCardIdSet.has(prop)) {
        // Resolve from the active (expanded) spacecraft card, or first card
        const activeCard = root.querySelector('.sc-card[data-expanded="true"]')
          || root.querySelector(".sc-card");
        if (activeCard) {
          return activeCard.querySelector(`[data-role="${prop}"]`) || null;
        }
        return null;
      }
      return target[prop];
    },
  });

  return {
    required: requiredProxy,
    optional,
    getRequired: (id) => {
      if (scCardIdSet.has(id)) {
        const activeCard = root.querySelector('.sc-card[data-expanded="true"]')
          || root.querySelector(".sc-card");
        return activeCard?.querySelector(`[data-role="${id}"]`) || null;
      }
      return getRequiredElement(root, id);
    },
    getOptional: (id) => queryByIdOrRole(root, id),
  };
}
