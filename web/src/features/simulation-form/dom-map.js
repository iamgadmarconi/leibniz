const REQUIRED_IDS = [
  "dynType",
  "builtinSection",
  "customSection",
  "nbodySection",
  "modelSelect",
  "paramInputs",
  "centralBody",
  "centralBodyLabel",
  "stateTypeLabel",
  "stateType",
  "cartesianStateLabel",
  "cr3bpHint",
  "presetBtns",
  "presetBtnContainer",
  "cartesianInputs",
  "keplerianInputs",
  "y0Input",
  "t0",
  "tf",
  "npts",
  "eqInput",
  "constInput",
  "epochInput",
  "coe_a",
  "coe_e",
  "coe_i",
  "coe_raan",
  "coe_aop",
  "coe_ta",
  "method",
  "rtol",
  "atol",
  "runBtn",
  "bodyGrid",
  "focusSelect",
];

const OPTIONAL_IDS = [
  "perturbationsFieldset",
  "gravityEnabled",
  "gravityParams",
  "gravityModel",
  "gravityDegree",
  "gravityOrder",
  "gravityCoeffFile",
  "dragEnabled",
  "dragParams",
  "dragAtmosphere",
  "dragCd",
  "dragArea",
  "dragMass",
  "dragSpaceWeather",
  "dragF107",
  "dragF107a",
  "dragAp",
  "dragApHistory",
  "dragWeatherTimes",
  "dragF107Series",
  "dragF107aSeries",
  "dragApSeriesFlat",
  "dragAllowFallback",
  "srpEnabled",
  "srpParams",
  "srpCr",
  "srpArea",
  "srpMass",
  "srpEclipseModel",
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
  "addObjectSection",
  "addObjectBtn",
  "initialStateForm",
  "initialStateFieldset",
  "maneuversFieldset",
  "maneuverNodesList",
  "maneuverAddBtn",
  "maneuverClearBtn",
  "maneuversStatus",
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

  return {
    required,
    optional,
    getRequired: (id) => getRequiredElement(root, id),
    getOptional: (id) => queryByIdOrRole(root, id),
  };
}
