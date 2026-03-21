import { getRequiredElement } from "./dom.js";

/** Resolve a group of elements sharing a common ID prefix. */
function resolveGroup(prefix, suffixes) {
  const group = {};
  for (const suffix of suffixes) {
    const idSuffix = suffix.endsWith("El") ? suffix.slice(0, -2) : suffix;
    group[prefix + suffix] = document.getElementById(prefix + idSuffix);
  }
  return group;
}

// Suffixes shared by the MGA and MGADSM element groups.
const MGA_SUFFIXES = [
  "DepartureBodyEl", "ArrivalBodyEl", "ArrivalAsteroidNumberEl",
  "FlybyCandidatesEl", "MaxFlybysEl", "AllowResonantEl", "MissionModeEl",
  "LaunchRangeEl", "LaunchVinfMinEl", "LaunchVinfMaxEl",
  "TofMinEl", "TofMaxEl", "MaxTotalTofEl", "MaxC3El", "MaxArrVinfEl",
  "DepartureAltitudeEl", "ArrivalAltitudeEl", "ArrivalEccentricityEl",
  "MaxRevolutionsEl", "AllowShortWayEl", "AllowLongWayEl",
  "AllowRightBranchEl", "AllowLeftBranchEl",
  "PopSizeEl", "GenerationsEl",
  "OptimizeBtnEl", "SeedBtnEl", "RunBtnEl",
  "StatusEl", "SequenceListEl", "ResultEl",
];

// Suffixes shared by the standard artifact button groups.
const ARTIFACT_FULL_SUFFIXES = ["StateEl", "ComputeBtn", "ShowBtn", "HideBtn", "RefreshBtn", "ClearBtn", "StatusEl"];
const ARTIFACT_NO_COMPUTE_SUFFIXES = ["StateEl", "ShowBtn", "HideBtn", "RefreshBtn", "ClearBtn"];
const ARTIFACT_NO_SHOW_HIDE_SUFFIXES = ["StateEl", "ComputeBtn", "RefreshBtn", "ClearBtn", "StatusEl"];
const ARTIFACT_MINIMAL_SUFFIXES = ["StateEl", "GenerateBtn", "RefreshBtn", "ClearBtn"];

export function resolveWorkflowElements() {
  const frameSelectEl = getRequiredElement("frameSelect");
  const frameBodyEl = getRequiredElement("frameBody");
  const dynTypeEl = getRequiredElement("dynType");
  const modelSelectEl = getRequiredElement("modelSelect");
  const centralBodyEl = getRequiredElement("centralBody");

  const workflowCenterDegreeEl = document.getElementById("workflowCenterDegree");
  const workflowCenterLibrationPointEl = document.getElementById("workflowCenterLibrationPoint");
  const workflowCenterEnergyEl = document.getElementById("workflowCenterEnergy");
  const workflowCenterSectionCoordEl = document.getElementById("workflowCenterSectionCoord");

  return {
    frameSelectEl,
    frameBodyEl,
    dynTypeEl,
    modelSelectEl,
    centralBodyEl,

    cr3bpGenerateBtnEl: document.getElementById("cr3bpGenerateBtn"),
    showLibrationBtn: document.getElementById("cr3bpShowLibrationBtn"),
    clearLibrationBtn: document.getElementById("cr3bpClearLibrationBtn"),
    librationStatusEl: document.getElementById("cr3bpLibrationStatus"),
    cr3bpIcStatusEl: document.getElementById("cr3bpIcStatus"),
    workflowCr3bpSectionEl: document.getElementById("workflowCr3bpSection"),
    workflowInterplanetarySectionEl: document.getElementById("workflowInterplanetarySection"),
    workspaceWorkflowWrapEl: document.getElementById("workspaceWorkflowWrap"),
    workflowArtifactIcInputsHostEl: document.getElementById("workflowArtifactIcInputsHost"),
    workflowEmptyStateEl: document.getElementById("workflowEmptyState"),
    cr3bpIcSectionEl: document.getElementById("cr3bpIcSection"),

    // Transfer elements
    workflowTransferDepartureBodyEl: document.getElementById("workflowTransferDepartureBody"),
    workflowTransferArrivalBodyEl: document.getElementById("workflowTransferArrivalBody"),
    workflowTransferDepartureRangeEl: document.getElementById("workflowTransferDepartureRange"),
    workflowTransferArrivalRangeEl: document.getElementById("workflowTransferArrivalRange"),
    workflowTransferSelectedDepartureEpochEl: document.getElementById("workflowTransferSelectedDepartureEpoch"),
    workflowTransferSelectedArrivalEpochEl: document.getElementById("workflowTransferSelectedArrivalEpoch"),
    workflowTransferPlotViewEl: document.getElementById("workflowTransferPlotView"),
    workflowTransferProgradeEl: document.getElementById("workflowTransferPrograde"),
    workflowTransferPathEl: document.getElementById("workflowTransferPath"),
    workflowTransferBranchEl: document.getElementById("workflowTransferBranch"),
    workflowTransferRevolutionsEl: document.getElementById("workflowTransferRevolutions"),
    workflowTransferSamplesEl: document.getElementById("workflowTransferSamples"),
    workflowTransferPorkchopDepGridEl: document.getElementById("workflowTransferPorkchopDepGrid"),
    workflowTransferPorkchopArrGridEl: document.getElementById("workflowTransferPorkchopArrGrid"),
    workflowTransferComputeBtn: document.getElementById("workflowTransferComputeBtn"),
    workflowTransferSeedBtn: document.getElementById("workflowTransferSeedBtn"),
    workflowTransferRunBtn: document.getElementById("workflowTransferRunBtn"),
    workflowTransferStatusEl: document.getElementById("workflowTransferStatus"),
    workflowTransferSummaryEl: document.getElementById("workflowTransferSummary"),

    // Tisserand elements
    workflowTisserandBodiesEl: document.getElementById("workflowTisserandBodies"),
    workflowTisserandVinfMinEl: document.getElementById("workflowTisserandVinfMin"),
    workflowTisserandVinfMaxEl: document.getElementById("workflowTisserandVinfMax"),
    workflowTisserandNContoursEl: document.getElementById("workflowTisserandNContours"),
    workflowTisserandComputeBtnEl: document.getElementById("workflowTisserandComputeBtn"),
    workflowTisserandStatusEl: document.getElementById("workflowTisserandStatus"),

    // MGA-DSM and MGA element groups
    ...resolveGroup("workflowMgadsm", MGA_SUFFIXES),
    ...resolveGroup("workflowMga", MGA_SUFFIXES),

    // Artifact slot button groups
    ...resolveGroup("workflowArtifactIc", ARTIFACT_MINIMAL_SUFFIXES),
    ...resolveGroup("workflowArtifactLibration", ARTIFACT_NO_COMPUTE_SUFFIXES),
    ...resolveGroup("workflowArtifactOrbit", ARTIFACT_FULL_SUFFIXES),
    ...resolveGroup("workflowArtifactFamily", [...ARTIFACT_FULL_SUFFIXES.filter((s) => s !== "ComputeBtn"), "GenerateBtn"]),
    ...resolveGroup("workflowArtifactManifold", ARTIFACT_FULL_SUFFIXES),
    ...resolveGroup("workflowArtifactCenter", ARTIFACT_NO_SHOW_HIDE_SUFFIXES),
    ...resolveGroup("workflowArtifactPoincare", ARTIFACT_FULL_SUFFIXES),
    ...resolveGroup("workflowArtifactHeteroclinic", ARTIFACT_FULL_SUFFIXES),

    // Heteroclinic form elements
    workflowHeteroclinicSourceArtifactEl: document.getElementById("workflowHeteroclinicSourceArtifact"),
    workflowHeteroclinicTargetArtifactEl: document.getElementById("workflowHeteroclinicTargetArtifact"),
    workflowHeteroclinicSectionAxisEl: document.getElementById("workflowHeteroclinicSectionAxis"),
    workflowHeteroclinicSectionOffsetEl: document.getElementById("workflowHeteroclinicSectionOffset"),
    workflowHeteroclinicPlaneCoordXEl: document.getElementById("workflowHeteroclinicPlaneCoordX"),
    workflowHeteroclinicPlaneCoordYEl: document.getElementById("workflowHeteroclinicPlaneCoordY"),
    workflowHeteroclinicDirectionEl: document.getElementById("workflowHeteroclinicDirection"),
    workflowHeteroclinicDeltaVTolEl: document.getElementById("workflowHeteroclinicDeltaVTol"),
    workflowHeteroclinicBallisticTolEl: document.getElementById("workflowHeteroclinicBallisticTol"),
    workflowHeteroclinicEps2dEl: document.getElementById("workflowHeteroclinicEps2d"),
    workflowHeteroclinicWorkersEl: document.getElementById("workflowHeteroclinicWorkers"),

    // Orbit family form elements
    workflowFamilyTargetParameterEl: document.getElementById("workflowFamilyTargetParameter"),
    workflowFamilyStepSizeEl: document.getElementById("workflowFamilyStepSize"),
    workflowFamilyMaxMembersEl: document.getElementById("workflowFamilyMaxMembers"),
    workflowFamilyPropagationStepsEl: document.getElementById("workflowFamilyPropagationSteps"),

    // Orbit seed form elements
    workflowOrbitFamilyEl: document.getElementById("workflowOrbitFamily"),
    workflowOrbitLibrationPointEl: document.getElementById("workflowOrbitLibrationPoint"),
    workflowOrbitZenithEl: document.getElementById("workflowOrbitZenith"),
    workflowOrbitAmplitudeXEl: document.getElementById("workflowOrbitAmplitudeX"),
    workflowOrbitAmplitudeYEl: document.getElementById("workflowOrbitAmplitudeY"),
    workflowOrbitAmplitudeZEl: document.getElementById("workflowOrbitAmplitudeZ"),
    workflowOrbitTargetJacobiEl: document.getElementById("workflowOrbitTargetJacobi"),
    workflowOrbitPhiEl: document.getElementById("workflowOrbitPhi"),
    workflowOrbitPsiEl: document.getElementById("workflowOrbitPsi"),
    workflowOrbitZenithFieldEl: document.getElementById("workflowOrbitZenithField"),
    workflowOrbitAmplitudeXFieldEl: document.getElementById("workflowOrbitAmplitudeXField"),
    workflowOrbitAmplitudeYFieldEl: document.getElementById("workflowOrbitAmplitudeYField"),
    workflowOrbitAmplitudeZFieldEl: document.getElementById("workflowOrbitAmplitudeZField"),
    workflowOrbitTargetJacobiFieldEl: document.getElementById("workflowOrbitTargetJacobiField"),
    workflowOrbitPhiFieldEl: document.getElementById("workflowOrbitPhiField"),
    workflowOrbitPsiFieldEl: document.getElementById("workflowOrbitPsiField"),

    // Manifold form elements
    workflowManifoldStableEl: document.getElementById("workflowManifoldStable"),
    workflowManifoldDirectionEl: document.getElementById("workflowManifoldDirection"),
    workflowManifoldNumTrajectoriesEl: document.getElementById("workflowManifoldNumTrajectories"),
    workflowManifoldIntegrationFractionEl: document.getElementById("workflowManifoldIntegrationFraction"),
    workflowManifoldPropagationStepsEl: document.getElementById("workflowManifoldPropagationSteps"),
    workflowManifoldEigenvectorIndexEl: document.getElementById("workflowManifoldEigenvectorIndex"),
    workflowManifoldDisplacementEl: document.getElementById("workflowManifoldDisplacement"),

    // Center manifold / Poincare form elements
    workflowCenterDegreeEl,
    workflowCenterLibrationPointEl,
    workflowCenterEnergyEl,
    workflowCenterSectionCoordEl,
    workflowPoincareAxisXEl: document.getElementById("workflowPoincareAxisX"),
    workflowPoincareAxisYEl: document.getElementById("workflowPoincareAxisY"),
    workflowPoincareSeedingEl: document.getElementById("workflowPoincareSeeding"),
    workflowPoincareNSeedsEl: document.getElementById("workflowPoincareNSeeds"),
    workflowPoincareIterationsEl: document.getElementById("workflowPoincareIterations"),

    // Log
    workflowLogStreamEl: document.getElementById("workflowLogStream"),
    workflowLogClearBtn: document.getElementById("workflowLogClearBtn"),

    // Artifact drawer
    artifactDrawerEl: document.getElementById("artifactDrawer"),
    artifactDrawerOpenBtn: document.getElementById("artifactDrawerOpen"),
    artifactDrawerCloseBtn: document.getElementById("artifactDrawerClose"),
    artifactLibraryListEl: document.getElementById("artifactLibraryList"),
    artifactShowAllBtn: document.getElementById("artifactShowAllBtn"),
    artifactHideAllBtn: document.getElementById("artifactHideAllBtn"),
    artifactClearAllBtn: document.getElementById("artifactClearAllBtn"),

    // CR3BP IC seed form elements
    cr3bpFamilyEl: document.getElementById("cr3bpFamily"),
    cr3bpLibrationPointEl: document.getElementById("cr3bpLibrationPoint"),
    cr3bpZenithEl: document.getElementById("cr3bpZenith"),
    cr3bpAmplitudeXEl: document.getElementById("cr3bpAmplitudeX"),
    cr3bpAmplitudeZEl: document.getElementById("cr3bpAmplitudeZ"),
    cr3bpTargetJacobiEl: document.getElementById("cr3bpTargetJacobi"),
  };
}
