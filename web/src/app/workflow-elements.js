import { getRequiredElement } from "./dom.js";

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
    workflowArtifactIcInputsHostEl: document.getElementById("workflowArtifactIcInputsHost"),
    workflowEmptyStateEl: document.getElementById("workflowEmptyState"),
    cr3bpIcSectionEl: document.getElementById("cr3bpIcSection"),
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
    workflowTransferComputeBtn: document.getElementById("workflowTransferComputeBtn"),
    workflowTransferSeedBtn: document.getElementById("workflowTransferSeedBtn"),
    workflowTransferRunBtn: document.getElementById("workflowTransferRunBtn"),
    workflowTransferStatusEl: document.getElementById("workflowTransferStatus"),
    workflowTransferSummaryEl: document.getElementById("workflowTransferSummary"),

    workflowArtifactIcStateEl: document.getElementById("workflowArtifactIcState"),
    workflowArtifactIcGenerateBtn: document.getElementById("workflowArtifactIcGenerateBtn"),
    workflowArtifactIcRefreshBtn: document.getElementById("workflowArtifactIcRefreshBtn"),
    workflowArtifactIcClearBtn: document.getElementById("workflowArtifactIcClearBtn"),

    workflowArtifactLibrationStateEl: document.getElementById("workflowArtifactLibrationState"),
    workflowArtifactLibrationShowBtn: document.getElementById("workflowArtifactLibrationShowBtn"),
    workflowArtifactLibrationHideBtn: document.getElementById("workflowArtifactLibrationHideBtn"),
    workflowArtifactLibrationRefreshBtn: document.getElementById("workflowArtifactLibrationRefreshBtn"),
    workflowArtifactLibrationClearBtn: document.getElementById("workflowArtifactLibrationClearBtn"),

    workflowArtifactOrbitStateEl: document.getElementById("workflowArtifactOrbitState"),
    workflowArtifactOrbitComputeBtn: document.getElementById("workflowArtifactOrbitComputeBtn"),
    workflowArtifactOrbitShowBtn: document.getElementById("workflowArtifactOrbitShowBtn"),
    workflowArtifactOrbitHideBtn: document.getElementById("workflowArtifactOrbitHideBtn"),
    workflowArtifactOrbitRefreshBtn: document.getElementById("workflowArtifactOrbitRefreshBtn"),
    workflowArtifactOrbitClearBtn: document.getElementById("workflowArtifactOrbitClearBtn"),
    workflowArtifactOrbitStatusEl: document.getElementById("workflowArtifactOrbitStatus"),

    workflowArtifactFamilyStateEl: document.getElementById("workflowArtifactFamilyState"),
    workflowArtifactFamilyGenerateBtn: document.getElementById("workflowArtifactFamilyGenerateBtn"),
    workflowArtifactFamilyShowBtn: document.getElementById("workflowArtifactFamilyShowBtn"),
    workflowArtifactFamilyHideBtn: document.getElementById("workflowArtifactFamilyHideBtn"),
    workflowArtifactFamilyRefreshBtn: document.getElementById("workflowArtifactFamilyRefreshBtn"),
    workflowArtifactFamilyClearBtn: document.getElementById("workflowArtifactFamilyClearBtn"),
    workflowArtifactFamilyStatusEl: document.getElementById("workflowArtifactFamilyStatus"),

    workflowArtifactManifoldStateEl: document.getElementById("workflowArtifactManifoldState"),
    workflowArtifactManifoldComputeBtn: document.getElementById("workflowArtifactManifoldComputeBtn"),
    workflowArtifactManifoldShowBtn: document.getElementById("workflowArtifactManifoldShowBtn"),
    workflowArtifactManifoldHideBtn: document.getElementById("workflowArtifactManifoldHideBtn"),
    workflowArtifactManifoldRefreshBtn: document.getElementById("workflowArtifactManifoldRefreshBtn"),
    workflowArtifactManifoldClearBtn: document.getElementById("workflowArtifactManifoldClearBtn"),
    workflowArtifactManifoldStatusEl: document.getElementById("workflowArtifactManifoldStatus"),

    workflowArtifactCenterStateEl: document.getElementById("workflowArtifactCenterState"),
    workflowArtifactCenterComputeBtn: document.getElementById("workflowArtifactCenterComputeBtn"),
    workflowArtifactCenterRefreshBtn: document.getElementById("workflowArtifactCenterRefreshBtn"),
    workflowArtifactCenterClearBtn: document.getElementById("workflowArtifactCenterClearBtn"),
    workflowArtifactCenterStatusEl: document.getElementById("workflowArtifactCenterStatus"),

    workflowArtifactPoincareStateEl: document.getElementById("workflowArtifactPoincareState"),
    workflowArtifactPoincareComputeBtn: document.getElementById("workflowArtifactPoincareComputeBtn"),
    workflowArtifactPoincareShowBtn: document.getElementById("workflowArtifactPoincareShowBtn"),
    workflowArtifactPoincareHideBtn: document.getElementById("workflowArtifactPoincareHideBtn"),
    workflowArtifactPoincareRefreshBtn: document.getElementById("workflowArtifactPoincareRefreshBtn"),
    workflowArtifactPoincareClearBtn: document.getElementById("workflowArtifactPoincareClearBtn"),
    workflowArtifactPoincareStatusEl: document.getElementById("workflowArtifactPoincareStatus"),

    workflowArtifactHeteroclinicStateEl: document.getElementById("workflowArtifactHeteroclinicState"),
    workflowArtifactHeteroclinicComputeBtn: document.getElementById("workflowArtifactHeteroclinicComputeBtn"),
    workflowArtifactHeteroclinicShowBtn: document.getElementById("workflowArtifactHeteroclinicShowBtn"),
    workflowArtifactHeteroclinicHideBtn: document.getElementById("workflowArtifactHeteroclinicHideBtn"),
    workflowArtifactHeteroclinicRefreshBtn: document.getElementById("workflowArtifactHeteroclinicRefreshBtn"),
    workflowArtifactHeteroclinicClearBtn: document.getElementById("workflowArtifactHeteroclinicClearBtn"),
    workflowArtifactHeteroclinicStatusEl: document.getElementById("workflowArtifactHeteroclinicStatus"),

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

    workflowFamilyTargetParameterEl: document.getElementById("workflowFamilyTargetParameter"),
    workflowFamilyStepSizeEl: document.getElementById("workflowFamilyStepSize"),
    workflowFamilyMaxMembersEl: document.getElementById("workflowFamilyMaxMembers"),
    workflowFamilyPropagationStepsEl: document.getElementById("workflowFamilyPropagationSteps"),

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

    workflowManifoldStableEl: document.getElementById("workflowManifoldStable"),
    workflowManifoldDirectionEl: document.getElementById("workflowManifoldDirection"),
    workflowManifoldNumTrajectoriesEl: document.getElementById("workflowManifoldNumTrajectories"),
    workflowManifoldIntegrationFractionEl: document.getElementById("workflowManifoldIntegrationFraction"),
    workflowManifoldPropagationStepsEl: document.getElementById("workflowManifoldPropagationSteps"),
    workflowManifoldEigenvectorIndexEl: document.getElementById("workflowManifoldEigenvectorIndex"),
    workflowManifoldDisplacementEl: document.getElementById("workflowManifoldDisplacement"),

    workflowCenterDegreeEl,
    workflowCenterLibrationPointEl,
    workflowCenterEnergyEl,
    workflowCenterSectionCoordEl,

    workflowPoincareAxisXEl: document.getElementById("workflowPoincareAxisX"),
    workflowPoincareAxisYEl: document.getElementById("workflowPoincareAxisY"),
    workflowPoincareSeedingEl: document.getElementById("workflowPoincareSeeding"),

    workflowLogStreamEl: document.getElementById("workflowLogStream"),
    workflowLogClearBtn: document.getElementById("workflowLogClearBtn"),
    workflowDrawerOpenBtn: document.getElementById("workflowDrawerOpen"),
    workflowDrawerCloseBtn: document.getElementById("workflowDrawerClose"),

    artifactDrawerEl: document.getElementById("artifactDrawer"),
    artifactDrawerOpenBtn: document.getElementById("artifactDrawerOpen"),
    artifactDrawerCloseBtn: document.getElementById("artifactDrawerClose"),
    artifactLibraryListEl: document.getElementById("artifactLibraryList"),
    artifactShowAllBtn: document.getElementById("artifactShowAllBtn"),
    artifactHideAllBtn: document.getElementById("artifactHideAllBtn"),
    artifactClearAllBtn: document.getElementById("artifactClearAllBtn"),

    cr3bpFamilyEl: document.getElementById("cr3bpFamily"),
    cr3bpLibrationPointEl: document.getElementById("cr3bpLibrationPoint"),
    cr3bpZenithEl: document.getElementById("cr3bpZenith"),
    cr3bpAmplitudeXEl: document.getElementById("cr3bpAmplitudeX"),
    cr3bpAmplitudeZEl: document.getElementById("cr3bpAmplitudeZ"),
    cr3bpTargetJacobiEl: document.getElementById("cr3bpTargetJacobi"),
  };
}
