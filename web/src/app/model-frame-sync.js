export function createModelFrameSync(config) {
  const {
    els,
    librationController,
    overlays,
    updateArtifactStates,
    getFrameController,
    getWorkflowController,
  } = config;

  function syncCr3bpFrameVisibility() {
    const isCr3bp = els.modelSelectEl.value === "cr3bp";
    const cr3bpOption = els.frameSelectEl.querySelector('option[value="cr3bp_rotating"]');
    if (!cr3bpOption) return;
    cr3bpOption.hidden = !isCr3bp;
    cr3bpOption.disabled = !isCr3bp;
    if (!isCr3bp && els.frameSelectEl.value === "cr3bp_rotating") {
      els.frameSelectEl.value = "body_inertial";
      const fc = getFrameController();
      if (fc) {
        void fc.handleFrameSelectChange();
      }
    }
    if (!isCr3bp) {
      librationController.clearOverlay();
      overlays.clearOrbitOverlay();
      overlays.clearOrbitFamilyOverlay();
      overlays.clearManifoldOverlay();
      overlays.hidePoincareMapPanel();
      overlays.hideHeteroclinicMapPanel();
    }
  }

  function syncWorkflowWithModel() {
    const wc = getWorkflowController();
    if (!wc) return;
    const active = wc.getActiveWorkflowId();
    const isCr3bpModel = els.dynTypeEl.value === "builtin" && els.modelSelectEl.value === "cr3bp";
    const modelId = els.modelSelectEl.value;
    const isInterplanetaryModel = els.dynTypeEl.value === "builtin" && (modelId === "nbody" || modelId === "two_body");
    if (isCr3bpModel && active !== "cr3bp") {
      wc.selectWorkflow("cr3bp");
      return;
    }
    if (isInterplanetaryModel && active !== "interplanetary") {
      wc.selectWorkflow("interplanetary");
      return;
    }
    if (!isCr3bpModel && !isInterplanetaryModel && (active === "cr3bp" || active === "interplanetary")) {
      wc.selectWorkflow("general");
    }
  }

  function syncWorkflowDrawerSections() {
    const isCr3bpWorkflow = els.dynTypeEl.value === "builtin" && els.modelSelectEl.value === "cr3bp";
    const modelId = els.modelSelectEl.value;
    const isInterplanetaryWorkflow = els.dynTypeEl.value === "builtin" && (modelId === "nbody" || modelId === "two_body");
    if (els.workflowCr3bpSectionEl) els.workflowCr3bpSectionEl.hidden = !isCr3bpWorkflow;
    if (els.workflowInterplanetarySectionEl) els.workflowInterplanetarySectionEl.hidden = !isInterplanetaryWorkflow;
    if (els.workflowEmptyStateEl) els.workflowEmptyStateEl.hidden = isCr3bpWorkflow || isInterplanetaryWorkflow;
    if (!isCr3bpWorkflow) {
      librationController.setStatus("");
      overlays.hideHeteroclinicMapPanel();
    }
    updateArtifactStates();
  }

  return { syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections };
}
