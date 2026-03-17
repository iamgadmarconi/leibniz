export function createModelFrameSync(ctx) {
  function syncCr3bpFrameVisibility() {
    const isCr3bp = ctx.els.modelSelectEl.value === "cr3bp";
    const cr3bpOption = ctx.els.frameSelectEl.querySelector('option[value="cr3bp_rotating"]');
    if (!cr3bpOption) return;
    cr3bpOption.hidden = !isCr3bp;
    cr3bpOption.disabled = !isCr3bp;
    if (!isCr3bp && ctx.els.frameSelectEl.value === "cr3bp_rotating") {
      ctx.els.frameSelectEl.value = "body_inertial";
      const fc = ctx.getFrameController();
      if (fc) {
        void fc.handleFrameSelectChange();
      }
    }
    if (!isCr3bp) {
      ctx.librationController.clearOverlay();
      ctx.overlays.clearOrbitOverlay();
      ctx.overlays.clearOrbitFamilyOverlay();
      ctx.overlays.clearManifoldOverlay();
      ctx.overlays.hidePoincareMapPanel();
      ctx.overlays.hideHeteroclinicMapPanel();
    }
  }

  function syncWorkflowWithModel() {
    const wc = ctx.getWorkflowController();
    if (!wc) return;
    const active = wc.getActiveWorkflowId();
    const isCr3bpModel = ctx.els.dynTypeEl.value === "builtin" && ctx.els.modelSelectEl.value === "cr3bp";
    const modelId = ctx.els.modelSelectEl.value;
    const isInterplanetaryModel = ctx.els.dynTypeEl.value === "builtin" && (modelId === "nbody" || modelId === "two_body");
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
    const isCr3bpWorkflow = ctx.els.dynTypeEl.value === "builtin" && ctx.els.modelSelectEl.value === "cr3bp";
    const modelId = ctx.els.modelSelectEl.value;
    const isInterplanetaryWorkflow = ctx.els.dynTypeEl.value === "builtin" && (modelId === "nbody" || modelId === "two_body");
    if (ctx.els.workflowCr3bpSectionEl) ctx.els.workflowCr3bpSectionEl.hidden = !isCr3bpWorkflow;
    if (ctx.els.workflowInterplanetarySectionEl) ctx.els.workflowInterplanetarySectionEl.hidden = !isInterplanetaryWorkflow;
    if (ctx.els.workflowEmptyStateEl) ctx.els.workflowEmptyStateEl.hidden = isCr3bpWorkflow || isInterplanetaryWorkflow;
    if (!isCr3bpWorkflow) {
      ctx.librationController.setStatus("");
      ctx.overlays.hideHeteroclinicMapPanel();
    }
    ctx.updateArtifactStates();
  }

  return { syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections };
}
