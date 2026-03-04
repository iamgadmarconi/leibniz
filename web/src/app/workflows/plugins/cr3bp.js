export const cr3bpWorkflowPlugin = {
  id: "cr3bp",
  label: "CR3BP Workflow",
  description: "Structured workflow for synodic CR3BP analysis and hiten artifacts.",
  capabilities: ["IC generation", "Libration points", "Synodic frame"],
  activate(ctx) {
    ctx.setVisibleTabs(["sidebarSetup", "sidebarAdvanced"], "sidebarSetup");
    ctx.ensureBuiltinCr3bpModel();
    ctx.setWorkflowNotice(
      "CR3BP workflow active: model locked to Circular Restricted Three-Body Problem."
    );
  },
  deactivate(ctx) {
    ctx.clearWorkflowNotice();
  },
};
