export const interplanetaryWorkflowPlugin = {
  id: "interplanetary",
  label: "Interplanetary Transfers",
  description: "Reserved workflow for patched-conic and transfer-design workflows.",
  capabilities: ["Transfer recipes", "Maneuver templates", "Future expansion"],
  activate(ctx) {
    ctx.setVisibleTabs(["sidebarSetup", "sidebarAdvanced"], "sidebarSetup");
    ctx.setWorkflowNotice("Interplanetary workflow is a scaffold. Use setup + advanced for now.");
  },
  deactivate(ctx) {
    ctx.clearWorkflowNotice();
  },
};
