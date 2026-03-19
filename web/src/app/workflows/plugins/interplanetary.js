export const interplanetaryWorkflowPlugin = {
  id: "interplanetary",
  label: "Interplanetary Transfers",
  description: "Lambert and patched-conic style transfer-design workflows.",
  capabilities: ["Lambert arcs", "Transfer artifacts", "Simulation seeding"],
  activate(ctx) {
    ctx.setVisibleTabs(["sidebarScenario", "sidebarSpacecraft", "sidebarPropagator"], "sidebarScenario");
    ctx.ensureBuiltinModel(["nbody", "two_body"]);
    ctx.setWorkflowNotice("Interplanetary workflow active: Lambert solutions can seed n-body or two-body propagation.");
  },
  deactivate(ctx) {
    ctx.clearWorkflowNotice();
  },
};
