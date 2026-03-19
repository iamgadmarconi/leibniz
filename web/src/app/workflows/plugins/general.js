export const generalWorkflowPlugin = {
  id: "general",
  label: "General Propagation",
  description: "Flexible sandbox for built-in, custom, and n-body propagation.",
  capabilities: ["Built-in models", "Custom ODEs", "N-body"],
  activate(ctx) {
    ctx.setVisibleTabs(["sidebarScenario", "sidebarSpacecraft", "sidebarPropagator"], "sidebarScenario");
    ctx.clearWorkflowNotice();
  },
  deactivate() {},
};
