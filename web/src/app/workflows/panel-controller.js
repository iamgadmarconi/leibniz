/**
 * Contract for top-level workflow tool groups inside #workspaceWorkflowWrap.
 *
 * - `id`: stable API key used by callers (e.g. "cr3bp", "interplanetary").
 * - `navSelector`: selector for the tool nav host.
 * - `sectionSelector`: selector for the section that contains tool panels.
 * - `toolAttr`: attribute on nav buttons that stores tool id.
 * - `panelAttr`: attribute on panels that maps to tool id.
 */
export const WORKFLOW_PANEL_TOOL_GROUP_CONTRACT = Object.freeze([
  Object.freeze({
    id: "cr3bp",
    navSelector: "#workflowCr3bpNav",
    sectionSelector: "#workflowCr3bpSection",
    toolAttr: "data-workflow-cr3bp-tool",
    panelAttr: "data-workflow-cr3bp-panel",
  }),
  Object.freeze({
    id: "interplanetary",
    navSelector: "#workflowInterplanetaryNav",
    sectionSelector: "#workflowInterplanetarySection",
    toolAttr: "data-workflow-ip-tool",
    panelAttr: "data-workflow-ip-panel",
  }),
]);

/**
 * Contract for second-level submenu tabs inside workflow tool blocks.
 */
export const WORKFLOW_PANEL_SUBMENU_CONTRACT = Object.freeze({
  hostAttr: "data-workflow-menu-group",
  tabAttr: "data-workflow-menu-tab",
  panelAttr: "data-workflow-menu-panel",
  rowSelector: ".workflow-tool-block, .workflow-artifact-row",
});

function buildToolGroup(root, spec) {
  const navEl = root.querySelector(spec.navSelector);
  const sectionEl = root.querySelector(spec.sectionSelector);
  if (!navEl || !sectionEl) return null;

  function getButtons() {
    return Array.from(navEl.querySelectorAll(`.workflow-tool-nav-item[${spec.toolAttr}]`));
  }

  function getPanels() {
    return Array.from(sectionEl.querySelectorAll(`.workflow-tool-block[${spec.panelAttr}]`));
  }

  function selectTool(toolId) {
    if (!toolId) return false;
    const buttons = getButtons();
    const panels = getPanels();
    if (buttons.length === 0 || panels.length === 0) return false;

    let found = false;
    for (const button of buttons) {
      const active = button.getAttribute(spec.toolAttr) === toolId;
      button.classList.toggle("active", active);
      if (active) found = true;
    }
    if (!found) return false;

    for (const panel of panels) {
      panel.hidden = panel.getAttribute(spec.panelAttr) !== toolId;
    }
    return true;
  }

  function resolveInitialTool() {
    const buttons = getButtons();
    const active = buttons.find((button) => button.classList.contains("active"));
    return active?.getAttribute(spec.toolAttr) || buttons[0]?.getAttribute(spec.toolAttr) || null;
  }

  return {
    id: spec.id,
    navEl,
    sectionEl,
    toolAttr: spec.toolAttr,
    selectTool,
    resolveInitialTool,
  };
}

export function createWorkflowPanelController({
  root = document.getElementById("workspaceWorkflowWrap"),
  toolGroups = WORKFLOW_PANEL_TOOL_GROUP_CONTRACT,
} = {}) {
  const rootEl = root instanceof Element ? root : null;
  const groupMap = new Map();
  let bound = false;

  if (rootEl) {
    for (const spec of toolGroups) {
      const group = buildToolGroup(rootEl, spec);
      if (group) groupMap.set(group.id, group);
    }
  }

  function syncInitialState() {
    for (const group of groupMap.values()) {
      const initialTool = group.resolveInitialTool();
      if (initialTool) group.selectTool(initialTool);
    }
  }

  function selectTool(groupId, toolId) {
    const group = groupMap.get(groupId);
    if (!group) return false;
    return group.selectTool(toolId);
  }

  function findSubmenuHost(menuGroup) {
    if (!rootEl || !menuGroup) return null;
    const selector = `[${WORKFLOW_PANEL_SUBMENU_CONTRACT.hostAttr}]`;
    const hosts = rootEl.querySelectorAll(selector);
    for (const host of hosts) {
      if (host.getAttribute(WORKFLOW_PANEL_SUBMENU_CONTRACT.hostAttr) === menuGroup) return host;
    }
    return null;
  }

  function activateSubmenu(menuGroup, tabId, { scrollIntoView = false } = {}) {
    if (!tabId) return false;
    const host = findSubmenuHost(menuGroup);
    if (!host) return false;
    const row = host.closest(WORKFLOW_PANEL_SUBMENU_CONTRACT.rowSelector);
    if (!row) return false;

    const tabSelector = `button[${WORKFLOW_PANEL_SUBMENU_CONTRACT.tabAttr}]`;
    host.querySelectorAll(tabSelector).forEach((button) => {
      const isActive = button.getAttribute(WORKFLOW_PANEL_SUBMENU_CONTRACT.tabAttr) === tabId;
      button.classList.toggle("active", isActive);
    });

    const panelSelector = `[${WORKFLOW_PANEL_SUBMENU_CONTRACT.panelAttr}]`;
    row.querySelectorAll(panelSelector).forEach((panel) => {
      const isActive = panel.getAttribute(WORKFLOW_PANEL_SUBMENU_CONTRACT.panelAttr) === tabId;
      panel.classList.toggle("active", isActive);
    });

    if (scrollIntoView) {
      row.scrollIntoView?.({ block: "nearest" });
    }
    return true;
  }

  function handleClick(event) {
    const target = event.target;
    if (!(target instanceof Element) || !rootEl) return;

    const navButton = target.closest(".workflow-tool-nav-item");
    if (navButton) {
      for (const group of groupMap.values()) {
        if (!group.navEl.contains(navButton)) continue;
        const toolId = navButton.getAttribute(group.toolAttr);
        if (toolId) {
          group.selectTool(toolId);
          return;
        }
      }
    }

    const submenuButton = target.closest(`button[${WORKFLOW_PANEL_SUBMENU_CONTRACT.tabAttr}]`);
    if (!submenuButton) return;
    const host = submenuButton.closest(`[${WORKFLOW_PANEL_SUBMENU_CONTRACT.hostAttr}]`);
    if (!host) return;
    const menuGroup = host.getAttribute(WORKFLOW_PANEL_SUBMENU_CONTRACT.hostAttr);
    const tabId = submenuButton.getAttribute(WORKFLOW_PANEL_SUBMENU_CONTRACT.tabAttr);
    if (!menuGroup || !tabId) return;
    activateSubmenu(menuGroup, tabId);
  }

  function bindEvents() {
    if (!rootEl || bound) return;
    rootEl.addEventListener("click", handleClick, true);
    bound = true;
  }

  function destroy() {
    if (!rootEl || !bound) return;
    rootEl.removeEventListener("click", handleClick, true);
    bound = false;
  }

  return {
    bindEvents,
    destroy,
    syncInitialState,
    selectTool,
    activateSubmenu,
  };
}
