import { workflowRegistry } from "./registry.js";

export function createWorkflowController({ elements }) {
  const drawerRoot = document.getElementById("workflowDrawer");
  const openBtn = document.getElementById("workflowDrawerOpen");
  const closeBtn = document.getElementById("workflowDrawerClose");

  let active = null;
  let drawerOpen = false;

  const ctx = {
    setVisibleTabs(tabIds, preferredActiveId) {
      const allowed = new Set(tabIds);
      const tabButtons = Array.from(document.querySelectorAll(".sidebar-tabs button[data-tab]"));

      for (const button of tabButtons) {
        const panelId = button.dataset.tab;
        const panel = panelId ? document.getElementById(panelId) : null;
        const visible = allowed.has(panelId);
        button.hidden = !visible;
        if (panel) panel.hidden = !visible;
      }

      const activePanel = document.querySelector(".sidebar-content .tab-panel.active");
      const currentActiveId = activePanel?.id || "";
      if (!allowed.has(currentActiveId) && preferredActiveId) {
        const targetButton = document.querySelector(`.sidebar-tabs button[data-tab="${preferredActiveId}"]`);
        if (targetButton) targetButton.click();
      }
    },
    ensureBuiltinCr3bpModel() {
      ctx.ensureBuiltinModel("cr3bp");
    },
    ensureBuiltinModel(modelIdOrIds) {
      if (!elements?.dynType || !elements?.modelSelect) return;
      const allowed = Array.isArray(modelIdOrIds) ? modelIdOrIds : [modelIdOrIds];
      const current = elements.modelSelect.value;
      if (allowed.includes(current)) return;
      const target = allowed[0];
      if (elements.dynType.value !== "builtin") {
        elements.dynType.value = "builtin";
        elements.dynType.dispatchEvent(new Event("change"));
      }
      if (elements.modelSelect.value !== target) {
        elements.modelSelect.value = target;
        elements.modelSelect.dispatchEvent(new Event("change"));
      }
    },
    setWorkflowNotice(message) {
      void message;
    },
    clearWorkflowNotice() {
      return;
    },
  };

  function selectWorkflow(id) {
    const next = workflowRegistry.find((plugin) => plugin.id === id);
    if (!next || next === active) return;
    if (active?.deactivate) active.deactivate(ctx);
    active = next;
    if (active.activate) active.activate(ctx);
  }

  function getActiveWorkflowId() {
    return active?.id || null;
  }

  function setDrawerOpen(nextOpen) {
    drawerOpen = Boolean(nextOpen);
    if (drawerRoot) {
      drawerRoot.classList.toggle("open", drawerOpen);
      drawerRoot.setAttribute("aria-hidden", drawerOpen ? "false" : "true");
    }
    if (openBtn) {
      openBtn.setAttribute("aria-expanded", drawerOpen ? "true" : "false");
    }
  }

  function openDrawer() {
    setDrawerOpen(true);
  }

  function closeDrawer() {
    setDrawerOpen(false);
  }

  function toggleDrawer() {
    setDrawerOpen(!drawerOpen);
  }

  if (openBtn) {
    openBtn.addEventListener("click", toggleDrawer);
  }
  if (closeBtn) {
    closeBtn.addEventListener("click", closeDrawer);
  }
  setDrawerOpen(false);

  return {
    selectWorkflow,
    getActiveWorkflowId,
    openDrawer,
    closeDrawer,
  };
}
