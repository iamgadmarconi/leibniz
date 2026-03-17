/**
 * UI helper functions extracted from bootstrap.js to reduce its size.
 */

export function createArtifactDrawerToggle(els, state) {
  return function setArtifactDrawerOpen(nextOpen) {
    state.artifactDrawerOpen = Boolean(nextOpen);
    if (els.artifactDrawerEl) {
      els.artifactDrawerEl.classList.toggle("open", state.artifactDrawerOpen);
      els.artifactDrawerEl.setAttribute("aria-hidden", state.artifactDrawerOpen ? "false" : "true");
    }
    if (els.artifactDrawerOpenBtn) {
      els.artifactDrawerOpenBtn.setAttribute("aria-expanded", state.artifactDrawerOpen ? "true" : "false");
    }
    const mainEl = document.querySelector(".main");
    if (mainEl) mainEl.classList.toggle("artifact-drawer-open", state.artifactDrawerOpen);
  };
}

export function createWorkflowArtifactPanelOpener(els, { getWorkflowController, getWorkflowPanelController }) {
  return function openWorkflowArtifactPanel({ menuGroup, tabId }) {
    if (els.dynTypeEl.value !== "builtin") {
      els.dynTypeEl.value = "builtin";
      els.dynTypeEl.dispatchEvent(new Event("change"));
    }
    if (els.modelSelectEl.value !== "cr3bp" && els.modelSelectEl.querySelector('option[value="cr3bp"]')) {
      els.modelSelectEl.value = "cr3bp";
      els.modelSelectEl.dispatchEvent(new Event("change"));
    }
    getWorkflowController()?.openDrawer();
    const cr3bpPanel = menuGroup === "orbit" ? "orbit" : menuGroup === "center" ? "center" : null;
    if (cr3bpPanel) {
      getWorkflowPanelController()?.selectTool("cr3bp", cr3bpPanel);
    }
    getWorkflowPanelController()?.activateSubmenu(menuGroup, tabId, { scrollIntoView: true });
  };
}

export function moveCr3bpSectionToWorkflowDrawer(els) {
  if (!els.workflowArtifactIcInputsHostEl || !els.cr3bpIcSectionEl) return;
  if (els.cr3bpIcSectionEl.parentElement === els.workflowArtifactIcInputsHostEl) return;
  els.workflowArtifactIcInputsHostEl.appendChild(els.cr3bpIcSectionEl);
  els.cr3bpIcSectionEl.style.marginTop = "0";
  if (els.cr3bpGenerateBtnEl) els.cr3bpGenerateBtnEl.style.display = "none";
  const librationRow = els.showLibrationBtn?.closest(".row");
  if (librationRow) librationRow.style.display = "none";
  if (els.librationStatusEl) els.librationStatusEl.style.display = "none";
}
