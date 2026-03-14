import {
  setAnimationPlaying,
  setAnimationSpeed,
  setAnimationTime,
  setScrubberCallback,
} from "../runtime/main.js";
import { bindPlaybackControls, setupPlayback } from "../ui/playback.js";
import { getRequiredElement } from "./dom.js";

export function addSpacecraftFocusButton(root = document) {
  const focusSelect = getRequiredElement("focusSelect", root);
  if (focusSelect.querySelector('option[value="spacecraft"]')) {
    return;
  }

  const option = root.createElement("option");
  option.value = "spacecraft";
  option.textContent = "spacecraft";
  focusSelect.appendChild(option);
}

export function setupPanelToggle(root = document) {
  const panel = getRequiredElement("secondaryPanel", root);
  const panelToggle = getRequiredElement("panelToggle", root);

  panelToggle.onclick = () => {
    panel.classList.toggle("collapsed");
    panelToggle.innerHTML = panel.classList.contains("collapsed") ? "&#9650;" : "&#9660;";
  };
}

const WORKSPACE_STORAGE_KEY = "leibniz:workspace-mode";

export function setupWorkspaceTabs(root = document) {
  const workspaceEl = root.getElementById("mainWorkspace");
  const tabButtons = root.querySelectorAll(".main-workspace-tabs button[data-workspace-tab]");
  if (!workspaceEl || !tabButtons.length) return;

  const stored = (typeof localStorage !== "undefined" && localStorage.getItem(WORKSPACE_STORAGE_KEY)) || "scene";
  const validModes = ["scene", "workflow", "scripting", "split"];
  const initialMode = validModes.includes(stored) ? stored : "scene";
  workspaceEl.setAttribute("data-workspace-mode", initialMode);

  tabButtons.forEach((btn) => {
    const active = btn.getAttribute("data-workspace-tab") === initialMode;
    btn.classList.toggle("active", active);
    btn.setAttribute("aria-selected", String(active));
  });

  tabButtons.forEach((button) => {
    button.addEventListener("click", () => {
      const mode = button.getAttribute("data-workspace-tab");
      if (!mode || !validModes.includes(mode)) return;

      tabButtons.forEach((b) => {
        b.classList.remove("active");
        b.setAttribute("aria-selected", "false");
      });
      button.classList.add("active");
      button.setAttribute("aria-selected", "true");
      workspaceEl.setAttribute("data-workspace-mode", mode);
      if (typeof localStorage !== "undefined") {
        localStorage.setItem(WORKSPACE_STORAGE_KEY, mode);
      }
    });
  });

  return {
    setMode(mode) {
      if (!validModes.includes(mode)) return;
      workspaceEl.setAttribute("data-workspace-mode", mode);
      tabButtons.forEach((btn) => {
        const active = btn.getAttribute("data-workspace-tab") === mode;
        btn.classList.toggle("active", active);
        btn.setAttribute("aria-selected", String(active));
      });
      if (typeof localStorage !== "undefined") {
        localStorage.setItem(WORKSPACE_STORAGE_KEY, mode);
      }
    },
    getMode() {
      return workspaceEl.getAttribute("data-workspace-mode") || "scene";
    },
  };
}

export function setupSidebarTabs(root = document) {
  const buttons = root.querySelectorAll(".sidebar-tabs button[data-tab]");
  buttons.forEach((button) => {
    button.addEventListener("click", () => {
      const tabId = button.getAttribute("data-tab");
      if (!tabId) return;

      root.querySelectorAll(".sidebar-tabs button[data-tab]").forEach((tabButton) => {
        tabButton.classList.remove("active");
      });
      root.querySelectorAll(".sidebar .tab-panel").forEach((panel) => {
        panel.classList.remove("active");
      });

      button.classList.add("active");
      const panel = root.getElementById(tabId);
      if (panel) {
        panel.classList.add("active");
      }
    });
  });
}

export function setupPlaybackUI(times, onTimeUpdate, root = document) {
  const playbackBar = getRequiredElement("playbackBar", root);
  const playPauseBtn = getRequiredElement("playPauseBtn", root);

  playbackBar.style.display = "flex";
  playPauseBtn.textContent = "\u25B6";
  setAnimationPlaying(false);

  setupPlayback(times, {
    root,
    setAnimationTime,
    setScrubberCallback,
    onTimeUpdate,
  });
}

export function bindGlobalPlaybackControls(root = document) {
  bindPlaybackControls({
    root,
    setAnimationPlaying,
    setAnimationSpeed,
  });
}
