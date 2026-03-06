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
