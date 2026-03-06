import { focusOnBody } from "../runtime/main.js";
import { getRequiredElement } from "./dom.js";

function isEditableTarget(target) {
  if (!target || !(target instanceof Element)) return false;
  if (target.isContentEditable) return true;
  const tagName = target.tagName;
  return tagName === "INPUT" || tagName === "TEXTAREA" || tagName === "SELECT";
}

function cycleSelect(selectEl, step) {
  if (!selectEl || selectEl.options.length === 0) return false;
  const currentIndex = selectEl.selectedIndex >= 0 ? selectEl.selectedIndex : 0;
  const nextIndex = (currentIndex + step + selectEl.options.length) % selectEl.options.length;
  selectEl.selectedIndex = nextIndex;
  return true;
}

export function setupGlobalHotkeys(root = document, target = window) {
  const focusSelect = getRequiredElement("focusSelect", root);
  const speedSelect = getRequiredElement("speedSelect", root);

  target.addEventListener("keydown", (event) => {
    if (event.defaultPrevented) return;
    if (event.ctrlKey || event.metaKey || event.altKey) return;
    if (isEditableTarget(event.target)) return;

    if (event.key === "[") {
      event.preventDefault();
      if (cycleSelect(focusSelect, -1) && focusSelect.value) {
        focusOnBody(focusSelect.value);
      }
      return;
    }

    if (event.key === "]") {
      event.preventDefault();
      if (cycleSelect(focusSelect, 1) && focusSelect.value) {
        focusOnBody(focusSelect.value);
      }
      return;
    }

    if (event.key === "-" || event.key === "_") {
      event.preventDefault();
      if (cycleSelect(speedSelect, -1)) {
        speedSelect.dispatchEvent(new Event("change", { bubbles: true }));
      }
      return;
    }

    if (event.key === "=" || event.key === "+") {
      event.preventDefault();
      if (cycleSelect(speedSelect, 1)) {
        speedSelect.dispatchEvent(new Event("change", { bubbles: true }));
      }
    }
  });
}
