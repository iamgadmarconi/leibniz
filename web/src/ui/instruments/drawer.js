/**
 * Instruments drawer: slide-in panel for editing spacecraft instruments.
 * Reuses the .workflow-drawer CSS pattern from artifact-drawer.
 */

let _drawerEl = null;
let _titleEl = null;
let _activeSpacecraftId = null;

/** HTML template for the instruments drawer. */
export function renderInstrumentsDrawer() {
  return `
    <aside id="instrumentsDrawer" class="workflow-drawer instruments-drawer" aria-hidden="true">
      <div class="workflow-drawer-header">
        <span id="instrumentsDrawerTitle">Instruments</span>
        <button id="instrumentsDrawerClose" class="workflow-drawer-close" aria-label="Close drawer">
          &times;
        </button>
      </div>
      <div class="workflow-content">
        <div id="instrumentsList" class="instruments-list"></div>
      </div>
      <div class="instruments-drawer-footer">
        <button id="instrumentAddBtn" class="subtle-btn instruments-add-btn">+ Add Instrument</button>
      </div>
    </aside>
  `;
}

/** Bind the drawer element after it's mounted in the DOM. */
export function bindDrawerElement(root) {
  _drawerEl = root.getElementById("instrumentsDrawer");
  _titleEl = root.getElementById("instrumentsDrawerTitle");
}

/** Open the drawer for a specific spacecraft. */
export function openInstrumentsDrawer(spacecraftId, spacecraftName) {
  if (!_drawerEl) return;
  _activeSpacecraftId = spacecraftId;
  if (_titleEl) {
    _titleEl.textContent = `${spacecraftName || "Spacecraft"} — Instruments`;
  }
  _drawerEl.classList.add("open");
  _drawerEl.setAttribute("aria-hidden", "false");
}

/** Close the drawer. */
export function closeInstrumentsDrawer() {
  if (!_drawerEl) return;
  _drawerEl.classList.remove("open");
  _drawerEl.setAttribute("aria-hidden", "true");
  _activeSpacecraftId = null;
}

/** Whether the drawer is currently open. */
export function isDrawerOpen() {
  return _drawerEl?.classList.contains("open") ?? false;
}

/** The spacecraft ID the drawer is currently editing. */
export function getDrawerSpacecraftId() {
  return _activeSpacecraftId;
}
